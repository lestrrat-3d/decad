package boredshaft

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Bars is the union of two crossing round bars, or their common part where
// Common is set. Its Payload is the record of cutting the thinner bar, its one
// tool, from the thicker one (agent-docs/bored-shaft-design.md, "Crossing bars").
type Bars struct {
	Payload
	Common bool
}

// BarsOf reads the record of two round bars, in either order. ok is false for a
// pair that is not proven to cross in two separate mouths.
func BarsOf(a, b *topo.Body, common bool) (Bars, bool) {
	for _, pair := range [2][2]*topo.Body{{a, b}, {b, a}} {
		p, ok := Of(pair[0], pair[1])
		if !ok || len(p.Tools) != 1 {
			continue
		}
		if _, _, cuts, err := p.cuts(); err == nil {
			p.proven = cuts
			return Bars{Payload: p, Common: common}, true
		}
	}
	return Bars{}, false
}

// BuildBars creates the topology and states volume, area, centroid and box. It
// builds no mesh.
func BuildBars(ctx context.Context, env topo.Env, p Bars) (*topo.Body, error) {
	frame, radius, cuts, err := p.cuts()
	if err != nil {
		return nil, err
	}
	cut, tool := cuts[0], p.Tools[0]
	body, wall, err := operand(ctx, env, p.Shaft, p.Origins)
	if err != nil {
		return nil, err
	}
	shell, surface := body.Lumps[0].Shells[0], wall.Surface.(surfacegeom.Cylinder)
	half := intervaljet.Point(0.5)
	part := func(like topo.Face, area iv) *topo.Face {
		like.Area, like.AreaBound = state(area)
		like.Body = body
		return topobuild.NewFace(env.Alloc, like)
	}
	barWall := topo.Face{Surface: tool.Surface, NormalRecord: tool.Normal, Origins: tool.Origins}

	scale := charge(p.Shaft, frame, radius)
	volume, area := cut.Volume, cut.ShaftArea.Add(cut.BoreArea)
	var moment [3]iv
	for k := range moment {
		moment[k] = cut.Foot[k].Mul(cut.Volume).Add(cut.Normal[k].Mul(cut.Moment))
	}
	// walls and bars are the faces of the two walls at the near and far mouth.
	var walls, bars [2]*topo.Face
	if p.Common {
		like := topo.Face{Surface: surface, NormalRecord: wall.NormalRecord, Origins: wall.Origins}
		walls = [2]*topo.Face{part(like, cut.ShaftArea.Mul(half)), part(like, cut.ShaftArea.Mul(half))}
		inner := part(barWall, cut.BoreArea)
		bars = [2]*topo.Face{inner, inner}
		shell.Faces = []*topo.Face{walls[0], walls[1], inner}
		box, ok := commonBox(frame, radius, cut, scale)
		if !ok {
			return nil, errMiss
		}
		body.Bounds = box
	} else {
		bar, whole, err := operand(ctx, env, tool.Prism, tool.Faces)
		if err != nil {
			return nil, err
		}
		before, barScale := p.beforeFoot(frame, cut, scale)
		scale = intervaljet.Up(scale + barScale)
		walls = [2]*topo.Face{wall, wall}
		wall.Area, wall.AreaBound = state(faceArea(wall).Sub(cut.ShaftArea))
		// The mouths lie alike about Foot, so each piece is the wall's share up
		// to Foot less half of the wall inside the shaft.
		inside := cut.BoreArea.Mul(half)
		for m, share := range [2]iv{before, intervaljet.Point(1).Sub(before)} {
			bars[m] = part(barWall, faceArea(whole).Mul(share).Sub(inside))
		}
		volume, area = volume.Neg(), area.Neg()
		for k := range moment {
			moment[k] = moment[k].Neg()
		}
		for _, b := range [2]*topo.Body{body, bar} {
			own := read(b.Volume)
			centre := frame.local(b.Centroid.Value.Sub(frame.Origin), intervaljet.Up(scale+b.Centroid.Bound.Base()))
			for k := range moment {
				moment[k] = moment[k].Add(centre[k].Mul(own))
			}
			volume, area = volume.Add(own), area.Add(read(b.Area))
		}
		body.Bounds = boxAround(body.Bounds, bar.Bounds)
		for _, end := range topobuild.Faces(bar) {
			if end == whole {
				continue
			}
			// Each rim of the bar's wall goes to the piece on its side.
			m := 0
			if end.CapRecord != nil && end.CapRecord.Z == tool.Prism.Z1 {
				m = 1
			}
			for _, loop := range whole.Loops {
				rim := loop.CoEdges[0].Edge
				if rim.Faces[0] == end || rim.Faces[1] == end {
					bars[m].Loops = append(bars[m].Loops, loop)
					rim.Faces = []*topo.Face{bars[m], end}
				}
			}
			end.Body = body
			shell.Faces = append(shell.Faces, end)
		}
		shell.Faces = append(shell.Faces, bars[0], bars[1])
	}
	for m, far := range [2]bool{false, true} {
		edge, ok := mouthEdge(env.Alloc, frame, scale, radius, cut, far, p.Common, surface, tool.Surface, walls[m], bars[m])
		if !ok {
			return nil, errMiss
		}
		// A union keeps the outer side of both walls at a mouth, as a bore's cut
		// does for the shaft. The common part keeps the inner side of both.
		way := far == p.Common
		walls[m].Loops = append(walls[m].Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: p.Common, CoEdges: []topo.CoEdge{{Edge: edge, Forward: way}}}))
		bars[m].Loops = append(bars[m].Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: p.Common && far, CoEdges: []topo.CoEdge{{Edge: edge, Forward: !way}}}))
	}
	if !publish(body, frame, scale, volume, area, moment) {
		return nil, errMiss
	}
	body.Payload = p
	return body, topobuild.ValidateAnalyticMeasurements(body)
}

// Far reports whether f, one of the two pieces of a bar's wall, lies at the far
// mouth (cutshape.Sided). Every point of such a piece lies on its mouth's side of
// the plane past reads, so the mean of its edges' ends does too.
func (p Bars) Far(f *topo.Face) bool {
	var mean r3.Vec
	ends := 0.0
	for _, loop := range f.Loops {
		for _, c := range loop.CoEdges {
			mean = mean.Add(c.Edge.Start.Position)
			ends++
		}
	}
	cu, cv, _, _ := circle(p.Shaft)
	shaft := axesOf(p.Shaft, cu, cv)
	x := surfacegeom.CylinderCrossing3{Shaft: surfacegeom.Cylinder{Origin: shaft.Origin, Axis: shaft.Z}, Bore: p.Tools[0].Surface}
	return past(x, mean.Scale(1/max(ends, 1)))
}

// beforeFoot is the share of the bar's length that lies before cut's Foot, a
// point of the bar's axis, and what reading a point of the bar through the
// shaft's frame is charged on top of scale.
func (p Bars) beforeFoot(frame axes, cut Cut, scale float64) (iv, float64) {
	cu, cv, _, _ := circle(p.Shaft)
	defect, _, _ := lift(p.Shaft, cu, cv)
	tool := p.Tools[0].Prism
	tu, tv, _, _ := circle(tool)
	toolDefect, toolOrigin, _ := lift(tool, tu, tv)
	start, length := axesOf(tool, tu, tv).Origin, tool.Z1-tool.Z0
	foot, bound := frame.world(cut.Foot, scale)
	size := foot.Len() + start.Len() + length + frame.Origin.Len()
	pad := intervaljet.Up(bound + toolOrigin + frameSlack*size)
	far := foot.Sub(start).Len()
	share, _ := iv{Lo: intervaljet.Down(far - pad), Hi: intervaljet.Up(far + pad)}.Div(wide(length, 4*(defect+toolDefect)))
	return share, intervaljet.Up((frameSlack + 4*defect) * size)
}

// faceArea encloses what f states as its area.
func faceArea(f *topo.Face) iv {
	return iv{Lo: intervaljet.Down(f.Area - f.AreaBound), Hi: intervaljet.Up(f.Area + f.AreaBound)}
}

// boxAround is the box of both boxes.
func boxAround(a, b measurement.Box) measurement.Box {
	bound := max(a.Bound.Base(), b.Bound.Base())
	return measurement.Box{Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound),
		Min: r3.NewVec(min(a.Min.X, b.Min.X), min(a.Min.Y, b.Min.Y), min(a.Min.Z, b.Min.Z)),
		Max: r3.NewVec(max(a.Max.X, b.Max.X), max(a.Max.Y, b.Max.Y), max(a.Max.Z, b.Max.Z))}
}
