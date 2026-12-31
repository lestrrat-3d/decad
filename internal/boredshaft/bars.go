package boredshaft

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Bars is the union of round bars that all cross the thickest one, or the common
// part of two where Common is set. Its Payload is the record of cutting the
// thinner bars, its tools, from the thickest (agent-docs/bored-shaft-design.md,
// "Crossing bars").
type Bars struct {
	Payload
	Common bool
}

// BarsOf reads the record of joining a and b, in either order, or of their common
// part. Both are round bars, or one is a union of them that a further bar joins. ok
// is false where the bars are not proven apart from one another outside the thickest
// one, or one of them neither passes its wall in two separate mouths nor passes it
// in one and ends inside.
func BarsOf(a, b *topo.Body, common bool) (Bars, bool) {
	for _, pair := range [2][2]*topo.Body{{a, b}, {b, a}} {
		tool, ok := toolOf(pair[1])
		if !ok {
			continue
		}
		var p Payload
		switch held := pair[0].Payload.(type) {
		case Bars:
			if common || held.Common {
				continue
			}
			p = held.Payload
		case prismrecord.Payload:
			if !plain(held) {
				continue
			}
			p = Payload{Shaft: held, Origins: originsOf(pair[0]), joined: !common}
		default:
			continue
		}
		p = p.with(tool)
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
	body, _, err := buildBars(ctx, env, p)
	if err != nil {
		return nil, err
	}
	if err := chargeMap(body, p.prisms()); err != nil {
		return nil, err
	}
	return body, nil
}

// buildBars is BuildBars, and lists the flat ends of a union's bars, the thickest
// bar first and then as in Tools, by their Z0 and Z1. An end inside the thickest bar
// is nil.
func buildBars(ctx context.Context, env topo.Env, p Bars) (*topo.Body, [][2]*topo.Face, error) {
	frame, radius, cuts, err := p.cuts()
	if err != nil {
		return nil, nil, err
	}
	body, wall, err := operand(ctx, env, p.Shaft, p.Origins)
	if err != nil {
		return nil, nil, err
	}
	b := barsBuild{alloc: env.Alloc, frame: frame, radius: radius, scale: charge(p.Shaft, frame, radius), common: p.Common, body: body}
	if p.Common {
		err = b.commonPart(ctx, env, cuts[0], p.Tools[0], mapsOf(p.Shaft, p.Tools[0].Prism), wall)
	} else {
		err = b.union(ctx, env, p, cuts, wall)
	}
	if err != nil {
		return nil, nil, err
	}
	if !publish(body, frame, b.scale, b.volume, b.area, b.moment) {
		return nil, nil, errMiss
	}
	body.Payload = p
	return body, b.ends, topobuild.ValidateAnalyticMeasurements(body)
}

// barsBuild sums what the faces and bars of one body contribute.
type barsBuild struct {
	alloc  topo.Alloc
	frame  axes
	radius iv
	scale  float64 // what a point read through frame is charged
	common bool
	body   *topo.Body

	volume, area iv
	moment       [3]iv // about the frame's origin
	ends         [][2]*topo.Face
}

// endOf tells which flat end of pp's prism f is: zero at Z0, one at Z1.
func endOf(pp prismrecord.Payload, f *topo.Face) int {
	if f.CapRecord != nil && f.CapRecord.Z == pp.Z1 {
		return 1
	}
	return 0
}

// part is a face like the given one, with area.
func (b *barsBuild) part(like topo.Face, area iv) *topo.Face {
	like.Area, like.AreaBound = state(area)
	like.Body = b.body
	return topobuild.NewFace(b.alloc, like)
}

// add counts a solid or, with its three values negated, takes one away.
func (b *barsBuild) add(volume, area iv, moment [3]iv) {
	b.volume, b.area = b.volume.Add(volume), b.area.Add(area)
	for k := range moment {
		b.moment[k] = b.moment[k].Add(moment[k])
	}
}

// addBar counts all of bar, whose points are charged scale.
func (b *barsBuild) addBar(bar *topo.Body, scale float64) {
	volume := read(bar.Volume)
	moment := b.frame.local(bar.Centroid.Value.Sub(b.frame.Origin), intervaljet.Up(scale+bar.Centroid.Bound.Base()))
	for k := range moment {
		moment[k] = moment[k].Mul(volume)
	}
	b.add(volume, read(bar.Area), moment)
}

// barWall is the wall of tool's bar.
func barWall(tool Tool) topo.Face {
	return topo.Face{Surface: tool.Surface, NormalRecord: tool.Normal, Origins: tool.Origins}
}

// mouths closes the near and the far mouth, or the one that cut has, between the given faces of the shaft's
// wall and the bar's. scale is what the mouths' points are charged, and maps are the two prisms'.
func (b *barsBuild) mouths(cut Cut, scale float64, maps [2]heldMap, walls, bars [2]*topo.Face) error {
	for m, far := range [2]bool{false, true} {
		if cut.Stops[m] {
			continue
		}
		shaft, onShaft := walls[m].Surface.(surfacegeom.Cylinder)
		bar, onBar := bars[m].Surface.(surfacegeom.Cylinder)
		if !onShaft || !onBar {
			return errMiss
		}
		edge, ok := mouthEdge(b.alloc, b.frame, scale, b.radius, cut, far, b.common, maps, shaft, bar, walls[m], bars[m])
		if !ok {
			return errMiss
		}
		// A union keeps the outer side of both walls at a mouth, as a bore's cut
		// does for the shaft. The common part keeps the inner side of both.
		way := far == b.common
		walls[m].Loops = append(walls[m].Loops, topobuild.NewLoop(b.alloc, topo.Loop{Outer: b.common, CoEdges: []topo.CoEdge{{Edge: edge, Forward: way}}}))
		bars[m].Loops = append(bars[m].Loops, topobuild.NewLoop(b.alloc, topo.Loop{Outer: b.common && far && !cut.blind(), CoEdges: []topo.CoEdge{{Edge: edge, Forward: !way}}}))
	}
	return nil
}

func (b *barsBuild) commonPart(ctx context.Context, env topo.Env, cut Cut, tool Tool, maps [2]heldMap, wall *topo.Face) error {
	b.add(cut.taken(b.radius))
	like, half := topo.Face{Surface: wall.Surface, NormalRecord: wall.NormalRecord, Origins: wall.Origins}, intervaljet.Point(0.5)
	var walls [2]*topo.Face
	var faces []*topo.Face
	for m := range walls {
		if !cut.Stops[m] {
			walls[m] = b.part(like, cut.ShaftArea.Mul(half))
			faces = append(faces, walls[m])
		}
	}
	inner := b.part(barWall(tool), cut.boreWall())
	faces = append(faces, inner)
	if cut.blind() {
		end, err := floorOf(ctx, env, tool, cut, inner)
		if err != nil {
			return err
		}
		faces = append(faces, end)
	}
	b.body.Lumps[0].Shells[0].Faces = faces
	box, ok := commonBox(b.frame, b.radius, cut, b.scale)
	if !ok {
		return errMiss
	}
	b.body.Bounds = box
	return b.mouths(cut, b.scale, maps, walls, [2]*topo.Face{inner, inner})
}

// union adds the bars of p outside the shaft. They have no common point there, so
// each adds what it holds less its common part with the shaft.
func (b *barsBuild) union(ctx context.Context, env topo.Env, p Bars, cuts []Cut, wall *topo.Face) error {
	b.addBar(b.body, b.scale)
	shell, wallArea, scale := b.body.Lumps[0].Shells[0], faceArea(wall), b.scale
	b.ends = make([][2]*topo.Face, 1, len(cuts)+1)
	for _, f := range shell.Faces {
		if f != wall {
			b.ends[0][endOf(p.Shaft, f)] = f
		}
	}
	for i, cut := range cuts {
		tool := p.Tools[i]
		bar, whole, err := operand(ctx, env, tool.Prism, tool.Faces)
		if err != nil {
			return err
		}
		barScale := intervaljet.Up(scale + p.barCharge(tool.Prism, b.frame, cut, scale))
		b.scale = max(b.scale, barScale)
		volume, area, moment := cut.taken(b.radius)
		b.add(volume.Neg(), area.Neg(), [3]iv{moment[0].Neg(), moment[1].Neg(), moment[2].Neg()})
		b.addBar(bar, barScale)
		b.body.Bounds = boxAround(b.body.Bounds, bar.Bounds)
		// The mouths lie alike about Foot, so each takes half of the shaft's wall,
		// and each piece is the bar's wall up to Foot less half of the wall inside.
		half, around := intervaljet.Point(0.5), intervaljet.Point(2).Mul(pi).Mul(cut.Radius)
		var bars [2]*topo.Face
		for m, long := range [2]iv{cut.Ends[0].Neg(), cut.Ends[1]} {
			if !cut.Stops[m] {
				wallArea = wallArea.Sub(cut.ShaftArea.Mul(half))
				bars[m] = b.part(barWall(tool), around.Mul(long).Sub(cut.BoreArea.Mul(half)))
				shell.Faces = append(shell.Faces, bars[m])
			}
		}
		var ends [2]*topo.Face
		for _, end := range topobuild.Faces(bar) {
			if end == whole {
				continue
			}
			// Each rim of the bar's wall goes to the piece on its side.
			m := endOf(tool.Prism, end)
			if cut.Stops[m] {
				continue
			}
			for _, loop := range whole.Loops {
				rim := loop.CoEdges[0].Edge
				if rim.Faces[0] == end || rim.Faces[1] == end {
					bars[m].Loops = append(bars[m].Loops, loop)
					rim.Faces = []*topo.Face{bars[m], end}
				}
			}
			end.Body = b.body
			ends[m] = end
		}
		for m, end := range ends {
			if (end == nil) != cut.Stops[m] {
				return errMiss
			}
			if end != nil {
				shell.Faces = append(shell.Faces, end)
			}
		}
		b.ends = append(b.ends, ends)
		if err := b.mouths(cut, barScale, mapsOf(p.Shaft, tool.Prism), [2]*topo.Face{wall, wall}, bars); err != nil {
			return err
		}
	}
	wall.Area, wall.AreaBound = state(wallArea)
	return nil
}

// Piece tells the faces with the same origins apart (cutshape.Pieces): the two
// pieces of one bar's wall by their side, and copies of one bar by their cylinders.
// Every point of a piece lies on its mouth's side of the plane past reads, so the
// mean of its edges' ends does too.
func (p Bars) Piece(f *topo.Face) int {
	i := -1
	for k, tool := range p.Tools {
		if topobuild.SameOrigins(tool.Origins, f.Origins) && (i < 0 || tool.Surface == f.Surface) {
			i = k
		}
	}
	i = max(i, 0) // a patch of the thicker bar's wall has the one tool's two sides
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
	x := surfacegeom.CylinderCrossing3{Shaft: surfacegeom.Cylinder{Origin: shaft.Origin, Axis: shaft.Z}, Bore: p.Tools[i].Surface}
	if past(x, mean.Scale(1/max(ends, 1))) {
		return 2*i + 1
	}
	return 2 * i
}

// Thicker reports whether a, one of the two bodies that p was read from, holds the
// thickest bar.
func (p Bars) Thicker(a *topo.Body) bool {
	if _, joined := a.Payload.(Bars); joined {
		return true
	}
	prism, ok := a.Payload.(prismrecord.Payload)
	if !ok {
		return false
	}
	return radiusOf(prism) == radiusOf(p.Shaft)
}

// radiusOf is the radius of the round bar pp, zero where pp is none.
func radiusOf(pp prismrecord.Payload) float64 {
	_, _, radius, ok := circle(pp)
	if !ok {
		return 0
	}
	return radius
}

// barCharge is what reading a point of tool, the bar that cut was measured from,
// through the shaft's frame is charged on top of scale.
func (p Bars) barCharge(tool prismrecord.Payload, frame axes, cut Cut, scale float64) float64 {
	cu, cv, _, _ := circle(p.Shaft)
	defect, _, _ := lift(p.Shaft, cu, cv)
	tu, tv, _, _ := circle(tool)
	foot, _ := frame.world(cut.Foot, scale)
	size := foot.Len() + axesOf(tool, tu, tv).Origin.Len() + (tool.Z1 - tool.Z0) + frame.Origin.Len()
	return intervaljet.Up((frameSlack + 4*defect) * size)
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
