package boredshaft

import (
	"context"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Pipe is a union of round bars less a union of round bores: one through the
// thickest bar and then one in or through each of some others
// (agent-docs/bored-shaft-design.md, "Pipes"). Inner holds the bores, each ended
// at the flat ends of the bars it opens, so Inner lies in Outer and touches its
// boundary in Rings only.
type Pipe struct {
	Outer, Inner Bars
	// Rings are the flat ends that each bore opens, the thickest bore first and then
	// as in Inner.Tools, by the bore's own two ends.
	Rings [][2]Ring
}

// RecordsBoolean marks the record as Payload's does.
func (Pipe) RecordsBoolean() {}

// Ring names the flat end of one of Outer's bars that a bore opens: Bar is zero for
// the thickest one and else one more than the place in Outer.Tools, and End is zero
// at its Z0. Open is false where the bore ends in the hollow.
type Ring struct {
	Bar, End int
	Open     bool
}

// Transform returns the thickest bar's accumulated placement.
func (p Pipe) Transform() r3.Transform { return p.Outer.Transform() }

// Placed refuses, as a bored shaft does.
func (p Pipe) Placed(ctx context.Context, env topo.Env, t r3.Transform) (*topo.Body, error) {
	return p.Outer.Placed(ctx, env, t)
}

// Piece tells the faces with the same origins apart, as [Bars.Piece] does.
func (p Pipe) Piece(f *topo.Face) int {
	for _, tool := range p.Inner.Tools {
		if topobuild.SameOrigins(tool.Origins, f.Origins) {
			return p.Inner.Piece(f)
		}
	}
	return p.Outer.Piece(f)
}

// PipeOf reads the record of cutting tool from target. A union of bars takes the
// bore through its thickest bar, and a pipe one along another bar. ok is false for
// any other pair, and where a bore is not proven to stay inside its bars and to end
// past a bar's flat end or in the hollow.
func PipeOf(target, tool *topo.Body) (Pipe, bool) {
	next, ok := toolOf(tool)
	if !ok {
		return Pipe{}, false
	}
	switch held := target.Payload.(type) {
	case Bars:
		if held.Common {
			return Pipe{}, false
		}
		prism, rings, ok := held.trim(next.Prism)
		if !ok || !rings[0].Open || !rings[1].Open || rings[0].Bar != 0 || rings[1].Bar != 0 {
			return Pipe{}, false
		}
		return Pipe{Outer: held, Inner: Bars{Payload: Payload{Shaft: prism, Origins: next.Faces, joined: true}}, Rings: [][2]Ring{rings}}, true
	case Pipe:
		whole := next.Prism
		var rings [2]Ring
		if next.Prism, rings, ok = held.Outer.trim(whole); !ok || !held.clearOf(whole, rings) {
			return Pipe{}, false
		}
		inner := held.Inner.with(next)
		_, _, cuts, err := inner.cuts()
		if err != nil {
			return Pipe{}, false
		}
		for k, stops := range cuts[len(cuts)-1].Stops {
			if stops == rings[k].Open {
				return Pipe{}, false
			}
		}
		inner.proven = cuts
		held.Inner.Payload = inner
		held.Rings = append(append([][2]Ring(nil), held.Rings...), rings)
		return held, true
	}
	return Pipe{}, false
}

// clearOf reports whether tool, which opens rings, is apart from every other bar
// outside the thickest one. A tool may reach past the end that it opens.
func (p Pipe) clearOf(tool prismrecord.Payload, rings [2]Ring) bool {
	s, ok := seatOf(p.Outer.Shaft)
	if !ok {
		return false
	}
	bore, ok := s.place(tool)
	if !ok {
		return false
	}
	_, _, bars, err := p.Outer.cuts()
	if err != nil {
		return false
	}
	for i, bar := range bars {
		own := false
		for _, r := range rings {
			own = own || r.Open && r.Bar == i+1
		}
		if !own && !ClearOutside(bar, bore) {
			return false
		}
	}
	return true
}

// trim ends tool at the flat ends of the bars that it runs along and passes. A bar's
// end inside the thickest bar is not a face, so it ends no tool. ok is false where
// tool runs along no bar, or runs along the thickest one and another.
func (p Bars) trim(tool prismrecord.Payload) (out prismrecord.Payload, rings [2]Ring, ok bool) {
	_, _, cuts, err := p.cuts()
	if err != nil {
		return tool, rings, false
	}
	out = tool
	z, delta := [2]*float64{&out.Z0, &out.Z1}, [2]*float64{&out.Z0Delta, &out.Z1Delta}
	for i := range len(cuts) + 1 {
		bar, stops := p.Shaft, [2]bool{}
		if i > 0 {
			bar, stops = p.Tools[i-1].Prism, cuts[i-1].Stops
		}
		ends, turned, inside := along(bar, tool)
		if !inside {
			continue
		}
		for k, end := range ends {
			side := k
			if turned {
				side = 1 - k
			}
			if !end.passed || stops[side] || rings[k].Open {
				continue
			}
			*z[k], *delta[k], rings[k] = end.z, end.delta, Ring{Bar: i, End: side, Open: true}
		}
	}
	return out, rings, (rings[0].Open || rings[1].Open) && out.Z1 > out.Z0
}

// flatEnd is where a tool meets the plane of a bar's flat end: at the level z of the
// tool's own prism, give or take delta. passed tells whether the tool reaches it.
type flatEnd struct {
	z, delta float64
	passed   bool
}

// along reads the bar's two flat ends in the order the tool meets them, and turned
// where that is the other way round. ok is false where the tool is not proven to
// run along the bar, parallel to it within rounding and inside its wall.
func along(bar, tool prismrecord.Payload) (ends [2]flatEnd, turned, ok bool) {
	s, ok := seatOf(bar)
	if !ok {
		return ends, false, false
	}
	b, length, ok := s.hold(tool)
	if !ok {
		return ends, false, false
	}
	tilt := intervaljet.Up(b.Dir[0].Abs() + b.Dir[1].Abs())
	if !(tilt <= level) {
		return ends, false, false
	}
	turned = b.Dir[2].Hi < 0
	planes := [2]iv{intervaljet.Point(0), s.height}
	if turned {
		planes[0], planes[1] = planes[1], planes[0]
	}
	// The bar's end cuts the tool at a slant, by at most this along the tool.
	slant := intervaljet.Up(2 * b.Radius.Hi * tilt)
	held := [2]float64{tool.Z0, tool.Z1}
	for k, plane := range planes {
		t, ok := plane.Sub(b.Point[2]).Div(b.Dir[2])
		if !ok {
			return ends, false, false
		}
		x, y := b.Point[0].Add(t.Mul(b.Dir[0])), b.Point[1].Add(t.Mul(b.Dir[1]))
		off, ok := x.Sq().Add(y.Sq()).Sqrt()
		if !ok || !(off.Add(b.Radius).Hi+slant < s.radius.Lo) {
			return ends, false, false
		}
		// t counts along the tool as placed, and length is that of its whole prism.
		z, ok := t.Mul(intervaljet.Point(tool.Z1).Sub(intervaljet.Point(tool.Z0))).Div(length)
		if !ok {
			return ends, false, false
		}
		at, delta := state(intervaljet.Point(tool.Z0).Add(z))
		ends[k] = flatEnd{z: at, delta: intervaljet.Up(delta + slant), passed: t.Lo > slant && k == 0 || t.Hi+slant < length.Lo && k == 1}
		if bar.Frame == tool.Frame && bar.Xform == tool.Xform && held[k] == [2]float64{bar.Z0, bar.Z1}[k] {
			ends[k] = flatEnd{z: held[k], passed: true} // both end in one plane
		}
	}
	return ends, turned, true
}

// BuildPipe creates the topology of p and states volume, area and centroid. The bores'
// union is turned inside out: its walls bound the hollow, and each of its flat ends
// leaves a ring of the bar's. It builds no mesh.
func BuildPipe(ctx context.Context, env topo.Env, p Pipe) (*topo.Body, error) {
	body, ends, err := buildBars(ctx, env, p.Outer)
	if err != nil {
		return nil, err
	}
	inner, caps, err := buildBars(ctx, env, p.Inner)
	if err != nil {
		return nil, err
	}
	s, ok := seatOf(p.Outer.Shaft)
	if !ok {
		return nil, errMiss
	}
	b := barsBuild{alloc: env.Alloc, frame: s.frame, radius: s.radius, scale: charge(p.Outer.Shaft, s.frame, s.radius), body: body}
	reading := func(x *topo.Body) float64 {
		size := x.Centroid.Value.Len() + s.frame.Origin.Len()
		return intervaljet.Up(b.scale + (frameSlack+4*s.defect)*size)
	}
	b.addBar(inner, reading(inner))
	b.volume = b.volume.Neg()
	for k := range b.moment {
		b.moment[k] = b.moment[k].Neg()
	}
	b.addBar(body, reading(body))

	for _, e := range topobuild.Edges(inner) {
		e.Convex = !e.Convex && !e.Tangent
	}
	opened := map[*topo.Face]bool{}
	for i, pair := range p.Rings {
		for k, ring := range pair {
			if !ring.Open {
				continue
			}
			end, disc := ends[ring.Bar][ring.End], caps[i][k]
			if end == nil || disc == nil || len(disc.Loops) != 1 || len(disc.Loops[0].CoEdges) != 1 {
				return nil, errMiss
			}
			opened[disc] = true
			hole := faceArea(disc)
			left := faceArea(end).Sub(hole)
			if !(left.Lo > 0) {
				return nil, errMiss
			}
			end.Area, end.AreaBound = state(left)
			b.area = b.area.Sub(hole.Mul(intervaljet.Point(2)))
			// The hole's edge runs against the disc's.
			rim := disc.Loops[0].CoEdges[0]
			for j, f := range rim.Edge.Faces {
				if f == disc {
					rim.Edge.Faces[j] = end
				}
			}
			end.Loops = append(end.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: []topo.CoEdge{{Edge: rim.Edge, Forward: !rim.Forward}}}))
		}
	}
	shell := body.Lumps[0].Shells[0]
	for _, f := range topobuild.Faces(inner) {
		if opened[f] {
			continue
		}
		if _, wall := f.Surface.(surfacegeom.Cylinder); !wall {
			return nil, errMiss // a flat end that opens nothing
		}
		for _, loop := range f.Loops {
			for i := range loop.CoEdges {
				loop.CoEdges[i].Forward = !loop.CoEdges[i].Forward
			}
		}
		f.Reversed, f.Body = true, body
		shell.Faces = append(shell.Faces, f)
	}
	if !publish(body, s.frame, b.scale, b.volume, b.area, b.moment) {
		return nil, errMiss
	}
	if err := chargeMap(body, append(p.Outer.prisms(), p.Inner.prisms()...)); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, topobuild.ValidateAnalyticMeasurements(body)
}

// seat is a round prism that other prisms are read in: its frame, its radius and
// height, how far its held map is from a rigid one, and how far its held centre at
// Z0 is from the denoted one. Heights count from that centre, so the start is at zero
// give or take the prism's Z0Delta.
type seat struct {
	prism          prismrecord.Payload
	frame          axes
	radius, height iv
	defect, origin float64
	// hollow encloses the radius of a pipe's hole, and is zero for a solid shaft.
	hollow iv
}

func seatOf(pp prismrecord.Payload) (seat, bool) {
	cu, cv, radius, ok := circle(pp)
	if !ok {
		return seat{}, false
	}
	defect, origin, ok := lift(pp, cu, cv)
	return seat{prism: pp, frame: axesOf(pp, cu, cv), radius: wide(radius, 4*defect),
		height: give(wide(pp.Z1-pp.Z0, 4*defect), pp.Z1Delta), defect: defect, origin: origin}, ok
}

// give is x, give or take delta.
func give(x iv, delta float64) iv {
	if delta == 0 {
		return x
	}
	return x.Add(iv{Lo: -delta, Hi: delta})
}

// hold reads tool's axis and radius in s, and the length of its prism without what
// its ends give or take.
//
// The seat's held map can stretch by its defect, and the tool's by its own, so
// neither is a round cylinder exactly: each radius, length and coordinate is
// widened by four times the defects, which covers the stretch and the shear of
// a section across the axis.
func (s seat) hold(tool prismrecord.Payload) (b Bore, length iv, ok bool) {
	tu, tv, r, ok := circle(tool)
	if !ok {
		return Bore{}, iv{}, false
	}
	toolDefect, toolOrigin, ok := lift(tool, tu, tv)
	if !ok {
		return Bore{}, iv{}, false
	}
	own := axesOf(tool, tu, tv)
	radius := radiusOf(s.prism)
	defect := 4 * (s.defect + toolDefect)
	offset := own.Origin.Sub(s.frame.Origin)
	lengths := radius + (s.prism.Z1 - s.prism.Z0) + (tool.Z1 - tool.Z0)
	// Both held centres are off the ones their records denote.
	padOver := func(reach float64) float64 {
		return intervaljet.Up((s.origin+toolOrigin)*(1+defect) + (frameSlack+defect)*reach)
	}
	// reach bounds how far a removed point lies from the bore's held Point, in either reading of it.
	reach := lengths + s.frame.Origin.Len() + own.Origin.Len()
	pad := padOver(reach)
	if !(s.origin+pad <= level*radius) {
		// Far from the world's origin that allowance is too wide. The frame's rounding and the map's stretch act on
		// the offset between the two centres only; s.origin and toolOrigin carry what the centres themselves are off by.
		reach = lengths + 2*offset.Len()
		if pad = padOver(reach); !(s.origin+pad <= level*radius) {
			return Bore{}, iv{}, false
		}
	}
	return Bore{Point: s.frame.local(offset, pad), Dir: s.frame.local(own.Z, intervaljet.Up(frameSlack+defect)),
		Radius: wide(r, defect),
		// Twice the pad, for the point, and twice again what the direction and the radius can add across the reach.
		Slip: intervaljet.Up(2 * (pad + (frameSlack+defect)*(reach+r)))}, wide(tool.Z1-tool.Z0, defect), true
}

// place reads where tool passes s, and proves the class of
// agent-docs/bored-shaft-design.md §3 for the two alone: the mouths lie between the
// ends of s, and each end of the tool lies farther along its axis from Foot than any
// removed point, or one of them has its whole flat end inside s. The cut it returns
// has no integrals yet.
func (s seat) place(tool prismrecord.Payload) (Cut, bool) {
	bore, length, ok := s.hold(tool)
	if !ok {
		return Cut{}, false
	}
	cut, ok := place(s.radius, bore)
	if !ok || !(cut.Low.Lo > s.prism.Z0Delta) || !(cut.High.Hi < s.height.Lo) {
		return Cut{}, false
	}
	var from iv
	for k := range 3 {
		from = from.Add(cut.Foot[k].Sub(bore.Point[k]).Mul(cut.Axis[k]))
	}
	cut.Ends = [2]iv{give(from.Neg(), tool.Z0Delta), give(length.Sub(from), tool.Z1Delta)}
	cut.Slip = intervaljet.Up(bore.Slip + math.Abs(tool.Z0Delta) + math.Abs(tool.Z1Delta))
	for k, beyond := range [2]bool{cut.Ends[0].Hi < -cut.Reach.Hi, cut.Ends[1].Lo > cut.Reach.Hi} {
		cut.Stops[k] = !beyond
		// A bore in a pipe may stop only in the hollow, with its whole flat end.
		room := s.radius
		if s.hollow.Lo > 0 {
			room = s.hollow
		}
		if !beyond && (cut.Stops[1-k] || !stopsInside(room, s.prism.Z0Delta, s.height.Lo, cut, cut.Ends[k])) {
			return Cut{}, false
		}
	}
	return cut, true
}

// plain reports whether pp is a round prism whose ends are where it records them.
func plain(pp prismrecord.Payload) bool {
	return radiusOf(pp) > 0 && math.Abs(pp.Z0Delta)+math.Abs(pp.Z1Delta) == 0
}
