package boredshaft

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Tool is the prism of one bore's tool and what its wall face carried: its
// origins, its cylinder and the record that charges a normal read from that
// cylinder. The bore's wall is the same denoted cylinder, so it keeps all three
// and no rounded place or axis of this package's own stands for it.
type Tool struct {
	Prism   prismrecord.Payload
	Origins []provenance.Ref
	// Faces are the origins of all the tool's faces, by role.
	Faces   map[string][]provenance.Ref
	Surface surfacegeom.Cylinder
	Normal  *topo.NormalRef
}

// Payload is a round shaft with round bores through its wall. Shaft is the
// shaft's own prism, one whole circle swept along its normal, and Tools the
// bores' tools in the order they were cut. Build proves again that each bore
// passes the wall as two separate mouths between the ends and apart from every
// other bore.
type Payload struct {
	Shaft prismrecord.Payload
	Tools []Tool
	// Origins are the origins of the shaft's faces by the role its own prism
	// gives them, so the faces keep the identities the shaft had.
	Origins map[string][]provenance.Ref
	// joined marks the record of a union, whose tools must be apart from one
	// another only outside the shaft, and may each end inside it on one side.
	joined bool
	// proven are the measured cuts of the first bores, kept from the body the
	// record was read from, so a later cut measures its own bore only.
	proven []Cut
}

// RecordsBoolean marks the record, and Bars with it, as the exact result of a
// Boolean over the operands its producer names (boolchain.BooleanRecord).
func (Payload) RecordsBoolean() {}

// Of reads the record of cutting tool from target: target is a round shaft's
// own prism or a bored shaft, and tool a round prism. ok is false for any other
// pair. Build proves the record.
func Of(target, tool *topo.Body) (Payload, bool) {
	next, ok := toolOf(tool)
	if !ok {
		return Payload{}, false
	}
	var p Payload
	switch held := target.Payload.(type) {
	case Payload:
		p = held.with(next)
	case prismrecord.Payload:
		p = Payload{Shaft: held, Origins: originsOf(target)}.with(next)
	default:
		return Payload{}, false
	}
	_, _, _, ok = circle(p.Shaft)
	return p, ok
}

// with is p with one more tool.
func (p Payload) with(next Tool) Payload {
	p.Tools = append(append([]Tool(nil), p.Tools...), next)
	return p
}

// toolOf reads a round prism as a tool.
func toolOf(tool *topo.Body) (Tool, bool) {
	tp, isPrism := tool.Payload.(prismrecord.Payload)
	if !isPrism {
		return Tool{}, false
	}
	var wall *topo.Face
	var surface surfacegeom.Cylinder
	for _, f := range topobuild.Faces(tool) {
		if c, round := f.Surface.(surfacegeom.Cylinder); round {
			wall, surface = f, c
		}
	}
	if wall == nil || len(wall.Origins) == 0 {
		return Tool{}, false
	}
	return Tool{Prism: tp, Origins: wall.Origins, Faces: originsOf(tool), Surface: surface, Normal: wall.NormalRecord}, true
}

// originsOf lists the origins of b's faces by role. A copied body's faces name
// the producer they were copied from.
func originsOf(b *topo.Body) map[string][]provenance.Ref {
	out := map[string][]provenance.Ref{}
	for _, f := range topobuild.Faces(b) {
		if len(f.Origins) != 0 {
			out[f.Origins[0].Role] = f.Origins
		}
	}
	return out
}

// Transform returns the shaft's accumulated placement.
func (p Payload) Transform() r3.Transform { return p.Shaft.Xform }

// Placed refuses: the public body reads its second shape for a placement.
func (p Payload) Placed(context.Context, topo.Env, r3.Transform) (*topo.Body, error) {
	return nil, fmt.Errorf(`%w: a bored shaft is placed through its mesh`, decaderr.ErrUnsupported)
}

// errMiss is the refusal of a shaft or bore outside the class.
var errMiss = fmt.Errorf(`%w: not a round bore through a round shaft's wall, apart from the others`, decaderr.ErrUnsupported)

// circle reads a prism swept from one whole circle about (cu, cv), with no
// displacement and no rounding.
func circle(pp prismrecord.Payload) (cu, cv, radius float64, ok bool) {
	if len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		pp.Rounded != nil || pp.SurfaceResult || pp.Carriers != nil || pp.ExactCarriers != nil || len(pp.BlendSegs) != 0 || pp.Xform.IsReflection() || !(pp.Z1 > pp.Z0) {
		return 0, 0, 0, false
	}
	seg, isCircle := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !isCircle {
		return 0, 0, 0, false
	}
	return seg.Center.U, seg.Center.V, seg.Radius.Base(), seg.Radius.Base() > 0
}

// axes is a prism's circle as world vectors: Origin the centre at Z0, and X, Y,
// Z its frame's directions under its placement.
type axes struct{ Origin, X, Y, Z r3.Vec }

func axesOf(pp prismrecord.Payload, cu, cv float64) axes {
	return axes{Origin: pp.Point(cu, cv, pp.Z0), X: pp.Dir(1, 0, 0), Y: pp.Dir(0, 1, 0), Z: pp.Dir(0, 0, 1)}
}

// frameSlack widens every coordinate read through a frame: the frame is
// orthonormal to rounding only, and its vectors and the placed points are
// themselves rounded.
const frameSlack = 0x1p-44

// level is the largest error of the shaft's or a bore's place, as a share of the
// shaft's radius, that still counts as rounding. A pair placed less exactly takes
// the Boolean.
const level = 0x1p-32

// local encloses world vector v in the frame's coordinates, each widened by pad.
func (a axes) local(v r3.Vec, pad float64) [3]iv {
	pt := intervaljet.Point
	var out [3]iv
	for i, e := range [3]r3.Vec{a.X, a.Y, a.Z} {
		dot := pt(v.X).Mul(pt(e.X)).Add(pt(v.Y).Mul(pt(e.Y))).Add(pt(v.Z).Mul(pt(e.Z)))
		out[i] = dot.Add(iv{Lo: -pad, Hi: pad})
	}
	return out
}

// lift is what a prism's own lift charges: defect bounds how far its held map
// is from a rigid one, and origin how far the held centre at Z0 is from the
// centre the record denotes. The held centre can be far off where the frame's
// origin and the placement cancel, whatever its own size. ok is false where
// either is too large to state a cylinder by.
func lift(pp prismrecord.Payload, cu, cv float64) (defect, origin float64, ok bool) {
	factor := pp.LiftFactor()
	origin = pp.PointBoundWith(factor, proofbound.ExactScalar(cu), proofbound.ExactScalar(cv), proofbound.ExactScalar(pp.Z0))
	defect = intervaljet.Up(factor - 1)
	return defect, origin, defect >= 0 && defect <= 0x1p-20 && origin >= 0 && !math.IsInf(origin, 0)
}

// wide encloses x scaled by any factor within rel of one.
func wide(x, rel float64) iv {
	return intervaljet.Point(x).Mul(iv{Lo: intervaljet.Down(1 - rel), Hi: intervaljet.Up(1 + rel)})
}

// world is the frame's point with local coordinates p, as a held point and a
// bound on its distance from every point of the enclosure, pad included.
func (a axes) world(p [3]iv, pad float64) (r3.Vec, float64) {
	mid := func(x iv) float64 { return x.Lo + (x.Hi-x.Lo)/2 }
	held := a.Origin.Add(a.X.Scale(mid(p[0]))).Add(a.Y.Scale(mid(p[1]))).Add(a.Z.Scale(mid(p[2])))
	spread := math.Sqrt(p[0].Width()*p[0].Width() + p[1].Width()*p[1].Width() + p[2].Width()*p[2].Width())
	return held, intervaljet.Up(spread + pad)
}

// cuts measures every bore of p in the shaft's coordinates and proves the class.
// The radius it returns encloses the shaft's.
//
// The shaft's held map can stretch by its defect, and the tool's by its own, so
// neither is a round cylinder exactly: each radius, length and coordinate is
// widened by four times the defects, which covers the stretch and the shear of
// a section across the axis.
func (p Payload) cuts() (axes, iv, []Cut, error) {
	cu, cv, radius, ok := circle(p.Shaft)
	if !ok {
		return axes{}, iv{}, nil, errMiss
	}
	shaftDefect, shaftOrigin, ok := lift(p.Shaft, cu, cv)
	if !ok {
		return axes{}, iv{}, nil, errMiss
	}
	shaft := axesOf(p.Shaft, cu, cv)
	R := wide(radius, 4*shaftDefect)
	height := wide(p.Shaft.Z1-p.Shaft.Z0, 4*shaftDefect).Lo
	scale := radius + (p.Shaft.Z1 - p.Shaft.Z0) + shaft.Origin.Len()
	out := make([]Cut, len(p.Tools))
	copy(out, p.proven)
	for i, tool := range p.Tools {
		if i < len(p.proven) {
			continue
		}
		tu, tv, r, ok := circle(tool.Prism)
		if !ok {
			return axes{}, iv{}, nil, errMiss
		}
		toolDefect, toolOrigin, ok := lift(tool.Prism, tu, tv)
		if !ok {
			return axes{}, iv{}, nil, errMiss
		}
		own := axesOf(tool.Prism, tu, tv)
		defect := 4 * (shaftDefect + toolDefect)
		reach := scale + own.Origin.Len() + (tool.Prism.Z1 - tool.Prism.Z0)
		// Both held centres are off the ones their records denote.
		pad := intervaljet.Up((shaftOrigin+toolOrigin)*(1+defect) + (frameSlack+defect)*reach)
		if !(shaftOrigin+pad <= level*radius) {
			return axes{}, iv{}, nil, errMiss
		}
		bore := Bore{Point: shaft.local(own.Origin.Sub(shaft.Origin), pad), Dir: shaft.local(own.Z, intervaljet.Up(frameSlack+defect)),
			Radius: wide(r, defect)}
		cut, ok := Measure(R, bore)
		if !ok || !(cut.Low.Lo > 0) || !(cut.High.Hi < height) {
			return axes{}, iv{}, nil, errMiss
		}
		// The tool passes the whole wall: both its ends are farther along its
		// axis from Foot than any removed point. A joined bar may have one of them
		// inside the shaft instead.
		var from iv
		for k := range 3 {
			from = from.Add(cut.Foot[k].Sub(bore.Point[k]).Mul(cut.Axis[k]))
		}
		length := wide(tool.Prism.Z1-tool.Prism.Z0, defect)
		cut.Ends = [2]iv{from.Neg(), length.Sub(from)}
		for k, beyond := range [2]bool{from.Lo > cut.Reach.Hi, cut.Ends[1].Lo > cut.Reach.Hi} {
			cut.Stops[k] = !beyond
			if !beyond && (!p.joined || cut.Stops[1-k] || !stopsInside(R, height, cut, cut.Ends[k])) {
				return axes{}, iv{}, nil, errMiss
			}
		}
		distinct := Clear
		if p.joined {
			distinct = ClearOutside
		}
		for _, earlier := range out[:i] {
			if !distinct(earlier, cut) {
				return axes{}, iv{}, nil, errMiss
			}
		}
		out[i] = cut
	}
	return shaft, R, out, nil
}

// Build creates the shaft's topology with two closed mouths in its wall and one
// wall for each bore, and states volume, area and centroid from the shaft's own
// less what each bore's integrals enclose. It builds no mesh.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	shaft, radius, cuts, err := p.cuts()
	if err != nil {
		return nil, err
	}
	body, wall, err := operand(ctx, env, p.Shaft, p.Origins)
	if err != nil {
		return nil, err
	}
	shell := body.Lumps[0].Shells[0]
	shaftSurface, ok := wall.Surface.(surfacegeom.Cylinder)
	if !ok {
		return nil, errMiss
	}
	scale := charge(p.Shaft, shaft, radius)

	volume, area := read(body.Volume), read(body.Area)
	wallArea := iv{Lo: intervaljet.Down(wall.Area - wall.AreaBound), Hi: intervaljet.Up(wall.Area + wall.AreaBound)}
	// The first moment of the body about the shaft's origin, in its coordinates.
	centre := shaft.local(body.Centroid.Value.Sub(shaft.Origin), scale)
	var moment [3]iv
	for k := range moment {
		pad := body.Centroid.Bound.Base()
		moment[k] = centre[k].Add(iv{Lo: -pad, Hi: pad}).Mul(volume)
	}
	for i, cut := range cuts {
		tool := p.Tools[i]
		lever, ok := cut.Moment.Div(cut.Volume)
		if !ok {
			return nil, errMiss
		}
		for k := range moment {
			moment[k] = moment[k].Sub(cut.Foot[k].Add(lever.Mul(cut.Normal[k])).Mul(cut.Volume))
		}
		volume = volume.Sub(cut.Volume)
		area = area.Sub(cut.ShaftArea).Add(cut.BoreArea)
		wallArea = wallArea.Sub(cut.ShaftArea)

		boreArea, boreAreaBound := state(cut.BoreArea)
		face := topobuild.NewFace(env.Alloc, topo.Face{
			Area: boreArea, AreaBound: boreAreaBound,
			Surface: tool.Surface, NormalRecord: tool.Normal,
			// The material is outside a hole's wall.
			Reversed: true,
			Origins:  tool.Origins,
			Body:     body,
		})
		for _, far := range [2]bool{false, true} {
			// A hole's mouth is concave by the walked boundary, as a hole's rim is.
			edge, ok := mouthEdge(env.Alloc, shaft, scale, radius, cut, far, false, shaftSurface, tool.Surface, wall, face)
			if !ok {
				return nil, errMiss
			}
			wall.Loops = append(wall.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: []topo.CoEdge{{Edge: edge, Forward: !far}}}))
			face.Loops = append(face.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: far, CoEdges: []topo.CoEdge{{Edge: edge, Forward: far}}}))
		}
		shell.Faces = append(shell.Faces, face)
	}
	if !publish(body, shaft, scale, volume, area, moment) {
		return nil, errMiss
	}
	wall.Area, wall.AreaBound = state(wallArea)
	p.proven = cuts
	body.Payload = p
	return body, nil
}

// operand builds the round prism pp and returns its wall. Its faces keep the
// origins that kept has for their roles.
func operand(ctx context.Context, env topo.Env, pp prismrecord.Payload, kept map[string][]provenance.Ref) (*topo.Body, *topo.Face, error) {
	body, err := prismrecord.Build(ctx, env, pp, freeform.NewFreeformWork())
	if err != nil {
		return nil, nil, err
	}
	var wall *topo.Face
	for _, f := range topobuild.Faces(body) {
		if _, round := f.Surface.(surfacegeom.Cylinder); round {
			wall = f
		}
		for _, o := range f.Origins {
			if was, ok := kept[o.Role]; ok && o.Producer == env.Ref {
				f.Origins = was
				break
			}
		}
	}
	if wall == nil || len(body.Lumps) != 1 || len(body.Lumps[0].Shells) != 1 {
		return nil, nil, errMiss
	}
	return body, wall, nil
}

// charge is what a point read through the held frame of the shaft pp is charged:
// the held centre's own distance from the denoted one, and the frame's defect and
// rounding over the size of the shaft.
func charge(pp prismrecord.Payload, frame axes, radius iv) float64 {
	cu, cv, _, _ := circle(pp)
	defect, off, _ := lift(pp, cu, cv)
	return intervaljet.Up(off + (frameSlack+4*defect)*(radius.Hi+(pp.Z1-pp.Z0)+frame.Origin.Len()))
}

// mouthEdge is the closed edge of one mouth between a face of the shaft's wall
// and one of the bore's. scale is the frame's charge.
func mouthEdge(alloc topo.Alloc, frame axes, scale float64, radius iv, cut Cut, far, convex bool,
	shaft, bore surfacegeom.Cylinder, wall, face *topo.Face) (*topo.Edge, bool) {
	// The mouth's one vertex is its point at x = r: there y = 0 and
	// s = ±sqrt(R² − (e + r)²)/Sin, positive at the mouth the axis leaves by.
	root, ok := radius.Sq().Sub(cut.Offset.Add(cut.Radius).Sq()).Sqrt()
	if !ok {
		return nil, false
	}
	along, _ := root.Div(cut.Sin)
	if !far {
		along = along.Neg()
	}
	var at [3]iv
	for k := range at {
		at[k] = cut.Foot[k].Add(cut.Radius.Mul(cut.Normal[k])).Add(along.Mul(cut.Axis[k]))
	}
	held, bound := frame.world(at, scale)
	v := topobuild.NewVertex(alloc, topo.Vertex{Position: held, Bound: units.Millimeters(bound)})
	gap, ok := crossingGap(radius, cut)
	if !ok {
		return nil, false
	}
	departure := intervaljet.Up(scale + gap)
	return topobuild.NewEdge(alloc, topo.Edge{
		Convex:          convex,
		LengthUnbounded: true,
		Curve:           surfacegeom.CylinderCrossing3{Shaft: shaft, Bore: bore, Far: far, Bound: units.Millimeters(departure)},
		Start:           v, End: v,
		Faces: []*topo.Face{wall, face},
	}), true
}

// publish states body's volume, area and centroid. moment is its first moment
// about the frame's origin, and scale the frame's charge. ok is false where the
// volume is not proven positive.
func publish(body *topo.Body, frame axes, scale float64, volume, area iv, moment [3]iv) bool {
	if !(volume.Lo > 0) {
		return false
	}
	v, vb := state(volume)
	body.Volume = measurement.Measurement{Value: units.CubicMillimeters(v), Exactness: measurement.ExactnessOf(vb), Bound: units.CubicMillimeters(vb)}
	a, ab := state(area)
	body.Area = measurement.Measurement{Value: units.SquareMillimeters(a), Exactness: measurement.ExactnessOf(ab), Bound: units.SquareMillimeters(ab)}
	var at [3]iv
	for k := range at {
		at[k], _ = moment[k].Div(volume)
	}
	held, bound := frame.world(at, scale)
	body.Centroid = measurement.VecMeasurement{Value: held, Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound)}
	body.VolumeLineage = nil // the lineage of the whole operand does not state this volume
	return true
}

// state is x as a stored value, which stands for the whole interval: the bound is
// the farther end.
func state(x iv) (float64, float64) {
	m := mid(x)
	return m, intervaljet.Up(max(m-x.Lo, x.Hi-m))
}

// read encloses what m states.
func read(m measurement.Measurement) iv {
	return iv{Lo: intervaljet.Down(m.Value.Base() - m.Bound.Base()), Hi: intervaljet.Up(m.Value.Base() + m.Bound.Base())}
}

// mid is the middle of x.
func mid(x iv) float64 { return x.Lo + (x.Hi-x.Lo)/2 }
