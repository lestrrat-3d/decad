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
	"github.com/lestrrat-3d/decad/internal/revolveplan"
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

// Payload is a round shaft with round bores through its wall, each open at both
// ends or with a flat floor inside the shaft. Shaft is the
// shaft's own prism, one whole circle swept along its normal, and Tools the
// bores' tools in the order they were cut. Build proves again that each bore
// passes the wall as one or two separate mouths between the ends and apart from
// every other bore.
type Payload struct {
	Shaft prismrecord.Payload
	Tools []Tool
	// Origins are the origins of the shaft's faces by the role its own prism
	// gives them, so the faces keep the identities the shaft had.
	Origins map[string][]provenance.Ref
	// joined marks the record of a union, whose tools must be apart from one
	// another only outside the shaft.
	joined bool
	// proven are the measured cuts of the first bores, kept from the body the
	// record was read from, so a later cut measures its own bore only.
	proven []Cut
	// host is the solid that has Shaft as one of its walls, and nil where Shaft is the whole shaft.
	host *host
	// tube is set where the shaft is a pipe, and inner then holds what proven's cuts take from its hollow.
	tube  *tube
	inner []Cut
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
	case Drilled:
		p = held.with(next)
	case prismrecord.Payload:
		if len(held.Profile.Holes) != 0 {
			return tubeOf(held, originsOf(target), next)
		}
		p = Payload{Shaft: held, Origins: originsOf(target)}.with(next)
	case revolveplan.Payload:
		if result, ok := hostOf(target, held, next); ok {
			return result, true
		}
		return turnedTubeOf(target, held, next)
	default:
		return Payload{}, false
	}
	return p, plain(p.Shaft)
}

// with is p with one more tool.
func (p Payload) with(next Tool) Payload {
	p.Tools = append(append([]Tool(nil), p.Tools...), next)
	return p
}

// toolOf reads a round prism as a tool.
func toolOf(tool *topo.Body) (Tool, bool) {
	tp, isPrism := tool.Payload.(prismrecord.Payload)
	if !isPrism || !plain(tp) {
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
// displacement of the circle and no rounding.
func circle(pp prismrecord.Payload) (cu, cv, radius float64, ok bool) {
	if len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 || pp.SectionDelta != 0 ||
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
func (p Payload) cuts() (axes, iv, []Cut, error) {
	s, ok := seatOf(p.Shaft)
	if !ok {
		return axes{}, iv{}, nil, errMiss
	}
	if p.tube != nil {
		s.hollow = wide(p.tube.radius, 4*s.defect)
	}
	distinct := Clear
	if p.joined {
		distinct = ClearOutside
	}
	out := make([]Cut, len(p.Tools))
	for i := copy(out, p.proven); i < len(out); i++ {
		cut, ok := s.place(p.Tools[i].Prism)
		if !ok {
			return axes{}, iv{}, nil, errMiss
		}
		if p.host != nil && !p.host.clear(s, p.Tools[i].Prism) {
			return axes{}, iv{}, nil, errMiss
		}
		for _, earlier := range out[:i] {
			if !distinct(earlier, cut) {
				return axes{}, iv{}, nil, errMiss
			}
		}
		if !cut.integrate(s.radius) {
			return axes{}, iv{}, nil, errMiss
		}
		out[i] = cut
	}
	return s.frame, s.radius, out, nil
}

// Build creates the shaft's topology with the closed mouths in its wall, one
// wall for each bore and a floor for each blind one, and states volume, area and centroid from the shaft's own
// less what each bore's integrals enclose. It builds no mesh.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	shaft, radius, cuts, err := p.cuts()
	if err != nil {
		return nil, err
	}
	hollows, err := p.hollows(cuts)
	if err != nil {
		return nil, err
	}
	var body *topo.Body
	var wall, hole *topo.Face
	if p.tube != nil {
		body, wall, hole, err = p.rebuildTube(ctx, env)
	} else {
		body, wall, err = p.rebuild(ctx, env)
	}
	if err != nil {
		return nil, err
	}
	shell := body.Lumps[0].Shells[0]
	shaftSurface, ok := wall.Surface.(surfacegeom.Cylinder)
	if !ok {
		return nil, errMiss
	}
	// The centroid of a longer or wider solid can lie farther out than any point of the shaft.
	defect, _, _ := lift(p.Shaft, 0, 0)
	scale := intervaljet.Up(charge(p.Shaft, shaft, radius) + (frameSlack+4*defect)*body.Centroid.Value.Sub(shaft.Origin).Len())

	volume, area := read(body.Volume), read(body.Area)
	wallArea := iv{Lo: intervaljet.Down(wall.Area - wall.AreaBound), Hi: intervaljet.Up(wall.Area + wall.AreaBound)}
	// The first moment of the body about the shaft's origin, in its coordinates.
	centre := shaft.local(body.Centroid.Value.Sub(shaft.Origin), scale)
	var moment [3]iv
	for k := range moment {
		pad := body.Centroid.Bound.Base()
		moment[k] = centre[k].Add(iv{Lo: -pad, Hi: pad}).Mul(volume)
	}
	var holeArea iv
	var holeSurface surfacegeom.Cylinder
	if hole != nil {
		if holeSurface, ok = hole.Surface.(surfacegeom.Cylinder); !ok {
			return nil, errMiss
		}
		holeArea = iv{Lo: intervaljet.Down(hole.Area - hole.AreaBound), Hi: intervaljet.Up(hole.Area + hole.AreaBound)}
	}
	for i, cut := range cuts {
		// cut is a copy: a one-wall bore halves its areas below.
		tool := p.Tools[i]
		if hole == nil {
			inside := cut.boreWall()
			if cut.blind() {
				gone, _, first := cut.taken(radius)
				for k := range moment {
					moment[k] = moment[k].Sub(first[k])
				}
				volume = volume.Sub(gone)
			} else {
				lever, ok := cut.Moment.Div(cut.Volume)
				if !ok {
					return nil, errMiss
				}
				for k := range moment {
					moment[k] = moment[k].Sub(cut.Foot[k].Add(lever.Mul(cut.Normal[k])).Mul(cut.Volume))
				}
				volume = volume.Sub(cut.Volume)
			}
			area = area.Sub(cut.shaftWall()).Add(inside)
			wallArea = wallArea.Sub(cut.shaftWall())

			boreArea, boreAreaBound := state(inside)
			face := topobuild.NewFace(env.Alloc, topo.Face{
				Area: boreArea, AreaBound: boreAreaBound,
				Surface: tool.Surface, NormalRecord: tool.Normal,
				// The material is outside a hole's wall.
				Reversed: true,
				Origins:  tool.Origins,
				Body:     body,
			})
			shell.Faces = append(shell.Faces, face)
			if cut.blind() {
				floor, err := floorOf(ctx, env, tool, cut, face)
				if err != nil {
					return nil, err
				}
				// The body lies on the other side of the floor and of its rim than the tool does.
				rim := floor.Loops[0].CoEdges[0].Edge
				rim.Convex = !rim.Convex && !rim.Tangent
				for _, f := range [2]*topo.Face{face, floor} {
					use := &f.Loops[0].CoEdges[0]
					use.Forward = !use.Forward
				}
				floor.Reversed = !floor.Reversed
				area = area.Add(faceArea(floor))
				shell.Faces = append(shell.Faces, floor)
			}
			for m, far := range [2]bool{false, true} {
				if cut.Stops[m] {
					continue
				}
				// A hole's mouth is concave by the walked boundary, as a hole's rim is.
				edge, ok := mouthEdge(env.Alloc, shaft, scale, radius, cut, far, false, mapsOf(p.Shaft, tool.Prism), shaftSurface, tool.Surface, wall, face)
				if !ok {
					return nil, errMiss
				}
				wall.Loops = append(wall.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: []topo.CoEdge{{Edge: edge, Forward: !far}}}))
				face.Loops = append(face.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: far && !cut.blind(), CoEdges: []topo.CoEdge{{Edge: edge, Forward: far}}}))
			}
			continue
		}
		// What the bore takes from the body: from a pipe, what it takes from the solid shaft less what lies in the hollow.
		taken, moment1, boreArea := cut.Volume, cut.Moment, cut.BoreArea
		inner := hollows[i]
		taken, moment1, boreArea = taken.Sub(inner.Volume), moment1.Sub(inner.Moment), boreArea.Sub(inner.BoreArea)
		// A bore that ends in the hollow takes one side of that, a half turn about Normal of the other. Along the bore
		// the two halves no longer cancel: over the bore's cross-section the two roots' squares differ by R² − Ri².
		sides := []bool{false, true}
		if cut.Stops[0] || cut.Stops[1] {
			far := cut.Stops[0]
			sides = []bool{far}
			half := intervaljet.Point(0.5)
			taken, moment1, boreArea = taken.Mul(half), moment1.Mul(half), boreArea.Mul(half)
			// Each wall of the pipe has one mouth, half of what the whole bore would take from it.
			cut.ShaftArea, inner.ShaftArea = cut.ShaftArea.Mul(half), inner.ShaftArea.Mul(half)
			along, ok := radius.Sq().Sub(wide(p.tube.radius, 4*defect).Sq()).Mul(pi).Mul(cut.Radius.Sq()).Mul(half).Div(cut.Sin.Sq())
			if !ok {
				return nil, errMiss
			}
			if !far {
				along = along.Neg()
			}
			for k := range moment {
				moment[k] = moment[k].Sub(cut.Axis[k].Mul(along))
			}
		}
		lever, ok := moment1.Div(taken)
		if !ok {
			return nil, errMiss
		}
		for k := range moment {
			moment[k] = moment[k].Sub(cut.Foot[k].Add(lever.Mul(cut.Normal[k])).Mul(taken))
		}
		volume = volume.Sub(taken)
		area = area.Sub(inner.ShaftArea).Sub(cut.ShaftArea).Add(boreArea)
		holeArea = holeArea.Sub(inner.ShaftArea)
		wallArea = wallArea.Sub(cut.ShaftArea)

		newWall := func(area iv) *topo.Face {
			held, bound := state(area)
			face := topobuild.NewFace(env.Alloc, topo.Face{
				Area: held, AreaBound: bound,
				Surface: tool.Surface, NormalRecord: tool.Normal,
				// The material is outside a hole's wall.
				Reversed: true,
				Origins:  tool.Origins,
				Body:     body,
			})
			shell.Faces = append(shell.Faces, face)
			return face
		}
		add := func(on, face *topo.Face, edge *topo.Edge, forward, outer bool) {
			on.Loops = append(on.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: []topo.CoEdge{{Edge: edge, Forward: !forward}}}))
			face.Loops = append(face.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: outer, CoEdges: []topo.CoEdge{{Edge: edge, Forward: forward}}}))
		}
		// A bored pipe's mouths are convex, as the mesh Boolean of the same cut states them.
		mouth := func(far bool, radius iv, cut Cut, surface surfacegeom.Cylinder, on, face *topo.Face) (*topo.Edge, bool) {
			return mouthEdge(env.Alloc, shaft, scale, radius, cut, far, true, mapsOf(p.Shaft, tool.Prism), surface, tool.Surface, on, face)
		}
		// The hollow parts the bore's wall in two, which a half turn about Normal maps onto each other.
		each := boreArea
		if len(sides) == 2 {
			each = boreArea.Mul(intervaljet.Point(0.5))
		}
		for _, far := range sides {
			face := newWall(each)
			outer, ok := mouth(far, radius, cut, shaftSurface, wall, face)
			if !ok {
				return nil, errMiss
			}
			inner, ok := mouth(far, wide(p.tube.radius, 4*defect), hollows[i], holeSurface, hole, face)
			if !ok {
				return nil, errMiss
			}
			add(wall, face, outer, far, true)
			add(hole, face, inner, !far, false)
		}
	}
	if !publish(body, shaft, scale, volume, area, moment) {
		return nil, errMiss
	}
	wall.Area, wall.AreaBound = state(wallArea)
	if hole != nil {
		hole.Area, hole.AreaBound = state(holeArea)
	}
	if err := chargeMap(body, p.prisms()); err != nil {
		return nil, err
	}
	p.proven, p.inner = cuts, hollows
	body.Payload = p
	if p.tube != nil {
		body.Payload = Drilled{p}
	}
	return body, nil
}

// floorOf is the flat end of tool inside the shaft, as the tool has it. Its rim becomes the first loop of wall.
func floorOf(ctx context.Context, env topo.Env, tool Tool, cut Cut, wall *topo.Face) (*topo.Face, error) {
	bar, whole, err := operand(ctx, env, tool.Prism, tool.Faces)
	if err != nil {
		return nil, err
	}
	for _, end := range topobuild.Faces(bar) {
		if end == whole || !cut.Stops[endOf(tool.Prism, end)] {
			continue
		}
		for _, loop := range whole.Loops {
			rim := loop.CoEdges[0].Edge
			if len(loop.CoEdges) != 1 || len(end.Loops) != 1 || len(end.Loops[0].CoEdges) != 1 || end.Loops[0].CoEdges[0].Edge != rim {
				continue
			}
			end.Body, rim.Faces = wall.Body, []*topo.Face{wall, end}
			wall.Loops = append([]*topo.Loop{loop}, wall.Loops...)
			return end, nil
		}
	}
	return nil, errMiss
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
// and one of the bore's. scale is the frame's charge, and maps are the two prisms'.
func mouthEdge(alloc topo.Alloc, frame axes, scale float64, radius iv, cut Cut, far, convex bool, maps [2]heldMap,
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
		LengthLater:     laterLength(radius, cut, maps),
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
