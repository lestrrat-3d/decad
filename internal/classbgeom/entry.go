package classbgeom

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is class B of agent-docs/prism-boolean-design.md Part G §3: an operand X read
// through its face view (§4.1) — a prism, a stacked prism or a brep body — and
// a prism Y whose axes are signed axes of X's reference frame. Every reading
// is taken in X's reference frame, the first face's: d is the reference axis
// Y sweeps along, e and w the other two.
//
// This increment builds the through-nesting reach (§3 B.3), decided by exact
// box comparisons of recorded coordinates. Y's tube — its section box swept
// over its interval — meets one or two faces of X and no other, each a face
// across d (a planar face whose normal lies on d, or a straight wall at
// constant d) whose region holds Y's section. Over the tube, X is then the
// slab between two such faces (through) or the half-space past one (rooted),
// and every boolean of X and Y is Y's section swept over an interval, joined
// to X's faces by those one or two faces taking Y's section as a hole. Y caps
// lying in the planes of every face the tube meets are the flush reach
// (FlushReach), the one coplanar contact B8 lets through. A tube meeting
// several faces, each across d, takes the sweep walk (WalkReach), which reads
// each layer of the tube between consecutive faces as inside or outside X.
// Every other pair misses silently and takes the mesh path.

// Pair is an admitted pair stated in X's reference frame: X's face view
// with each face's map onto the reference, Y's axes as signed reference axes,
// and Y's record re-expressed exactly into the frame g (Y's axes at the
// reference origin).
type Pair struct {
	x      breprecord.Payload
	embeds []brepgeom.Embed
	faces  []FaceRecord
	tool   ToolRecord
	ref    r3.Frame
	y      prismrecord.Payload // re-expressed: frame g, coordinates shifted exactly
	g      r3.Frame
	// axis/sign map Y's local axis i (U, V, N) onto reference axis axis[i]
	// with sign[i]; axis[2] is d.
	axis [3]int
	sign [3]float64
	// flush names each tool cap (Z0, Z1) lying in a target plane, which only
	// the flush reach admits (FlushReach).
	flush [2]bool
	// slanted says that a line of an operand runs along no reference axis, and that
	// slantedApart holds.
	slanted bool
	// farWall says a tool wall shares its plane with a target face that lies
	// apart from the tool, which the crossing reach does not admit
	// (CoplanarFaces).
	farWall bool
	// quarter says B7 holds only by the quarter of a rounded corner's circle
	// (CurvedApart).
	quarter bool
	// margin is the target's section displacement, nonzero only for a blended
	// target (lifts.displaced).
	margin float64
}

// orMesh says that only B8's lift for a far wall, the target's bands or a corner's
// quarter let the pair in. The mesh path took such a pair, so an unsupported
// refusal of its build is a miss.
func (cp Pair) orMesh() bool { return cp.farWall || cp.quarter || len(cp.x.LoopBands) != 0 }

// settle returns a build's answer, with orMesh for the body's own build.
func (cp Pair) settle(p topo.Payload, ok bool, err error) (topo.Payload, bool, bool, error) {
	if cp.orMesh() && errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, false, nil
	}
	return p, cp.orMesh(), ok, err
}

// d is the reference axis Y sweeps along.
func (cp Pair) d() int { return cp.axis[2] }

// OfPayloads is class B's entry over two payloads and the one placement
// both are stated under (agent-docs/modify-design.md Part G §3.3 step 4). It
// builds no Body and touches no document, so a caller that needs a boolean's
// record alone (a private cut) reaches it without one. ok=false (err nil) is
// a silent miss. A non-nil err is a refusal past the point of no return
// (prism-boolean §3.4) or a cancellation. Cut takes a as the target and b as
// the tool; Union and Intersect, being symmetric, also try the operands the
// other way round, so a brep payload or a stacked prism enters in either
// position. A payload whose transform is not placement is a silent miss.
//
// delta is a displacement the caller charges every face of both operands
// afterwards, beyond what their records state (route S's offsets,
// agent-docs/modify-design.md Part G §3.3 step 4); a class-B boolean passes zero.
// A positive delta widens every box B7 and the through reach compare by it,
// and refuses the crossing reach, which charges the crossings it cuts no
// angle for a displacement its records do not carry.
func OfPayloads(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload, placement r3.Transform, delta float64) (topo.Payload, bool, error) {
	p, _, ok, err := ofPayloads(ctx, op, a, b, placement, delta, false, false)
	return p, ok, err
}

// OfPayloadsOrMesh is OfPayloads for a caller that builds the record's body.
// orMesh says that the mesh path is to take the pair when that build refuses the
// record as unsupported (Pair.orMesh). ordinary says that the caller drops an orMesh record, so a Cut that could only
// give one is a miss before its section is built.
func OfPayloadsOrMesh(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload, placement r3.Transform, ordinary bool) (p topo.Payload, orMesh, ok bool, err error) {
	return ofPayloads(ctx, op, a, b, placement, 0, false, ordinary)
}

// InsideRoundWalls is OfPayloads for a tool beside or inside round walls that
// run along its sweep, each read by its circle and not by the circle's box
// (ToolRecord.ByCircle). It takes the pairs every other exact route leaves, so
// its caller treats a refusal as a miss.
func InsideRoundWalls(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload, placement r3.Transform) (topo.Payload, bool, error) {
	p, _, ok, err := ofPayloads(ctx, op, a, b, placement, 0, true, false)
	return p, ok, err
}

func ofPayloads(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload, placement r3.Transform, delta float64, byCircle, ordinary bool) (p topo.Payload, orMesh, ok bool, err error) {
	pairs := [][2]topo.Payload{{a, b}}
	if op != meshbool.OpCut {
		pairs = append(pairs, [2]topo.Payload{b, a})
	}
	for _, pair := range pairs {
		_, brep := pair[0].(breprecord.Payload)
		cp, ok, err := admitPair(ctx, pair[0], pair[1], placement, delta,
			lifts{flush: delta == 0, bands: delta == 0 && op != meshbool.OpIntersect, byCircle: byCircle,
				displaced:   delta == 0 && op == meshbool.OpCut,
				slantedTool: byCircle && brep && op == meshbool.OpCut})
		if err != nil {
			return nil, false, false, err
		}
		if !ok {
			continue
		}
		if ordinary && op == meshbool.OpCut && cp.orMesh() {
			return nil, false, false, nil
		}
		flush := cp.flush[0] || cp.flush[1]
		// A displaced target (Pair.margin) takes the flush and through reaches
		// alone: neither cuts a line of it.
		widen := max(delta, cp.margin)
		if flush {
			// B8's flush lift: only the flush reach and the sweep walk read a
			// shared plane.
			slabs, side, ok, err := FlushReach(ctx, cp.faces, cp.tool, cp.flush, widen)
			if err != nil {
				return nil, false, false, err
			}
			if ok && flushOpAdmitted(op, side) {
				return cp.settle(buildClassB(ctx, op, cp, slabs))
			}
		} else {
			slabs, ok, err := ThroughReach(ctx, cp.faces, cp.tool, widen)
			if err != nil {
				return nil, false, false, err
			}
			if ok {
				return cp.settle(buildClassB(ctx, op, cp, slabs))
			}
		}
		if cp.margin > 0 {
			continue
		}
		// A tube meeting several faces, or two the reaches above do not
		// build, takes the sweep walk when no displacement is charged.
		if delta == 0 {
			walk, ok, err := WalkReach(ctx, cp.faces, cp.tool)
			if err != nil {
				return nil, false, false, err
			}
			if ok {
				bp, orMesh, built, err := cp.settle(buildClassBWalk(ctx, op, cp, walk))
				if err != nil || built {
					return bp, orMesh, built, err
				}
			}
		}
		if brep && byCircle && op == meshbool.OpCut && !flush && !cp.farWall {
			bp, err := crossBox(ctx, cp)
			if err == nil {
				return bp, true, true, nil
			}
			return nil, false, false, ctx.Err()
		}
		if flush || cp.farWall || cp.slanted {
			continue // the crossing reach reads every line of the target along an axis
		}
		// A Cut of a prism outside the through reach takes the crossing
		// reach (crossing_cut.go).
		x, isPrism := pair[0].(prismrecord.Payload)
		if op == meshbool.OpUnion && isPrism && delta == 0 {
			// A rod with a box standing out of its side (raised_rod.go). Whatever
			// this does not build takes the mesh path, so only cancellation is an
			// error, and the record is always one the mesh path can replace.
			bp, ok, err := tryRaisedRod(ctx, x, cp)
			if err != nil || !ok {
				if ctxErr := ctx.Err(); ctxErr != nil {
					return nil, false, false, ctxErr
				}
				continue
			}
			return bp, true, true, nil
		}
		if op == meshbool.OpIntersect && isPrism && delta == 0 && !ordinary {
			// Each prism trims a face of the other (crossing_intersect.go). The
			// mesh path takes whatever this does not build.
			bp, ok, err := tryCrossingIntersect(ctx, x, cp)
			if err != nil {
				return nil, false, false, err
			}
			if ok {
				return bp, true, true, nil
			}
			continue
		}
		if op != meshbool.OpCut || !isPrism {
			continue
		}
		if delta > 0 {
			return nil, false, false, fmt.Errorf(`%w: the tool leaves class B's through reach, so the cut would take its crossing reach, and the crossings that reach cuts carry no charge for the displacement %s its operands carry beyond their records`, decaderr.ErrUnsupported, units.Millimeters(delta))
		}
		bp, ok, err := tryClassBCrossingCut(ctx, x, cp)
		if err != nil || ok {
			return bp, cp.orMesh(), ok, err
		}
	}
	return nil, false, false, nil
}

// classBFaceView is X's face view, or ok=false where X has none this
// increment reads: a prism (not a surface result), a stacked prism whose
// slabs keep one outer loop and one region, or a brep body. lift.bands admits a
// brep body with blended loops (wholeLoopBands) and a prism with chamfered cap
// loops (breprecord.OfCapBlend). lift.byCircle admits a stack whose outer loop
// changes from slab to slab, with one region in each: a plate with a boss.
func classBFaceView(ctx context.Context, payload topo.Payload, lift lifts) (breprecord.Payload, bool, error) {
	switch p := payload.(type) {
	case prismrecord.Payload:
		if p.SurfaceResult {
			return breprecord.Payload{}, false, nil
		}
		bp, err := breprecord.OfPrism(p)
		return bp, err == nil, err
	case stackedrecord.Payload:
		if p.IsGroup() {
			return breprecord.Payload{}, false, nil
		}
		if len(p.OuterRuns()) != 1 && (!lift.byCircle || !oneRegionEach(p)) {
			return breprecord.Payload{}, false, nil
		}
		bp, err := breprecord.OfStacked(ctx, p)
		if err != nil {
			if ctxErr := ctx.Err(); ctxErr != nil {
				return breprecord.Payload{}, false, ctxErr
			}
			// A stack its own audit refuses has no face view: a silent miss.
			return breprecord.Payload{}, false, nil
		}
		return bp, true, nil
	case breprecord.Payload:
		// A route L body's band patches are no face of its record, so the
		// record is no face view of the body (agent-docs/modify-design.md Part G
		// Table DG's DG4): the pair takes the mesh path, but for a Cut clear of
		// every band (bandsClear).
		if len(p.LoopBands) > 0 && (!lift.bands || !wholeLoopBands(p)) || p.BossShell != nil || p.PocketShell != nil || p.BoxBevel != nil {
			return breprecord.Payload{}, false, nil
		}
		return p, true, nil
	case capblend.Payload:
		if !lift.bands {
			return breprecord.Payload{}, false, nil
		}
		bp, ok, err := breprecord.OfCapBlend(ctx, p)
		if err != nil {
			// A chamfer that has no such record is a silent miss: the mesh path
			// takes the body.
			return breprecord.Payload{}, false, ctx.Err()
		}
		return bp, ok, nil
	default:
		return breprecord.Payload{}, false, nil
	}
}

// oneRegionEach reports whether every slab of sp has one region.
func oneRegionEach(sp stackedrecord.Payload) bool {
	return !slices.ContainsFunc(sp.Slabs, func(s stackedrecord.Slab) bool { return len(s.Regions) != 1 })
}

// flushOpAdmitted reports whether op over a flush pair builds the solid the
// rooted, through or bridging build states: a Union of a tool standing
// outside one face or bridging the gap between two, and a Cut or Intersect
// of a tool inside the target. The other three miss: a Union of a tool
// inside is the target itself, and a Cut or Intersect of a tool outside
// meets the target in the shared disks alone.
func flushOpAdmitted(op meshbool.OperationKind, side FlushSide) bool {
	if op == meshbool.OpUnion {
		return side == FlushOutside
	}
	return side == FlushInside
}

// AdmitPair runs §3's entry gate B1–B8 in order, plus the two conditions
// the brep record itself needs: one shared placement, and Y's axes carried
// bit for bit as signed reference axes at the reference origin (§4.1). Every
// miss is silent. delta widens B7's boxes (OfPayloads).
func AdmitPair(ctx context.Context, xPayload, yPayload topo.Payload, placement r3.Transform, delta float64) (Pair, bool, error) {
	return admitPair(ctx, xPayload, yPayload, placement, delta, lifts{})
}

// lifts names what admitPair takes beyond B1–B8. flush lets a tool cap lie in
// target planes, and a tool wall in the plane of a face apart from the tool
// (CoplanarFaces); the pair records both. bands is classBFaceView's, and
// byCircle is ToolRecord.ByCircle and classBFaceView's.
// slantedTool admits non-axis tool lines in the late Cut of a BRep, and displaced
// a blended target with a section displacement (Pair.margin). holed admits a tool with holes, which only the corner
// union proves clear of the target.
type lifts struct{ flush, bands, byCircle, slantedTool, displaced, holed bool }

// admitPair is AdmitPair with the caller's lifts.
func admitPair(ctx context.Context, xPayload, yPayload topo.Payload, placement r3.Transform, delta float64, lift lifts) (Pair, bool, error) {
	// B1: X exposes a face view; Y is a prism.
	y, okY := yPayload.(prismrecord.Payload)
	if !okY || y.SurfaceResult {
		return Pair{}, false, nil
	}
	x, ok, err := classBFaceView(ctx, xPayload, lift)
	if err != nil || !ok {
		return Pair{}, false, err
	}
	if err := ctx.Err(); err != nil {
		return Pair{}, false, err
	}
	// B5: no section displacement to amplify. lift.bands admits a blended target
	// whose contours carry one, as the margin every gate below reads.
	margin := x.SectionDelta()
	if y.SectionDelta != 0 || margin != 0 && (!lift.displaced || len(x.LoopBands) == 0) {
		return Pair{}, false, nil
	}
	if x.Xform != placement || y.Xform != placement {
		return Pair{}, false, nil
	}
	embeds, err := breprecord.Embeds(x.Faces)
	if err != nil {
		return Pair{}, false, nil //nolint:nilerr // frames with no exact map onto the reference are a silent miss, not a refusal
	}
	ref := x.Faces[0].Frame
	// B3 and B4: every axis dot is exactly 0 or ±1, and Y's axes are the
	// reference axes, signed, bit for bit.
	refAxes := [3]r3.Vec{ref.U(), ref.V(), ref.N()}
	yAxes := [3]r3.Vec{y.Frame.U(), y.Frame.V(), y.Frame.N()}
	for _, a := range refAxes {
		for _, b := range yAxes {
			if dot := a.Dot(b); dot != 0 && dot != 1 && dot != -1 {
				return Pair{}, false, nil
			}
		}
	}
	isBrep := false
	switch p := xPayload.(type) {
	case breprecord.Payload, capblend.Payload:
		isBrep = true
	case stackedrecord.Payload:
		isBrep = lift.byCircle || len(p.OuterRuns()) != 1
	}
	cp := Pair{x: x, embeds: embeds, ref: ref, margin: margin}
	cp.faces = make([]FaceRecord, len(x.Faces))
	for i, f := range x.Faces {
		cp.faces[i] = FaceRecord{
			Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1,
			Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta, Denoted: f.Denoted, Outward: f.Outward,
			Axis: embeds[i].Axis, Sign: embeds[i].Sign, Brep: isBrep,
		}
	}
	used := [3]bool{}
	for i, b := range yAxes {
		found := false
		for j, a := range refAxes {
			switch {
			case b == a:
				cp.axis[i], cp.sign[i], found = j, 1, true
			case b == a.Scale(-1):
				cp.axis[i], cp.sign[i], found = j, -1, true
			}
			if found {
				break
			}
		}
		if !found || used[cp.axis[i]] {
			return Pair{}, false, nil
		}
		used[cp.axis[i]] = true
	}
	// B3 for a prism or a stacked X: the sweeps are perpendicular. A
	// co-directional pair is class A's. A brep body, a prism read as one for its
	// chamfered cap loops, and a stack read with lift.byCircle (a stepped one is
	// admitted only so) take Y along any reference axis: a boss on a pocket's floor.
	if !isBrep && cp.axis[2] == 2 {
		return Pair{}, false, nil
	}
	g, err := r3.NewFrame(ref.Origin(), yAxes[0], yAxes[1])
	if err != nil {
		return Pair{}, false, fmt.Errorf(`%w: the tool's axes at the target's origin make no frame: %s`, decaderr.ErrDegenerate, err)
	}
	if g.U() != yAxes[0] || g.V() != yAxes[1] || g.N() != yAxes[2] {
		return Pair{}, false, nil
	}
	cp.g = g
	// B2: lines, circles and arcs only, each over its natural range, so every
	// recorded point is the point the record states.
	if !NaturalPair(cp.faces, y.Profile) {
		return Pair{}, false, nil
	}
	// G6: the tool is hole-free.
	if len(y.Profile.Holes) != 0 && !lift.holed {
		return Pair{}, false, nil
	}
	shifted, ok := ShiftedTool(ref, y, g, lift.byCircle)
	if !ok {
		return Pair{}, false, nil
	}
	cp.y = shifted
	cp.tool = ToolRecord{
		Profile: shifted.Profile, Z0: shifted.Z0, Z1: shifted.Z1,
		Z0Delta: shifted.Z0Delta, Z1Delta: shifted.Z1Delta,
		Z0Denoted: shifted.Z0Denoted, Z1Denoted: shifted.Z1Denoted, Axis: cp.axis, Sign: cp.sign,
		ByCircle: lift.byCircle, Margin: margin,
	}
	// B6: every line runs along a reference axis. Under B4 that is parallel
	// or perpendicular to the other operand's normal. With lift.byCircle a line of
	// the tool may slant, and one of the target where no wall of the tool reaches it
	// (slantedApart).
	if !AxisAlignedPair(cp.faces, cp.tool.Profile) {
		if cp.slanted, err = slantedApart(ctx, cp.faces, cp.tool, lift.slantedTool); err != nil || !cp.slanted {
			return Pair{}, false, err
		}
	}
	if lift.byCircle {
		if err := cp.markOpenings(ctx); err != nil {
			return Pair{}, false, err
		}
	}
	cp.quarter, ok, err = CurvedApart(ctx, cp.faces, cp.tool, max(delta, margin))
	if err != nil || !ok {
		return Pair{}, false, err
	}
	cp.flush, cp.farWall, ok, err = CoplanarFaces(ctx, cp.faces, cp.tool, lift.flush)
	if err != nil || !ok || margin > 0 && cp.farWall {
		return Pair{}, false, err
	}
	if ok, err = bandsClear(cp); err != nil || !ok {
		return Pair{}, false, err
	}
	return cp, true, nil
}
