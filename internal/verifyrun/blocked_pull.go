package verifyrun

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/analyticundercut"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/capblendsurvey"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/meshthick"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// This file asks whether the body itself blocks a face from the pull, for every exact record
// (agent-docs/mesh-wall-survey-design.md §8). The normal rule clears a face looking exactly against the pull, which is
// right for the face the mould parts at and wrong for one with material behind it.

// surveyPull answers the pull question on one body (readPull). A Revolve with a shifted arc keeps only the faces it
// proves against the pull: the proofs that nothing blocks a face read the recorded meridian as exact, so an answer that
// clears every face is undecided for it.
func surveyPull(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body, pull r3.Vec) (undercutOutcome, error) {
	out, err := readPull(ctx, budget, mesher, b, pull)
	if rp, ok := b.Payload.(revolveplan.Payload); err == nil && ok && rp.ArcShift != 0 && out.clear() {
		return undercutOutcome{}, nil
	}
	return out, err
}

// readPull is the normal rule, then whether the body blocks a face that rule clears.
// A record with a form in its own coordinates is judged as moved rigidly (rigidPull), and any other on its stored image.
func readPull(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body, pull r3.Vec) (undercutOutcome, error) {
	if _, ok := b.Payload.(facetedrecord.Payload); ok {
		pl, _, err := facetedrecord.Settled(ctx, b)
		if err != nil {
			return undercutOutcome{}, err
		}
		return facetedUndercuts(budget, b, pl, pull)
	}
	if _, ok := b.Payload.(revolveinset.Payload); ok {
		return blockedByRays(ctx, budget, mesher, b, pull, 0, undercutOutcome{reason: surveyPayloadStaged})
	}
	if turned, ok := rigidlyMoved(b.Payload); ok {
		return rigidPull(ctx, budget, mesher, b, turned, pull)
	}
	allow := placedAllow(b.Payload)
	out, err := placedPull(ctx, budget, mesher, b, pull, allow)
	if err != nil || allow == 0 || len(out.faces) > 0 || out.clear() {
		return out, err
	}
	// The placed faces leave it open: a blended body is read in its own coordinates, where nothing leans.
	own, ok := ownBlend(b.Payload)
	if !ok {
		return out, nil
	}
	read, err := rigidPull(ctx, budget, mesher, b, own, pull)
	if err != nil || read.clear() || len(read.faces) > 0 {
		return read, err
	}
	return out, nil
}

// placedAllow is how far the pull may turn against the placed faces of a cap blend, a draft or a BRep whose map is a
// rounded motion: 2(2^-51 + 2e) for the map's orthonormality defect e (agent-docs/mesh-wall-survey-design.md §8). It is
// zero for a map that only swaps and reverses axes, for one with a larger defect than turns leave, and for every record
// judged in its own coordinates.
func placedAllow(payload topo.Payload) float64 {
	flat, err := r3.NewFrame(r3.Vec{}, r3.Vec{X: 1}, r3.Vec{Y: 1})
	if err != nil {
		return 0
	}
	frame, xform := flat, payload.Transform()
	switch pl := payload.(type) {
	case capblend.Payload:
		frame = pl.Frame
	case draftrecord.Payload:
		frame = pl.Band().PrismLike(0, 0).Frame
	case breprecord.Payload:
	default:
		return 0
	}
	m, err := massmoment.PlaneMap(frame, xform)
	if err != nil {
		return 0
	}
	charge, err := massmoment.MapChargeOf(m)
	if err != nil || charge.Stretch == 0 || charge.Stretch > rigidDefect {
		return 0
	}
	return 2 * (pullRound + 2*charge.Stretch)
}

// placedPull judges b on its placed faces, with the pull free to turn by allow.
func placedPull(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body, pull r3.Vec, allow float64) (undercutOutcome, error) {
	out, err := normalRule(ctx, budget, b, b.Payload, pull, allow)
	if err != nil {
		return undercutOutcome{}, err
	}
	if out.clear() {
		if b.Kind != topo.BodySolid {
			// A sheet has no free proof, and normals alone clear nothing for the body meant.
			if allow != 0 {
				return undercutOutcome{}, nil
			}
			return out, nil
		}
		if free, err := provenFree(ctx, budget, b, b.Payload, pull, pull); err != nil || free {
			return out, err
		}
		return blockedByRays(ctx, budget, mesher, b, pull, 0, undercutOutcome{})
	}
	if _, stacked := b.Payload.(stackedrecord.Payload); stacked && !out.ok {
		return blockedByRays(ctx, budget, mesher, b, pull, 0, out)
	}
	return out, nil
}

// clear reports whether the survey decided every face and listed none.
func (o undercutOutcome) clear() bool { return o.ok && !o.undecided && len(o.faces) == 0 }

// normalRule reads the faces of b by their normals alone, from payload: b's own, or the same record in its own
// coordinates. allow is how far the pull may turn (survey2d.PlacedFrameMap.Allow).
func normalRule(ctx context.Context, budget *proofbound.WorkBudget, b *topo.Body, payload topo.Payload, pull r3.Vec, allow float64) (undercutOutcome, error) {
	switch pl := payload.(type) {
	case prismrecord.Payload:
		return undercutFromNodes(analyticundercut.Prism(b, pl, pull, allow)), nil
	case revolveplan.Payload:
		return undercutFromNodes(analyticundercut.Revolve(b, pl, pull, allow)), nil
	case cupwall.Payload:
		return undercutFromNodes(analyticundercut.Cup(b, pl.View(), pull, allow)), nil
	case capblend.Payload:
		return undercutFromNodes(capblendsurvey.CapBlendUndercuts(b, pl, pull, allow)), nil
	case draftrecord.Payload:
		return undercutFromNodes(capblendsurvey.DraftUndercuts(b, pl, pull, allow)), nil
	case breprecord.Payload, stackedrecord.Payload:
		if bp, err := faceView(ctx, pl); err == nil {
			return brepUndercuts(budget, b, bp, pull, allow), nil
		}
	}
	return undercutOutcome{reason: surveyPayloadStaged}, ctx.Err()
}

// faceView is the exact face record of a BRep, a stacked prism, a prism or, for a pull along its axis, the meridian of
// a revolved body as a prism. A stack's faces carry the roles of its own body.
func faceView(ctx context.Context, payload topo.Payload) (breprecord.Payload, error) {
	switch pl := payload.(type) {
	case breprecord.Payload:
		return pl, nil
	case stackedrecord.Payload:
		view, roles, err := breprecord.OfStackedWithRoles(ctx, pl)
		if err == nil && len(roles) == len(view.Faces) {
			for i, role := range roles {
				view.Faces[i].Role = role
			}
			return view, nil
		}
	case prismrecord.Payload:
		return breprecord.OfPrism(pl)
	case revolveplan.Payload:
		return breprecord.OfPrism(prismrecord.Payload{Profile: pl.Profile, Frame: pl.Frame, Xform: pl.Xform, Z1: 1})
	}
	return breprecord.Payload{}, decaderr.ErrUnsupported
}

// provenFree reports whether no part of the body lies in the way of a face, once the normal rule has cleared every face
// of payload against pull. placed is the pull in the world, where b's built faces are. False proves nothing.
func provenFree(ctx context.Context, budget *proofbound.WorkBudget, b *topo.Body, payload topo.Payload, pull, placed r3.Vec) (bool, error) {
	if oneFaceBack(b, placed) {
		return true, nil
	}
	switch pl := payload.(type) {
	case stackedrecord.Payload:
		if twoSlabsAlong(pl, pull) {
			return true, nil
		}
	case cupwall.Payload:
		// A cup is two slabs that share the level of its floor.
		view := pl.View().BasePrism()
		return sweptAlong(view.Frame, view.Xform, pull), nil
	case revolveplan.Payload:
		// Turned about the axis, rings overlap where their meridian segments do.
		if !analyticundercut.AlongAxis(pl, pull) {
			return analyticundercut.HalfTurnAcross(pl, pull), nil
		}
	}
	bp, err := faceView(ctx, payload)
	if err != nil {
		return false, ctx.Err()
	}
	return entersOnce(ctx, budget, bp, pull)
}

// oneFaceBack reports whether at most one face of b looks against the pull all over. The normal rule has cleared every
// face, so such a face is flat and looks exactly against it, and every other one looks along it or square to it.
func oneFaceBack(b *topo.Body, pull r3.Vec) bool {
	dir, ok := pull.Normalize()
	if !ok {
		return false
	}
	back := 0
	for _, f := range topobuild.Faces(b) {
		switch s := f.Surface.(type) {
		case surfacegeom.Plane:
			c := s.Frame.N().Dot(dir)
			if f.Reversed {
				c = -c
			}
			if c < -0.5 {
				back++
			}
		case surfacegeom.Cylinder, surfacegeom.Cone, surfacegeom.Sphere, surfacegeom.Torus:
		default:
			return false
		}
	}
	return back < 2
}

// twoSlabsAlong reports whether sp is one slab, or two that share one level, swept exactly along the pull. A line along
// the pull then holds material in the lower slab, the upper one or both, which is one piece.
func twoSlabsAlong(sp stackedrecord.Payload, pull r3.Vec) bool {
	switch len(sp.Slabs) {
	case 1:
	case 2:
		lo, hi := sp.Slabs[0], sp.Slabs[1]
		if lo.Z1 != hi.Z0 || lo.Z1Delta != hi.Z0Delta {
			return false
		}
		if a, b := lo.DenotedZ1(), hi.DenotedZ0(); (a == nil) != (b == nil) || a != nil && a.Cmp(b) != 0 {
			return false
		}
	default:
		return false
	}
	return sweptAlong(sp.Frame, sp.Xform, pull)
}

// sweptAlong reports whether the placed normal of frame, which a section is swept along, runs exactly along the pull.
func sweptAlong(frame r3.Frame, xform r3.Transform, pull r3.Vec) bool {
	m, ok := survey2d.NewPlacedFrameMap(frame, xform)
	p, okP := proofbound.IvVec3Of(pull)
	if !ok || !okP {
		return false
	}
	for _, c := range proofbound.IvVec3Cross(m.Dn, p) {
		if c.Lo.Sign() != 0 || c.Hi.Sign() != 0 {
			return false
		}
	}
	return true
}

// backFace is one face looking exactly against the pull, by its box across the pull.
type backFace struct {
	face   breprecord.Face
	lo, hi [2]*big.Rat
	level  *big.Rat // the face's level along the pull, or nil where the record does not hold it exactly
}

// entersOnce reports whether a line along the pull enters the body's material at most once, over any area. The normal
// rule has decided every face and found none that opposes, so material is entered only through a face looking exactly
// against the pull. It is entered once where no two such faces overlap across the pull, and then nothing lies in
// the way of any face. False proves nothing.
func entersOnce(ctx context.Context, budget *proofbound.WorkBudget, bp breprecord.Payload, pull r3.Vec) (bool, error) {
	p, ok := proofbound.IvVec3Of(pull)
	if !ok || len(bp.LoopBands) != 0 || bp.InsetRim {
		// Bands trim the recorded faces, so the boxes would not be those of the body's own faces.
		return false, nil
	}
	work := freeform.NewFreeformWork()
	// A bevelled box's bevels are no recorded faces. A pull one of them looks back along is opposed by the two box sides
	// beside it, so the normal rule has not cleared it.
	var back []backFace
	var axes [2]proofbound.IvVec3
	for _, f := range bp.Faces {
		m, ok := survey2d.NewPlacedFrameMap(f.Frame, bp.Xform)
		if !ok {
			return false, nil
		}
		normal, straight, ok := outwardNormal(f, m, work)
		if !ok {
			return false, nil
		}
		if !straight || !looksBack(normal, p) {
			continue
		}
		if len(back) == 0 {
			along := m.Du
			if !f.Planar() {
				along = m.Dn
			}
			axes[0] = proofbound.IvVec3Cross(p, along)
			axes[1] = proofbound.IvVec3Cross(p, axes[0])
		}
		box, ok := boxAcross(f, m, p, axes, work)
		if !ok {
			box = backFace{face: f}
		}
		back = append(back, box)
	}
	for i := range back {
		for j := range i {
			apart, err := apartAcross(ctx, budget, back[i], back[j])
			if err != nil || !apart {
				return false, err
			}
		}
	}
	return true, nil
}

// looksBack reports whether a face the normal rule cleared looks against the pull. Its component along p is then at least
// zero or exactly -1 times the lengths, so a normal rounded by its walk's ends is told apart at the half.
func looksBack(normal, p proofbound.IvVec3) bool {
	c := proofbound.IvVec3Dot(normal, p).Lo
	if c.Sign() >= 0 {
		return false
	}
	lengths := new(big.Rat).Mul(proofbound.IvVec3NormSq(normal).Lo, proofbound.IvVec3NormSq(p).Lo)
	return c.Mul(c, c).Mul(c, big.NewRat(4, 1)).Cmp(lengths) >= 0
}

// outwardNormal is the outward normal of a flat face, unnormalized. straight is false for a curved wall, which
// never looks against one direction all over.
func outwardNormal(f breprecord.Face, m survey2d.PlacedFrameMap, work *freeform.FreeformWork) (proofbound.IvVec3, bool, bool) {
	if f.Planar() {
		if f.Outward {
			return m.Dn, true, true
		}
		return proofbound.IvVec3Sub(proofbound.IvVec3{zeroIv(), zeroIv(), zeroIv()}, m.Dn), true, true
	}
	w, err := boundarywalk.WalkOf(f.DirectionWall(), work)
	if err != nil {
		return proofbound.IvVec3{}, false, false
	}
	if !w.IsLine() {
		return proofbound.IvVec3{}, false, true
	}
	du, okU := proofbound.RatOf(w.EndU - w.StartU)
	dv, okV := proofbound.RatOf(w.EndV - w.StartV)
	if !okU || !okV {
		return proofbound.IvVec3{}, false, false
	}
	// The walk keeps the material on its left.
	return proofbound.IvVec3Sub(proofbound.IvVec3Mul(m.Du, proofbound.PointInterval(dv)),
		proofbound.IvVec3Mul(m.Dv, proofbound.PointInterval(du))), true, true
}

func zeroIv() proofbound.RatInterval { return proofbound.PointInterval(new(big.Rat)) }

// boxAcross encloses f across the pull on the two axes, with every bound of the record charged.
func boxAcross(f breprecord.Face, m survey2d.PlacedFrameMap, p proofbound.IvVec3, axes [2]proofbound.IvVec3, work *freeform.FreeformWork) (backFace, bool) {
	segs := []sectionrecord.CurveSegment{f.Wall}
	levels := [][2]float64{{f.Z0, f.Z0Delta}, {f.Z1, f.Z1Delta}}
	if f.Planar() {
		segs = f.Region.Outer.Segments
		levels = levels[:1]
	}
	out := backFace{face: f}
	exact := f.Delta == 0
	for _, seg := range segs {
		w, err := boundarywalk.WalkOf(seg, work)
		if err != nil || !w.IsLine() && !w.IsCircular() {
			return backFace{}, false
		}
		type disc struct{ u, v, r float64 }
		pts := []disc{{w.StartU, w.StartV, proofbound.WalkEndBoundAllow(w.StartBound)}, {w.EndU, w.EndV, proofbound.WalkEndBoundAllow(w.EndBound)}}
		if w.IsCircular() {
			// The whole circle encloses the arc.
			pts = []disc{{w.CU, w.CV, math.Nextafter(w.Radius+w.RadiusBound, math.Inf(1))}}
		}
		for _, q := range pts {
			for _, z := range levels {
				u, okU := proofbound.RatOf(q.u)
				v, okV := proofbound.RatOf(q.v)
				h, okH := proofbound.RatOf(z[0])
				r, okR := proofbound.RatOf(q.r)
				d, okD := proofbound.RatOf(f.Delta)
				e, okE := proofbound.RatOf(z[1])
				if !okU || !okV || !okH || !okR || !okD || !okE {
					return backFace{}, false
				}
				at := proofbound.IvVec3Add(m.Origin, proofbound.IvVec3Add3(proofbound.IvVec3Mul(m.Du, proofbound.PointInterval(u)),
					proofbound.IvVec3Mul(m.Dv, proofbound.PointInterval(v)), proofbound.IvVec3Mul(m.Dn, proofbound.PointInterval(h))))
				reach := new(big.Rat).Add(r, d)
				for k, axis := range axes {
					c := proofbound.IvVec3Dot(at, axis).Lo
					pad := new(big.Rat)
					if reach.Sign() != 0 {
						if pad = padAlong(reach, axis, m.Du, m.Dv); pad == nil {
							return backFace{}, false
						}
					}
					if e.Sign() != 0 {
						pad.Add(pad, new(big.Rat).Mul(e, new(big.Rat).Abs(proofbound.IvVec3Dot(m.Dn, axis).Lo)))
					}
					lo, hi := new(big.Rat).Sub(c, pad), new(big.Rat).Add(c, pad)
					if out.lo[k] == nil || lo.Cmp(out.lo[k]) < 0 {
						out.lo[k] = lo
					}
					if out.hi[k] == nil || hi.Cmp(out.hi[k]) > 0 {
						out.hi[k] = hi
					}
				}
				level := proofbound.IvVec3Dot(at, p).Lo
				exact = exact && e.Sign() == 0 && (w.IsCircular() || r.Sign() == 0) && (out.level == nil || out.level.Cmp(level) == 0)
				out.level = level
			}
		}
	}
	if !exact {
		out.level = nil
	}
	return out, out.lo[0] != nil
}

// padAlong bounds how far a point moved by up to reach in the plane of du and dv moves along axis.
func padAlong(reach *big.Rat, axis, du, dv proofbound.IvVec3) *big.Rat {
	a, b := proofbound.IvVec3Dot(du, axis).Lo, proofbound.IvVec3Dot(dv, axis).Lo
	length := proofbound.RatSqrtUp(new(big.Rat).Add(new(big.Rat).Mul(a, a), new(big.Rat).Mul(b, b)))
	r, ok := proofbound.RatOf(length)
	if !ok {
		return nil
	}
	return r.Mul(r, reach)
}

// apartAcross reports whether two back faces are proven to share no area across the pull: they lie in one plane, their
// boxes are apart, or Sketch finds their regions apart.
func apartAcross(ctx context.Context, budget *proofbound.WorkBudget, a, b backFace) (bool, error) {
	if a.level != nil && b.level != nil && a.level.Cmp(b.level) == 0 {
		return true, nil
	}
	if a.lo[0] != nil && b.lo[0] != nil {
		for k := range a.lo {
			if a.hi[k].Cmp(b.lo[k]) <= 0 || b.hi[k].Cmp(a.lo[k]) <= 0 {
				return true, nil
			}
		}
	}
	f, g := a.face, b.face
	if !f.Planar() || !g.Planar() || f.Frame != g.Frame || f.Delta != 0 || g.Delta != 0 {
		return false, nil
	}
	return prismcells.SectionsApart(ctx, budget, []momentinput.Profile{*f.Region}, []momentinput.Profile{*g.Region})
}

// pairedMesh reports whether each facet of payload's mesh stands for a piece of its own face, point by point within the
// mesh's bound. The strips of a cap blend, a draft or a banded face pair their points farther apart than the bound they
// publish (agent-docs/tessellation-reach-design.md §7.4).
func pairedMesh(payload topo.Payload) bool {
	switch pl := payload.(type) {
	case prismrecord.Payload, stackedrecord.Payload, cupwall.Payload, revolveplan.Payload, revolveinset.Payload:
		return true
	case breprecord.Payload:
		return len(pl.LoopBands) == 0 && !pl.InsetRim
	}
	return false
}

// blockedByRays lists the faces of b that rays through a mesh of it prove blocked, as facetedUndercuts does on a held
// mesh. A ray that hits nothing proves nothing, so a body with no hit reads as none states. defect is how far the body
// asked about may be turned from its stored image.
func blockedByRays(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body, pull r3.Vec, defect float64, none undercutOutcome) (undercutOutcome, error) {
	dir, ok := pull.Normalize()
	if !ok || mesher == nil || !pairedMesh(b.Payload) {
		return none, nil
	}
	mesh, diameter, err := surveyMesh(ctx, budget, mesher, b)
	if err != nil || mesh == nil || len(mesh.Source) != len(mesh.Triangles) {
		return none, err
	}
	tree, err := meshthick.NewTree(budget, mesh.Vertices, mesh.Triangles)
	if err != nil || tree.Empty() {
		return none, err
	}
	// Each facet stands for its own piece of the true surface, which lies within the mesh's bound of it, so the bound moves
	// a hit sideways as well as along the ray.
	// The body moved rigidly lies within the defect times its size of the stored image, about one point of it.
	size := math.Max(diameter, tree.Diameter())
	shift := mesh.Bound + 2*defect*size + 0x1p-46*size
	blocked, err := meshthick.UndercutsOfMoved(budget, tree, dir, 2*mesh.Bound+facetedWallSlack*size, shift)
	if err != nil {
		return undercutOutcome{}, err
	}
	hit := map[*topo.Face]struct{}{}
	for _, tri := range blocked {
		hit[mesh.Source[tri]] = struct{}{}
	}
	var listed []*topo.Face
	for _, f := range topobuild.Faces(b) {
		if _, ok := hit[f]; ok {
			listed = append(listed, f)
		}
	}
	if len(listed) == 0 {
		return none, nil
	}
	return undercutOutcome{faces: listed, ok: true, undecided: true}, nil
}

// surveyMesh is the mesh a survey of a recorded body reads, at half the tolerance a Boolean would mesh the body at, and
// the body's diameter. The mesh is nil where the body has none whose boundary is proven; only cancellation returns an
// error.
func surveyMesh(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body) (*topo.Mesh, float64, error) {
	var share meshbool.ChordOperand
	var err error
	switch b.Payload.(type) {
	case breprecord.Payload, stackedrecord.Payload:
		share, err = booloperand.ChordShareWithin(budget, b)
	default:
		// The other records hold no list of faces to read.
		if err = budget.Step(); err == nil {
			share = booloperand.ChordShare(ctx, b)
		}
	}
	if err != nil {
		return nil, 0, err
	}
	tol, diameter, ok := meshbool.PairChordFrom(share, share)
	if !ok {
		return nil, 0, ctx.Err()
	}
	mesh, err := mesher.VerifyAll(ctx, b, tol/2)
	if err != nil || !mesh.BoundaryOK || proofbound.IsNonFinite(mesh.Bound) || mesh.Bound < 0 {
		return nil, 0, ctx.Err()
	}
	return mesh, diameter, nil
}
