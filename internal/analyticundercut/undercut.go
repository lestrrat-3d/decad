// Package analyticundercut maps recorded prism, revolve, and cup walls to
// their own-step topology faces for Verify's undercut survey.
package analyticundercut

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/verifypublish"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolvesurvey"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/wallsurvey"
	"github.com/lestrrat-3d/r3"
)

type outcome = verifypublish.UndercutSurvey[*topo.Face]

func listVerdict(faces *[]*topo.Face, undecided *bool, f *topo.Face, verdict survey2d.PullVerdict, ok bool) bool {
	if !ok {
		return false
	}
	switch verdict {
	case survey2d.PullOpposes:
		*faces = append(*faces, f)
	case survey2d.PullUndecided:
		*undecided = true
	}
	return true
}

// Prism surveys a prism's faces against the pull, which may turn by up to allow (survey2d.PlacedFrameMap.Allow), through the exact
// three-valued survey2d reader shared with Cup and capblendsurvey's
// receiver-wall loop: planar sides and caps carry one
// normal each, cylindrical sides sweep their walk's exact angular range. A
// straddling face sets undecided without discarding a face already proven to
// oppose (agent-docs/verification-design.md §6).
//
// A surface result (pp.SurfaceResult) publishes no cap face at all
// (internal/prismrecord/build.go), so the cap loop below is skipped for one
// rather than probed and refused on a nil role lookup. On a solid a missing
// provenance.RoleCapStart or provenance.RoleCapEnd is a build defect and the
// existing total refusal must still catch it. The guard reads
// pp.SurfaceResult, never f == nil. Every
// wall input this function reads — the placed frame's exact directions, the
// walk's plane-local tangent or circular range, the caller's pull — is
// unchanged on a sheet, because §2.3 gives a surface result's walls the
// orientation the solid would have had: the identical outward normal, from
// the identical code. The survey therefore quantifies over exactly the
// sheet's own published faces, which are its walls.
func Prism(b *topo.Body, pp prismrecord.Payload, pull r3.Vec, allow float64) verifypublish.UndercutSurvey[*topo.Face] {
	if _, ok := pull.Normalize(); !ok {
		return outcome{}
	}
	m, okM := survey2d.NewPlacedFrameMap(pp.Frame, pp.Xform)
	if !okM {
		return outcome{}
	}
	m.Allow = allow
	roles := topobuild.FacesByRole(b)
	loops, err := boundarywalk.SurveyLoops(nil, boundarywalk.Profile(pp.Profile))
	if err != nil {
		return outcome{}
	}
	faces := []*topo.Face{}
	undecided := false
	for li, loop := range loops {
		for _, w := range loop {
			f := roles[fmt.Sprintf("side(%d,%d)", li, w.Segs[0])]
			if f == nil {
				return outcome{}
			}
			verdict, ok := survey2d.WallNormalDecision(w, m, pull)
			if !listVerdict(&faces, &undecided, f, verdict, ok) {
				return outcome{}
			}
		}
	}
	if !pp.SurfaceResult {
		for _, endCap := range []struct {
			role string
			sign float64
		}{{role: provenance.RoleCapStart, sign: -1}, {role: provenance.RoleCapEnd, sign: 1}} {
			f := roles[endCap.role]
			if f == nil {
				return outcome{}
			}
			verdict, ok := survey2d.CapNormalDecision(m, pull, endCap.sign)
			if !listVerdict(&faces, &undecided, f, verdict, ok) {
				return outcome{}
			}
		}
	}
	if undecided && len(faces) == 0 {
		// Keep an entirely undecided result distinct from a proven all-clear.
		faces = nil
	}
	return outcome{Faces: faces, OK: true, Undecided: undecided}
}

// Revolve surveys a revolved body's faces against the pull: each
// wall's normal is n_ρ·radial(φ) + n_z·ŵ over the meridian range its walk
// sweeps and the azimuth range of the sweep. A pull exactly along the axis is
// decided from the recorded meridian, in exact numbers (alongAxis). The pull may
// turn by up to turn, as Prism's by allow.
func Revolve(b *topo.Body, rp revolveplan.Payload, pull r3.Vec, turn float64) verifypublish.UndercutSurvey[*topo.Face] {
	if rp.SectionDelta != 0 || !rp.ShiftIsRadial() {
		// The survey reads the recorded meridian's own tangents as exact, and a
		// displaced meridian's tangents only sit within its displacement of the
		// denoted ones: a planar wall recorded off a rounded miter tilts by an
		// ulp and would list as an undercut. Undecided, which reads Suspect
		// (agent-docs/surface-intersection-design.md §7.2). A radial shift alone is read: every arc keeps its centre and every
		// line its own line, so only the directions to its ends move, and the walks carry that.
		return outcome{}
	}
	p, ok := pull.Normalize()
	if !ok {
		return outcome{}
	}
	bas := rp.Basis()
	pw := rp.Xform.ApplyDir(bas.W).Dot(p)
	c0 := rp.Xform.ApplyDir(bas.E0).Dot(p)
	c1 := rp.Xform.ApplyDir(bas.E1).Dot(p)
	roles := topobuild.FacesByRole(b)
	loops, err := wallsurvey.RevolveLoops(nil, rp.Profile, rp.Ax)
	if err != nil {
		return outcome{}
	}
	survey2d.ShiftLoops(loops, rp.ArcShift)
	if AlongAxis(rp, pull) {
		return alongAxis(rp, loops, roles, pull, turn)
	}
	if sweep, ok := quarterSweep(rp, pull); ok {
		return acrossAxis(rp, loops, roles, sweep, turn)
	}
	allow := proofbound.AbsSumUpper(rp.Ax.DUBound, rp.Ax.DVBound, turn)
	if !rp.Full {
		allow = proofbound.AbsSumUpper(allow, rp.AngularDelta())
	}
	faces := []*topo.Face{}
	undecided := false
	for _, decision := range revolvesurvey.UndercutRoles(
		loops, rp.Ax, pw, c0, c1, rp.Phi0, rp.Phi1, allow, rp.Full, [2]string{provenance.RoleCapStart, provenance.RoleCapEnd},
	) {
		f := roles[decision.Role]
		if f == nil {
			return outcome{}
		}
		listVerdict(&faces, &undecided, f, decision.Verdict, true)
	}
	if undecided && len(faces) == 0 {
		faces = nil
	}
	return outcome{Faces: faces, OK: true, Undecided: undecided}
}

// AlongAxis reports whether pull runs exactly along the placed axis of rp, whose direction the record states exactly.
func AlongAxis(rp revolveplan.Payload, pull r3.Vec) bool {
	basis, p, ok := exactBasis(rp, pull)
	return ok && proofbound.IvVec3Dot(basis[1], p).Lo.Sign() == 0 && proofbound.IvVec3Dot(basis[2], p).Lo.Sign() == 0 &&
		parallel(basis[0], p)
}

// HalfTurnAcross reports whether rp is turned by exactly half a turn and pulled exactly along the radius a quarter turn
// from both its ends, either way. Its two end caps then lie in one plane through the axis, and once the normal rule has cleared
// every face no other face looks against such a pull all over: a line along the pull enters the body only through that
// plane, so once.
func HalfTurnAcross(rp revolveplan.Payload, pull r3.Vec) bool {
	sweep, ok := quarterSweep(rp, pull)
	return ok && !rp.Full && sweep.FromWhole && sweep.ToWhole && sweep.To-sweep.From == 2 && math.Mod(sweep.From, 2) != 0
}

// exactBasis is the placed axis direction of rp, the radius at azimuth zero and the one a quarter turn on, unnormalized
// but exact, and the pull. ok is false where the record only bounds the axis direction.
func exactBasis(rp revolveplan.Payload, pull r3.Vec) (basis [3]proofbound.IvVec3, p proofbound.IvVec3, ok bool) {
	m, okM := survey2d.NewPlacedFrameMap(rp.Frame, rp.Xform)
	p, okP := proofbound.IvVec3Of(pull)
	du, okU := proofbound.RatOf(rp.Ax.DU)
	dv, okV := proofbound.RatOf(rp.Ax.DV)
	if !okM || !okP || !okU || !okV || rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 {
		return basis, p, false
	}
	combine := func(a, b *big.Rat) proofbound.IvVec3 {
		return proofbound.IvVec3Add(proofbound.IvVec3Mul(m.Du, proofbound.PointInterval(a)), proofbound.IvVec3Mul(m.Dv, proofbound.PointInterval(b)))
	}
	return [3]proofbound.IvVec3{combine(du, dv), combine(new(big.Rat).Neg(dv), du), m.Dn}, p, true
}

// parallel reports whether two exact vectors are parallel.
func parallel(a, b proofbound.IvVec3) bool {
	for _, c := range proofbound.IvVec3Cross(a, b) {
		if c.Lo.Sign() != 0 || c.Hi.Sign() != 0 {
			return false
		}
	}
	return true
}

// quarterSweep reads rp's sweep against a pull that runs exactly along the radius at azimuth zero or a quarter turn on,
// either way, and exactly square to the axis and to the other one of those two radii. A held frame is square only to
// rounding, and an end cap a quarter turn from the pull holds the axis and that other radius: square to both, the pull is
// exactly along its normal.
func quarterSweep(rp revolveplan.Payload, pull r3.Vec) (revolvesurvey.QuarterSweep, bool) {
	basis, p, ok := exactBasis(rp, pull)
	if !ok {
		return revolvesurvey.QuarterSweep{}, false
	}
	for k := range 2 {
		if !parallel(basis[1+k], p) || proofbound.IvVec3Dot(basis[0], p).Lo.Sign() != 0 || proofbound.IvVec3Dot(basis[2-k], p).Lo.Sign() != 0 {
			continue
		}
		at := k
		if proofbound.IvVec3Dot(basis[1+k], p).Lo.Sign() < 0 {
			at += 2
		}
		if rp.Full {
			return revolvesurvey.QuarterSweep{}, true
		}
		return revolvesurvey.NewQuarterSweep(rp.Den, rp.Phi0, rp.Phi1, at)
	}
	return revolvesurvey.QuarterSweep{}, false
}

// acrossAxis decides each face for such a pull: a wall by whether its segments look away from the axis or toward it, read
// in exact numbers in the sketch plane, and an end cap by its azimuth.
func acrossAxis(rp revolveplan.Payload, loops [][]survey2d.SideWalk, roles map[string]*topo.Face, sweep revolvesurvey.QuarterSweep, turn float64) outcome {
	flat, err := r3.NewFrame(r3.Vec{}, r3.Vec{X: 1}, r3.Vec{Y: 1})
	if err != nil {
		return outcome{}
	}
	m, ok := survey2d.NewPlacedFrameMap(flat, r3.Identity())
	if !ok {
		return outcome{}
	}
	// An end that is no whole quarter turn lies more than 1e-9 of one from it, so the sweep takes a radial component to at
	// least that part of itself.
	m.Allow = math.Min(turn*0x1p30, 0.5)
	outward := r3.Vec{X: -rp.Ax.DV, Y: rp.Ax.DU}
	// against reports whether plane's normal has a component against dir somewhere.
	against := func(plane survey2d.SegmentWalk, dir r3.Vec) (survey2d.PullVerdict, bool) {
		verdict, ok := survey2d.WallNormalDecision(survey2d.SideWalk{SegmentWalk: plane, Segs: []int{0}}, m, dir)
		// A straight wall cleared with a component far below zero looks exactly against dir, the one such case that clears.
		if ok && verdict == survey2d.PullClear && plane.IsLine() &&
			plane.TanInV*dir.X-plane.TanInU*dir.Y < -0.5*math.Hypot(plane.TanInU, plane.TanInV)*dir.Len() {
			verdict = survey2d.PullOpposes
		}
		return verdict, ok
	}
	return meridianWalls(rp, loops, roles, sweep.Caps(), func(plane survey2d.SegmentWalk) (survey2d.PullVerdict, bool) {
		in, okIn := against(plane, outward)
		out, okOut := against(plane, outward.Scale(-1))
		if !okIn || !okOut || in == survey2d.PullUndecided || out == survey2d.PullUndecided {
			return survey2d.PullUndecided, okIn && okOut
		}
		return sweep.Wall(out == survey2d.PullOpposes, in == survey2d.PullOpposes, rp.Full), true
	})
}

// alongAxis decides each wall from its meridian segments: about the axis the component of a wall's normal along the axis
// does not change, so it is that of the segment's own normal in the sketch plane. The end caps are square to the pull.
func alongAxis(rp revolveplan.Payload, loops [][]survey2d.SideWalk, roles map[string]*topo.Face, pull r3.Vec, turn float64) outcome {
	m, ok := survey2d.NewPlacedFrameMap(rp.Frame, rp.Xform)
	if !ok {
		return outcome{}
	}
	m.Allow = turn
	square := [2]survey2d.PullVerdict{survey2d.PullClear, survey2d.PullClear}
	return meridianWalls(rp, loops, roles, square, func(plane survey2d.SegmentWalk) (survey2d.PullVerdict, bool) {
		return survey2d.WallNormalDecision(survey2d.SideWalk{SegmentWalk: plane, Segs: []int{0}}, m, pull)
	})
}

// meridianWalls gives each wall the verdict decide reads from its meridian segments in the sketch plane, and the end
// caps of a partial turn theirs.
func meridianWalls(rp revolveplan.Payload, loops [][]survey2d.SideWalk, roles map[string]*topo.Face, caps [2]survey2d.PullVerdict,
	decide func(survey2d.SegmentWalk) (survey2d.PullVerdict, bool)) outcome {
	faces := []*topo.Face{}
	undecided := false
	work := freeform.NewFreeformWork()
	for li, loop := range append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...) {
		for _, w := range loops[li] {
			if rp.Ax.IsAxis(w.SegmentWalk) {
				continue
			}
			f := roles[fmt.Sprintf("side(%d,%d)", li, w.Segs[0])]
			if f == nil {
				return outcome{}
			}
			verdict := survey2d.PullClear
			for _, si := range w.Segs {
				plane, err := boundarywalk.WalkOf(loop.Segments[si], work)
				if err != nil {
					return outcome{}
				}
				if rp.ArcShift != 0 {
					plane, err = shiftedSegment(loop, si, plane, rp.ArcShift, work)
					if err != nil {
						return outcome{}
					}
				}
				one, ok := decide(plane)
				if !ok {
					return outcome{}
				}
				if one == survey2d.PullOpposes || one == survey2d.PullUndecided && verdict == survey2d.PullClear {
					verdict = one
				}
			}
			listVerdict(&faces, &undecided, f, verdict, true)
		}
	}
	if !rp.Full {
		for i, role := range []string{provenance.RoleCapStart, provenance.RoleCapEnd} {
			f := roles[role]
			if f == nil {
				return outcome{}
			}
			listVerdict(&faces, &undecided, f, caps[i], true)
		}
	}
	if undecided && len(faces) == 0 {
		faces = nil
	}
	return outcome{Faces: faces, OK: true, Undecided: undecided}
}

// cupWalks resolves one cup region loop into its coalesced walks, as the cup
// wall builder does.
func cupWalks(loop sectionrecord.LoopRecord) ([]survey2d.SideWalk, error) {
	return cupWalksBudget(nil, loop)
}

func cupWalksBudget(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord) ([]survey2d.SideWalk, error) {
	loops, err := boundarywalk.SurveyLoopsBudget(budget, boundarywalk.Profile{Outer: loop})
	if err != nil {
		return nil, err
	}
	return loops[0], nil
}

// Cup surveys a cup's faces against the pull (agent-docs/modify-design.md
// D2): the outer walls over EVERY loop of region O (role side(i,j)), the cavity
// walls over every loop of the reversed region C (role shellSide(i,j)) — each
// read by the same exact three-valued survey2d reader Prism uses, so a post
// wall is surveyed like any other — and the
// planar faces (the kept cap, the pocket floor, one rim per loop). The cavity
// being a pocket, the pocket floor (shellCap) and the rims face the open end
// and the kept cap (capStart) faces away from it, so their outward normals
// are ±N by which side of the outer floor the open end lies on.
func Cup(b *topo.Body, cp cupwall.View, pull r3.Vec, allow float64) verifypublish.UndercutSurvey[*topo.Face] {
	if _, ok := pull.Normalize(); !ok {
		return outcome{}
	}
	base := cp.BasePrism()
	m, okM := survey2d.NewPlacedFrameMap(base.Frame, base.Xform)
	if !okM {
		return outcome{}
	}
	m.Allow = allow
	roles := topobuild.FacesByRole(b)

	faces := []*topo.Face{}
	undecided := false
	survey := func(loop sectionrecord.LoopRecord, role string) bool {
		walks, err := cupWalks(loop)
		if err != nil {
			return false
		}
		for _, w := range walks {
			f := roles[fmt.Sprintf(role, w.Segs[0])]
			if f == nil {
				return false
			}
			verdict, ok := survey2d.WallNormalDecision(w, m, pull)
			if !listVerdict(&faces, &undecided, f, verdict, ok) {
				return false
			}
		}
		return true
	}
	oLoops := append([]sectionrecord.LoopRecord{cp.Outer.Outer}, cp.Outer.Holes...)
	cLoops := append([]sectionrecord.LoopRecord{cp.Cavity.Outer}, cp.Cavity.Holes...)
	for i, loop := range oLoops {
		if !survey(loop, fmt.Sprintf("side(%d,%%d)", i)) {
			return outcome{}
		}
	}
	for i, loop := range cLoops {
		crev, err := offset2d.ReverseLoopRecord(loop)
		if err != nil {
			return outcome{}
		}
		if !survey(crev, fmt.Sprintf("shellSide(%d,%%d)", i)) {
			return outcome{}
		}
	}

	// The planar faces. sOpen is +1 when the open end lies above the outer
	// floor: the kept cap then faces −N and the pocket floor and every rim
	// face +N. All rims share the open-end plane, so each has the same normal.
	sOpen := -1.0
	if cp.ZOpen > cp.ZOuter {
		sOpen = 1
	}
	caps := []struct {
		role string
		sign float64
	}{
		{role: provenance.RoleCapStart, sign: -sOpen},
		{role: cupwall.RoleShellCap, sign: sOpen},
	}
	for i := range cLoops {
		caps = append(caps, struct {
			role string
			sign float64
		}{role: fmt.Sprintf("rim(%d)", i), sign: sOpen})
	}
	for _, c := range caps {
		f := roles[c.role]
		if f == nil {
			return outcome{}
		}
		verdict, ok := survey2d.CapNormalDecision(m, pull, c.sign)
		if !listVerdict(&faces, &undecided, f, verdict, ok) {
			return outcome{}
		}
	}
	if undecided && len(faces) == 0 {
		// Keep an entirely undecided result distinct from a proven all-clear.
		faces = nil
	}
	return outcome{Faces: faces, OK: true, Undecided: undecided}
}

// shiftedSegment is plane, the walk of segment i of loop, widened for an arc shift of by. An end of an arc where the
// next wall is a line through the arc's centre keeps its bound: the shift moves that corner along the line, so the
// direction from the centre to it, which is all a wall's normal reads of an end, stays the recorded one.
func shiftedSegment(loop sectionrecord.LoopRecord, i int, plane survey2d.SegmentWalk, by float64,
	work *freeform.FreeformWork) (survey2d.SegmentWalk, error) {
	out := survey2d.ShiftedWalk(plane, by)
	if !plane.IsCircular() || plane.Closed {
		return out, nil
	}
	n := len(loop.Segments)
	for _, end := range []int{-1, 1} {
		next, err := boundarywalk.WalkOf(loop.Segments[(i+end+n)%n], work)
		if err != nil {
			return survey2d.SegmentWalk{}, err
		}
		if !throughPoint(next, plane.CU, plane.CV) {
			continue
		}
		if end < 0 {
			out.StartBound = plane.StartBound
		} else {
			out.EndBound = plane.EndBound
		}
	}
	return out, nil
}

// throughPoint reports that w is a line between two recorded points whose own line passes exactly through (u, v).
func throughPoint(w survey2d.SegmentWalk, u, v float64) bool {
	if !w.IsLine() || w.StartBound != (proofbound.WalkEndBound{}) || w.EndBound != (proofbound.WalkEndBound{}) {
		return false
	}
	var at [6]*big.Rat
	for i, x := range [6]float64{w.StartU, w.StartV, w.EndU, w.EndV, u, v} {
		q, ok := proofbound.RatOf(x)
		if !ok {
			return false
		}
		at[i] = q
	}
	du, dv := new(big.Rat).Sub(at[2], at[0]), new(big.Rat).Sub(at[3], at[1])
	cu, cv := new(big.Rat).Sub(at[4], at[0]), new(big.Rat).Sub(at[5], at[1])
	return (du.Sign() != 0 || dv.Sign() != 0) && du.Mul(du, cv).Cmp(dv.Mul(dv, cu)) == 0
}
