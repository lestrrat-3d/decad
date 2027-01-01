package prismplacement

import (
	"fmt"
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// Operand holds only the stored placement and sweep fields used by the
// shared-axis and relative-placement calculations. Z0Delta and Z1Delta bound
// how far each held level sits from the level it denotes, and Z0Denoted and
// Z1Denoted record that level where the producer knows it. The G5 interval
// relations read all three; an operand that leaves them zero states two
// undisplaced levels.
type Operand struct {
	Frame                r3.Frame
	Xform                r3.Transform
	Z0, Z1               float64
	Z0Delta, Z1Delta     float64
	Z0Denoted, Z1Denoted LevelDenotation
}

// SharedAxis is G3's exact shared-axis result. Shift is the rational axial
// displacement of B's origin from A's.
type SharedAxis struct {
	OK    bool
	Shift *big.Rat
}

// SharedAxisOf decides G3's shared-axis arms over the stored floats taken
// exactly. Equal transform bases and equal section axes make the section
// coordinates identical; only an exact displacement along the common sweep
// axis may change the recorded interval.
func SharedAxisOf(pa, pb Operand) SharedAxis {
	if pa.Xform.Basis() != pb.Xform.Basis() || pa.Frame.U() != pb.Frame.U() || pa.Frame.V() != pb.Frame.V() {
		return SharedAxis{}
	}
	oa, ob, n := pa.Frame.Origin(), pb.Frame.Origin(), pa.Frame.N()
	basis := pa.Xform.Basis()
	if !proofbound.FiniteVec(oa) || !proofbound.FiniteVec(ob) || !proofbound.FiniteVec(n) ||
		!proofbound.FiniteVec(pa.Xform.Translation()) || !proofbound.FiniteVec(pb.Xform.Translation()) ||
		!proofbound.FiniteVec(basis.EX) || !proofbound.FiniteVec(basis.EY) || !proofbound.FiniteVec(basis.EZ) {
		return SharedAxis{}
	}
	d := proofarith.DvSub(proofarith.DvTransform(pb.Xform, proofarith.DyVec(ob)),
		proofarith.DvTransform(pa.Xform, proofarith.DyVec(oa)))
	nd := proofarith.DvSub(proofarith.DvTransform(pa.Xform, proofarith.DyVec(n)),
		proofarith.DyVec(pa.Xform.Translation()))
	if !proofarith.DvIsZero(proofarith.DvCross(d, nd)) {
		return SharedAxis{}
	}
	// Any nonzero axis component gives s = d_i/axis_i. Choose the
	// largest magnitude without rounding the exact transformed axis.
	i := 0
	for j := 1; j < len(nd); j++ {
		if proofarith.DyCmp(proofarith.DyAbs(nd[j]), proofarith.DyAbs(nd[i])) > 0 {
			i = j
		}
	}
	// The locals keep both components alive across the allocations below (golang/go#83201).
	shift, along := d[i], nd[i]
	if along.Sign() == 0 {
		return SharedAxis{}
	}
	return SharedAxis{OK: true, Shift: new(big.Rat).Quo(shift.Rat(), along.Rat())}
}

// ZShift is G5's exact shift, or zero for G3's coplanar arm.
func ZShift(pa, pb Operand) *big.Rat {
	if sa := SharedAxisOf(pa, pb); sa.OK {
		return sa.Shift
	}
	return new(big.Rat)
}

// ShiftedInterval lifts B's sweep levels exactly before applying G5.
func ShiftedInterval(pa, pb Operand) (*big.Rat, *big.Rat, bool) {
	return ShiftedIntervalBy(pb, ZShift(pa, pb))
}

// ShiftedIntervalBy applies a caller-proven exact shift to B's held levels.
func ShiftedIntervalBy(pb Operand, shift *big.Rat) (*big.Rat, *big.Rat, bool) {
	b0, b1 := proofarith.FloatRat(pb.Z0), proofarith.FloatRat(pb.Z1)
	if b0 == nil || b1 == nil {
		return nil, nil, false
	}
	return b0.Add(b0, shift), b1.Add(b1, shift), true
}

// AdmittedShiftedInterval reads the exact interval after G5 has admitted the
// pair. A failed lift here violates that gate's contract.
func AdmittedShiftedInterval(pa, pb Operand) (*big.Rat, *big.Rat) {
	z0, z1, ok := ShiftedInterval(pa, pb)
	if !ok {
		panic("decad: G5 admitted a prism pair whose sweep interval does not lift exactly")
	}
	return z0, z1
}

// IntersectLowerEnd chooses the higher of A's lower level and B's exact
// shifted lower level, and the displacement that covers the true result: the
// higher of the two true levels. The winner's own displacement covers it
// unless the loser's range, its held level widened by its displacement,
// reaches past the winner's; then the loser's true level may be the result,
// and the larger of the two displacements covers either, since the loser's
// held level lies on the winner's far side. A tie takes A's float and the
// larger displacement. A shifted B endpoint rounds once, and
// RationalFloatError charges that rounding beside the displacement.
func IntersectLowerEnd(aVal, aDelta float64, bVal *big.Rat, bDelta float64) (float64, float64) {
	return intersectEnd(aVal, aDelta, bVal, bDelta, true)
}

// IntersectUpperEnd chooses the lower of A's upper level and B's exact
// shifted upper level, with IntersectLowerEnd's displacement rule mirrored.
func IntersectUpperEnd(aVal, aDelta float64, bVal *big.Rat, bDelta float64) (float64, float64) {
	return intersectEnd(aVal, aDelta, bVal, bDelta, false)
}

func intersectEnd(aVal, aDelta float64, bVal *big.Rat, bDelta float64, lower bool) (float64, float64) {
	a := proofarith.FloatRat(aVal)
	cmp := a.Cmp(bVal)
	aWins := cmp == 0 || lower && cmp > 0 || !lower && cmp < 0
	delta := max(aDelta, bDelta)
	if cmp != 0 {
		win, winDelta, lose, loseDelta := a, aDelta, bVal, bDelta
		if !aWins {
			win, winDelta, lose, loseDelta = bVal, bDelta, a, aDelta
		}
		if !loserReaches(win, winDelta, lose, loseDelta, lower) {
			delta = winDelta
		}
	}
	if aWins {
		return aVal, delta
	}
	held, _ := bVal.Float64()
	return held, proofbound.AbsSumUpper(delta, proofarith.RationalFloatError(bVal, held))
}

// loserReaches reports whether the losing end's range reaches past the
// winner's: for a lower end (the higher level wins) the loser's top lies above
// the winner's bottom, and mirrored for an upper end. A non-finite
// displacement reaches.
func loserReaches(win *big.Rat, winDelta float64, lose *big.Rat, loseDelta float64, lower bool) bool {
	wd, ld := proofarith.FloatRat(winDelta), proofarith.FloatRat(loseDelta)
	if wd == nil || ld == nil {
		return true
	}
	if lower {
		return new(big.Rat).Add(lose, ld).Cmp(new(big.Rat).Sub(win, wd)) > 0
	}
	return new(big.Rat).Sub(lose, ld).Cmp(new(big.Rat).Add(win, wd)) < 0
}

// CutZIntervalSpans reports that the shifted tool interval provably spans the
// target's. Each comparison holds for every true level the held floats and
// displacements allow (LevelRange.AtOrBelow): a cap meeting the target
// endpoint is a valid span when both denote one rational. Equal held floats
// within a displacement prove nothing, so such a pair declines.
func CutZIntervalSpans(target, tool Operand) bool {
	return spans(IntervalRanges(target, tool))
}

// CutZIntervalSpansShared is CutZIntervalSpans that also reads the record of a
// motion both operands share (sharedIntervalRanges).
func CutZIntervalSpansShared(target, tool Operand) bool {
	return spans(sharedIntervalRanges(target, tool))
}

func spans(t0, t1, z0, z1 LevelRange, ok bool) bool {
	return ok && z0.AtOrBelow(t0) && t1.AtOrBelow(z1)
}

// UnionZIntervalMatches reports that the shifted B interval provably equals
// A's: the held floats agree exactly after the shift, and each pair of levels
// denotes one rational (LevelRange.SameLevel). A displaced level without a
// denotation proves no equality.
func UnionZIntervalMatches(pa, pb Operand) bool {
	return intervalMatches(pa, pb, IntervalRanges)
}

// UnionZIntervalMatchesShared is UnionZIntervalMatches that also reads the
// record of a motion both operands share (sharedIntervalRanges).
func UnionZIntervalMatchesShared(pa, pb Operand) bool {
	return intervalMatches(pa, pb, sharedIntervalRanges)
}

func intervalMatches(pa, pb Operand,
	ranges func(pa, pb Operand) (a0, a1, b0, b1 LevelRange, ok bool)) bool {
	a0, a1 := proofarith.FloatRat(pa.Z0), proofarith.FloatRat(pa.Z1)
	z0, z1, ok := ShiftedInterval(pa, pb)
	if a0 == nil || a1 == nil || !ok || a0.Cmp(z0) != 0 || a1.Cmp(z1) != 0 {
		return false
	}
	r0, r1, s0, s1, ok := ranges(pa, pb)
	return ok && r0.SameLevel(s0) && r1.SameLevel(s1)
}

// IntersectZIntervalOverlaps reports that the shifted B interval provably
// overlaps A's: each lower level lies strictly below the other's upper level
// for every true level the displacements allow (LevelRange.Below). A pair
// touching only at a cap, or whose caps meet within their displacements, has
// no proven overlap.
func IntersectZIntervalOverlaps(pa, pb Operand) bool {
	return IntersectZIntervalOverlapsBy(pa, pb, ZShift(pa, pb))
}

// IntersectZIntervalOverlapsBy is IntersectZIntervalOverlaps with B's exact axial shift already read.
func IntersectZIntervalOverlapsBy(pa, pb Operand, shift *big.Rat) bool {
	a0, a1, z0, z1, ok := IntervalRangesShift(pa, pb, shift)
	return ok && a0.Below(z1) && z0.Below(a1)
}

// Relative is the composed map from B's plane-local coordinates into A's. As
// Compose sets them, TransError + TurnError*r bounds how far the map puts a
// line, an arc or a whole circle of B from its true place (misplacement), r
// being the farthest from B's origin of a line's ends, of an arc's ends and
// centre, or of the circle's own points.
type Relative struct {
	Map        r3.Transform
	Identity   bool
	Reflection bool
	TransAbs   float64
	TransError float64
	TurnError  float64
}

// Compose builds the relative map in the same frame and transform order as
// the prism boolean gate. Equal placements and shared axes are exact identity.
func Compose(pa, pb Operand) (Relative, error) {
	if (pa.Frame == pb.Frame && pa.Xform == pb.Xform) || SharedAxisOf(pa, pb).OK {
		return Relative{Identity: true}, nil
	}
	fail := func(err error) (Relative, error) {
		return Relative{}, fmt.Errorf(`decad: the operands' relative placement has no rigid composition: %w`, err)
	}
	m, err := r3.FromFrame(pb.Frame)
	if err != nil {
		return fail(err)
	}
	if m, err = m.Then(pb.Xform); err != nil {
		return fail(err)
	}
	invA, err := pa.Xform.Inverse()
	if err != nil {
		return fail(err)
	}
	if m, err = m.Then(invA); err != nil {
		return fail(err)
	}
	toWorldA, err := r3.FromFrame(pa.Frame)
	if err != nil {
		return fail(err)
	}
	invFrameA, err := toWorldA.Inverse()
	if err != nil {
		return fail(err)
	}
	if m, err = m.Then(invFrameA); err != nil {
		return fail(err)
	}
	out := Relative{
		Map:        m,
		Reflection: m.IsReflection(),
		TransAbs:   proofbound.VecMaxAbs(m.Translation()),
	}
	out.TransError, out.TurnError = misplacement(pa, pb, m)
	return out, nil
}

// misplacement measures in exact arithmetic how far A's lift after m differs
// from B's lift, and returns the two bounds of Relative.
//
// The difference at B's point p is a fixed vector plus a linear map of p.
// Dividing by the least stretch of A's lift, at least 1-d, reads both in A's
// coordinates. The scene keeps a circle's radius, and rebuilds an arc from its
// mapped centre and ends. The map stretches a section direction by a factor
// within k of one, so a kept radius is off by at most k of it and an arc's by
// at most 2k. An arc's circle reaches at most three times as far as the
// farthest of its ends and centre, hence the factor three.
func misplacement(pa, pb Operand, m r3.Transform) (float64, float64) {
	liftA, columnsA := exactLift(pa)
	liftB, columnsB := exactLift(pb)
	basis := m.Basis()
	apply := func(v r3.Vec) proofarith.DyV3 {
		p := proofarith.DyVec(v)
		return proofarith.DvAdd(proofarith.DvScale(columnsA[0], p[0]),
			proofarith.DvAdd(proofarith.DvScale(columnsA[1], p[1]), proofarith.DvScale(columnsA[2], p[2])))
	}
	shift := proofarith.DvSub(liftB, proofarith.DvAdd(liftA, apply(m.Translation())))
	turn := proofbound.AbsSumUpper(
		proofarith.DvNormUp(proofarith.DvSub(columnsB[0], apply(basis.EX)), 0),
		proofarith.DvNormUp(proofarith.DvSub(columnsB[1], apply(basis.EY)), 0))
	// The least stretch of A's lift is at least 1 - d, because its square is.
	d := orthonormalDefect(columnsA[:])
	if !(d < 0.5) {
		return math.Inf(1), math.Inf(1)
	}
	inPlane := func(length float64) float64 { return proofbound.UpRound(length / math.Nextafter(1-d, 0)) }
	// Point drops the third coordinate, so the scene is stretched by the columns without it.
	k := orthonormalDefect([]proofarith.DyV3{
		proofarith.DyVec(r3.Vec{X: basis.EX.X, Y: basis.EX.Y}), proofarith.DyVec(r3.Vec{X: basis.EY.X, Y: basis.EY.Y})})
	return inPlane(proofarith.DvNormUp(shift, 0)), proofbound.ProductUpper(3, proofbound.AbsSumUpper(inPlane(turn), 2*k))
}

// exactLift returns the exact origin of op's section and the images of its
// frame's axes U, V and N.
func exactLift(op Operand) (proofarith.DyV3, [3]proofarith.DyV3) {
	zero := proofarith.DyVec(op.Xform.Translation())
	axis := func(v r3.Vec) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(op.Xform, proofarith.DyVec(v)), zero)
	}
	return proofarith.DvTransform(op.Xform, proofarith.DyVec(op.Frame.Origin())),
		[3]proofarith.DyV3{axis(op.Frame.U()), axis(op.Frame.V()), axis(op.Frame.N())}
}

// orthonormalDefect bounds how far the squared length of any unit combination
// of columns lies from one: the sum of every entry of their Gram matrix less
// the identity.
func orthonormalDefect(columns []proofarith.DyV3) float64 {
	var off []proofarith.Dyadic
	for i, a := range columns {
		for j, b := range columns {
			entry := proofarith.DvDot(a, b)
			if i == j {
				entry = proofarith.DySubScalar(entry, proofarith.MustDyOf(1))
			}
			off = append(off, entry)
		}
	}
	return proofarith.DyL1Upper(off...)
}

// Point maps one plane-local point and increases the placement-rounding
// charge. The caller owns the running maximum across its mapped points.
func Point(re Relative, delta *float64, p sectionrecord.Point2) sectionrecord.Point2 {
	if re.Identity {
		return p
	}
	out := re.Map.Apply(r3.NewVec(p.U, p.V, 0))
	charge := proofbound.RigidRoundAllow(max(math.Abs(p.U), math.Abs(p.V)), re.TransAbs)
	if re.TransError != 0 || re.TurnError != 0 {
		charge = proofbound.AbsSumUpper(charge, re.TransError,
			proofbound.ProductUpper(re.TurnError, proofbound.AbsSumUpper(p.U, p.V)))
	}
	*delta = math.Max(*delta, charge)
	return sectionrecord.Point2{U: out.X, V: out.Y}
}
