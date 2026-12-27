package clearance

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/r3"
)

// ClrLadder is the deterministic cast-direction ladder of §2: fixed,
// never random, so a replay resolves identically.
func ClrLadder() []r3.Vec {
	out := make([]r3.Vec, 16)
	for i := range out {
		th := 0.5 + float64(i)*2.399963229728653
		z := 1 - 2*(float64(i)+0.5)/16
		r := math.Sqrt(math.Max(0, 1-z*z))
		out[i] = r3.NewVec(r*math.Cos(th), r*math.Sin(th), z)
	}
	return out
}

// PointInBody decides strict membership from certified crossings of every
// carrier face. An ambiguous cast retries the next deterministic direction.
// ok is false when every direction remains ambiguous.
func PointInBody(ctx context.Context, faces []*CFace, p r3.Vec, tol float64) (bool, bool, error) {
	return PointInJoinedBody(ctx, faces, nil, p, tol)
}

// Seam bounds an opening of a carrier model within Reach of a planar rim or
// a swept endpoint's segment.
type Seam struct {
	Disc    *CFace
	Reach   float64
	pinSpan *[2]r3.Vec
}

// clearOf reports that the ray from p along the unit vector dir is proven to stay clear of the strip by more than tol. A
// point where the ray meets the strip lies within Reach of the disc's plane, so the ray meets that plane within
// Reach/|N·dir| of the point, and within that much plus Reach of the rim.
//
// round bounds the error of each reading below, whose terms are all at most size: the rounding of its steps, and what
// axes that are only nearly unit and square (seamAxes) change in a projection or a length. slip bounds the error of the
// way along the ray to the plane. A ray nearly parallel to the plane, and one with a reading that is not finite, are not
// proven clear.
func (s Seam) clearOf(p, dir r3.Vec, tol float64) bool {
	if s.pinSpan != nil {
		return rayMissesPinSpan(p, dir, *s.pinSpan, proofbound.AbsSumUpper(s.Reach, tol))
	}
	off, unit := s.Disc.PlaneOffset()-s.Disc.N.Dot(p), seamRound(1)
	slope := math.Abs(s.Disc.N.Dot(dir)) - unit
	if !(slope >= 1e-7) || !seamAxes(s.Disc, dir, unit) {
		return false
	}
	t := off / s.Disc.N.Dot(dir)
	reach := proofbound.AbsSumUpper(s.Reach, tol)
	slide := proofbound.UpRound(reach / slope)
	size := proofbound.AbsSumUpper(p.X, p.Y, p.Z, s.Disc.O.X, s.Disc.O.Y, s.Disc.O.Z, t, reach, slide, s.Disc.Region.Scale)
	round := seamRound(size)
	slip := proofbound.UpRound(proofbound.AbsSumUpper(round, round) / slope)
	if proofbound.IsNonFinite(slip) {
		return false
	}
	if t < -proofbound.AbsSumUpper(slide, slip, round) {
		return true
	}
	x, y := s.Disc.PlaneCoords(p.Add(dir.Scale(t)))
	need := proofbound.AbsSumUpper(reach, slide, slip, round)
	for _, e := range s.Disc.Region.Elems {
		gap := carrierGap(e, x, y)
		if proofbound.IsNonFinite(gap) || gap <= need {
			return false
		}
	}
	return len(s.Disc.Region.Elems) > 0
}

// rayMissesPinSpan excludes every point in the closed, widened segment box.
func rayMissesPinSpan(p, dir r3.Vec, span [2]r3.Vec, reach float64) bool {
	start, direction := [3]float64{p.X, p.Y, p.Z}, [3]float64{dir.X, dir.Y, dir.Z}
	a, b := span[0], span[1]
	lo, hi := [3]float64{min(a.X, b.X), min(a.Y, b.Y), min(a.Z, b.Z)},
		[3]float64{max(a.X, b.X), max(a.Y, b.Y), max(a.Z, b.Z)}
	enter, leave := 0.0, math.Inf(1)
	for i := range start {
		slab := (intervaljet.Interval{Lo: lo[i], Hi: hi[i]}).Add(intervaljet.Interval{Lo: -reach, Hi: reach})
		if !slab.FiniteOrdered() {
			return false
		}
		if direction[i] == 0 {
			if start[i] < slab.Lo || start[i] > slab.Hi {
				return true
			}
			continue
		}
		t, ok := slab.Sub(intervaljet.Point(start[i])).Div(intervaljet.Point(direction[i]))
		if !ok || !t.FiniteOrdered() {
			return false
		}
		enter, leave = max(enter, t.Lo), min(leave, t.Hi)
		if enter > leave {
			return true
		}
	}
	return false
}

// seamRound is the error clearOf grants to a reading whose terms are at most size.
func seamRound(size float64) float64 {
	return proofbound.ProductUpper(8, proofbound.AnalyticRoundBound(size))
}

// seamAxes reports that the ray's direction and the disc's three axes are unit vectors, and the axes square to each other,
// within an eighth of slack.
func seamAxes(disc *CFace, dir r3.Vec, slack float64) bool {
	for _, r := range [...]float64{
		dir.Dot(dir) - 1, disc.N.Dot(disc.N) - 1, disc.U.Dot(disc.U) - 1, disc.V.Dot(disc.V) - 1,
		disc.N.Dot(disc.U), disc.N.Dot(disc.V), disc.U.Dot(disc.V),
	} {
		if !(math.Abs(r) <= slack/8) {
			return false
		}
	}
	return true
}

// carrierGap is the distance from (x, y) to the whole circle or line that carries e, which is never more than the distance
// to e itself. It is NaN for a line whose length is not a finite normal number.
func carrierGap(e survey2d.SurveyElem, x, y float64) float64 {
	if e.Kind == survey2d.SurveyLine {
		dx, dy := e.Bx-e.Ax, e.By-e.Ay
		length := math.Hypot(dx, dy)
		if !(length >= 0x1p-1022) || math.IsInf(length, 1) {
			return math.NaN()
		}
		return math.Abs((x-e.Ax)*(dy/length) - (y-e.Ay)*(dx/length))
	}
	return math.Abs(math.Hypot(x-e.Qx, y-e.Qy)-e.Rr) - e.RrBound
}

// PointInJoinedBody is PointInBody for faces that leave the strips of seams open. A ray through a strip crosses the
// boundary where no face counts it, so a ray that is not clear of every seam gives no answer.
func PointInJoinedBody(ctx context.Context, faces []*CFace, seams []Seam, p r3.Vec, tol float64) (bool, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	for _, dir := range ClrLadder() {
		if err := ctx.Err(); err != nil {
			return false, false, err
		}
		total, ok := 0, true
		for _, s := range seams {
			if err := budget.Step(); err != nil {
				return false, false, err
			}
			ok = ok && s.clearOf(p, dir, tol)
		}
		if !ok {
			continue
		}
		for _, f := range faces {
			if err := budget.Step(); err != nil {
				return false, false, err
			}
			n, good, err := f.RayCrossings(ctx, p, dir, tol)
			if err != nil {
				return false, false, err
			}
			if !good {
				ok = false
				break
			}
			total += n
		}
		if ok {
			return total%2 == 1, true, nil
		}
	}
	return false, false, nil
}

// survey2d.RayCrossings counts certified transversal crossings of the ray p + t·dir
// (t > tol) with the trimmed face; good is false on any ambiguity.
func (f *CFace) RayCrossings(ctx context.Context, p, dir r3.Vec, tol float64) (int, bool, error) {
	if err := ctx.Err(); err != nil {
		return 0, false, err
	}
	switch f.Kind {
	case CkPlane:
		nd := f.N.Dot(dir)
		if nd == 0 {
			// EXACTLY parallel: the ray never meets the carrier when the
			// start is cleanly off the plane; on the plane it is a graze —
			// ambiguous, retry the ladder.
			if math.Abs(f.N.Dot(p)-f.PlaneOffset()) > tol {
				return 0, true, nil
			}
			return 0, false, nil
		}
		if math.Abs(nd) < 1e-7 {
			// Near-parallel: the crossing exists but sits far away and
			// poorly conditioned — the count is not certified; retry the
			// ladder rather than claim zero.
			return 0, false, nil
		}
		t := (f.PlaneOffset() - f.N.Dot(p)) / nd
		if math.Abs(t) <= tol {
			// The carrier passes through the ray start (a witness on a
			// shared construction plane): a crossing only if the start sits
			// on the trimmed face — cleanly off it, no crossing.
			if f.AdmitPoint(p.Add(dir.Scale(t)), tol) == -1 {
				return 0, true, nil
			}
			return 0, false, nil
		}
		if t < 0 {
			return 0, true, nil
		}
		switch f.AdmitPoint(p.Add(dir.Scale(t)), tol) {
		case 1:
			return 1, true, nil
		case -1:
			return 0, true, nil
		default:
			return 0, false, nil
		}
	case CkCylinder:
		rel := p.Sub(f.Anchor)
		relP := rel.Sub(f.Axis.Scale(rel.Dot(f.Axis)))
		dirP := dir.Sub(f.Axis.Scale(dir.Dot(f.Axis)))
		a := dirP.Dot(dirP)
		b := relP.Dot(dirP)
		c := relP.Dot(relP) - f.Radius*f.Radius
		n, ok := f.QuadraticCrossings(p, dir, a, b, c, tol)
		return n, ok, nil
	case CkSphere:
		rel := p.Sub(f.Anchor)
		n, ok := f.QuadraticCrossings(p, dir, 1, rel.Dot(dir), rel.Dot(rel)-f.Radius*f.Radius, tol)
		return n, ok, nil
	case CkCone:
		rel := p.Sub(f.Anchor)
		k := f.ConeTan()
		az := rel.Dot(f.Axis)
		dz := dir.Dot(f.Axis)
		relP := rel.Sub(f.Axis.Scale(az))
		dirP := dir.Sub(f.Axis.Scale(dz))
		a := dirP.Dot(dirP) - k*k*dz*dz
		b := relP.Dot(dirP) - k*k*az*dz
		c := relP.Dot(relP) - k*k*az*az
		n, ok := f.QuadraticCrossings(p, dir, a, b, c, tol)
		if !ok {
			return 0, false, nil
		}
		return n, true, nil
	default: // CkTorus
		return f.TorusCrossings(ctx, p, dir, tol)
	}
}

// QuadraticCrossings counts admitted roots of a·t² + 2b·t + c = 0 along the
// ray; the cone caller relies on CFace.AdmitPoint's z-window (from the apex,
// positive) to reject the wrong nappe.
func (f *CFace) QuadraticCrossings(p, dir r3.Vec, a, b, c, tol float64) (int, bool) {
	if math.Abs(a) < 1e-14 {
		return 0, false
	}
	disc := b*b - a*c
	scale := math.Abs(a)*f.Radius*f.Radius + math.Abs(c) + 1
	if f.Kind == CkCone {
		scale = math.Abs(c) + math.Abs(b) + 1
	}
	if disc <= 0 {
		if disc > -1e-9*scale {
			return 0, false
		}
		return 0, true
	}
	s := math.Sqrt(disc)
	if s <= 1e-9*math.Sqrt(scale) {
		return 0, false
	}
	n := 0
	for _, t := range []float64{(-b - s) / a, (-b + s) / a} {
		q := p.Add(dir.Scale(t))
		if f.Kind == CkCone && q.Sub(f.Anchor).Dot(f.Axis) < 0 {
			continue
		}
		if math.Abs(t) <= tol {
			// The carrier passes through the ray start: cleanly off the
			// trimmed face means no crossing; anything else is ambiguous.
			if f.AdmitPoint(q, tol) == -1 {
				continue
			}
			return 0, false
		}
		if t < 0 {
			continue
		}
		switch f.AdmitPoint(q, tol) {
		case 1:
			n++
		case -1:
		default:
			return 0, false
		}
	}
	return n, true
}

// TorusCrossings counts admitted ray roots of the torus quartic with Sturm
// certification (§2): a root count is a proof only when the isolation
// certifies it — a non-square-free quartic (a tangency) is ambiguous and the
// ladder retries.
func (f *CFace) TorusCrossings(ctx context.Context, p, dir r3.Vec, tol float64) (int, bool, error) {
	if err := ctx.Err(); err != nil {
		return 0, false, err
	}
	rel := p.Sub(f.Anchor)
	// |x−C|² = q2 t² + q1 t + q0; axial² = (a0 + a1 t)².
	q2 := dir.Dot(dir)
	q1 := 2 * rel.Dot(dir)
	q0 := rel.Dot(rel)
	a0 := rel.Dot(f.Axis)
	a1 := dir.Dot(f.Axis)
	k := f.Major*f.Major + q0 - f.Radius*f.Radius
	// f(t) = (|x−C|² + R² − r²)² − 4R²(|x−C|² − axial²)
	quad, ok := polynomial.RatPolyOf(k, q1, q2)
	if !ok {
		return 0, false, nil
	}
	sq := polynomial.RpMul(quad, quad)
	perpBase, ok := polynomial.RatPolyOf(q0, q1, q2)
	if !ok {
		return 0, false, nil
	}
	axial, ok := polynomial.RatPolyOf(a0, a1)
	if !ok {
		return 0, false, nil
	}
	perp := polynomial.RpSub(perpBase, polynomial.RpMul(axial, axial))
	four, ok := proofbound.RatOf(4 * f.Major * f.Major)
	if !ok {
		return 0, false, nil
	}
	poly := polynomial.RpTrim(polynomial.RpSub(sq, polynomial.RpScale(perp, four)))
	if polynomial.RpDeg(poly) < 1 {
		return 0, false, nil
	}
	sf := polynomial.RpSquareFree(poly)
	if polynomial.RpDeg(sf) != polynomial.RpDeg(poly) {
		// A repeated root is a tangency somewhere on the line: ambiguous.
		return 0, false, nil
	}
	chain, err := polynomial.SturmChainIntContext(ctx, sf)
	if err != nil {
		return 0, false, err
	}
	n := 0
	ivs, err := polynomial.RpIsolateRootsContext(ctx, sf, chain)
	if err != nil {
		return 0, false, err
	}
	for _, iv := range ivs {
		iv, err = polynomial.RpRefineRootContext(ctx, chain, iv, func(lo, hi float64) bool { return hi-lo <= 1e-11*math.Max(1, math.Abs(lo)) })
		if err != nil {
			return 0, false, err
		}
		tLo, _ := iv.Lo.Float64()
		tHi, _ := iv.Hi.Float64()
		if tHi <= -tol {
			continue // behind the start
		}
		if tLo <= tol {
			// At or straddling the start: a crossing there can only be the
			// carrier passing through the witness — cleanly off the trimmed
			// face means no crossing, anything else is ambiguous.
			q0 := p.Add(dir.Scale((tLo + tHi) / 2))
			if tHi-tLo <= tol && f.AdmitPoint(q0, tol+(tHi-tLo)) == -1 {
				continue
			}
			return 0, false, nil
		}
		q := p.Add(dir.Scale((tLo + tHi) / 2))
		switch f.AdmitPoint(q, tol+(tHi-tLo)) {
		case 1:
			n++
		case -1:
		default:
			return 0, false, nil
		}
	}
	return n, true, nil
}
