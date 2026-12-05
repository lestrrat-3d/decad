package brepmodify

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// prepareCarrierSeam verifies the original edge mapping and constructs the
// temporary one-arc record of prism-boolean Part K §7.2a. A miss keeps the
// existing carrier route, which refuses the short seam walk.
func prepareCarrierSeam(budget *proofbound.WorkBudget, pp prismrecord.Payload, cr prismrecord.CarrierRecord,
	edges []*topo.Edge) (prismrecord.Payload, prismrecord.CarrierRecord, bool, error) {
	if cr.Seam == nil || !cr.Seam.Source.CCW || len(edges) != 2 || len(pp.Profile.Holes) != 0 ||
		len(cr.Segment) != 1 || len(cr.Junction) != 1 {
		return pp, cr, false, nil
	}
	i := cr.Seam.First
	segs := pp.Profile.Outer.Segments
	if i < 0 || i+1 >= len(segs) || len(cr.Segment[0]) != len(segs) || len(cr.Junction[0]) != len(segs) {
		return pp, cr, false, nil
	}
	loops, err := offset2d.ProfileCornerLoopsBudget(budget, pp.Profile)
	if err != nil {
		return pp, cr, false, err
	}
	if len(loops) != 1 || len(loops[0].Walks) != len(segs) {
		return pp, cr, false, nil
	}
	for j, w := range loops[0].Walks {
		if len(w.Segs) != 1 || w.Segs[0] != j || cr.Segment[0][j] != 0 {
			return pp, cr, false, nil
		}
		// The narrower first route accepts no uncertain untouched junctions.
		if j != (i+len(segs)-1)%len(segs) && j != i && j != i+1 && cr.Junction[0][j] != 0 {
			return pp, cr, false, nil
		}
	}
	matched := map[int]struct{}{}
	for _, edge := range edges {
		li, ci, ok, err := modifyselect.MatchCorner(budget, pp, loops, edge)
		if err != nil {
			return pp, cr, false, err
		}
		if !ok || li != 0 {
			return pp, cr, false, nil
		}
		matched[ci] = struct{}{}
	}
	if len(matched) != 2 {
		return pp, cr, false, nil
	}
	if _, ok := matched[i]; !ok {
		return pp, cr, false, nil
	}
	if _, ok := matched[(i+2)%len(segs)]; !ok {
		return pp, cr, false, nil
	}
	a, oka := segs[i].(sectionrecord.CircleSeg)
	b, okb := segs[i+1].(sectionrecord.CircleSeg)
	if !oka || !okb {
		return pp, cr, false, nil
	}
	wa, ea := boundarywalk.WalkOf(a, nil)
	wb, eb := boundarywalk.WalkOf(b, nil)
	if ea != nil || eb != nil {
		return pp, cr, false, nil //nolint:nilerr // An unreadable walk misses this optional route.
	}
	merged := offset2d.ArcSegment(a.Center, sectionrecord.Point2{U: wa.StartU, V: wa.StartV},
		sectionrecord.Point2{U: wb.EndU, V: wb.EndV}, wa.Th1 > wa.Th0)
	w, err := boundarywalk.WalkOf(merged, nil)
	if err != nil {
		return pp, cr, false, nil //nolint:nilerr // An unreadable temporary arc misses the route.
	}
	arc, ok := merged.(sectionrecord.ArcSeg)
	if !ok {
		return pp, cr, false, nil
	}
	cx, cy, ok1 := ratOf2(arc.Center.U, arc.Center.V)
	sx, sy, ok2 := ratOf2(arc.Start.U, arc.Start.V)
	r, er := cr.Seam.Source.Radius.In(units.Millimeter)
	rr, ok3 := proofbound.RatOf(r)
	if !ok1 || !ok2 || !ok3 || er != nil {
		return pp, cr, false, nil //nolint:nilerr // An invalid source radius misses the route.
	}
	dx, dy := new(big.Rat).Sub(sx, cx), new(big.Rat).Sub(sy, cy)
	r2 := new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy))
	rlo, rhi := proofbound.RatSqrtDown(r2), proofbound.RatSqrtUp(r2)
	lq, lok := proofbound.RatOf(rlo)
	hq, hok := proofbound.RatOf(rhi)
	if !lok || !hok {
		return pp, cr, false, nil
	}
	d1 := new(big.Rat).Abs(new(big.Rat).Sub(lq, rr))
	d2 := new(big.Rat).Abs(new(big.Rat).Sub(hq, rr))
	if d2.Cmp(d1) > 0 {
		d1 = d2
	}
	eps := proofbound.RatFloatUp(d1)
	d0 := seamEndMove(a, wa, merged, w, true)
	dn := seamEndMove(b, wb, merged, w, false)
	out := cr.Clone()
	out.Seam = nil
	out.Segment[0][i] = eps
	out.Junction[0][(i+len(segs)-1)%len(segs)] = proofbound.AbsSumUpper(out.Junction[0][(i+len(segs)-1)%len(segs)], d0)
	out.Junction[0][i] = proofbound.AbsSumUpper(out.Junction[0][i+1], dn)
	out.Segment[0] = slices.Delete(out.Segment[0], i+1, i+2)
	out.Junction[0] = slices.Delete(out.Junction[0], i+1, i+2)
	newSegs := slices.Clone(segs)
	newSegs[i] = merged
	pp.Profile.Outer.Segments = slices.Delete(newSegs, i+1, i+2)
	out.Profile = pp.Profile
	if !seamTemporaryCR1(a, b, arc, wa, wb, cr, out, i, r) {
		return pp, cr, false, nil
	}
	h := out.HMax()
	if proofbound.IsNonFinite(h) {
		return pp, cr, false, nil
	}
	out.SectionDelta = math.Max(cr.SectionDelta, math.Max(out.Max(), h))
	pp.SectionDelta = out.SectionDelta
	return pp, out, true, nil
}

// seamTemporaryCR1 proves that the merged arc and the source-circle arc use
// the same directed interval, with the two actual end slides below alpha.
func seamTemporaryCR1(a, b sectionrecord.CircleSeg, merged sectionrecord.ArcSeg,
	wa, wb survey2d.SegmentWalk, old, out prismrecord.CarrierRecord, i int, radius float64) bool {
	if i < 0 || len(old.Junction) != 1 || len(out.Junction) != 1 || len(out.Segment) != 1 ||
		i >= len(out.Segment[0]) || i+1 >= len(old.Junction[0]) || len(out.Junction[0]) == 0 || !(radius > 0) {
		return false
	}
	forward := a.TEnd == 1 && b.TStart == 0
	if !forward && !(a.TEnd == 0 && b.TStart == 1) {
		return false
	}
	ar, aok := proofbound.RatOf(a.TStart)
	br, bok := proofbound.RatOf(b.TEnd)
	if !aok || !bok {
		return false
	}
	if forward {
		br.Add(br, big.NewRat(1, 1))
	} else {
		ar.Sub(big.NewRat(1, 1), ar)
		br.Sub(big.NewRat(2, 1), br)
	}
	tp := proofbound.TwoPiInterval()
	turn := ivl{tp.Lo, tp.Hi}
	start, end := turn.mul(ivPoint(ar)), turn.mul(ivPoint(br))
	n := len(old.Junction[0])
	angleAllowance := func(j, read float64) float64 {
		x := proofbound.AbsSumUpper(j, read)
		if !(x >= 0 && x < radius) {
			return math.Inf(1)
		}
		return proofbound.DivUpper(proofbound.ProductUpper(2, x), math.Nextafter(radius-x, math.Inf(-1)))
	}
	beta0 := angleAllowance(old.Junction[0][(i+n-1)%n], proofbound.WalkEndBoundAllow(boundarywalk.DenotedStartBound(a, wa)))
	beta1 := angleAllowance(old.Junction[0][i+1], proofbound.WalkEndBoundAllow(boundarywalk.DenotedEndBound(b, wb)))
	b0, ok0 := proofbound.RatOf(beta0)
	b1, ok1 := proofbound.RatOf(beta1)
	if !ok0 || !ok1 || new(big.Rat).Add(start.hi, b0).Cmp(turn.lo) >= 0 ||
		new(big.Rat).Sub(end.lo, b1).Cmp(turn.hi) <= 0 {
		return false
	}
	rec, ok := seamArcOf(merged, nil)
	if !ok || rec.reverse == forward {
		return false
	}
	rq, ok := proofbound.RatOf(radius)
	if !ok {
		return false
	}
	den, ok := seamArcOf(merged, new(big.Rat).Mul(rq, rq))
	if !ok {
		return false
	}
	s, oks := seamPointOf(sectionrecord.Point2{U: wa.StartU, V: wa.StartV})
	e, oke := seamPointOf(sectionrecord.Point2{U: wb.EndU, V: wb.EndV})
	if !oks || !oke {
		return false
	}
	if forward {
		den.start, den.end = s, e
	} else {
		den.start, den.end = e, s
	}
	m := len(out.Junction[0])
	delta := math.Max(out.Junction[0][(i+m-1)%m], out.Junction[0][i])
	return seamArcCR1(rec, den, out.Segment[0][i], delta, beta0, beta1)
}

// seamEndMove bounds the distance between the exact read ends of two walks,
// including an ArcSeg.End's radial residual, even when its held pin is exact.
func seamEndMove(a sectionrecord.CurveSegment, aw survey2d.SegmentWalk,
	b sectionrecord.CurveSegment, bw survey2d.SegmentWalk, start bool) float64 {
	au, av, bu, bv := aw.EndU, aw.EndV, bw.EndU, bw.EndV
	ab, bb := boundarywalk.DenotedEndBound(a, aw), boundarywalk.DenotedEndBound(b, bw)
	if start {
		au, av, bu, bv = aw.StartU, aw.StartV, bw.StartU, bw.StartV
		ab, bb = boundarywalk.DenotedStartBound(a, aw), boundarywalk.DenotedStartBound(b, bw)
	}
	ax, ay, oka := ratOf2(au, av)
	bx, by, okb := ratOf2(bu, bv)
	if !oka || !okb {
		return math.Inf(1)
	}
	return proofbound.AbsSumUpper(pointDistUp(ax, ay, bx, by),
		proofbound.WalkEndBoundAllow(ab), proofbound.WalkEndBoundAllow(bb))
}

// seamFootAngle is an interval for the direction from the source centre to a
// float foot, in the circle's directed, unwrapped coordinate.
func seamFootAngle(p, center sectionrecord.Point2, forward bool, start ivl) (ivl, bool) {
	px, py, ok1 := ratOf2(p.U, p.V)
	cx, cy, ok2 := ratOf2(center.U, center.V)
	if !ok1 || !ok2 {
		return ivl{}, false
	}
	x, y := new(big.Rat).Sub(px, cx), new(big.Rat).Sub(py, cy)
	if y.Sign() == 0 {
		return ivl{}, false
	}
	a := proofbound.Atan2Interval(y, x, false)
	angle := ivl{a.Lo, a.Hi}
	tp := proofbound.TwoPiInterval()
	turn := ivl{tp.Lo, tp.Hi}
	if y.Sign() < 0 {
		angle = angle.add(turn)
	}
	if !forward {
		angle = turn.sub(angle)
	}
	if angle.hi.Cmp(start.lo) < 0 {
		angle = angle.add(turn)
	} else if angle.lo.Cmp(start.hi) <= 0 {
		return ivl{}, false
	}
	return angle, true
}

// checkSeamSetbacks proves directed foot order and the combined S6 margin on
// the original exact circle, including the position-to-arc transport charge.
func checkSeamSetbacks(source *prismrecord.CircleSeam, original prismrecord.Payload, old prismrecord.CarrierRecord,
	loops []survey2d.CornerLoop, blends []map[int]*offset2d.Blend, corners []map[int]*cbCorner) bool {
	i := source.First
	segs := original.Profile.Outer.Segments
	a, oka := segs[i].(sectionrecord.CircleSeg)
	b, okb := segs[i+1].(sectionrecord.CircleSeg)
	if !oka || !okb || len(loops) != 1 {
		return false
	}
	startBlend, endBlend := blends[0][i], blends[0][i+1]
	startCorner, endCorner := corners[0][i], corners[0][i+1]
	if startBlend == nil || endBlend == nil || startCorner == nil || endCorner == nil {
		return false
	}
	r, err := source.Source.Radius.In(units.Millimeter)
	rr, ok := proofbound.RatOf(r)
	if err != nil || !ok || !(r > 0) {
		return false
	}
	forward := a.TEnd == 1 && b.TStart == 0
	ar, aok := proofbound.RatOf(a.TStart)
	br, bok := proofbound.RatOf(b.TEnd)
	if !aok || !bok {
		return false
	}
	if !forward {
		ar.Sub(big.NewRat(1, 1), ar)
		br.Sub(big.NewRat(2, 1), br)
	} else {
		br.Add(big.NewRat(1, 1), br)
	}
	tp := proofbound.TwoPiInterval()
	turn := ivl{tp.Lo, tp.Hi}
	A, B := turn.mul(ivPoint(ar)), turn.mul(ivPoint(br))
	F, okf := seamFootAngle(startBlend.FB, source.Source.Center, forward, A)
	G, okg := seamFootAngle(endBlend.FA, source.Source.Center, forward, A)
	if !okf || !okg {
		return false
	}
	n := len(segs)
	wa, ea := boundarywalk.WalkOf(a, nil)
	wb, eb := boundarywalk.WalkOf(b, nil)
	if ea != nil || eb != nil {
		return false
	}
	x := math.Max(proofbound.AbsSumUpper(old.Junction[0][(i+n-1)%n], proofbound.WalkEndBoundAllow(wa.StartBound)),
		proofbound.AbsSumUpper(old.Junction[0][i+1], proofbound.WalkEndBoundAllow(wb.EndBound)))
	x = math.Max(x, proofbound.AbsSumUpper(old.Junction[0][i], proofbound.WalkEndBoundAllow(wa.EndBound), proofbound.WalkEndBoundAllow(wb.StartBound)))
	if !(x >= 0 && x < r) {
		return false
	}
	beta := proofbound.DivUpper(proofbound.ProductUpper(2, x), math.Nextafter(r-x, math.Inf(-1)))
	betar, ok := proofbound.RatOf(beta)
	if !ok {
		return false
	}
	if new(big.Rat).Add(A.hi, betar).Cmp(F.lo) >= 0 || new(big.Rat).Add(G.hi, betar).Cmp(B.lo) >= 0 ||
		new(big.Rat).Add(F.hi, new(big.Rat).Mul(big.NewRat(2, 1), betar)).Cmp(G.lo) >= 0 {
		return false
	}
	if G.hi.Cmp(turn.lo) >= 0 && F.lo.Cmp(turn.hi) <= 0 {
		return false
	}
	Llo := proofbound.RatFloatDown(new(big.Rat).Mul(rr, new(big.Rat).Sub(B.lo, A.hi)))
	c0 := proofbound.RatFloatUp(new(big.Rat).Mul(rr, new(big.Rat).Sub(F.hi, A.lo)))
	c1 := proofbound.RatFloatUp(new(big.Rat).Mul(rr, new(big.Rat).Sub(B.hi, G.lo)))
	allow := func(c *cbCorner) float64 {
		return math.Max(x, math.Max(proofbound.AbsSumUpper(c.deltaJ, c.aJ), math.Max(c.dfA, c.dfB)))
	}
	transport := func(x float64) float64 {
		if !(x < r) {
			return math.Inf(1)
		}
		return proofbound.DivUpper(proofbound.ProductUpper(r, x), math.Nextafter(r-x, math.Inf(-1)))
	}
	t0, t1 := transport(allow(startCorner)), transport(allow(endCorner))
	widened := proofbound.AbsSumUpper(c0, t0, t0, c1, t1, t1)
	tol := proofbound.ProductUpper(sectionaudit.Tolerance, math.Max(1, Llo))
	return Llo > 0 && widened < math.Nextafter(Llo-tol, math.Inf(-1))
}

// seamReconstruction demands that Sketch reproduce the bounded section.
func seamReconstruction(ctx context.Context, profile momentinput.Profile, pp prismrecord.Payload) error {
	_, _, err := momentinput.ReconstructProfileOnFrame(ctx, profile, pp.Frame)
	return err
}
