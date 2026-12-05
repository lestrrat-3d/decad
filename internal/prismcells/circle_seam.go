package prismcells

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// certifyCircleSeam retains the exact pair Union's same-entity periodic
// continuation, under the restrictions of prism-boolean Part K §7.2a.
func certifyCircleSeam(budget *proofbound.WorkBudget, chain []sketch.BoundaryEdge,
	merged, pa, pb momentinput.Profile, tags map[sketch.Entity]Origin,
	cr *prismrecord.CarrierRecord) (*prismrecord.CircleSeam, error) {
	if cr.SectionDelta == 0 || len(merged.Holes) != 0 || len(pa.Holes) != 0 || len(pb.Holes) != 0 ||
		!TaggedSegments(tags, len(pa.Outer.Segments), len(pb.Outer.Segments)) {
		return nil, nil //nolint:nilnil // No certificate is an ordinary route miss.
	}
	segs := merged.Outer.Segments
	if len(chain) != len(segs) || len(cr.Segment) != 1 || len(cr.Segment[0]) != len(segs) {
		return nil, nil //nolint:nilnil // A malformed chain cannot mint a certificate.
	}
	// The initial route does not remap a seam across the loop's array end.
	// Decline it even when another certified pair is present in the loop.
	if len(segs) > 1 && chain[len(chain)-1].Entity == chain[0].Entity {
		a, oka := segs[len(segs)-1].(sectionrecord.CircleSeg)
		b, okb := segs[0].(sectionrecord.CircleSeg)
		if oka && okb && ((a.TEnd == 1 && b.TStart == 0) || (a.TEnd == 0 && b.TStart == 1)) {
			return nil, nil //nolint:nilnil // A wrapped seam is outside this route.
		}
	}
	var found *prismrecord.CircleSeam
	for i := 0; i+1 < len(segs); i++ {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		a, oka := segs[i].(sectionrecord.CircleSeg)
		b, okb := segs[i+1].(sectionrecord.CircleSeg)
		if !oka || !okb || chain[i].Entity != chain[i+1].Entity ||
			!chain[i].Partial || !chain[i+1].Partial || !chain[i].TExact || !chain[i+1].TExact ||
			a.Center != b.Center || a.Radius != b.Radius || a.CCW != b.CCW ||
			cr.Segment[0][i] != 0 || cr.Segment[0][i+1] != 0 {
			continue
		}
		forward := a.TEnd == 1 && b.TStart == 0 && a.TStart > 0 && a.TStart < 1 && b.TEnd > 0 && b.TEnd < a.TStart
		backward := a.TEnd == 0 && b.TStart == 1 && a.TStart > 0 && a.TStart < 1 && b.TEnd > a.TStart && b.TEnd < 1
		if !forward && !backward {
			continue
		}
		o, ok := tags[chain[i].Entity]
		if !ok || o.Region != 0 || o.Hole != -1 {
			continue
		}
		p := pa
		if o.IsB {
			p = pb
		}
		if o.Segment < 0 || o.Segment >= len(p.Outer.Segments) {
			continue
		}
		src, ok := p.Outer.Segments[o.Segment].(sectionrecord.CircleSeg)
		if !ok || src.Center != a.Center || src.Radius != a.Radius || src.CCW != a.CCW ||
			!((src.TStart == 0 && src.TEnd == 1) || (src.TStart == 1 && src.TEnd == 0)) {
			continue
		}
		r, err := src.Radius.In(units.Millimeter)
		if err != nil || !(r > 0) {
			continue
		}
		cu, ok1 := proofbound.RatOf(src.Center.U)
		cv, ok2 := proofbound.RatOf(src.Center.V)
		rr, ok3 := proofbound.RatOf(r)
		if !ok1 || !ok2 || !ok3 {
			continue
		}
		seam := [2]*big.Rat{new(big.Rat).Add(cu, rr), cv}
		separated, err := seamCarrierClear(budget, chain[i].Entity, tags, pa, pb, seam)
		if err != nil {
			return nil, err
		}
		if !separated {
			continue
		}
		wa, errA := boundarywalk.WalkOf(a, nil)
		wb, errB := boundarywalk.WalkOf(b, nil)
		if errA != nil || errB != nil {
			continue
		}
		da, errA := CutDelta(chain[i], a)
		db, errB := CutDelta(chain[i+1], b)
		if errA != nil || errB != nil {
			continue
		}
		if !seamCutClear(seam, wa.StartU, wa.StartV, proofbound.AbsSumUpper(da, proofbound.WalkEndBoundAllow(wa.StartBound))) ||
			!seamCutClear(seam, wb.EndU, wb.EndV, proofbound.AbsSumUpper(db, proofbound.WalkEndBoundAllow(wb.EndBound))) {
			continue
		}
		if found != nil {
			return nil, nil //nolint:nilnil // Multiple seams cannot mint this claim.
		}
		found = &prismrecord.CircleSeam{First: i, Source: src}
	}
	return found, nil
}

func seamCutClear(seam [2]*big.Rat, u, v, allowance float64) bool {
	uq, ok1 := proofbound.RatOf(u)
	vq, ok2 := proofbound.RatOf(v)
	if !ok1 || !ok2 {
		return false
	}
	du := new(big.Rat).Sub(uq, seam[0])
	dv := new(big.Rat).Sub(vq, seam[1])
	d2 := new(big.Rat).Add(new(big.Rat).Mul(du, du), new(big.Rat).Mul(dv, dv))
	return proofbound.RatSqrtDown(d2) > allowance
}

// seamCarrierClear rejects any other entity whose infinite carrier contains
// the seam. Entity tags are from the same scene as the resolved chain.
func seamCarrierClear(budget *proofbound.WorkBudget, source sketch.Entity, tags map[sketch.Entity]Origin,
	pa, pb momentinput.Profile, seam [2]*big.Rat) (bool, error) {
	for entity, o := range tags {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if entity == source {
			continue
		}
		p := pa
		if o.IsB {
			p = pb
		}
		if o.Region != 0 || o.Hole != -1 || o.Segment < 0 || o.Segment >= len(p.Outer.Segments) {
			return false, nil
		}
		if !seamOffCarrier(seam, p.Outer.Segments[o.Segment]) {
			return false, nil
		}
	}
	return true, nil
}

func seamOffCarrier(p [2]*big.Rat, seg sectionrecord.CurveSegment) bool {
	var center sectionrecord.Point2
	var radius2 *big.Rat
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		ax, ok1 := proofbound.RatOf(s.Start.U)
		ay, ok2 := proofbound.RatOf(s.Start.V)
		bx, ok3 := proofbound.RatOf(s.End.U)
		by, ok4 := proofbound.RatOf(s.End.V)
		if !ok1 || !ok2 || !ok3 || !ok4 {
			return false
		}
		dx, dy := new(big.Rat).Sub(bx, ax), new(big.Rat).Sub(by, ay)
		px, py := new(big.Rat).Sub(p[0], ax), new(big.Rat).Sub(p[1], ay)
		return new(big.Rat).Sub(new(big.Rat).Mul(dx, py), new(big.Rat).Mul(dy, px)).Sign() != 0
	case sectionrecord.CircleSeg:
		center = s.Center
		r, err := s.Radius.In(units.Millimeter)
		if err != nil {
			return false
		}
		rq, ok := proofbound.RatOf(r)
		if !ok {
			return false
		}
		radius2 = new(big.Rat).Mul(rq, rq)
	case sectionrecord.ArcSeg:
		center = s.Center
		cx, ok1 := proofbound.RatOf(s.Center.U)
		cy, ok2 := proofbound.RatOf(s.Center.V)
		sx, ok3 := proofbound.RatOf(s.Start.U)
		sy, ok4 := proofbound.RatOf(s.Start.V)
		if !ok1 || !ok2 || !ok3 || !ok4 {
			return false
		}
		dx, dy := new(big.Rat).Sub(sx, cx), new(big.Rat).Sub(sy, cy)
		radius2 = new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy))
	default:
		return false
	}
	cx, ok1 := proofbound.RatOf(center.U)
	cy, ok2 := proofbound.RatOf(center.V)
	if !ok1 || !ok2 {
		return false
	}
	dx, dy := new(big.Rat).Sub(p[0], cx), new(big.Rat).Sub(p[1], cy)
	d2 := new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy))
	return d2.Cmp(radius2) != 0
}
