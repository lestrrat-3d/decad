package prismboolean

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// chargeRadius is out with its section displaced by radius, how far the circles of a turned tool may lie from the ones
// its placement denotes (agent-docs/prism-boolean-design.md §3.1 "A tool turned about its sweep"). The routes decide on
// the recorded circles, and the charge states where the section lies. A prism that had no displacement also takes a
// carrier record, so Fillet and Chamfer read it. ok is false where that record's clearance is not proven.
func chargeRadius(budget *proofbound.WorkBudget, out topo.Payload, radius float64) (topo.Payload, bool, error) {
	if radius == 0 {
		return out, true, nil
	}
	switch p := out.(type) {
	case prismrecord.Payload:
		exact := p.SectionDelta == 0
		p.SectionDelta = proofbound.AbsSumUpper(p.SectionDelta, radius)
		if !exact {
			return p, true, nil
		}
		cr, ok, err := circleCarriers(budget, p.Profile, p.SectionDelta)
		if err != nil || !ok {
			return nil, false, err
		}
		p.Carriers = &cr
		return p, true, nil
	case stackedrecord.Payload:
		p.SectionDelta = proofbound.AbsSumUpper(p.SectionDelta, radius)
		return p, true, nil
	case breprecord.Payload:
		p.Faces = slices.Clone(p.Faces)
		for i := range p.Faces {
			p.Faces[i].Delta = proofbound.AbsSumUpper(p.Faces[i].Delta, radius)
		}
		return p, true, nil
	}
	return nil, false, nil
}

// ChargeBrepRadius is chargeRadius for a BRep record that a route outside this package built from a stated tool.
func ChargeBrepRadius(ctx context.Context, out breprecord.Payload, radius float64) (breprecord.Payload, bool, error) {
	charged, ok, err := chargeRadius(proofbound.NewWorkBudget(ctx), out, radius)
	if err != nil || !ok {
		return out, false, err
	}
	record, ok := charged.(breprecord.Payload)
	return record, ok, nil
}

// circleCarriers is the carrier record of a section whose whole circles each lie within delta of the ones they denote,
// and whose other segments are exact. Each circle must keep clear of every other loop by more than twice delta, so the
// denoted section has the recorded structure; ok is false otherwise.
func circleCarriers(budget *proofbound.WorkBudget, profile momentinput.Profile, delta float64) (prismrecord.CarrierRecord, bool, error) {
	loops := append([]momentinput.LoopRecord{profile.Outer}, profile.Holes...)
	cr := prismrecord.ZeroCarrierRecord(profile)
	cr.SectionDelta = delta
	margin := proofbound.AbsSumUpper(delta, delta)
	for i, loop := range loops {
		others := slices.Delete(slices.Clone(loops), i, i+1)
		for s, segment := range loop.Segments {
			circle, ok := segment.(momentinput.CircleSeg)
			if !ok {
				continue
			}
			cr.Segment[i][s] = delta
			if apart, err := circleClearOf(budget, circle, others, margin); err != nil || !apart {
				return prismrecord.CarrierRecord{}, false, err
			}
		}
	}
	return cr, true, nil
}

// circlesClearOf reports whether every circle of region stands farther than margin from every loop of others. A circle a
// turned map restates lies within its charge of the one it denotes, so a route may read the recorded circle only where
// this holds: nearer than that, the two may be one record and two curves (agent-docs/prism-boolean-design.md §3.1 "A tool
// turned about its sweep").
func circlesClearOf(budget *proofbound.WorkBudget, region momentinput.Profile, others []momentinput.LoopRecord,
	margin float64) (bool, error) {
	for _, loop := range append([]momentinput.LoopRecord{region.Outer}, region.Holes...) {
		for _, segment := range loop.Segments {
			circle, ok := segment.(momentinput.CircleSeg)
			if !ok {
				continue
			}
			if apart, err := circleClearOf(budget, circle, others, margin); err != nil || !apart {
				return false, err
			}
		}
	}
	return true, nil
}

// circleClearOf is circlesClearOf for one circle: exactly against a whole circle, and by boxes against any other loop.
func circleClearOf(budget *proofbound.WorkBudget, circle momentinput.CircleSeg, others []momentinput.LoopRecord,
	margin float64) (bool, error) {
	for _, other := range others {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if that, round := wholeCircle(other); round {
			if !circlesClear(circle, that, margin) {
				return false, nil
			}
			continue
		}
		if apart, err := prismcells.CircleClear(budget, circle, other, margin); err != nil || !apart {
			return false, err
		}
	}
	return true, nil
}

// loopsOf is every loop of each region.
func loopsOf(regions ...momentinput.Profile) []momentinput.LoopRecord {
	var out []momentinput.LoopRecord
	for _, region := range regions {
		out = append(append(out, region.Outer), region.Holes...)
	}
	return out
}

// wholeCircle is the circle a loop is, if it is one.
func wholeCircle(loop momentinput.LoopRecord) (momentinput.CircleSeg, bool) {
	if len(loop.Segments) != 1 {
		return momentinput.CircleSeg{}, false
	}
	circle, ok := loop.Segments[0].(momentinput.CircleSeg)
	return circle, ok
}

// circlesClear reports whether two circles stand farther than margin from each other, one inside the other or apart,
// decided exactly.
func circlesClear(a, b momentinput.CircleSeg, margin float64) bool {
	au, av, ar := proof.FloatRat(a.Center.U), proof.FloatRat(a.Center.V), proof.FloatRat(a.Radius.Base())
	bu, bv, br := proof.FloatRat(b.Center.U), proof.FloatRat(b.Center.V), proof.FloatRat(b.Radius.Base())
	m := proof.FloatRat(margin)
	if au == nil || av == nil || ar == nil || bu == nil || bv == nil || br == nil || m == nil {
		return false
	}
	du, dv := new(big.Rat).Sub(au, bu), new(big.Rat).Sub(av, bv)
	square := du.Add(du.Mul(du, du), dv.Mul(dv, dv))
	// Apart: the centres stand farther than both radii and the margin.
	far := new(big.Rat).Add(new(big.Rat).Add(ar, br), m)
	if square.Cmp(far.Mul(far, far)) > 0 {
		return true
	}
	// Nested: the centres stand closer than the radii differ, less the margin.
	near := new(big.Rat).Sub(ar, br)
	near.Sub(near.Abs(near), m)
	return near.Sign() > 0 && square.Cmp(near.Mul(near, near)) < 0
}
