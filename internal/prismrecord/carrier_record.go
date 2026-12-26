package prismrecord

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// CarrierRecord is a displaced section's per-segment and per-junction proof
// (agent-docs/prism-boolean-design.md Part K §3). Segment[l][j] is ε, the
// displacement of segment j of loop l's carrier: the line through its
// recorded Start and End, or the circle its recorded centre and radius state
// (an ArcSeg's radius is |Start − Center|). Junction[l][j] is δ, the
// displacement of the exact point where segment j of loop l ends and segment
// j+1 starts. Loop 0 is the outer loop and loop i+1 is hole i.
//
// A valid record proves that the section the payload denotes has the
// recorded section's loops and segments in order, of the same kinds and walk
// senses (CR1), on carriers within ε (CR2), with every junction within δ
// (CR3), and every entry at most SectionDelta (CR4).
//
// SectionDelta and Profile are the payload's own when the record was made. A
// copy that changes either leaves the record stale, and Payload.CarrierRecord
// then answers false: a stale record withholds a claim and never states one.
type CarrierRecord struct {
	SectionDelta float64
	Profile      momentinput.Profile
	Segment      [][]float64
	Junction     [][]float64
	// Seam is minted only by the exact-operand pair Union producer.
	Seam *CircleSeam

	// owner is the one body the record was minted for (BuildWithRecord). A
	// copy of the payload in another body, or a payload copied out of its body,
	// names another owner or none and claims nothing (§3.4).
	owner *topo.Body
}

// CircleSeam binds a periodic continuation claim to one outer-loop junction.
// First is the index of the fragment ending at the seam; Source names the
// exact whole source circle. The bound record owns the profile and claim.
type CircleSeam struct {
	First  int
	Source sectionrecord.CircleSeg
}

// CarrierRecord returns the payload's carrier record when it is valid. A
// payload with no section displacement denotes its own record and answers a
// record of zeros. A displaced payload answers its record only when the
// record's SectionDelta is bit-identical to the payload's, its profile equals
// the payload's loop for loop, and its entries match the profile's shape and
// are finite, non-negative and at most SectionDelta.
func (pp Payload) CarrierRecord(budget *proofbound.WorkBudget) (CarrierRecord, bool, error) {
	if pp.tube != nil {
		return CarrierRecord{}, false, nil
	}
	if pp.SectionDelta == 0 {
		return ZeroCarrierRecord(pp.Profile), true, nil
	}
	cr := pp.Carriers
	if cr == nil || math.Float64bits(cr.SectionDelta) != math.Float64bits(pp.SectionDelta) {
		return CarrierRecord{}, false, nil
	}
	if !cr.wellFormed(pp.SectionDelta) {
		return CarrierRecord{}, false, nil
	}
	// CR4: every loop's Lemma H bound is finite and at most SectionDelta.
	for l := range cr.Segment {
		if h := cr.LoopH(l); !(h <= pp.SectionDelta) {
			return CarrierRecord{}, false, nil
		}
	}
	same, err := momentinput.ExactProfileEqual(budget, cr.Profile, pp.Profile)
	if err != nil || !same {
		return CarrierRecord{}, false, err
	}
	return *cr, true, nil
}

// ZeroCarrierRecord is the record of a section that denotes itself: every
// entry zero.
func ZeroCarrierRecord(profile momentinput.Profile) CarrierRecord {
	loops := carrierLoops(profile)
	cr := CarrierRecord{Profile: cloneProfile(profile), Segment: make([][]float64, len(loops)), Junction: make([][]float64, len(loops))}
	for l, loop := range loops {
		cr.Segment[l] = make([]float64, len(loop.Segments))
		cr.Junction[l] = make([]float64, len(loop.Segments))
	}
	return cr
}

// UniformCarrierRecord is a record whose every entry is delta, for a section
// whose every carrier datum and junction moved by at most delta.
func UniformCarrierRecord(profile momentinput.Profile, delta float64) CarrierRecord {
	cr := ZeroCarrierRecord(profile)
	cr.SectionDelta = delta
	for l := range cr.Segment {
		for j := range cr.Segment[l] {
			cr.Segment[l][j] = delta
			cr.Junction[l][j] = delta
		}
	}
	return cr
}

// Max is the largest entry of the record, zero for an empty one.
func (cr CarrierRecord) Max() float64 {
	worst := 0.0
	for l := range cr.Segment {
		worst = math.Max(worst, cr.LoopMax(l))
	}
	return worst
}

// LoopMax is the largest entry of loop l.
func (cr CarrierRecord) LoopMax(l int) float64 {
	worst := 0.0
	if l < 0 || l >= len(cr.Segment) {
		return worst
	}
	for j := range cr.Segment[l] {
		worst = math.Max(worst, math.Max(cr.Segment[l][j], cr.Junction[l][j]))
	}
	return worst
}

// ExactLoop reports whether every entry of loop l is zero: the denoted
// section holds that loop of the recorded section unchanged, point for point.
func (cr CarrierRecord) ExactLoop(l int) bool {
	if l < 0 || l >= len(cr.Segment) {
		return false
	}
	return cr.LoopMax(l) == 0
}

// ExactWalls reports whether every carrier of the section is exact, so that
// only the junctions between walls moved.
func (cr CarrierRecord) ExactWalls() bool {
	for _, loop := range cr.Segment {
		for _, d := range loop {
			if d != 0 {
				return false
			}
		}
	}
	return true
}

// wellFormed reports whether the record's entries match its profile's shape
// and are finite, non-negative and at most delta.
func (cr CarrierRecord) wellFormed(delta float64) bool {
	loops := carrierLoops(cr.Profile)
	if len(cr.Segment) != len(loops) || len(cr.Junction) != len(loops) {
		return false
	}
	for l, loop := range loops {
		if len(cr.Segment[l]) != len(loop.Segments) || len(cr.Junction[l]) != len(loop.Segments) {
			return false
		}
		for j := range loop.Segments {
			for _, v := range []float64{cr.Segment[l][j], cr.Junction[l][j]} {
				if proofbound.IsNonFinite(v) || v < 0 || v > delta {
					return false
				}
			}
		}
	}
	if cr.Seam != nil {
		i := cr.Seam.First
		if delta == 0 || len(loops) != 1 || i < 0 || i+1 >= len(loops[0].Segments) {
			return false
		}
		a, oka := loops[0].Segments[i].(sectionrecord.CircleSeg)
		b, okb := loops[0].Segments[i+1].(sectionrecord.CircleSeg)
		s := cr.Seam.Source
		if !oka || !okb || a.Center != s.Center || b.Center != s.Center ||
			a.Radius != s.Radius || b.Radius != s.Radius || a.CCW != s.CCW || b.CCW != s.CCW ||
			cr.Segment[0][i] != 0 || cr.Segment[0][i+1] != 0 ||
			!((s.TStart == 0 && s.TEnd == 1) || (s.TStart == 1 && s.TEnd == 0)) {
			return false
		}
		forward := a.CCW && a.TEnd == 1 && b.TStart == 0 && a.TStart > 0 && a.TStart < 1 && b.TEnd > 0 && b.TEnd < a.TStart
		backward := !a.CCW && a.TEnd == 0 && b.TStart == 1 && a.TStart > 0 && a.TStart < 1 && b.TEnd > a.TStart && b.TEnd < 1
		if !forward && !backward {
			return false
		}
	}
	return true
}

// cloneProfile is a deep copy of a profile, so a record shares no segment
// slice with the payload that carries it (§3.1).
func cloneProfile(p momentinput.Profile) momentinput.Profile {
	out := momentinput.Profile{Outer: sectionrecord.CloneLoopRecord(p.Outer)}
	if p.Holes != nil {
		out.Holes = make([]sectionrecord.LoopRecord, 0, len(p.Holes)) // nil-ness is part of the profile's identity
	}
	for _, h := range p.Holes {
		out.Holes = append(out.Holes, sectionrecord.CloneLoopRecord(h))
	}
	return out
}

func carrierLoops(p momentinput.Profile) []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{p.Outer}, p.Holes...)
}

// Minted reports whether the record is freshly made by a producer and bound
// to no body yet. A record bound to a body that reaches another payload was
// passed through.
func (cr CarrierRecord) Minted() bool { return cr.owner == nil }

// BuildWithRecord is Build for a producer of §5: the new body carries a deep
// copy of rec bound to that body. Build itself always clears the record.
func BuildWithRecord(ctx context.Context, env topo.Env, pp Payload, rec CarrierRecord) (*topo.Body, error) {
	body, err := Build(ctx, env, pp, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	built, ok := body.Payload.(Payload)
	if !ok {
		return body, nil
	}
	bound := rec.Clone()
	bound.owner = body
	built.Carriers = &bound
	body.Payload = built
	built.noteEntries(body)
	return body, nil
}

// AttachBlendRecord binds a freshly made BlendCarriers record to the body built
// from its payload, as BuildWithRecord binds Carriers. A record already bound to
// another body was passed through and is left off.
func AttachBlendRecord(body *topo.Body, rec *CarrierRecord) {
	built, ok := body.Payload.(Payload)
	if !ok || rec == nil || !rec.Minted() {
		return
	}
	bound := rec.Clone()
	bound.owner = body
	built.BlendCarriers = &bound
	body.Payload = built
}

// heldRecords answers the two records of pp that the body they are bound to
// still holds. A record that was passed through to another payload is left out.
func (pp Payload) heldRecords() (carriers, blend *CarrierRecord) {
	holder := func(rec *CarrierRecord) (Payload, bool) {
		if rec == nil || rec.owner == nil {
			return Payload{}, false
		}
		held, ok := rec.owner.Payload.(Payload)
		return held, ok
	}
	if held, ok := holder(pp.Carriers); ok && held.Carriers == pp.Carriers {
		carriers = pp.Carriers
	}
	if held, ok := holder(pp.BlendCarriers); ok && held.BlendCarriers == pp.BlendCarriers {
		blend = pp.BlendCarriers
	}
	return carriers, blend
}

// bindRecords binds copies of the held records of a payload to the body built
// from that same section, which Build left without any.
func bindRecords(body *topo.Body, carriers, blend *CarrierRecord) {
	built, ok := body.Payload.(Payload)
	if !ok || carriers == nil && blend == nil {
		return
	}
	bind := func(rec *CarrierRecord) *CarrierRecord {
		if rec == nil {
			return nil
		}
		bound := rec.Clone()
		bound.owner = body
		return &bound
	}
	built.Carriers, built.BlendCarriers = bind(carriers), bind(blend)
	body.Payload = built
	if carriers != nil {
		built.noteEntries(body)
	}
}

// BlendView is body's payload as Fillet and Chamfer read it: where the body
// holds only a BlendCarriers record, that record is its carrier record and the
// section displacement is the record's. Any other payload answers itself.
func BlendView(body *topo.Body) (Payload, bool) {
	pp, ok := body.Payload.(Payload)
	if !ok || pp.Carriers != nil || pp.BlendCarriers == nil || pp.BlendCarriers.owner != body || pp.tube != nil {
		return pp, false
	}
	pp.Carriers, pp.BlendCarriers = pp.BlendCarriers, nil
	pp.SectionDelta = pp.Carriers.SectionDelta
	return pp, true
}

// OwnedPayload is body's payload with a record it does not own removed: a
// record bound to another body (a payload copied between bodies) claims
// nothing. Every reader of a record starts from it or CarrierRecordOf.
func OwnedPayload(body *topo.Body) topo.Payload {
	pp, ok := body.Payload.(Payload)
	if !ok {
		return body.Payload
	}
	if pp.Carriers != nil && pp.Carriers.owner != body {
		pp.Carriers = nil
	}
	return pp
}

// CarrierRecordOf is the body's carrier record when it is valid and owned by
// the body (§3.4): a payload with no displacement answers a record of zeros.
func CarrierRecordOf(budget *proofbound.WorkBudget, body *topo.Body) (CarrierRecord, bool, error) {
	pp, ok := OwnedPayload(body).(Payload)
	if !ok {
		return CarrierRecord{}, false, nil
	}
	return pp.CarrierRecord(budget)
}

// BlendCarrierRecordOf gives the lateral blend evaluator the measured
// line and junction errors of an inward rectangle, after checking the
// current payload against the eight ordered corners of its inset proof.
// Other receivers keep their ordinary carrier admission.
func BlendCarrierRecordOf(budget *proofbound.WorkBudget, body *topo.Body) (CarrierRecord, bool, error) {
	pp, ok := body.Payload.(Payload)
	if view, only := BlendView(body); only {
		return view.CarrierRecord(budget)
	}
	if !ok || pp.tube == nil {
		return CarrierRecordOf(budget, body)
	}
	if pp.tubeOwner != body {
		return CarrierRecord{}, false, nil
	}
	inset, err := pp.InsetSection(budget)
	if err != nil || inset == nil {
		return CarrierRecord{}, false, err
	}
	if err := budget.Err(); err != nil {
		return CarrierRecord{}, false, err
	}
	if err := budget.SpendWork(8); err != nil {
		return CarrierRecord{}, false, err
	}
	key := inset.record.key
	corners := inset.record.corners
	cr := ZeroCarrierRecord(pp.Profile)
	for i, p := range key.inner {
		j := (i + 1) % 4
		q := key.inner[j]
		// Inset reversal fixes corner zero. Each held line must
		// advance along the corresponding exact rectangle edge.
		// CR2 bounds the two endpoints separately, so rounding
		// may tilt the line. CR3 uses its ending corner.
		a, b := key.outer[(4-i)%4], key.outer[(4-j)%4]
		if a.U < b.U && !(p.U < q.U) || a.U > b.U && !(p.U > q.U) ||
			a.V < b.V && !(p.V < q.V) || a.V > b.V && !(p.V > q.V) {
			return CarrierRecord{}, false, nil
		}
		cr.Segment[1][i] = max(corners[i], corners[j])
		cr.Junction[1][i] = corners[j]
	}
	cr.SectionDelta = max(cr.Max(), cr.HMax())
	if proofbound.IsNonFinite(cr.SectionDelta) || cr.SectionDelta <= 0 {
		return CarrierRecord{}, false, nil
	}
	return cr, true, nil
}
