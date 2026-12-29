// Package prismrecord owns the plain data of the evaluator's prism record: the
// recorded section, the plane frame it lifts through, the two sweep levels with
// their proven displacements, the accumulated rigid placement, the blend-role
// descriptors and the walk cache, with the builder that evaluates it over
// topology nodes (Build) and its topo.Payload methods. The root package
// names it prismPayload (agent-docs/evaluator-design.md §5, §8).
package prismrecord

import (
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/momentline"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Payload is the plain record a straight extrude evaluates from: the recorded
// region, the plane frame it lifts through, the signed sweep interval, and the
// accumulated rigid placement. Every measurement and the whole topology derive
// from it, which is what makes Transform exact: Placed re-evaluates the same
// record under the composed motion (agent-docs/evaluator-design.md §8).
//
// A prism-derived modify body (a filleted or chamfered prism, modify §2) also
// carries the blend-role descriptors of its own rewritten section: BlendSegs
// names, per loop, the (loop, segment) indices whose side face is a blend wall,
// and BlendKind is "fillet" or "chamfer". They are part of the re-evaluable
// record so a copy or placement re-mints its own blend roles from its own record
// (the modify §9 role rule) — a plain extrude leaves them empty (no-op).
//
// SurfaceResult is SurfaceResult's own flag (agent-docs/surface-design.md §4):
// true when the build must omit its closing caps and publish a sheet instead
// of a solid. It is part of the re-evaluable record for the same reason the
// blend descriptors are, so Transform and Copy reproduce the
// sheet with no further code — a plain solid extrude leaves it false.
//
// SectionDelta is the proven upper bound on how far any recorded boundary
// coordinate of the section sits from the section this payload's construction
// DENOTES (agent-docs/prism-boolean-design.md §7). It is zero for every payload a
// caller draws directly — a plain extrude, a placement and every modify rewrite
// record their own coordinates, so the record IS the section they denote — and
// the analytic prism boolean is the one construction that sets it, to the
// displacement its coordinate re-expression commits. Being a payload field it
// re-evaluates with the payload, so a placement or copy keeps it, and every
// measurement evalPrism publishes composes it (never Exact while it is nonzero).
//
// Z0Delta and Z1Delta are the AXIAL twin of that displacement, one per end: each
// bounds how far the sweep level recorded beside it sits from the level this
// payload's construction denotes. A level the caller stated is its own denotation
// and carries zero — a Distance in millimetres records the number it was given —
// while a COMPUTED level carries the computation's own proven rounding: a ToFace
// or ThroughAll stop resolves its level by float arithmetic over another body's
// face (stops.go), a magnitude in a non-base unit rounds in its rescale to
// millimetres (extent.MagnitudeInBounded), and a chamfered end pulls its level in by the
// setback (capblend_moments.go). The two displacements are tracked apart and
// neither ever stands in for the other — SectionDelta moves a boundary coordinate
// IN the plane, these move a level ALONG the normal — while a reading both of them
// displace, a side vertex or the box, sums the two into its own bound. Every
// level-derived reading takes these: the sweep
// height and the volume, wall area and centroid built on it, the box, the side
// vertices and the vertical edge lengths. Being payload fields they re-evaluate
// with the payload, so a placement or copy keeps them.
//
// Z0Denoted and Z1Denoted record, where the producer knows it, the exact
// rational each displaced level denotes (an inch Distance records
// extent.ExactConversion of its magnitude). The zero value records nothing,
// and a level with zero displacement denotes its own held float without one.
// DenotedZ0 and DenotedZ1 read them; a copy that rewrites a level or its
// displacement without restating the denotation reads nil there
// (agent-docs/prism-boolean-design.md Part S §2.1).
//
// ExactCarriers lists, for a displaced section, the loops whose carriers are
// exact even so (exact_carriers.go): a Cut whose result keeps the target's own
// undisplaced loops verbatim lists them, so a carrier reader can tell them
// from the displaced loops the tool brought. It refines no coordinate reading,
// which keeps SectionDelta, and a copy that changes SectionDelta or a listed
// loop leaves it stale, which CarrierExact reads as no listing.
//
// Walks holds the plane-local walks and moments of THIS payload's own profile,
// published by the evaluation that built the body and carried through every
// rigid re-evaluation of it (Placed). It is a pure cache: it
// holds nothing the record does not already determine, nothing
// placement-dependent, and every read of it is guarded by
// momentinput.ProfileWalks.reusable, so a payload whose profile differs by one
// float bit resolves afresh. A payload a caller draws directly — a plain
// extrude, a modify rewrite, a boolean result — leaves it nil and resolves as
// before. See agent-docs/evaluator-design.md §8.
type Payload struct {
	Profile       momentinput.Profile
	Frame         r3.Frame
	Z0, Z1        float64
	Z0Delta       float64
	Z1Delta       float64
	Z0Denoted     prismplacement.LevelDenotation
	Z1Denoted     prismplacement.LevelDenotation
	Xform         r3.Transform
	BlendSegs     []map[int]struct{}
	BlendKind     string
	SectionDelta  float64
	ExactCarriers *ExactCarriers
	// Carriers is the section's carrier record (carrier_record.go,
	// agent-docs/prism-boolean-design.md Part K §3): per segment and junction, how far
	// the denoted section's carriers and junctions sit from the recorded ones.
	// Read it through CarrierRecord, which answers false for a stale record.
	Carriers *CarrierRecord
	// BlendCarriers is a carrier record only Fillet and Chamfer read, through
	// BlendView. Its SectionDelta is at least the payload's, so no other reading
	// of the body moves with it.
	BlendCarriers *CarrierRecord
	// Rounded is the float rounding corner blends left in the section (rounding.go). SectionDelta does not hold it.
	Rounded       *Rounding
	Walks         *momentinput.ProfileWalks
	SurfaceResult bool
	// Upstream is the operand roles an analytic Boolean attributed to this
	// result's faces (topo.UpstreamRoles). Build stores the payload without
	// it, so a record derived from this one by copying it carries none; only
	// the Boolean's own attach and Placed set it on a body.
	Upstream  topo.UpstreamRoles
	tube      *tubeVolume
	tubeOwner *topo.Body
	// InsetBlend marks a carrier rewrite whose walls lack a direction
	// certificate. A placement rebuilds them under the same restriction.
	InsetBlend bool
	// StateExactWalls has Build ask StateWallPlane of walls whose corners are all exact too. A composite sweep sets it
	// for the one Build of a run whose corners get their bounds only in the joined mesh. A recorded payload holds false.
	StateExactWalls bool
}

// SurveyClass names the payload class a staged survey diagnostic reports
// (internal/verifypublish): the root type name this payload had before it moved.
func (Payload) SurveyClass() string { return "prismPayload" }

// DenotedZ0 is the exact level Z0 denotes, or nil when no record proves it.
func (pp Payload) DenotedZ0() *big.Rat {
	return prismplacement.DenotedLevel(pp.Z0, pp.Z0Delta, pp.Z0Denoted)
}

// DenotedZ1 is the exact level Z1 denotes, or nil when no record proves it.
func (pp Payload) DenotedZ1() *big.Rat {
	return prismplacement.DenotedLevel(pp.Z1, pp.Z1Delta, pp.Z1Denoted)
}

// DenotedCapLevels is the record a through-all stop reads of the prism's two
// caps: its frame, placement, held levels and the levels they denote, nil
// where no record proves one (extent.ThroughAll).
func (pp Payload) DenotedCapLevels() (r3.Frame, r3.Transform, float64, float64, *big.Rat, *big.Rat) {
	return pp.Frame, pp.Xform, pp.Z0, pp.Z1, pp.DenotedZ0(), pp.DenotedZ1()
}

// The two ordered loops are values. A profile rewrite can mutate a shared slice.
type tubeVolume struct {
	corners   [4]float64
	key       insetKey
	allowance float64
}

type insetKey struct {
	outer, inner [4]sectionrecord.Point2
	frame        r3.Frame
	start, end   float64
	z0, z1       prismplacement.LevelDenotation
}

func (pp Payload) tubeKey() (insetKey, bool) {
	if pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		len(pp.Profile.Holes) != 1 || pp.Carriers != nil || pp.ExactCarriers != nil {
		return insetKey{}, false
	}
	a, ok := wholeCorners(pp.Profile.Outer, true)
	if !ok {
		return insetKey{}, false
	}
	b, ok := wholeCorners(pp.Profile.Holes[0], false)
	return insetKey{a, b, pp.Frame, pp.Z0, pp.Z1, pp.Z0Denoted, pp.Z1Denoted}, ok
}

// Four joined nonzero edges alternating axes close only as a rectangle.
func wholeCorners(loop sectionrecord.LoopRecord, rectangle bool) ([4]sectionrecord.Point2, bool) {
	var p [4]sectionrecord.Point2
	if len(loop.Segments) != 4 {
		return p, false
	}
	for i, seg := range loop.Segments {
		l, ok := seg.(sectionrecord.LineSeg)
		if !ok || l.TStart != 0 || l.TEnd != 1 || l.Start == l.End ||
			proofbound.IsNonFinite(l.Start.U) || proofbound.IsNonFinite(l.Start.V) ||
			rectangle && (l.Start.U == l.End.U) == (l.Start.V == l.End.V) {
			return p, false
		}
		p[i] = l.Start
	}
	for i, seg := range loop.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok || line.End != p[(i+1)%4] ||
			rectangle && (p[i].U == p[(i+1)%4].U) == (p[(i+1)%4].U == p[(i+2)%4].U) {
			return p, false
		}
	}
	return p, true
}

func (k insetKey) nested() bool {
	a, c := k.outer[0], k.outer[2]
	for _, p := range k.inner {
		if !(min(a.U, c.U) < p.U && p.U < max(a.U, c.U) && min(a.V, c.V) < p.V && p.V < max(a.V, c.V)) {
			return false
		}
	}
	separated := func(a, b, c, d float64) bool { return max(a, b) < min(c, d) || max(c, d) < min(a, b) }
	a, b, c, d := k.inner[0], k.inner[1], k.inner[2], k.inner[3]
	return separated(a.U, b.U, c.U, d.U) && separated(b.V, c.V, d.V, a.V) ||
		separated(a.V, b.V, c.V, d.V) && separated(b.U, c.U, d.U, a.U)
}

// RecordInsetVolume records the local area difference after the inward
// offset audit and reversal. Its input thickness is in millimetres.
func (pp *Payload) RecordInsetVolume(budget *proofbound.WorkBudget, t *big.Rat) error {
	pp.tube = nil
	if t == nil || t.Sign() <= 0 {
		return nil
	}
	key, ok := pp.tubeKey()
	if !ok || !key.nested() {
		return nil
	}
	span := func(a, b float64) *big.Rat {
		x := new(big.Rat).Sub(proofarith.FloatRat(a), proofarith.FloatRat(b))
		return x.Abs(x)
	}
	a, c := key.outer[0], key.outer[2]
	w, d := span(a.U, c.U), span(a.V, c.V)
	twice := new(big.Rat).Add(t, t)
	if w.Sub(w, twice).Sign() <= 0 || d.Sub(d, twice).Sign() <= 0 {
		return nil
	}
	area := new(big.Rat)
	for i, a := range key.inner {
		b := key.inner[(i+1)%4]
		line := momentline.Line{Start: momentline.Point(a), End: momentline.Point(b), TEnd: 1}
		area.Add(area, momentline.ExactLineArea(line, momentline.Point{}))
	}
	if area.Sign() >= 0 {
		return nil
	}
	diff := new(big.Rat).Add(w.Mul(w, d), area)
	record := tubeVolume{key: key, allowance: proofbound.RatFloatUp(diff.Abs(diff))}
	if err := budget.Err(); err != nil {
		return err
	}
	if err := budget.SpendWork(8); err != nil {
		return err
	}
	// BuildLoop emits the four miters in source order. Reversing the
	// loop keeps corner zero and walks the other three backwards.
	coordinate := func(from, opposite, held float64) float64 {
		q := proofarith.FloatRat(from)
		if from < opposite {
			q.Add(q, t)
		} else {
			q.Sub(q, t)
		}
		return proofarith.RationalFloatError(q, held)
	}
	for i, p := range key.inner {
		from, opposite := key.outer[(4-i)%4], key.outer[(6-i)%4]
		record.corners[i] = proofbound.AbsSumUpper(coordinate(from.U, opposite.U, p.U), coordinate(from.V, opposite.V, p.V))
	}
	if record.allowance != 0 || record.corners != [4]float64{} {
		pp.tube = &record
	}
	return nil
}

// OwnsInset reports whether the original builder bound this inset to body.
func (pp Payload) OwnsInset(body *topo.Body) bool {
	return pp.tube != nil && body != nil && pp.tubeOwner == body
}

// InsetSection keeps the immutable local correspondence behind a
// rectangular tube. No edge or vertex slice of the source is retained.
type InsetSection struct {
	record *tubeVolume
}

// InsetSection returns a witness only for a matching recorded tube.
func (pp Payload) InsetSection(budget *proofbound.WorkBudget) (*InsetSection, error) {
	if pp.tube == nil {
		return nil, nil //nolint:nilnil // No inset is an expected absence, not an error.
	}
	if err := budget.Err(); err != nil {
		return nil, err
	}
	if err := budget.SpendWork(8); err != nil {
		return nil, err
	}
	if key, ok := pp.tubeKey(); !ok || key != pp.tube.key {
		return nil, nil //nolint:nilnil // A stale witness is an expected absence, not an error.
	}
	return &InsetSection{record: pp.tube}, nil
}

// LocalBound bounds every corner of the cavity in section coordinates.
func (s *InsetSection) LocalBound() float64 {
	c := s.record.corners
	return max(c[0], c[1], c[2], c[3])
}

// Matches checks both ordered rings before the sketch receives this witness.
func (s *InsetSection) Matches(rings [][]sectionrecord.Point2) bool {
	return s != nil && s.record != nil && len(rings) == 2 &&
		slices.Equal(rings[0], s.record.key.outer[:]) && slices.Equal(rings[1], s.record.key.inner[:])
}

// Bind restores the source ring order after the certificate authenticates
// both rings. Sketch can rotate a walk or reverse a whole line. Only the
// original order pairs a cavity vertex with its opposite source corner.
func (s *InsetSection) Bind(pp *Payload, work *freeform.FreeformWork) (bool, error) {
	if pp.Z0Delta != 0 || pp.Z1Delta != 0 || pp.SurfaceResult || pp.Xform != r3.Identity() {
		return false, nil
	}
	if err := work.Step(8); err != nil {
		return false, err
	}
	ring := func(points [4]sectionrecord.Point2) sectionrecord.LoopRecord {
		loop := sectionrecord.LoopRecord{Segments: make([]sectionrecord.CurveSegment, 4)}
		for i, a := range points {
			loop.Segments[i] = sectionrecord.LineSeg{Start: a, End: points[(i+1)%4], TEnd: 1}
		}
		return loop
	}
	record := *s.record
	pp.Profile = momentinput.Profile{Outer: ring(record.key.outer), Holes: []sectionrecord.LoopRecord{ring(record.key.inner)}}
	record.key.frame = pp.Frame
	record.key.start, record.key.end = pp.Z0, pp.Z1
	record.key.z0, record.key.z1 = pp.Z0Denoted, pp.Z1Denoted
	pp.tube = &record
	return true, nil
}

// InsetSampleBound covers all samples on the four straight cavity edges.
// The error along an edge interpolates between its two endpoint errors.
func (pp Payload) InsetSampleBound(budget *proofbound.WorkBudget) (float64, error) {
	inset, err := pp.InsetSection(budget)
	if err != nil || inset == nil {
		return 0, err
	}
	if err := budget.Err(); err != nil {
		return 0, err
	}
	if err := budget.SpendWork(wallPlaneWork); err != nil {
		return 0, err
	}
	return proofbound.ProductUpper(pp.LiftFactor(), inset.LocalBound()), nil
}

// HasInset marks operands whose held cavity can differ from the exact
// inset. An exact-only consumer must decline even at zero SectionDelta.
func HasInset(p topo.Payload) bool {
	pp, ok := p.(Payload)
	return ok && pp.tube != nil
}
