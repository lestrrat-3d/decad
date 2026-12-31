package meshbool

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"
	"sort"

	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

type BooleanExpectedKind int

const (
	BooleanExpectedEmpty BooleanExpectedKind = iota
	// BooleanExpectedContact is a TRUE contact/proximity refusal of the boolean
	// geometry itself: an unclassifiable tangent contact (ErrUnclassifiableContact
	// / MeshBoolean) or an undecidable near-miss (RefuseUndecidableProximity). It
	// maps to the public BooleanUnsupportedContact.
	BooleanExpectedContact
	// BooleanExpectedUnsupported is an in-pipeline reach of the boolean geometry
	// on operands that DID tessellate — a collapsed or welded-away facet
	// (prepBoolMesh / stitchFacets) or a trim amplification that outgrew the pair
	// diameter (RimBound, refused by the root). Like a contact refusal the model is real and the limit
	// is the evaluator's reach, so it too maps to BooleanUnsupportedContact.
	BooleanExpectedUnsupported
	// BooleanExpectedStaging is a capability/staging limit of one operand: a
	// mesh the operand cannot give (a tessellation ErrUnsupported reached
	// before any contact is examined), or a restating operand whose facets
	// where the pair meets hold bounds coarser than the pair tolerance
	// (RefuseCoarseHeldContact, which runs on the contact classification but
	// before any facet is cut). The limit is the operand's held geometry, not
	// the contact's shape, so it is NOT a contact refusal — it passes through
	// the public boundary as a plain ErrUnsupported, never a BooleanError.
	BooleanExpectedStaging
	BooleanExpectedCoarseTessellation
	// BooleanExpectedVolumeProof is BooleanExpectedStaging's sibling for the one
	// staging cause that is NOT a tessellation limit: the operand meshes, but its
	// mesh carries no proof of the volume it and the body it stands for differ by
	// (agent-docs/tessellation-design.md §11), so no boolean may compose it. It maps to
	// the same public error as BooleanExpectedStaging; it exists so Verify can say
	// which of the two happened.
	BooleanExpectedVolumeProof
	// BooleanExpectedUnprovenEmpty is an empty result that nothing proves: the facets left nothing, and the solids may
	// share, or leave, up to BooleanExpectedError.Missed. The public Booleans report it as BooleanUnsupportedContact.
	BooleanExpectedUnprovenEmpty
)

// BooleanExpectedError identifies an ordinary geometric non-result for the
// read-only evaluator. Public booleans still expose the wrapped sentinel;
// Verify recognizes the private type and leaves the pair undecided. Invariant
// failures remain ordinary errors and return from Verify.
type BooleanExpectedError struct {
	Kind         BooleanExpectedKind
	Operand      int
	Err          error
	AppliedShift *AppliedShift
	// Missed is set on an empty result that facets gave: no more volume of the true result than this, in cubic
	// millimetres, can lie off them. An exact route leaves it nil.
	Missed *float64
}

// AppliedShift describes a shift accepted by a retry whose final result is
// empty. It carries only the charged displacement and configured reach.
type AppliedShift struct {
	DisplacementBound float64
	AllowedReach      float64
}

func (e *BooleanExpectedError) Error() string { return e.Err.Error() }

func (e *BooleanExpectedError) Unwrap() error { return e.Err }

func ExpectedBoolean(kind BooleanExpectedKind, err error) error {
	return ExpectedBooleanForOperand(kind, -1, err)
}

func ExpectedBooleanAfterShift(err error, displacementBound, allowedReach float64) error {
	cause := ExpectedBoolean(BooleanExpectedEmpty, err)
	var expected *BooleanExpectedError
	if !errors.As(cause, &expected) {
		return cause
	}
	expected.AppliedShift = &AppliedShift{DisplacementBound: displacementBound, AllowedReach: allowedReach}
	return expected
}

// EmptyByFacets marks the empty result err as one that facets gave, which miss at most missed of the true result.
func EmptyByFacets(err error, missed float64) error {
	if expected, ok := errors.AsType[*BooleanExpectedError](err); ok && expected.Kind == BooleanExpectedEmpty {
		expected.Missed = &missed
	}
	return err
}

// UnprovenEmpty is the refusal err of an empty result that nothing proves. The true result holds at most most.
func UnprovenEmpty(err error, most float64) error {
	return &BooleanExpectedError{Kind: BooleanExpectedUnprovenEmpty, Operand: -1, Err: err, Missed: &most}
}

// ExpectedBooleanForOperand retains which operand hit a pre-contact staging
// limit. Other expected outcomes concern the pair or the result and use -1.
func ExpectedBooleanForOperand(kind BooleanExpectedKind, operand int, err error) error {
	if _, ok := errors.AsType[*BooleanExpectedError](err); ok {
		return err
	}
	return &BooleanExpectedError{Kind: kind, Operand: operand, Err: err}
}

// CoarseHeldContactError is RefuseCoarseHeldContact's refusal: operand
// Operand's facets where the pair meets carry a bound of Bound, above Gate.
// Tol is the pair's ordinary chord limit. The root restates it in the boolean's own
// terms (StagingError).
type CoarseHeldContactError struct {
	Operand          int
	Bound, Tol, Gate float64
	ChainAllowance   float64
	Detail           string
}

func (e *CoarseHeldContactError) Error() string {
	if e.Detail != "" {
		return fmt.Sprintf(`%v: %s`, decaderr.ErrUnsupported, e.Detail)
	}
	return fmt.Sprintf(`%v: operand %d's held facets where the pair meets carry a bound of %g mm, above the local gate %g mm`,
		decaderr.ErrUnsupported, e.Operand, e.Bound, e.Gate)
}

func (e *CoarseHeldContactError) Unwrap() error { return decaderr.ErrUnsupported }

// RefuseCoarseHeldContact is agent-docs/faceted-vertex-bounds-design.md §5's local
// chain-depth gate: it refuses when any of the listed facets of a gated
// operand (m.Gate > 0) carries a facet bound above m.Gate, the pair's chord
// tolerance, and quotes the largest such bound. A bound within m.ChordReach, a
// tolerance an earlier pair of the operand's chain used, passes too. An ungated operand passes.
// Reject-only: it compares two proven numbers and admits nothing; a facet it
// passes enters the composition with its own bound.
func RefuseCoarseHeldContact(m *BoolMesh, operand int, facets []int) error {
	if m.Gate <= 0 {
		return nil
	}
	return refuseCoarseHeldMaximum(m, operand, coarsestSlab(m, facets))
}

func coarsestSlab(m *BoolMesh, facets []int) float64 {
	worst := 0.0
	for _, f := range facets {
		bound, ok := m.CutGateBounds[f]
		if !ok {
			bound = m.contactSlab(f)
		}
		worst = max(worst, bound)
	}
	return worst
}

func refuseCoarseHeldMaximum(m *BoolMesh, operand int, worst float64) error {
	if m.Gate <= 0 {
		return nil
	}
	m.ChainTouchedBound = max(m.ChainTouchedBound, worst)
	if m.ChainAllowance > m.PairChordLimit && worst > m.PairChordLimit && worst <= m.ChainAllowance {
		m.ChainAllowanceUsed = true
	}
	if worst <= max(m.Gate, m.ChordReach) {
		return nil
	}
	refusal := ExpectedBooleanForOperand(BooleanExpectedStaging, operand,
		&CoarseHeldContactError{Operand: operand, Bound: worst, Tol: m.PairChordLimit, Gate: m.Gate,
			ChainAllowance: m.ChainAllowance})
	if m.LeaveChainGate {
		m.ChainRefusal = refusal
		return nil
	}
	return refusal
}

// NearContacts is what GatherNearContacts collects for one face pair: the
// facets of each side that meet or come within slack of the other side, and
// every contact segment among those meets.
type NearContacts struct {
	CloseA, CloseB []int
	Spans          []ContactSpan
}

// sameFacets reports that n and o hold the same facets and the spans of the same facet pairs, each in the same order.
func (n NearContacts) sameFacets(o NearContacts) bool {
	return slices.Equal(n.CloseA, o.CloseA) && slices.Equal(n.CloseB, o.CloseB) &&
		slices.EqualFunc(n.Spans, o.Spans, func(s, t ContactSpan) bool { return s.I == t.I && s.J == t.J })
}

// GatherNearContacts classifies every facet pair of two faces whose boxes come
// within slack and collects the pairs that meet or stay within slack. deferred
// reports a coplanar face-on-face overlap, which FacesNearMiss leaves to the
// mesh pass: it refuses a pair holding an inexact facet with TouchCoplanar and
// classifies a pair of exact facets, so the deferral is backed for the
// pre-pass. The occupancy re-run is the exception, which drops its record
// instead (agent-docs/coplanar-contact-design.md §6).
func GatherNearContacts(ctx context.Context, bmA *BoolMesh, fis []int, bmB *BoolMesh, fjs []int, slack float64, memo *ContactMemo) (NearContacts, bool, error) {
	return gatherNearContacts(ctx, bmA, fis, bmB, fjs, slack, memo, nearRunner(slack, memo.kindOnly()), ContactBatchSize)
}

// gatherNearContacts is GatherNearContacts with the batch runner and the batch
// size as parameters, so tests can observe batches and cancel between them.
// The gate uses ContactBatchSize: the batch size fixes where ctx.Err is polled
// relative to each read, and the poll schedule is the one the gate always had.
// run must fill Measured and Far as NearContactRunner(slack) does.
func gatherNearContacts(ctx context.Context, bmA *BoolMesh, fis []int, bmB *BoolMesh, fjs []int, slack float64, memo *ContactMemo, run ContactBatchRunner, limit int) (NearContacts, bool, error) {
	return gatherNearContactsLog(ctx, bmA, fis, bmB, fjs, slack, memo, run, limit, nil, false)
}

// gatheredPair is one facet pair a gather read back from its classifier, in
// the order it read them: the pair's contact kind, whether a ContactNone pair
// lies farther than the gather's slack, and the index in Spans of a
// ContactSegment pair's span (-1 for any other pair).
type gatheredPair struct {
	I, J int
	Kind ContactKind
	Far  bool
	Span int
}

const gatheredFacetLimit = 1 << 31

type gatheredLog struct {
	packed []uint64
	native []gatheredPair
}

func newGatheredLog(facetsA, facetsB int) gatheredLog {
	if uint64(facetsA) <= gatheredFacetLimit && uint64(facetsB) <= gatheredFacetLimit {
		return gatheredLog{packed: []uint64{}}
	}
	return gatheredLog{}
}

func (log *gatheredLog) append(p gatheredPair) {
	if log.packed == nil {
		log.native = append(log.native, p)
		return
	}
	// The facet counts bound both indices. Region contacts defer before
	// logging, leaving tags 0 and 1 for near and far, 2 for point, 3 for segment.
	tag := uint64(p.Kind)
	if p.Kind != ContactNone || p.Far {
		tag++
	}
	log.packed = append(log.packed, uint64(p.I)<<33|uint64(p.J)<<2|tag)
}

func (log gatheredLog) pair(i int, span *int) gatheredPair {
	if log.packed == nil {
		return log.native[i]
	}
	word := log.packed[i]
	p := gatheredPair{I: int(word >> 33), J: int((word >> 2) & (gatheredFacetLimit - 1)), Span: -1}
	if tag := word & 3; tag > 1 {
		p.Kind = ContactKind(tag - 1)
	} else {
		p.Far = tag == 1
	}
	// Count every logged segment, including any the tight scan will skip.
	if p.Kind == ContactSegment {
		p.Span = *span
		*span = *span + 1
	}
	return p
}

// gatherNearContactsLog is gatherNearContacts, and when log is not nil it
// also appends every pair it reads back to *log. A deferred gather's log is
// incomplete and means nothing. noLookup skips the memo reads of its executor;
// the caller must know none would hit (refuseProximity).
type contactGatherScratch struct {
	batch   []ContactBatchEntry
	misses  []ContactPair
	results []ContactBatchResult
	hits    []TriContact
	// cover searches the second mesh's facet covers, and position holds each
	// of its facets' place in the gathered list, or -1.
	cover     *facetCoverScan
	coverOf   *BoolMesh
	position  []int32
	boxScrap  []int
	sortScrap []int
	// boxes indexes the second mesh's facet boxes. It belongs to this scratch,
	// so no other gather builds it or waits for it.
	boxes heldBoxTree
	// normals holds the normals of the second mesh's facets read so far.
	normals []coverNormal
	// scanned counts the boxes read in a line instead of through boxes, and
	// near the candidates those scans left to facets a search of the covers
	// could help. They decide when the trees pay (scanPays, coverPays).
	scanned, near int
}

// gatherScanBoxes is how many box tests cost less than building the box tree
// and the cover index does for one facet of the indexed mesh.
const gatherScanBoxes = 128

// scanPays reports whether a gather over nfis × nfjs facets of bm tests every
// box in a line, and counts them. Without bm's trees it does so until the boxes
// read that way have cost as much as the trees would. The trees and the line
// give the same candidates in the same order.
func (s *contactGatherScratch) scanPays(bm *BoolMesh, nfis, nfjs int) bool {
	if s.coverOf == bm && s.position != nil || s.scanned+nfis*nfjs > gatherScanBoxes*len(bm.Tris) {
		return false
	}
	s.scanned += nfis * nfjs
	return true
}

// coverPays reports whether to search bm's covers for a facet that a scan left
// kept candidates: always when bm has its cover index, else once the candidates
// so far are a fourth of bm's facets. For each facet the index costs about as much
// as reading two candidates, and a search of the covers cannot drop every one.
func (s *contactGatherScratch) coverPays(bm *BoolMesh, kept int) bool {
	s.near += kept
	return s.coverOf == bm || bm.boxTree != nil && bm.boxTree.cover.Load() != nil || s.near*4 >= len(bm.Tris)
}

// coverReachMin is the fewest box-near candidates of a facet for which the
// gather searches the covers. The search proves pairs far apart and never
// changes a reading, so with fewer candidates reading each one costs less.
const coverReachMin = 12

// coverReachPays reports whether a search of the covers can prove pairs of the
// facet in box far apart at slack: a cover is no thinner than a sixteenth of
// the box, so a slack above a quarter of the box's longest side reaches past
// the gaps between covers.
func coverReachPays(box [2]r3.Vec, slack float64) bool {
	return slack*4 <= max(box[1].X-box[0].X, box[1].Y-box[0].Y, box[1].Z-box[0].Z)
}

// coverSearch returns a search of bm's facet covers. It polls ctx as it goes.
func (s *contactGatherScratch) coverSearch(ctx context.Context, bm *BoolMesh) (*facetCoverScan, error) {
	if s.cover == nil || s.coverOf != bm {
		s.dropCover()
		index, err := bm.pairCover(ctx)
		if err != nil {
			return nil, err
		}
		s.cover, s.coverOf, s.normals = newFacetCoverScan(index), bm, make([]coverNormal, len(bm.Tris))
	}
	return s.cover, nil
}

// coverFor returns a search of bm's facet covers and marks the facets fjs with
// their places in the gathered list. The caller clears the marks with
// clearPositions. It polls ctx as it goes.
func (s *contactGatherScratch) coverFor(ctx context.Context, bm *BoolMesh, fjs []int) (*facetCoverScan, error) {
	if _, err := s.coverSearch(ctx, bm); err != nil {
		return nil, err
	}
	if s.position == nil {
		position := make([]int32, len(bm.Tris))
		for j := range position {
			if j%4096 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			position[j] = -1
		}
		boxes, err := newPolledBoxTree(bm.Boxes, ctx.Err)
		if err != nil {
			return nil, err
		}
		s.position, s.boxes = position, boxes
	}
	for k, j := range fjs {
		if k%256 == 0 {
			if err := ctx.Err(); err != nil {
				s.dropCover()
				return nil, err
			}
		}
		s.position[j] = int32(k)
	}
	return s.cover, nil
}

// clearPositions takes the marks of coverFor off the facets fjs. A cancelled
// gather drops the table instead of walking it.
func (s *contactGatherScratch) clearPositions(ctx context.Context, fjs []int) {
	for k, j := range fjs {
		if k%4096 == 0 && ctx.Err() != nil {
			s.dropCover()
			return
		}
		s.position[j] = -1
	}
}

// dropCover forgets the search and its marks, so the next gather builds them again.
func (s *contactGatherScratch) dropCover() {
	s.cover, s.coverOf, s.position, s.normals, s.boxes = nil, nil, nil, nil, heldBoxTree{}
}

// sortPolled sorts s, which holds no negative value, in ascending order. It
// polls every 4096 values it moves, when poll is not nil, and returns the
// scratch it used.
func sortPolled(s, scratch []int, poll func() error) ([]int, error) {
	if poll == nil {
		poll = func() error { return nil }
	}
	if len(s) <= 256 {
		if err := poll(); err != nil {
			return scratch, err
		}
		slices.Sort(s)
		return scratch, nil
	}
	largest := 0
	for k, v := range s {
		if k%4096 == 0 {
			if err := poll(); err != nil {
				return scratch, err
			}
		}
		largest = max(largest, v)
	}
	scratch = slices.Grow(scratch[:0], len(s))[:len(s)]
	from, to := s, scratch
	passes := 0
	for shift := 0; largest>>shift > 0; shift += 8 {
		var start [257]int
		for k, v := range from {
			if k%4096 == 0 {
				if err := poll(); err != nil {
					return scratch, err
				}
			}
			start[(v>>shift)&255+1]++
		}
		for b := 1; b < len(start); b++ {
			start[b] += start[b-1]
		}
		for k, v := range from {
			if k%4096 == 0 {
				if err := poll(); err != nil {
					return scratch, err
				}
			}
			b := (v >> shift) & 255
			to[start[b]] = v
			start[b]++
		}
		from, to = to, from
		passes++
	}
	if passes%2 == 1 {
		for k := 0; k < len(s); k += 4096 {
			if err := poll(); err != nil {
				return scratch, err
			}
			copy(s[k:min(k+4096, len(s))], from[k:min(k+4096, len(s))])
		}
	}
	return scratch, nil
}

// coverGatherSlack is the slack a gather at slack searches facet covers with,
// for corners of magnitude at most m, and whether it may search them at all.
// Two facets the search keeps apart have their cover boxes more than the
// returned slack apart along some axis, for each pair of boxes. Then every
// distance TriTriDistance reads between an edge of one and an edge or a corner
// of the other exceeds slack after its nudge: its float closest points lie
// within 2^-50*m of the facets along each axis, the float length of their
// offset is at least 1-2^-50 of its largest component, which is above 2^-400
// and so does not underflow when squared, and the nudge takes 1e-12 of it. No
// step of those readings overflows or makes a NaN at magnitudes up to 2^200.
func coverGatherSlack(slack, m float64) (float64, bool) {
	if !(slack >= 0 && slack <= 0x1p200 && m <= 0x1p200) {
		return 0, false
	}
	return math.Nextafter(slack+slack*0x1p-38+m*0x1p-47+0x1p-400, math.Inf(1)), true
}

// coverNormal is a facet's float normal as farBeyondCovers reads it.
type coverNormal struct {
	n r3.Vec
	// nn is n.Dot(n), and reach is its square root scaled up past its rounding, or
	// 0 when nn is too small for the quick test.
	nn, reach float64
	set       bool
}

func coverNormalOf(t [3]r3.Vec) coverNormal {
	n := triNormal(t)
	c := coverNormal{n: n, nn: n.Dot(n), set: true}
	if c.nn >= 0x1p-900 && c.nn <= math.MaxFloat64 {
		c.reach = math.Sqrt(c.nn) * (1 + 0x1p-40)
	}
	return c
}

// footExceeds reports whether the distance pointTriFoot reads from p to the
// plane through t0 with the normal c exceeds slack after its nudge, were the
// foot inside the facet. wide is coverGatherSlack's slack.
//
// The reading is the length of p less its foot, which is n*h rounded three
// times, h = s/nn and s = n.Dot(p.Sub(t0)). At magnitudes up to 2^200 it is at
// least |s|/|n| less 2^-48 of the magnitude, to 2^-49 of itself. So a float s
// with |s| > wide*reach puts the reading above slack/(1-1e-12), with no need
// to form it: wide exceeds slack by 2^-38 of it and 2^-47 of the magnitude.
// Any other s takes the reading itself.
func (c *coverNormal) footExceeds(p, t0 r3.Vec, slack, wide float64) bool {
	if !(c.nn > 0) {
		// pointTriFoot reads no foot along such a normal.
		return true
	}
	s := c.n.Dot(p.Sub(t0))
	if c.reach > 0 && math.Abs(s) > wide*c.reach {
		return true
	}
	return distanceCandidateExceeds(footDistance(p, t0, c.n, c.nn), slack)
}

// farBeyondCovers reports whether TriTriDistance(ta, tb) > slack, for two
// facets whose covers a search at wide = coverGatherSlack(slack, m) keeps
// apart, with na and nb their normals. The edge and corner-to-edge readings
// exceed slack by that search, which leaves the six readings along a facet
// normal. They are tried first as if every foot fell inside its facet, and
// the whole distance is read when one fails.
func farBeyondCovers(ta, tb [3]r3.Vec, na, nb *coverNormal, slack, wide float64) bool {
	for i := range 3 {
		if !nb.footExceeds(ta[i], tb[0], slack, wide) || !na.footExceeds(tb[i], ta[0], slack, wide) {
			return TriTriDistance(ta, tb) > slack
		}
	}
	return true
}

// boxMagnitude is the largest coordinate magnitude of a box, or NaN.
func boxMagnitude(box [2]r3.Vec) float64 {
	m := 0.0
	for _, p := range box {
		for _, x := range [3]float64{p.X, p.Y, p.Z} {
			if x != x {
				return x
			}
			m = max(m, math.Abs(x))
		}
	}
	return m
}

func gatherNearContactsLog(ctx context.Context, bmA *BoolMesh, fis []int, bmB *BoolMesh, fjs []int, slack float64, memo *ContactMemo, run ContactBatchRunner, limit int, log *gatheredLog, noLookup bool) (NearContacts, bool, error) {
	return gatherNearContactsLogScratch(ctx, bmA, fis, bmB, fjs, slack, memo, run, limit, log, noLookup, nil)
}

func gatherNearContactsLogScratch(ctx context.Context, bmA *BoolMesh, fis []int, bmB *BoolMesh, fjs []int, slack float64, memo *ContactMemo, run ContactBatchRunner, limit int, log *gatheredLog, noLookup bool, scratch *contactGatherScratch) (NearContacts, bool, error) {
	var nc NearContacts
	seenA := map[int]bool{}
	seenB := map[int]bool{}
	work := 0
	contacts := NewContactBatchExecutor(ctx, bmA, bmB, memo, ContactWorkers(ctx), nil)
	if scratch != nil {
		// The caller reuses this scratch only across sequential face pairs.
		contacts.Batch, contacts.Misses = scratch.batch[:0], scratch.misses[:0]
		contacts.Results, contacts.memoHits = scratch.results[:0], scratch.hits[:0]
		defer func() {
			// Contacts can hold exact-point and error references after a failed batch.
			clear(contacts.Results[:cap(contacts.Results)])
			clear(contacts.memoHits[:cap(contacts.memoHits)])
			scratch.batch, scratch.misses = contacts.Batch[:0], contacts.Misses[:0]
			scratch.results, scratch.hits = contacts.Results[:0], contacts.memoHits[:0]
		}()
	}
	contacts.Run = run
	contacts.Limit = limit
	contacts.NoMemoLookup = noLookup
	var hitAxis separatingAxis // for the memo hits measured below
	contacts.ConsumeResult = func(pair ContactPair, r ContactBatchResult) error {
		i, j := pair.I, pair.J
		c := r.Contact
		if c.Kind == ContactRegion {
			return ErrContactBatchStop
		}
		if c.Kind == ContactNone {
			far := r.Far
			if !r.Measured { // a memo hit: no worker measured it
				far = triTriDistanceExceedsFrom(TriCorners(bmA, i), TriCorners(bmB, j), slack, &hitAxis)
			}
			if log != nil {
				log.append(gatheredPair{I: i, J: j, Kind: c.Kind, Far: far, Span: -1})
			}
			if far {
				return nil
			}
		} else if log != nil {
			span := -1
			if c.Kind == ContactSegment {
				span = len(nc.Spans)
			}
			log.append(gatheredPair{I: i, J: j, Kind: c.Kind, Span: span})
		}
		if c.Kind == ContactSegment {
			nc.Spans = append(nc.Spans, ContactSpan{I: i, J: j, P0: c.P0, P1: c.P1})
		}
		if !seenA[i] {
			seenA[i] = true
			nc.CloseA = append(nc.CloseA, i)
		}
		if !seenB[j] {
			seenB[j] = true
			nc.CloseB = append(nc.CloseB, j)
		}
		return nil
	}
	// A face pair usually queues few contacts, so keep its initial buffers
	// small without changing when the ordered batch is flushed.
	contacts.initialCapacity = contactBatchInitialCapacity
	useTree := gatherUsesTree(len(fis), len(fjs), slack)
	var tree heldBoxTree
	var candidateIDs []int
	nextPoll := 256
	// A search of facet covers proves most box-near pairs farther apart than
	// slack (facetCoverScan.reach). Such a pair is skipped when its float
	// reading is far too (farBeyondCovers): the gather would have classified it
	// ContactNone and far, and read no more of it. Every other pair is queued in
	// the order the boxes give.
	var cover *facetCoverScan
	coverMagnitude := 0.0
	scan := useTree && scratch != nil && scratch.scanPays(bmB, len(fis), len(fjs))
	if scan {
		candidateIDs = scratch.boxScrap[:0]
		defer func() { scratch.boxScrap = candidateIDs[:0] }()
	} else if useTree && scratch != nil {
		var err error
		if cover, err = scratch.coverFor(ctx, bmB, fjs); err != nil {
			return NearContacts{}, false, err
		}
		defer scratch.clearPositions(ctx, fjs)
		coverMagnitude = boxMagnitude(cover.index.root)
		candidateIDs = scratch.boxScrap[:0]
		defer func() { scratch.boxScrap = candidateIDs[:0] }()
	}
	if useTree && !scan && cover == nil {
		boxes := make([][2]r3.Vec, len(fjs))
		for position, j := range fjs {
			boxes[position] = bmB.Boxes[j]
		}
		tree = newQueryBoxTree(boxes)
		candidateIDs = make([]int, 0, min(len(fjs), 64))
	}
	for _, i := range fis {
		if useTree {
			candidateIDs = candidateIDs[:0]
			box := expandBoxForSlack(bmA.Boxes[i], slack)
			covered, wide := false, 0.0
			var normalA coverNormal
			if scan {
				for position, j := range fjs {
					if position%4096 == 4095 {
						if err := ctx.Err(); err != nil {
							return NearContacts{}, false, err
						}
					}
					if BoxesOverlap(box, bmB.Boxes[j]) {
						candidateIDs = append(candidateIDs, position)
					}
				}
			} else if cover != nil {
				if err := scratch.boxes.visitOverlaps(box, ctx.Err, func(j int) error {
					if position := scratch.position[j]; position >= 0 {
						candidateIDs = append(candidateIDs, int(position))
					}
					return nil
				}); err != nil {
					return NearContacts{}, false, err
				}
			} else if err := tree.visitOverlaps(box, nil, func(position int) error {
				candidateIDs = append(candidateIDs, position)
				return nil
			}); err != nil {
				return NearContacts{}, false, err
			}
			if kept := len(candidateIDs); scratch != nil && kept >= coverReachMin && coverReachPays(bmA.Boxes[i], slack) {
				if cover == nil && scratch.coverPays(bmB, kept) {
					var err error
					if cover, err = scratch.coverSearch(ctx, bmB); err != nil {
						return NearContacts{}, false, err
					}
					coverMagnitude = boxMagnitude(cover.index.root)
				}
				if cover != nil {
					if w, ok := coverGatherSlack(slack, max(coverMagnitude, boxMagnitude(bmA.Boxes[i]))); ok {
						if err := cover.reach(TriCorners(bmA, i), bmA.Boxes[i], w, ctx.Err, nil); err != nil {
							return NearContacts{}, false, err
						}
						covered, wide, normalA = true, w, coverNormalOf(TriCorners(bmA, i))
					}
				}
			}
			if scan {
				// The line gives the candidates in order.
			} else if cover != nil {
				var err error
				if scratch.sortScrap, err = sortPolled(candidateIDs, scratch.sortScrap, ctx.Err); err != nil {
					return NearContacts{}, false, err
				}
			} else {
				sort.Ints(candidateIDs)
			}
			rowStart := work
			for _, position := range candidateIDs {
				target := rowStart + position + 1
				for nextPoll <= target {
					if err := ctx.Err(); err != nil {
						return NearContacts{}, false, err
					}
					nextPoll += 256
				}
				j := fjs[position]
				if !BoxesWithin(bmA.Boxes[i], bmB.Boxes[j], slack) {
					continue
				}
				if covered && !cover.reached(j) {
					normalB := &scratch.normals[j]
					if !normalB.set {
						*normalB = coverNormalOf(TriCorners(bmB, j))
					}
					if farBeyondCovers(TriCorners(bmA, i), TriCorners(bmB, j), &normalA, normalB, slack, wide) {
						continue
					}
				}
				if err := contacts.Add(i, j); err != nil {
					if err == ErrContactBatchStop {
						return NearContacts{}, true, nil
					}
					return NearContacts{}, false, err
				}
			}
			rowEnd := rowStart + len(fjs)
			for nextPoll <= rowEnd {
				if err := ctx.Err(); err != nil {
					return NearContacts{}, false, err
				}
				nextPoll += 256
			}
			work = rowEnd
			continue
		}
		for _, j := range fjs {
			work++
			if work%256 == 0 {
				if err := ctx.Err(); err != nil {
					return NearContacts{}, false, err
				}
			}
			if !BoxesWithin(bmA.Boxes[i], bmB.Boxes[j], slack) {
				continue
			}
			if err := contacts.Add(i, j); err != nil {
				if err == ErrContactBatchStop {
					return NearContacts{}, true, nil
				}
				return NearContacts{}, false, err
			}
		}
	}
	if err := contacts.Done(); err != nil {
		if err == ErrContactBatchStop {
			return NearContacts{}, true, nil
		}
		return NearContacts{}, false, err
	}
	return nc, false, nil
}

// gatherUsesTree reports whether a gather over nfis × nfjs facets at slack
// takes its candidates from the boxes widened by slack, as a box tree gives
// them, instead of testing every pair.
func gatherUsesTree(nfis, nfjs int, slack float64) bool {
	return nfis > 0 && nfjs > 0 && nfis*nfjs > 16384 && slack >= 0 && !math.IsNaN(slack)
}

func expandBoxForSlack(box [2]r3.Vec, slack float64) [2]r3.Vec {
	return [2]r3.Vec{
		{
			X: math.Nextafter(box[0].X-slack, math.Inf(-1)),
			Y: math.Nextafter(box[0].Y-slack, math.Inf(-1)),
			Z: math.Nextafter(box[0].Z-slack, math.Inf(-1)),
		},
		{
			X: math.Nextafter(box[1].X+slack, math.Inf(1)),
			Y: math.Nextafter(box[1].Y+slack, math.Inf(1)),
			Z: math.Nextafter(box[1].Z+slack, math.Inf(1)),
		},
	}
}

// ContactSpan is one exact contact segment of a face pair the gate examines:
// facet i of operand A and facet j of operand B meet along p0–p1, and every
// point of that segment lies on both closed facets (TriTriClassify).
//
// A gather over a ContactMemo.KindOnly memo leaves P0 and P1 unset, and ends
// reads them.
type ContactSpan struct {
	I, J   int
	P0, P1 proof.Xpt
}

// ends returns the span's end points, classifying its facet pair again when the
// gather left them unset.
func (s ContactSpan) ends(bmA, bmB *BoolMesh) (proof.Xpt, proof.Xpt, error) {
	if s.P0.W != nil {
		return s.P0, s.P1, nil
	}
	r := classifyContactPair(bmA, bmB, ContactPair{I: s.I, J: s.J})
	return r.Contact.P0, r.Contact.P1, r.Err
}

// MaxDepthWitnessFacets caps how many contacting facets DeepWitnessInside
// probes at their fixed sample points on each side of a face pair, and
// MaxDepthWitnessSpans caps how many contact segments SpanWitness walks from.
// The fixed samples sit wherever the tessellation put the facet's corners, so a
// LONG facet can cross the other operand deeply while all seven of its samples
// lie outside it (two prism walls crossing near the middle of their length);
// the segment walk finds that crossing's witness at the segment itself. The
// caps only bound the work the reject-only refusal path spends confirming no
// witness exists: capping over-refuses at worst, which is sound.
const (
	MaxDepthWitnessFacets = 96
	MaxDepthWitnessSpans  = 96
	// MaxDepthWitnessPairs caps how many pairs of near facets NearestWitness
	// probes, for the same reason.
	MaxDepthWitnessPairs = 96
	// SpanWalkSteps is how many halving steps SpanWitness takes from a contact
	// segment's midpoint toward one facet corner: the step lengths run from
	// half the corner's distance down to 2^-SpanWalkSteps of it.
	SpanWalkSteps = 24
)

// SpanWitness walks each contact segment's two facets for a deep witness.
// Where facet i of A crosses facet j of B, the points of facet i next to their
// shared segment lie on the inner side of facet j's plane on one side of the
// segment, and so inside B whenever the crossing is real and B's other facets
// stay farther than b away. The walk starts at the segment's exact midpoint,
// which lies on both facets, and steps toward each corner of facet i that lies
// STRICTLY on the inner side of facet j's plane (its outward normal is the CCW
// winding normal), halving the step each time. Every candidate is the exact
// point mid + (c − mid)/2^k, which lies on facet i because the facet is convex.
// The same walk then runs on facet j against A. Points toward a corner on the
// outer side lie outside the other solid near the segment, so the walk skips
// that corner rather than pay an exact parity test per step; a skipped
// candidate can only refuse. The halving
// stops once the step falls below b, because the midpoint lies on the other
// operand's boundary and no point within b of it can be deeper than b.
// Reject-only: the walk only nominates; DeepWitnessAt certifies each witness.
func SpanWitness(ctx context.Context, bmA, bmB *BoolMesh, spans []ContactSpan, b float64) (bool, error) {
	return spanWitness(ctx, bmA, bmB, spans, b, nil)
}

// spanWitness is SpanWitness without the segments tried holds.
func spanWitness(ctx context.Context, bmA, bmB *BoolMesh, spans []ContactSpan, b float64, tried *triedDepths) (bool, error) {
	if len(spans) == 0 {
		return false, nil
	}
	one, two := big.NewInt(1), big.NewInt(2)
	for n, s := range spans {
		if n >= MaxDepthWitnessSpans {
			break
		}
		if err := ctx.Err(); err != nil {
			return false, err
		}
		if tried.span(s.I, s.J) {
			continue
		}
		p0, p1, err := s.ends(bmA, bmB)
		if err != nil {
			return false, err
		}
		mid := proof.Xlerp(p0, p1, one, two)
		deep, err := WalkFacetFromSpan(ctx, mid, bmA, s.I, bmB, s.J, b)
		if err != nil || deep {
			return deep, err
		}
		deep, err = WalkFacetFromSpan(ctx, mid, bmB, s.J, bmA, s.I, b)
		if err != nil || deep {
			return deep, err
		}
	}
	return false, nil
}

// WalkFacetFromSpan is one side of SpanWitness: from mid, a point on facet fi
// of m and on facet fj of other, it steps toward every corner of facet fi that
// lies strictly on the inner side of facet fj's plane and asks DeepWitnessAt
// about each step.
func WalkFacetFromSpan(ctx context.Context, mid proof.Xpt, m *BoolMesh, fi int, other *BoolMesh, fj int, b float64) (bool, error) {
	ot := other.Tris[fj]
	origin, normal := other.Xverts[ot[0]], other.Norms[fj]
	midF := mid.Vec()
	one := big.NewInt(1)
	// mid lies on facet fj, so the walk's points start out nearest it.
	hint := fj
	for _, vi := range m.Tris[fi] {
		c := m.Xverts[vi]
		if proof.XdotSign(normal, proof.Xsub(c, origin)) >= 0 {
			continue
		}
		// The float length only decides when to stop halving. Stopping early
		// drops candidates, which can only refuse, so its rounding is harmless.
		reach := m.Verts[vi].Sub(midF).Len()
		den := big.NewInt(1)
		for range SpanWalkSteps {
			den = new(big.Int).Lsh(den, 1)
			reach /= 2
			if reach*(1+1e-6) <= b {
				break
			}
			p := proof.Xlerp(mid, c, one, den)
			deep, err := deepWitnessOn(ctx, p, m, fi, other, b, &hint)
			if err != nil || deep {
				return deep, err
			}
		}
	}
	return false, nil
}

// DeepWitnessAt reports whether the exact point p is PROVEN to lie strictly
// inside other's solid, deeper than b: its certified LOWER-bound distance to the
// other mesh's boundary exceeds b, and the exact ray-parity predicate places it
// strictly inside (never on a boundary). This is the one certification every
// witness search goes through. The cheap float depth runs before the costly
// exact parity: a point no deeper than b is no witness however it classifies,
// so the order changes which points are tested, never which become witnesses.
func DeepWitnessAt(ctx context.Context, p proof.Xpt, other *BoolMesh, b float64) (bool, error) {
	return deepWitnessAt(ctx, p, other, b, nil)
}

// deepWitnessAt is DeepWitnessAt with a nearest-facet hint the caller carries
// from one candidate point to the next (depthBeyond). The hint changes how
// fast a shallow point is dismissed, never which points become witnesses.
func deepWitnessAt(ctx context.Context, p proof.Xpt, other *BoolMesh, b float64, hint *int) (bool, error) {
	if !depthBeyond(p, other, b, hint) {
		return false, nil
	}
	return strictlyInside(ctx, p, other)
}

// deepWitnessOn is deepWitnessAt for a point p of facet fi of m, which must
// also clear every facet of other by the two facets' own bounds
// (witnessClears): b may cover only the facets near one face pair. Where p does
// not, a neighbour of fi on the same face may (aroundWitness).
func deepWitnessOn(ctx context.Context, p proof.Xpt, m *BoolMesh, fi int, other *BoolMesh, b float64, hint *int) (bool, error) {
	if !depthBeyond(p, other, b, hint) {
		return false, nil
	}
	return clearWitness(ctx, p, m, fi, other, b, nil, depthSample{})
}

// clearWitness is deepWitnessOn for a point already proven deeper than b. A
// non-nil proven is the record of m's sample points against other, and at is
// p's name in it.
func clearWitness(ctx context.Context, p proof.Xpt, m *BoolMesh, fi int, other *BoolMesh, b float64,
	proven *provenDepths, at depthSample) (bool, error) {
	clears, err := witnessClears(p, p.Vec(), m, fi, other, b, nil)
	if err != nil || !clears && !m.knowsFaces() {
		return false, err
	}
	inside, err := proven.strictlyInside(ctx, at, p, other)
	if err != nil || !inside || clears {
		return inside, err
	}
	return m.aroundWitness(ctx, fi, other, b, func(i int) (bool, error) {
		hint := -1
		tri := m.Tris[i]
		for _, q := range facetSamplePoints(m.Xverts[tri[0]], m.Xverts[tri[1]], m.Xverts[tri[2]]) {
			if !depthBeyond(q, other, b, &hint) {
				continue
			}
			if clears, err := witnessClears(q, q.Vec(), m, i, other, b, nil); err != nil || !clears {
				if err != nil {
					return false, err
				}
				continue
			}
			if inside, err := strictlyInside(ctx, q, other); err != nil || inside {
				return inside, err
			}
		}
		return false, nil
	}, nil)
}

// strictlyInside reports whether the exact ray parity places p strictly inside
// other's solid.
func strictlyInside(ctx context.Context, p proof.Xpt, other *BoolMesh) (bool, error) {
	inside, onBoundary, err := MeshParityAllContext(ctx, p, other.Parity)
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return false, ctxErr
		}
		// The only other error is an all-axes-ambiguous parity ray: this point
		// cannot be PROVEN inside, so it is no witness — reject-only, never a
		// failure of the whole boolean.
		return false, nil
	}
	return inside && !onBoundary, nil
}

// CertifiedInteriorDepth is a certified LOWER bound (mm) on the distance from the
// exact point p to the boundary of the other operand's mesh: the float
// point-to-facet distances (depthFacetDistance), taken at their minimum and
// nudged DOWN by a relative 1e-12 and an absolute bound on their own float
// error, then reduced by an upper bound on p's exact→float rounding
// (depthCertificate, which holds the proof). It is only ever read as "> b",
// so under-reporting is safe (it over-refuses, never over-admits).
func CertifiedInteriorDepth(p proof.Xpt, other *BoolMesh) float64 {
	pf := p.Vec()
	best := math.Inf(1)
	for i := range other.Tris {
		// The facet lies inside its own containing box, so the point's distance
		// to that box never exceeds its distance to the facet. A box already at or
		// beyond the running minimum therefore cannot hold a nearer facet — skip
		// it. A skipped box's own rounding is a relative error the 1e-12 nudge
		// covers (depthCertificate).
		if PointBoxDist(pf, other.Boxes[i]) >= best {
			continue
		}
		best = math.Min(best, depthFacetDistance(pf, TriCorners(other, i), other.depthNormal(i)))
	}
	return depthCertificate(best, p, pf, other)
}

// depthBeyond reports !(CertifiedInteriorDepth(p, other) <= b) for every
// input. It stops the facet scan once the running minimum, or the distance
// bound at the hint facet, settles that p is no deeper than b; the soundness
// argument is agent-docs/evaluator-design.md §9, "The witness depth scan stops
// once a candidate is settled as no deeper than b". A candidate it does not
// settle finishes CertifiedInteriorDepth's own scan. The scan passes over a
// run of facets at once where a depth block's box shows the prune would skip
// every one of them (setDepthBlocks), and over a box whose facets all read
// above a threshold that certifies p deeper than b (depth_prune.go; §9, "The
// witness depth scan passes over blocks that cannot settle a candidate"). A
// non-nil hint is updated to the facet that settled a shallow answer.
func depthBeyond(p proof.Xpt, other *BoolMesh, b float64, hint *int) bool {
	pf := p.Vec()
	if hint != nil && *hint >= 0 && *hint < len(other.Tris) {
		h := *hint
		up := math.Max(PointBoxDist(pf, other.Boxes[h]), depthFacetDistance(pf, TriCorners(other, h), other.depthNormal(h)))
		if up*(1-1e-12) <= b {
			return false
		}
	}
	s := depthScan{pf: pf, other: other, b: b, best: math.Inf(1), prune: true}
	settled := s.scan()
	if settled >= 0 {
		if hint != nil {
			*hint = settled
		}
		return false
	}
	if s.passed {
		return true
	}
	depth := depthCertificate(s.best, p, pf, other)
	// Negated rather than written as depth > b, so a NaN b answers as
	// DeepWitnessAt's original "depth <= b" test answered it.
	return !(depth <= b)
}

// PointRoundBound upper-bounds the 3D displacement between the exact point p and
// its float rounding pf: the largest per-coordinate rational gap, up-rounded and
// read as a 3D distance (internal/proofbound/bounds.go, proofbound.Radius3D).
func PointRoundBound(p proof.Xpt, pf r3.Vec) float64 {
	px, py, pz := proof.XhpRat(proof.Xhp(p))
	worst := new(big.Rat)
	for _, pair := range [][2]*big.Rat{{px, polynomial.MustRatOf(pf.X)}, {py, polynomial.MustRatOf(pf.Y)}, {pz, polynomial.MustRatOf(pf.Z)}} {
		d := proof.SubRat(new(big.Rat), pair[0], pair[1])
		d.Abs(d)
		if proof.CmpRat(d, worst) > 0 {
			worst = d
		}
	}
	if worst.Sign() == 0 {
		return 0
	}
	w, _ := worst.Float64()
	return proofbound.Radius3D(proofbound.ProvenUpRound(w))
}

// BoxesWithin reports whether the two boxes come within slack of each other.
func BoxesWithin(a, b [2]r3.Vec, slack float64) bool {
	return a[0].X-slack <= b[1].X && b[0].X-slack <= a[1].X &&
		a[0].Y-slack <= b[1].Y && b[0].Y-slack <= a[1].Y &&
		a[0].Z-slack <= b[1].Z && b[0].Z-slack <= a[1].Z
}

// TriTriDistance is the distance between two DISJOINT triangles: the smallest
// of the nine edge-edge distances and the six vertex-to-triangle distances,
// which is where the minimum of two disjoint convex sets is always attained.
// The result is a float estimate, scaled down by the relative factor
// 1 - 1e-12. That factor does not bound its error: each candidate carries an
// absolute float error of about eps*m (m the largest coordinate magnitude),
// far more for two edges near parallel or for a sliver facet, so the result
// can exceed the exact distance. A reading at or below a slack only ever
// refuses; a reading above it proves nothing, and TriTriDistanceExceeds adds
// the proof a "far" answer needs.
//
// Disjointness is the CALLER's obligation, discharged by the exact classifier
// before the call, never by this routine: an intersecting pair attains its
// minimum where the two triangles' interiors meet, which this candidate set
// does not contain, so the value returned for such a pair is neither the
// distance nor a lower bound on it and must never gate an admission.
func TriTriDistance(ta, tb [3]r3.Vec) float64 {
	d, _ := triTriDistanceEdgeOffset(ta, tb)
	return d
}

// triTriDistanceEdgeOffset returns TriTriDistance(ta, tb) and the nearest
// edge pair's offset: the segSegOffset of the first edge pair, in the loop's
// order, that reaches the smallest length below +Inf. A tie keeps the earlier
// pair, a NaN or +Inf length is never picked, and the offset is the zero
// vector when no length is below +Inf. Each edge candidate is that offset's length, as
// SegSegDist3 computes it, so the distance reads the same nine offsets.
func triTriDistanceEdgeOffset(ta, tb [3]r3.Vec) (float64, r3.Vec) {
	best := posInf
	nearest := posInf
	var offset r3.Vec
	for i := range 3 {
		for j := range 3 {
			off := segSegOffset(ta[i], ta[(i+1)%3], tb[j], tb[(j+1)%3])
			d := off.Len()
			best = minFloat64(best, d)
			if d < nearest {
				nearest, offset = d, off
			}
		}
	}
	for i := range 3 {
		best = minFloat64(best, PointTriDistance(ta[i], tb))
		best = minFloat64(best, PointTriDistance(tb[i], ta))
	}
	if best <= 0 || proofbound.IsNonFinite(best) {
		return 0, offset
	}
	return best * (1 - 1e-12), offset
}

// SegSegDist3 is the distance between two closed 3D segments.
func SegSegDist3(p0, p1, q0, q1 r3.Vec) float64 {
	return segSegOffset(p0, p1, q0, q1).Len()
}

// segSegOffset is the float closest point SegSegDist3 finds on the segment
// p0p1 less the one it finds on q0q1. SegSegDist3 is its length.
func segSegOffset(p0, p1, q0, q1 r3.Vec) r3.Vec {
	u := p1.Sub(p0)
	v := q1.Sub(q0)
	w := p0.Sub(q0)
	a, b, c := u.Dot(u), u.Dot(v), v.Dot(v)
	d, e := u.Dot(w), v.Dot(w)
	den := a*c - b*b
	var s, t float64
	if den <= 0 {
		// Parallel (or a collapsed segment): pin s and solve for t.
		s, t = 0, Clamp01(e, c)
	} else {
		s = Clamp01(b*e-c*d, den)
		t = Clamp01(a*e-b*d, den)
	}
	// Re-clamp against the other segment's ends, the standard two-pass fix.
	if tn := e + s*b; c > 0 {
		t = Clamp01(tn, c)
	}
	if sn := -d + t*b; a > 0 {
		s = Clamp01(sn, a)
	}
	return p0.Add(u.Scale(s)).Sub(q0.Add(v.Scale(t)))
}

// Clamp01 is num/den clamped into [0, 1], or 0 when den <= 0. It returns the
// same bits as math.Max(0, math.Min(1, num/den)) for every input, written as
// comparisons because the race build instruments math.Max and math.Min.
func Clamp01(num, den float64) float64 {
	if den <= 0 {
		return 0
	}
	q := num / den
	switch {
	case q != q:
		// math.Min and math.Max return the canonical NaN, not q's payload.
		return math.NaN()
	case q <= 0:
		// math.Max(0, q) is +0 for q == -0 as well.
		return 0
	case q >= 1:
		return 1
	}
	return q
}

// posInf is math.Inf(1), read once so the hot minimum folds do not rebuild it.
var posInf = math.Inf(1)

// minFloat64 returns the same bits as math.Min(x, y) for every input: the
// canonical NaN when either side is NaN and neither is -Inf, -Inf when either
// is -Inf, and -0 for the pair (-0, +0). The ordered cases use plain
// comparisons because the race build instruments math.Min.
func minFloat64(x, y float64) float64 {
	if x < y {
		return x
	}
	if y < x {
		return y
	}
	if x == y {
		// Equal and nonzero means identical bits. Only the zeros differ.
		if x == 0 && math.Signbit(x) {
			return x
		}
		return y
	}
	// Unordered: at least one NaN.
	if math.IsInf(x, -1) || math.IsInf(y, -1) {
		return math.Inf(-1)
	}
	return math.NaN()
}

// PointBoxDist is the Euclidean distance from a point to an axis-aligned box
// (zero when the point is inside it). It lower-bounds the distance to anything
// the box contains, so it is a sound distance prune for a nearest-facet scan.
//
// It stays out of line so depthBeyond's hint reading and its scan run the same
// compiled code (agent-docs/evaluator-design.md §9).
//
//go:noinline
func PointBoxDist(p r3.Vec, box [2]r3.Vec) float64 {
	axis := func(v, lo, hi float64) float64 {
		switch {
		case v < lo:
			return lo - v
		case v > hi:
			return v - hi
		default:
			return 0
		}
	}
	dx := axis(p.X, box[0].X, box[1].X)
	dy := axis(p.Y, box[0].Y, box[1].Y)
	dz := axis(p.Z, box[0].Z, box[1].Z)
	return math.Sqrt(dx*dx + dy*dy + dz*dz)
}

// PointTriDistance is the distance from a point to a closed triangle: the
// perpendicular foot when it lands inside, otherwise the nearest edge.
//
// It projects along triNormal, the float cross product of the edges, whose
// direction errs by up to about 2^-53 over the sine of the facet's smallest
// angle; the witness depth scan reads depthFacetDistance instead. It stays out
// of line so every caller runs the same compiled code.
//
//go:noinline
func PointTriDistance(p r3.Vec, t [3]r3.Vec) float64 {
	if d, ok := pointTriFoot(p, t, triNormal(t)); ok {
		return d
	}
	best := posInf
	for i := range 3 {
		best = minFloat64(best, pointSegDist3(p, t[i], t[(i+1)%3]))
	}
	return best
}

// pointSegDist3 is the degenerate-first-segment case of SegSegDist3. Non-finite
// projection terms retain the general routine's NaN and infinity behavior.
func pointSegDist3(p, q0, q1 r3.Vec) float64 {
	v := q1.Sub(q0)
	w := p.Sub(q0)
	c := v.Dot(v)
	e := v.Dot(w)
	if proofbound.IsNonFinite(c) || proofbound.IsNonFinite(e) {
		return SegSegDist3(p, p, q0, q1)
	}
	t := Clamp01(e, c)
	return p.Sub(q0.Add(v.Scale(t))).Len()
}

// triNormal is the unnormalised facet normal PointTriDistance projects along.
func triNormal(t [3]r3.Vec) r3.Vec { return t[1].Sub(t[0]).Cross(t[2].Sub(t[0])) }

// pointTriFoot is the perpendicular-foot reading along a normal n of t:
// triNormal(t) for PointTriDistance and the TriTriDistance checks, the depth
// normal for depthFacetDistance. It returns the distance from p to its foot on
// the plane through t[0] normal to n and true when PointInTriangle places the
// foot inside t, and false when the caller falls back to the nearest edge. Every product in it is rounded on its own (r3's explicit
// float64 conversions), so no fused multiply-add can make its value depend on
// the function it is inlined into.
func pointTriFoot(p r3.Vec, t [3]r3.Vec, n r3.Vec) (float64, bool) {
	if nn := n.Dot(n); nn > 0 {
		h := n.Dot(p.Sub(t[0])) / nn
		foot := p.Sub(n.Scale(h))
		if PointInTriangle(foot, t, n) {
			return p.Sub(foot).Len(), true
		}
	}
	return 0, false
}

// footDistance is the distance pointTriFoot returns for a foot it places
// inside the facet whose first corner is t0: the same operations in the same
// order, for n with n.Dot(n) == nn > 0.
func footDistance(p, t0, n r3.Vec, nn float64) float64 {
	h := n.Dot(p.Sub(t0)) / nn
	foot := p.Sub(n.Scale(h))
	return p.Sub(foot).Len()
}

// PointInTriangle reports whether a point already on the triangle's plane lies
// inside it, by the three edge cross products against the facet normal.
func PointInTriangle(p r3.Vec, t [3]r3.Vec, n r3.Vec) bool {
	for i := range 3 {
		if t[(i+1)%3].Sub(t[i]).Cross(p.Sub(t[i])).Dot(n) < 0 {
			return false
		}
	}
	return true
}
