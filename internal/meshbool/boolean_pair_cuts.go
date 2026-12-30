package meshbool

import (
	"context"
	"fmt"
	"maps"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

type pairCutsResult struct {
	CutsA, CutsB       map[int][]Xseg
	BlockedA, BlockedB map[[2]int]struct{}
	Rims               map[string]float64
	// NearRims, set when the first operand records lower figures, is Rims with the lower figure of each point.
	NearRims map[string]float64
	MaxRim   float64
	// FixedRim is the largest bound of an end of an in-plane contact.
	FixedRim float64
	// MinSin is the smallest proven crossing sine over the pair's contact
	// segments, +Inf when none crosses (Stats.MinSin).
	MinSin float64
	// DeepTerm is Stats.DeepTerm.
	DeepTerm float64
	// Contacts is Stats.Contacts.
	Contacts []ContactSite
	// CoplanarA and CoplanarB map each facet of an operand to the facets of
	// the other that form an admitted coplanar pair with it
	// (agent-docs/coplanar-contact-design.md §3.2). Both are nil unless a pair
	// was admitted.
	CoplanarA, CoplanarB map[int][]int
	// CoplanarBounds is coplanarPass.bounds: nil unless a flush pair was admitted.
	CoplanarBounds map[string]float64
	// BandA and BandB are coplanarPass.bandA and bandB: nil unless a separated cap pair was admitted.
	BandA, BandB map[int][]*separatedBand
	// Zones holds the crossing of circle intervals of every flush pair the pass admitted, nil when none
	// (agent-docs/flush-contact-design.md §4.4.1).
	Zones []*zoneCharge
	// Owned holds the exact key of every point the coplanar pass accepted, and
	// is nil unless some pair or edge was admitted.
	Owned map[string]struct{}
	// Legacy is the refusal the pass returns with the coplanar switch off for
	// the same operands, kept for the manifold audit (§5); nil when Owned is
	// empty.
	Legacy error
	// SharedEdges holds the verdict of every shared edge the pass accepted
	// (agent-docs/coplanar-contact-design.md §22); nil when it accepted none.
	SharedEdges map[sharedEdgeKey]sharedEdgeVerdict
}

func pairCuts(ctx context.Context, ma, mb *BoolMesh, memo *ContactMemo, keyOf func(proof.Xpt) string) (pairCutsResult, error) {
	return pairCutsForOperation(ctx, ma, mb, memo, keyOf, OpCut)
}

// roomForSegments returns segs with room for four when it is empty. Most cut
// facets hold three segments or more, and a list that starts at one is copied twice to
// reach three.
func roomForSegments(segs []Xseg) []Xseg {
	if segs == nil {
		return make([]Xseg, 0, 4)
	}
	return segs
}

func pairCutsForOperation(ctx context.Context, ma, mb *BoolMesh, memo *ContactMemo, keyOf func(proof.Xpt) string,
	op OperationKind) (pairCutsResult, error) {
	// Exact contacts, per facet of each operand. Facet boxes prune the pairs.
	cutsA := map[int][]Xseg{}
	cutsB := map[int][]Xseg{}
	var pointTouches []proof.Xpt
	var pointFacets [][2]int
	var pointCoplanar []bool
	var inPlane []PairContact
	// inPlaneRims holds each in-plane contact's RimBound, written to rims only after the contact is decided: an edge
	// the flush rule accepts takes its pair's bound instead (agent-docs/flush-contact-design.md §4.8).
	var inPlaneRims []float64
	// segments lists every segment that cuts a facet, for the bound of the
	// corners between them.
	var segments []rimSegment
	// rims maps each rim vertex (a contact segment's endpoint, by exact key)
	// to the largest RimBound over the facet pairs whose segment ends there.
	rims := map[string]float64{}
	maxRim := 0.0
	minSin := math.Inf(1)
	deepTerm := 0.0
	if ma.Bulge == nil || mb.Bulge == nil {
		deepTerm = math.Inf(1)
	}
	var contactSites []ContactSite
	// touchedA and touchedB are the facets of each operand that meet the
	// other, which the held-mesh gate reads once classification is done.
	var touchedA, touchedB []int
	// coplanar collects the coplanar facet pairs the scan meets, up to
	// maxTouchContacts and then one for each further face pair, so the refusal
	// can say which planes are involved.
	var coplanar []TouchContact
	facePairs := coplanarFacePairs{}
	// The coplanar pass (agent-docs/coplanar-contact-design.md §3.2). refused
	// is set when a coplanar pair holds an inexact facet: that pair, and so the
	// pass, refuses with TouchCoplanar. The legacy lists are the contacts a
	// refusing pass collects for the admitted pairs, edges and points.
	cp := &coplanarPass{coplanarA: map[int][]int{}, coplanarB: map[int][]int{}, owned: map[string]struct{}{}}
	refused := false
	// full reports that the refusal is settled and its list holds
	// maxTouchContacts: the scan then only looks for face pairs it has not met.
	full := func() bool { return refused && len(coplanar) >= maxTouchContacts }
	appendLive := func(side, facet int, seg Xseg) error { //nolint:unparam // the shape the bounded pass shares, whose appends can fail
		if side == 0 {
			cutsA[facet] = append(cutsA[facet], seg)
		} else {
			cutsB[facet] = append(cutsB[facet], seg)
		}
		return nil
	}
	work := 0
	// Facet covers find the candidates: a pair they leave out shares no point (facetCoverScan.appendNear), so it
	// would have classified as no contact and added nothing. The candidates come sorted.
	index, err := mb.pairCover(ctx)
	if err != nil {
		return pairCutsResult{}, err
	}
	cover := newFacetCoverScan(index)
	candidates := make([]int, 0, 64)
	nativeRims := axialRimsFor(ctx, ma, mb)
	contacts := NewContactBatchExecutor(ctx, ma, mb, memo, ContactWorkers(ctx), func(pair ContactPair, c TriContact) error {
		i, j := pair.I, pair.J
		if c.Kind != ContactRegion && full() {
			return nil
		}
		if c.Kind == ContactRegion {
			admitted, err := pairExact(ma, mb, i, j)
			if err != nil {
				return err
			}
			admitted = admitted || seatPair(ma, mb, i, j)
			if !admitted {
				refused = true
			}
			fresh := !facePairs.holds(ma, mb, i, j)
			facePairs.add(ma, mb, i, j)
			if fresh || len(coplanar) < maxTouchContacts {
				coplanar = append(coplanar, coplanarContactOf(ma, mb, i, j))
			}
			if full() {
				return nil
			}
			if admitted {
				return cp.admit(ma, mb, i, j, keyOf, appendLive)
			}
			return nil
		}
		// A contact along a wall's rim against a carrier-exact facet is decided by the seat (§16), not by how
		// finely the wall is held: the held-mesh gate does not read the wall's facet there.
		// A point contact at a rim vertex is a contact on the rim too.
		if !rimOnCarrier(mb, j, c.EdgeB, ma, i) && !rimPointOnCarrier(mb, j, c, ma, i, keyOf) {
			touchedB = append(touchedB, j)
		}
		if !rimOnCarrier(ma, i, c.EdgeA, mb, j) && !rimPointOnCarrier(ma, i, c, mb, j, keyOf) {
			touchedA = append(touchedA, i)
		}
		if c.Kind == ContactPoint {
			pointTouches = append(pointTouches, c.P0)
			pointFacets = append(pointFacets, [2]int{i, j})
			// A coplanar point touch of two exact facets, or of a flush pair, is
			// accepted unless a crossing segment ends there, which the rim map
			// settles below.
			coplanarPoint := false
			if c.Coplanar {
				var err error
				if coplanarPoint, err = pairExact(ma, mb, i, j); err != nil {
					return err
				}
			}
			pointCoplanar = append(pointCoplanar, coplanarPoint)
			return nil
		}
		sin := 0.0
		if c.Sin2 != nil {
			sin = SinLowerBound(c.Sin2)
		}
		rim := rimBoundFromSin(ma.rimSlab(i), mb.rimSlab(j), sin, c.Sin2 != nil)
		rim = trimClearRim(ma, mb, i, j, c, rim)
		native := false
		if nativeRims != nil {
			bound, err := nativeRims.bound(ctx, i, j, c.P0, c.P1, rim)
			if err != nil {
				return err
			}
			rim, native = bound, bound < rim
		}
		// A contact in the plane that separates the operands is a touch of the two caps' outlines, not a crossing: its
		// true point lies within the pair's reach of it in that plane (agent-docs/coplanar-contact-design.md §19.5).
		separated := false
		if r0, ok0 := separatedPoint(ma, c.P0); ok0 {
			if _, ok1 := separatedPoint(ma, c.P1); ok1 {
				rim, separated = r0, true
			}
		}
		maxRim = max(maxRim, rim)
		minSin = min(minSin, sin)
		if !math.IsInf(deepTerm, 1) {
			contactSites = append(contactSites, ContactSite{I: i, J: j, Sin: sin, Box: segmentSite(c.P0, c.P1)})
			bulge := max(ma.Bulge[i], mb.Bulge[j])
			if bulge > 0 {
				deepTerm = max(deepTerm, proofbound.DivUpper(proofbound.AbsSumUpper(bulge, bulge), sin))
			}
		}
		// Few candidate pairs get this far, so the others never read their corners.
		ta, tb := TriCorners(ma, i), TriCorners(mb, j)
		if c.EdgeA >= 0 || c.EdgeB >= 0 {
			// The segment runs ALONG a facet edge. Graze or crossing is not
			// decidable here — hold it for the mesh-level call below.
			inPlane = append(inPlane, PairContact{I: i, J: j, Ta: ta, Tb: tb, C: c})
			inPlaneRims = append(inPlaneRims, rim)
			return nil
		}
		segment := rimSegment{p: [2]proof.Xpt{c.P0, c.P1}, key: [2]string{keyOf(c.P0), keyOf(c.P1)}, facet: [2]int{i, j},
			rim: rim, near: rim, fixed: native, inside: insideFacets(c)}
		if ma.Lower && !native && !separated {
			segment.near = clearRim(ma, mb, i, j, c, rim)
		}
		raiseRim(rims, segment.key[0], rim)
		raiseRim(rims, segment.key[1], rim)
		segments = append(segments, segment)
		cutsA[i] = append(roomForSegments(cutsA[i]), Xseg{
			A: c.P0, B: c.P1,
			AOnEdge: c.P0OnA, BOnEdge: c.P1OnA,
			Partner: tb,
		})
		cutsB[j] = append(roomForSegments(cutsB[j]), Xseg{
			A: c.P0, B: c.P1,
			AOnEdge: c.P0OnB, BOnEdge: c.P1OnB,
			Partner: ta,
		})
		return nil
	})
	contacts.SkipEmpty = true
	if memo != nil {
		// The scan asks for each facet pair once, so an empty memo answers none.
		contacts.NoMemoLookup, contacts.NoMemoStore = memo.untouched(), memo.Closed
	}
	for i := range ma.Tris {
		if err := ctx.Err(); err != nil {
			return pairCutsResult{}, err
		}
		var err error
		if candidates, err = cover.appendNear(candidates[:0], TriCorners(ma, i), ma.Boxes[i], 0, ctx.Err); err != nil {
			return pairCutsResult{}, err
		}
		for _, j := range candidates {
			work++
			if work%256 == 0 {
				if err := ctx.Err(); err != nil {
					return pairCutsResult{}, err
				}
			}
			if !BoxesOverlap(ma.Boxes[i], mb.Boxes[j]) {
				continue
			}
			if full() && facePairs.holds(ma, mb, i, j) {
				continue
			}
			if err := contacts.Add(i, j); err != nil {
				return pairCutsResult{}, err
			}
		}
	}
	if err := contacts.Done(); err != nil {
		return pairCutsResult{}, err
	}
	if refused {
		return pairCutsResult{}, ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchCoplanar, Contacts: coplanar})
	}
	// The held-mesh gate runs on the classification's own answer and before
	// any facet is cut (agent-docs/faceted-vertex-bounds-design.md §5).
	if err := RefuseCoarseHeldContact(ma, 0, touchedA); err != nil {
		return pairCutsResult{}, err
	}
	if err := RefuseCoarseHeldContact(mb, 1, touchedB); err != nil {
		return pairCutsResult{}, err
	}

	// The graze-or-crossing call, made once, OUTSIDE the pair loop: an in-plane
	// facet edge grazes the other operand exactly when the edge's two adjacent
	// facets lie strictly on ONE side of the other facet's plane — the operand's
	// boundary touches the plane and comes back, a tangency no side
	// classification can be proven for. Apexes that STRADDLE the plane are an
	// ordinary crossing: the boundary genuinely passes through, and the segment
	// is a real rim of the result.
	blockedA := map[[2]int]struct{}{}
	blockedB := map[[2]int]struct{}{}
	// acceptShared classifies a contact that runs along an edge of each operand
	// when the certifier vouches for the edge and the exact local arrangement
	// is a strict wedge pair (agent-docs/coplanar-contact-design.md §22). The
	// edge blocks flood fill on both operands; the verdict reaches the
	// manifold check.
	var shared map[sharedEdgeKey]sharedEdgeVerdict
	acceptShared := func(p PairContact) (bool, error) {
		if memo == nil || memo.SharedEdges == nil || p.C.Kind != ContactSegment || p.C.EdgeA < 0 || p.C.EdgeB < 0 {
			return false, nil
		}
		key := sharedEdgeKey{a: edgeKeyOf(ma, p.I, p.C.EdgeA), b: edgeKeyOf(mb, p.J, p.C.EdgeB)}
		if _, ok := shared[key]; !ok {
			vouched, err := memo.SharedEdges.CertifySharedEdge(ctx, p.I, p.C.EdgeA, p.J, p.C.EdgeB)
			if err != nil || !vouched {
				return false, err
			}
			verdict, ok := sharedEdgeWedge(ma, mb, p.I, p.C.EdgeA, p.J, p.C.EdgeB)
			if !ok {
				return false, nil
			}
			if shared == nil {
				shared = map[sharedEdgeKey]sharedEdgeVerdict{}
			}
			shared[key] = verdict
		}
		blockedA[key.a] = struct{}{}
		blockedB[key.b] = struct{}{}
		return true, nil
	}
	// grazes collects the facets of the first operand at every graze, so the
	// refusal can say where the operands touch.
	var grazes []TouchContact
	acceptGraze := func(edge *BoolMesh, facet, edgeIndex int, plane *BoolMesh, planeIndex, otherEdge int,
		p PairContact) (bool, error) {
		if op != OpCut && otherEdge < 0 {
			ok, err := containedGraze(ctx, edge, facet, edgeIndex, plane, planeIndex, nil)
			if err != nil {
				return false, err
			}
			if ok {
				if len(grazes) < maxTouchContacts {
					grazes = append(grazes, touchOf(ma, mb, p.I, p.J))
				}
				return true, nil
			}
		}
		return acceptShared(p)
	}
	// realGraze is set by a graze no coplanar patch accounts for; only then
	// do the grazes refuse, and the refusal lists every contact in order.
	realGraze := false
	// accepting holds, for each in-plane contact an edge rule accepted, the coplanar facet pair that accepted it.
	accepting := make([][2]int, len(inPlane))
	for i := range accepting {
		accepting[i] = [2]int{-1, -1}
	}
	for i, p := range inPlane {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return pairCutsResult{}, err
			}
		}
		// skipCut is set by an edge that bounds an admitted coplanar patch: the
		// segment runs on the facet's own edge and the admitted pair already
		// cut the partner.
		skipCut, grazed := false, false
		if p.C.EdgeA >= 0 {
			key, side, adjacent, err := EdgeSide(ma, p.I, p.C.EdgeA, p.Tb)
			if err != nil {
				return pairCutsResult{}, err
			}
			accept := false
			if side == EdgeCoplanarBounded {
				// The wall's rim on a flush face is an outline edge of it, which the flush verdict covers
				// (agent-docs/flush-contact-design.md §4.6).
				if accept, err = inPlaneEdgeAdmitted(ma, mb, p.I, p.J, adjacent, p.J); err != nil {
					return pairCutsResult{}, err
				}
				accept = accept || rimEdge(ma, p.I, p.C.EdgeA) && slices.Contains(cp.coplanarA[adjacent], p.J)
			}
			if accept {
				if err := cp.acceptEdge(p, adjacent, p.J, keyOf); err != nil {
					return pairCutsResult{}, err
				}
				accepting[i] = [2]int{adjacent, p.J}
				skipCut, grazed = true, true
			} else if side == EdgeGraze && p.C.EdgeB >= 0 && separatedEdge(ma, p.I, p.C.EdgeA) {
				// Both rims lie in the plane that separates the operands (agent-docs/coplanar-contact-design.md §19.6).
				cp.acceptSeparated(p, keyOf)
				skipCut, grazed = true, true
			} else if side == EdgeGraze {
				accepted, err := acceptGraze(ma, p.I, p.C.EdgeA, mb, p.J, p.C.EdgeB, p)
				if err != nil {
					return pairCutsResult{}, err
				}
				if accepted {
					ma.SkippedCorner = true
					continue
				}
				if len(grazes) < maxTouchContacts {
					grazes = append(grazes, touchOf(ma, mb, p.I, p.J))
				}
				realGraze = true
				continue
			} else if side != EdgeCrossing {
				if len(grazes) < maxTouchContacts {
					grazes = append(grazes, touchOf(ma, mb, p.I, p.J))
				}
				realGraze = true
				continue
			} else {
				blockedA[key] = struct{}{}
			}
		}
		if p.C.EdgeB >= 0 {
			key, side, adjacent, err := EdgeSide(mb, p.J, p.C.EdgeB, p.Ta)
			if err != nil {
				return pairCutsResult{}, err
			}
			accept := false
			if side == EdgeCoplanarBounded {
				if accept, err = inPlaneEdgeAdmitted(ma, mb, p.I, p.J, p.I, adjacent); err != nil {
					return pairCutsResult{}, err
				}
				accept = accept || rimEdge(mb, p.J, p.C.EdgeB) && slices.Contains(cp.coplanarA[p.I], adjacent)
			}
			if accept {
				if err := cp.acceptEdge(p, p.I, adjacent, keyOf); err != nil {
					return pairCutsResult{}, err
				}
				accepting[i] = [2]int{p.I, adjacent}
				skipCut, grazed = true, true
			} else if side == EdgeGraze && p.C.EdgeA >= 0 && separatedEdge(mb, p.J, p.C.EdgeB) {
				cp.acceptSeparated(p, keyOf)
				skipCut, grazed = true, true
			} else if side == EdgeGraze {
				accepted, err := acceptGraze(mb, p.J, p.C.EdgeB, ma, p.I, p.C.EdgeA, p)
				if err != nil {
					return pairCutsResult{}, err
				}
				if accepted {
					ma.SkippedCorner = true
					continue
				}
				if len(grazes) < maxTouchContacts {
					grazes = append(grazes, touchOf(ma, mb, p.I, p.J))
				}
				realGraze = true
				continue
			} else if side != EdgeCrossing {
				if len(grazes) < maxTouchContacts {
					grazes = append(grazes, touchOf(ma, mb, p.I, p.J))
				}
				realGraze = true
				continue
			} else {
				blockedB[key] = struct{}{}
			}
		}
		if grazed && len(grazes) < maxTouchContacts {
			// The refusal the pair gives with no accepted edge records one
			// graze per contact, however many of its edges graze.
			grazes = append(grazes, touchOf(ma, mb, p.I, p.J))
		}
		if skipCut {
			ma.SkippedCorner = true
			continue
		}
		segments = append(segments, rimSegment{p: [2]proof.Xpt{p.C.P0, p.C.P1}, key: [2]string{keyOf(p.C.P0), keyOf(p.C.P1)},
			facet: [2]int{p.I, p.J}, rim: inPlaneRims[i], near: inPlaneRims[i]})
		// A crossing segment subdivides whichever facet does NOT already own it
		// as an edge — a segment lying along a facet's own boundary cuts nothing
		// off it. Its regions classify by exact parity, never by the partner
		// facet's plane: the other operand's boundary there is the DIHEDRAL
		// between two facets, and one plane of it decides nothing.
		if p.C.EdgeA < 0 {
			cutsA[p.I] = append(cutsA[p.I], Xseg{
				A: p.C.P0, B: p.C.P1,
				AOnEdge: p.C.P0OnA, BOnEdge: p.C.P1OnA,
				Partner: p.Tb, ViaParity: true, EdgeCrossing: true,
			})
		}
		if p.C.EdgeB < 0 {
			cutsB[p.J] = append(cutsB[p.J], Xseg{
				A: p.C.P0, B: p.C.P1,
				AOnEdge: p.C.P0OnB, BOnEdge: p.C.P1OnB,
				Partner: p.Ta, ViaParity: true, EdgeCrossing: true,
			})
		}
	}

	ends, fixedRim := make([]inPlaneEnd, 0, 2*len(inPlane)), 0.0
	for i, p := range inPlane {
		for _, x := range [2]proof.Xpt{p.C.P0, p.C.P1} {
			ends = append(ends, inPlaneEnd{key: keyOf(x), rim: inPlaneRims[i], pair: accepting[i]})
		}
		fixedRim = max(fixedRim, inPlaneRims[i])
	}
	settleInPlaneRims(rims, ends, cp.pairBounds)
	if op == OpUnion && ma.RimLimit > 0 && !realGraze && len(cp.owned) == 0 {
		// A point touch no segment ends at may still turn out to be a contact, and that refusal starts a move
		// (agent-docs/gap-tolerance-design.md §5.2). Settling the corners only adds to rims.
		open := slices.ContainsFunc(pointTouches, func(p proof.Xpt) bool {
			_, ok := rims[keyOf(p)]
			return !ok
		})
		if err := RefuseRimPastPair(maxRim, ma.RimLimit); err != nil && !open {
			return pairCutsResult{}, ExpectedBoolean(BooleanExpectedUnsupported, err)
		}
	}
	if ma.Lower {
		ma.Corners.near = map[string]float64{}
	}
	unproven, err := settleRimCorners(ctx, ma, mb, segments, cp.bounds, op, func(key string, rim float64) error {
		if prev, ok := rims[key]; ok && rim > prev {
			ma.Corners.before(key, prev)
		}
		raiseRim(rims, key, rim)
		return nil
	}, nil)
	if err != nil {
		return pairCutsResult{}, err
	}
	ma.UnprovenCorner = ma.UnprovenCorner || unproven

	if realGraze {
		if len(coplanar) > 0 {
			// The pair always refused its coplanar contacts first, and the
			// retry reads that refusal.
			return pairCutsResult{}, ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchCoplanar, Contacts: coplanar})
		}
		return pairCutsResult{}, ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchGraze, Contacts: grazes})
	}
	cp.legacyGrazes = grazes

	// A point contact is legitimate only as the endpoint of some crossing
	// segment (a chain passing exactly through a vertex). An isolated one is a
	// tangency the boolean cannot classify: the operands pinch at a point, and
	// stitching it would emit a non-manifold result — refuse, never a wrong mesh.
	if len(pointTouches) > 0 {
		// every lists each point contact no crossing segment ends at, in order,
		// the accepted ones too, so a refusal reads as it does with none accepted.
		var every []TouchContact
		isolated := false
		// A point a coplanar pair of exact facets touches is owned whatever the
		// order its contacts arrive in.
		for k, p := range pointTouches {
			if pointCoplanar[k] {
				if _, ok := rims[keyOf(p)]; !ok {
					cp.owned[keyOf(p)] = struct{}{}
				}
			}
		}
		for k, p := range pointTouches {
			key := keyOf(p)
			if _, ok := rims[key]; ok {
				continue
			}
			if len(every) < maxTouchContacts {
				every = append(every, touchOf(ma, mb, pointFacets[k][0], pointFacets[k][1]))
			}
			// A point in the plane that separates the operands is where the two caps' outlines touch
			// (agent-docs/coplanar-contact-design.md §19.6).
			if _, ok := separatedPoint(ma, p); ok {
				cp.owned[key] = struct{}{}
				continue
			}
			seat, err := seatPoint(ma, mb, pointFacets[k][0], pointFacets[k][1])
			if err != nil {
				return pairCutsResult{}, err
			}
			if seat {
				_, owned := cp.owned[key]
				if pointCoplanar[k] || owned {
					cp.owned[key] = struct{}{}
					continue
				}
			}
			isolated = true
		}
		if isolated {
			if len(coplanar) > 0 {
				return pairCutsResult{}, ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchCoplanar, Contacts: coplanar})
			}
			return pairCutsResult{}, ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchPoint, Contacts: every})
		}
		cp.legacyPoints = every
	}

	res := pairCutsResult{CutsA: cutsA, CutsB: cutsB, BlockedA: blockedA, BlockedB: blockedB, Rims: rims,
		MaxRim: maxRim, FixedRim: fixedRim, MinSin: minSin, DeepTerm: deepTerm, Contacts: contactSites}
	if ma.Lower {
		res.NearRims = maps.Clone(rims)
		lowerClearRims(res.NearRims, ma.Corners.near, ends, cp.bounds)
		ma.Corners.near = nil
	}
	if len(cp.coplanarA) > 0 {
		res.CoplanarA, res.CoplanarB = cp.coplanarA, cp.coplanarB
		res.CoplanarBounds = cp.bounds
		res.BandA, res.BandB = cp.bandA, cp.bandB
		res.Zones = cp.zones
	}
	if len(cp.owned) > 0 {
		res.Owned = cp.owned
		res.Legacy = cp.legacy(coplanar)
	}
	res.SharedEdges = shared
	return res, nil
}

// segmentSite is a float box that holds the exact contact segment p0–p1:
// each rounded endpoint is within half an ulp, which one ulp outward covers.
func segmentSite(p0, p1 proof.Xpt) [2]r3.Vec {
	a, b := p0.Vec(), p1.Vec()
	inf := math.Inf(1)
	return [2]r3.Vec{
		{X: math.Nextafter(math.Min(a.X, b.X), -inf), Y: math.Nextafter(math.Min(a.Y, b.Y), -inf), Z: math.Nextafter(math.Min(a.Z, b.Z), -inf)},
		{X: math.Nextafter(math.Max(a.X, b.X), inf), Y: math.Nextafter(math.Max(a.Y, b.Y), inf), Z: math.Nextafter(math.Max(a.Z, b.Z), inf)},
	}
}

// isExact reports whether facet t is exact (BoolMesh.Exact); a mesh that never
// had its facets read has none.
func (bm *BoolMesh) isExact(t int) bool { return bm.Exact != nil && bm.Exact[t] }

// containedGraze proves the exact convex wedge at edge k lies inside the
// material side of the exact opposing facet. EdgeSide has already proved
// both apexes lie strictly on the same side of that facet's plane.
func containedGraze(ctx context.Context, edgeMesh *BoolMesh, facet, k int, planeMesh *BoolMesh, plane int,
	budget *proofbound.ReplayBudget) (bool, error) {
	var twin int
	var ok bool
	if budget != nil {
		var err error
		twin, ok, err = edgeMesh.twinFacetReplay(ctx, facet, k)
		if err != nil {
			return false, err
		}
	} else {
		twin, ok = edgeMesh.TwinFacet(facet, k)
	}
	if !ok || !edgeMesh.isExact(facet) || !edgeMesh.isExact(twin) || !planeMesh.isExact(plane) {
		return false, nil
	}
	tri, other := edgeMesh.Tris[facet], edgeMesh.Tris[twin]
	u, v := tri[k], tri[(k+1)%3]
	apex := tri[(k+2)%3]
	twinApex := other[0] + other[1] + other[2] - u - v
	sign := func(m *BoolMesh, f int, pointMesh *BoolMesh, point int) (int, error) {
		t := m.Tris[f]
		a, b, c, d := m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]], pointMesh.Verts[point]
		if budget != nil {
			return proof.ReplayOrientSignPrepared(ctx, a, b, c, d, m.Xverts[t[0]], pointMesh.Xverts[point], m.Norms[f], budget)
		}
		return proof.OrientSignPrepared(a, b, c, d, m.Xverts[t[0]], pointMesh.Xverts[point], m.Norms[f]), nil
	}
	material, err := sign(planeMesh, plane, edgeMesh, apex)
	if err != nil || material >= 0 {
		return false, err
	}
	convex, err := sign(edgeMesh, facet, edgeMesh, twinApex)
	return convex < 0, err
}

// coplanarPass is the state of the exact coplanar pass over one pairCuts call
// (agent-docs/coplanar-contact-design.md §3.2–§3.3).
type coplanarPass struct {
	// Allocate this on the first clip. Non-coplanar pairs need no projection scratch.
	clipProjection *clipProjectionScratch
	// twin reads the facet across an edge, and charge meters the exact work of
	// the bounded replay pass; both are nil for the live pass, which reads the
	// operand's own owner table and meters nothing.
	twin                 func(m *BoolMesh, f, k int) (int, bool, error)
	charge               func(n uint64) error
	reserve              func(n uint64) error
	coplanarA, coplanarB map[int][]int
	owned                map[string]struct{}
	// bounds holds, by exact key, the bound of every point a flush pair's clip placed: the largest over such pairs of
	// both facets' FacetBound and the pair's crossing bound (agent-docs/flush-contact-design.md §4.8). An exact pair
	// records none.
	bounds map[string]float64
	// pairBounds holds the same bound by facet pair and key: what the pair (a, b) recorded for that point alone.
	pairBounds map[pairPoint]float64
	// bandA and bandB hold, for each facet of an operand that a separated cap pair admitted, that pair's band: a piece
	// the side pass keeps near it takes the pair's reach (separatedBand.raise, agent-docs/coplanar-contact-design.md
	// §19.5).
	bandA, bandB map[int][]*separatedBand
	// zones holds the crossings of the admitted flush pairs once each, in admission order.
	zones []*zoneCharge
	// legacyGrazes and legacyPoints are the contacts the switch-off pass would
	// have collected for what this pass accepted; the coplanar facet pairs
	// themselves are pairCuts' own list.
	legacyGrazes, legacyPoints []TouchContact
}

// admit records the admitted coplanar pair (i, j): it inserts each operand's
// patch-boundary edges, clipped to the other facet, as cuts, and owns the
// clipped end points.
func (cp *coplanarPass) admit(ma, mb *BoolMesh, i, j int, keyOf func(proof.Xpt) string, appendCut func(side, facet int, seg Xseg) error) error {
	cp.coplanarA[i] = append(cp.coplanarA[i], j)
	cp.coplanarB[j] = append(cp.coplanarB[j], i)
	record := func(Xseg) {}
	stableOutline := ma.isExact(i) && mb.isExact(j)
	if !stableOutline {
		verdict, err := flushVerdict(ma, mb, i, j)
		if err != nil {
			return err
		}
		if verdict.Separated {
			cp.bandA = addBand(cp.bandA, i, verdict.Band)
			cp.bandB = addBand(cp.bandB, j, verdict.Band)
		} else if verdict.Clear {
			stableOutline = verdict.StableOutline
			cp.addZones(verdict.Charges)
			b := max(ma.FacetBound[i], mb.FacetBound[j], verdict.Cross)
			record = func(seg Xseg) {
				if cp.bounds == nil {
					cp.bounds = map[string]float64{}
					cp.pairBounds = map[pairPoint]float64{}
				}
				for _, p := range [2]proof.Xpt{seg.A, seg.B} {
					k := keyOf(p)
					cp.bounds[k] = max(cp.bounds[k], b)
					pk := pairPoint{a: i, b: j, key: k}
					cp.pairBounds[pk] = max(cp.pairBounds[pk], b)
				}
			}
		}
	}
	if err := cp.clipEdges(mb, j, ma, i, stableOutline, keyOf, func(seg Xseg) error {
		record(seg)
		return appendCut(0, i, seg)
	}); err != nil {
		return err
	}
	return cp.clipEdges(ma, i, mb, j, stableOutline, keyOf, func(seg Xseg) error {
		record(seg)
		return appendCut(1, j, seg)
	})
}

// addZones records the zones of an admitted flush pair once: every facet pair of one face pair carries the same
// memoised pointers.
func (cp *coplanarPass) addZones(zones []*zoneCharge) {
	for _, z := range zones {
		if !slices.Contains(cp.zones, z) {
			cp.zones = append(cp.zones, z)
		}
	}
}

// inPlaneEdgeAdmitted is the in-plane edge rule of agent-docs/coplanar-contact-design.md §3.3 for the edge contact of
// facet i of ma and facet j of mb: both facets exact, or the coplanar facets a of ma and b of mb, one of which is the
// edge's in-plane neighbour, on a flush pair (agent-docs/flush-contact-design.md §4.6).
func inPlaneEdgeAdmitted(ma, mb *BoolMesh, i, j, a, b int) (bool, error) {
	if ma.isExact(i) && mb.isExact(j) {
		return true, nil
	}
	return flushPair(ma, mb, a, b)
}

// clipEdges clips the patch-boundary edges of facet src of from to the closed
// facet dst of into and appends each surviving piece to cuts[dst].
func (cp *coplanarPass) clipEdges(from *BoolMesh, src int, into *BoolMesh, dst int, stableOutline bool, keyOf func(proof.Xpt) string, add func(Xseg) error) error {
	xs, xd := XtriCorners(from, src), XtriCorners(into, dst)
	partner := TriCorners(from, src)
	exactClipFace := uint16(0)
	if id := from.Src[src]; stableOutline && id < math.MaxUint16 {
		exactClipFace = uint16(id) + 1
	}
	for k := range 3 {
		boundary, err := cp.patchBoundary(from, src, k)
		if err != nil {
			return err
		}
		if !boundary {
			continue
		}
		if cp.charge != nil {
			if err := cp.charge(coplanarClipWork); err != nil {
				return err
			}
		}
		if cp.clipProjection == nil {
			cp.clipProjection = new(clipProjectionScratch)
		}
		piece, ok, err := cp.clipProjection.clip([2]proof.Xpt{xs[k], xs[(k+1)%3]}, xd, into.Norms[dst])
		if err != nil {
			return err
		}
		if !ok {
			continue
		}
		if cp.reserve != nil {
			// A kept piece holds a cut and two owned keys.
			if err := cp.reserve(8); err != nil {
				return err
			}
		}
		if err := add(Xseg{
			A: piece.P0, B: piece.P1,
			AOnEdge: piece.P0OnA, BOnEdge: piece.P1OnA,
			Partner: partner, ViaParity: true, ExactClipFace: exactClipFace,
		}); err != nil {
			return err
		}
		cp.owned[keyOf(piece.P0)] = struct{}{}
		cp.owned[keyOf(piece.P1)] = struct{}{}
	}
	return nil
}

// coplanarClipWork is the work a bounded pass charges for one exact clip of an
// edge to a triangle.
const coplanarClipWork = 512

// patchBoundary is patchBoundaryEdge through the pass's own twin lookup.
func (cp *coplanarPass) patchBoundary(m *BoolMesh, f, k int) (bool, error) {
	return patchBoundaryEdgeBy(m, f, k, cp.twin)
}

// patchBoundaryEdgeBy reports whether edge k of facet f bounds a planar patch of
// its operand: the facet across it is not coplanar with f. An edge between two
// coplanar facets is a triangulation diagonal and is never inserted
// (agent-docs/coplanar-contact-design.md §3.2).
func patchBoundaryEdgeBy(m *BoolMesh, f, k int, lookup func(m *BoolMesh, f, k int) (int, bool, error)) (bool, error) {
	var twin int
	var ok bool
	if lookup != nil {
		var err error
		twin, ok, err = lookup(m, f, k)
		if err != nil {
			return false, err
		}
	} else {
		twin, ok = m.TwinFacet(f, k)
	}
	if !ok {
		return false, fmt.Errorf(`%w: a coplanar facet edge has no twin facet`, decaderr.ErrBooleanFailed)
	}
	t, tt := m.Tris[f], m.Tris[twin]
	u, v := t[k], t[(k+1)%3]
	apex := m.Verts[tt[0]+tt[1]+tt[2]-u-v]
	return proof.OrientSign(m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]], apex) != 0, nil
}

// acceptEdge accepts an in-plane edge that bounds a coplanar patch (§3.3). The
// facet of the first operand is a, of the second b; adjacent is the facet of
// the edge's own operand that lies in the plane, and the pair it forms with the
// partner facet must be one the pair pass admitted. It owns the contact segment's end points.
func (cp *coplanarPass) acceptEdge(p PairContact, a, b int, keyOf func(proof.Xpt) string) error {
	if cp.charge != nil {
		// Two exact keys and two owned entries.
		if err := cp.charge(128); err != nil {
			return err
		}
		if err := cp.reserve(4); err != nil {
			return err
		}
	}
	recorded := cp.coplanarA[a]
	if !slices.Contains(recorded, b) {
		return fmt.Errorf(`%w: an in-plane edge bounds a coplanar patch no admitted pair recorded`, decaderr.ErrBooleanFailed)
	}
	cp.owned[keyOf(p.C.P0)] = struct{}{}
	cp.owned[keyOf(p.C.P1)] = struct{}{}
	return nil
}

// addBand records band for facet f in bands, once, and returns bands.
func addBand(bands map[int][]*separatedBand, f int, band *separatedBand) map[int][]*separatedBand {
	if band == nil {
		return bands
	}
	if bands == nil {
		bands = map[int][]*separatedBand{}
	}
	if !slices.Contains(bands[f], band) {
		bands[f] = append(bands[f], band)
	}
	return bands
}

// acceptSeparated owns the two ends of an edge contact between two rims that lie in the plane separating the operands
// (agent-docs/coplanar-contact-design.md §19.6).
func (cp *coplanarPass) acceptSeparated(p PairContact, keyOf func(proof.Xpt) string) {
	cp.owned[keyOf(p.C.P0)] = struct{}{}
	cp.owned[keyOf(p.C.P1)] = struct{}{}
}

// legacy is the refusal the pass returns with the switch off for the contacts
// this one accepted, in that pass's order: coplanar facet pairs, then edge
// grazes, then isolated points (§5).
func (cp *coplanarPass) legacy(coplanar []TouchContact) error {
	switch {
	case len(coplanar) > 0:
		return ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchCoplanar, Contacts: coplanar})
	case len(cp.legacyGrazes) > 0:
		return ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchGraze, Contacts: cp.legacyGrazes})
	case len(cp.legacyPoints) > 0:
		return ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: touchPoint, Contacts: cp.legacyPoints})
	}
	return nil
}

// pairPoint names a point a coplanar facet pair (a of the first operand, b of the second) clipped.
type pairPoint struct {
	a, b int
	key  string
}

// inPlaneEnd is one end of an in-plane contact: its exact key, its RimBound, and the coplanar facet pair whose edge rule
// accepted it ({-1, -1} when none did).
type inPlaneEnd struct {
	key  string
	rim  float64
	pair [2]int
}

// settleInPlaneRims writes each in-plane contact end's bound to rims, keeping the largest per key. An end that a flush
// pair's edge rule accepted lies on an outline edge of that pair (agent-docs/flush-contact-design.md §4.6), and when
// that same pair's clip recorded the point (§4.8) the end takes that pair's bound in place of its grazing RimBound.
// Every other end keeps its RimBound: a bound another pair recorded for the same point says nothing about this one.
func settleInPlaneRims(rims map[string]float64, ends []inPlaneEnd, pairBounds map[pairPoint]float64) {
	for _, e := range ends {
		rim := e.rim
		if b, ok := pairBounds[pairPoint{a: e.pair[0], b: e.pair[1], key: e.key}]; ok {
			rim = b
		}
		raiseRim(rims, e.key, rim)
	}
}

// raiseRim records rim for key k, keeping the largest.
func raiseRim(rims map[string]float64, k string, rim float64) {
	if prev, ok := rims[k]; !ok || rim > prev {
		rims[k] = rim
	}
}
