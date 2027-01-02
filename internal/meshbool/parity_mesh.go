package meshbool

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"

	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/r3"
)

// AxisRays is the deterministic retry list for the parity test: the six
// axis-aligned directions. axis names the swept coordinate, dir its sense,
// and (u, v) the two projection coordinates.
var AxisRays = [6]struct {
	Axis, U, V int
	Dir        int
}{
	{0, 1, 2, 1}, {0, 1, 2, -1},
	{1, 2, 0, 1}, {1, 2, 0, -1},
	{2, 0, 1, 1}, {2, 0, 1, -1},
}

// CoordOf reads one coordinate of a float vertex by axis index.
func CoordOf(v r3.Vec, axis int) float64 {
	switch axis {
	case 0:
		return v.X
	case 1:
		return v.Y
	default:
		return v.Z
	}
}

// RatCoordOf materialises one exact coordinate of p as a big.Rat, by axis
// index — the projection into Xp2's own (untouched) rational domain. This is
// the one place a homogeneous coordinate pays a normalisation to become a
// value; a sign-only reader wants XIntCoordOf instead.
func RatCoordOf(p proof.Xpt, axis int) *big.Rat {
	switch axis {
	case 0:
		return proof.RatFrac(new(big.Rat), p.X, p.W)
	case 1:
		return proof.RatFrac(new(big.Rat), p.Y, p.W)
	default:
		return proof.RatFrac(new(big.Rat), p.Z, p.W)
	}
}

// XIntCoordOf reads one coordinate's raw homogeneous numerator by axis index,
// with no normalisation at all: since the denominator (p.w) is always
// positive, this integer's sign already IS the coordinate's sign, which is
// what every sign-only reader in this file actually wants.
func XIntCoordOf(p proof.Xpt, axis int) *big.Int {
	switch axis {
	case 0:
		return p.X
	case 1:
		return p.Y
	default:
		return p.Z
	}
}

// ParityMesh is one mesh's vertex-projection cache for the parity kernel: the
// mesh's own vertex and facet buffers, held by reference, plus one lazily
// filled projection slice per swept axis.
//
// A cache belongs to ONE prepared operand within ONE operation. Every path that
// holds one — KeepSide, ClassifyRegion, and the near-miss depth witness scan —
// runs serially on its caller's goroutine, so an entry is never read while
// another goroutine writes it. There is deliberately no global, no pool and no
// Document field: a cache outliving its operation would outlive the buffers it
// projects.
//
// An entry is IMMUTABLE once initialized. Cross2xSign and Cross2x only read an
// Xp2's rationals — neither ever uses one as an arithmetic destination — so a
// projection shared across every query of this mesh classifies exactly as the
// fresh per-facet copy it replaces.
type ParityMesh struct {
	replayAxes [3]*replayParityAxis
	Verts      []r3.Vec
	Tris       [][3]int
	// exactVerts and exactNorms borrow the exact geometry of a BoolMesh when
	// parity is part of Boolean evaluation. They are immutable for the same
	// operation lifetime as the mesh. Standalone NewParityMesh callers leave
	// them nil and classifyFacet builds the exact geometry on demand.
	exactVerts []proof.Xpt
	exactNorms []proof.Xpt
	// obliqueBoxes borrows the prepared operand's immutable facet boxes.
	// obliqueScales holds each box's maximum absolute coordinate, floored at 1.
	obliqueBoxes  [][2]r3.Vec
	obliqueScales []float64
	obliqueMu     sync.Mutex
	// projections[axis][vi] is vertex vi projected onto the plane a ray
	// sweeping axis leaves. Both rays of an axis carry the same (u, v) pair
	// (AxisRays), so one slot per axis serves both senses. A slot stays nil
	// until that axis is first swept, and within a slot a nil u marks an entry
	// still unfilled: a materialized projection's coordinates are always
	// non-nil rationals, an exact zero included, so the two states never alias.
	Projections [3][]Xp2
	// boxes[axis][ti] is facet ti's projected box on that same plane, filled
	// on the facet's first visit for that axis and immutable from there. A
	// slot stays nil until the axis is first swept, and ParityFacetBox.built
	// marks an individual entry filled.
	Boxes [3][]ParityFacetBox
	// unfiltered turns the projected-box rejection off, leaving every query to
	// the exact sign tests alone. It exists so a differential test can run the
	// same query both ways and require the same answer; nothing in production
	// sets it.
	Unfiltered bool
	// index[axis] is that axis's parity index, built by MeshParityAllContext
	// after ParityIndexDeferScans completed finite, box-filtered plain queries
	// on that axis; indexBuilt marks the attempt, since a mesh the grid would
	// not help keeps a nil index. plainScans counts those completed queries.
	index      [3]*ParityIndex
	indexBuilt [3]bool
	plainScans [3]int
	// maxMemberships overrides ParityIndexMaxMemberships when positive; only
	// tests set it.
	maxMemberships int
	// singleUse marks a cache MeshParityContext prepares for one query. Its
	// plain scan builds each facet's box into a local value instead of Boxes:
	// a box is a pure function of the mesh, the axis and the facet, so a
	// rebuilt box equals a stored one, and a single query reads a facet's box
	// on one axis once per ray, never often enough to repay the slice.
	singleUse bool
}

// ParityIndexDeferScans is the number of completed finite, box-filtered plain
// scans on one axis after which MeshParityAllContext builds that axis's parity
// index. Which path answers a query never changes the answer. A boolean cut of a
// large blank by a small tool asks a handful of queries, so building the index
// on the second sweep cost more than the scans it saved.
const ParityIndexDeferScans = 16

// ParityAreaErrCoef and ParityAreaFloor bound projectedFacetBox's own float
// evaluation of the projected area. The true forward error of a 2x2
// determinant over float64 inputs is a few units in the last place of its
// permanent, so the relative coefficient carries about three decades of
// margin — enough to cover the rounding of the permanent and the threshold
// themselves. The floor is one absolute term for the gradual-underflow crumbs
// a relative bound cannot speak for: each is at most 2⁻¹⁰⁷⁵ and there are a
// handful, so 2⁻¹⁰⁰⁰ dominates them together.
const (
	ParityAreaErrCoef = 1e-12
	ParityAreaFloor   = 0x1p-1000
)

// ParityFacetBox is one facet's projection onto the plane a ray sweeping some
// axis leaves, reduced to a coordinate box plus the one fact that makes the box
// usable as a rejection filter.
//
// The bounds are EXACT, not an outward enclosure. A parity mesh's vertices are
// float64 coordinates and a projection just selects two of them, so each bound
// IS one of the triangle's own coordinates with no rounding to widen. The query
// side is what rounds: Xp2 caches its rational coordinate's nearest float
// (NewXP2), and round-to-nearest is monotone — x ≤ y implies rn(x) ≤ rn(y) — so
// rn(q) strictly past a bound proves q strictly past it exactly. The converse
// never holds, which is why equality decides nothing and falls through to the
// exact predicate.
//
// nondegenerate records that the projected triangle's area is provably nonzero,
// and without it the box says nothing about the answer.
// MeshParityPreparedContext turns a strict separation into a `continue` only
// because the three edge signs of a nondegenerate triangle cannot all be
// non-positive — they sum to twice its signed area — so a point outside it
// always shows the loop both a negative and a positive sign. A projection that
// collapses to a segment sums to zero instead, and every point on that
// segment's LINE, however far outside this box, makes all three signs vanish
// and the ray AMBIGUOUS. Skipping such a facet would drop an ambiguity the
// reference path reports, so a facet whose projected area cannot be proven
// nonzero is filtered only in the one case AxisSegment names.
//
// AxisSegment marks a facet whose projection is a segment of nonzero length on
// a line of constant u or of constant v (exactly one of MinU == MaxU and
// MinV == MaxV holds, and the exact area is zero). It is false for every other
// box, including every box a replay tree merges.
type ParityFacetBox struct {
	MinU, MaxU, MinV, MaxV float64
	Nondegenerate          bool
	Built                  bool
	AxisSegment            bool
}

// rejects reports whether a query projected to (fu, fv) provably lies strictly
// outside this facet's projection. The caller owes it a finite (fu, fv) —
// MeshParityPreparedContext checks the query's own floatFinite once per scan
// rather than once per facet.
//
// An AxisSegment box rejects every query off its line, and only those. The
// proof that classifyFacet returns facetOutside for such a query, whichever
// way the facet's signs fall, runs as follows.
//
// Say the line is v = c, the facet's projected corners are (ua, c), (ub, c)
// and (uc, c), and the query's exact projection is (qu, qv). Every projected
// coordinate is a float lifted exactly (newXP2FromFloats), so Cross2xSign over
// them is exact, and for a segment on v = c
//
//	s1 = sign((ub − ua)·(qv − c)),
//	s2 = sign((uc − ub)·(qv − c)),
//	s3 = sign((ua − uc)·(qv − c)).
//
// Let d1 = ub − ua, d2 = uc − ub, d3 = ua − uc, and σ = sign(qv − c). The
// differences sum to zero. They are not all zero, because MinU < MaxU for a
// segment of nonzero length. A nonzero set of reals that sums to zero has a
// positive member and a negative member. If σ ≠ 0, then s1, s2, s3 are the
// signs of d1, d2, d3 times σ, so the three signs include a positive and a
// negative one: classifyFacet returns facetOutside, either at once when
// s1·s2 < 0 or after s3, on the neg && pos test. Neither return reads the
// facet's normal, so it does not matter whether the facet is parallel to the
// ray. The same argument holds for a line u = const with the roles of u and v
// swapped, because the sign of (b − a) × (q − a) then is −(vb − va)·(qu − c).
//
// The query's float fv is the nearest float to qv, and round-to-nearest is
// monotone. The line's c is a float, so qv = c implies fv = c. The test
// fv ≠ c therefore proves qv ≠ c, and so σ ≠ 0. The converse does not hold,
// so a query with fv == c is never rejected: it reaches classifyFacet, which
// may report it ambiguous.
//
// A rejected facet is exactly one the scan would have continued past, so the
// order of the remaining facets, and the facet at which an ambiguity is first
// seen, do not change.
func (b *ParityFacetBox) Rejects(fu, fv float64) bool {
	if b.AxisSegment {
		if b.MinV == b.MaxV {
			return fv != b.MinV
		}
		return fu != b.MinU
	}
	return b.Nondegenerate &&
		(fu < b.MinU || fu > b.MaxU || fv < b.MinV || fv > b.MaxV)
}

// BuildFacetBox builds facet ti's box on the (u, v) plane a ray sweeping axis
// leaves. A non-finite coordinate leaves nondegenerate false: the box would not
// bound anything, and an unusable box costs only the rejections it does not
// make.
//
// The area is decided adaptively, the same discipline as OrientSign: a float
// determinant whose magnitude clears its own error bound proves the sign;
// inside that bound projectedAreaSign settles the exact sign from the floats
// when it can; and anything left falls back to the exact 2D cross over the
// cached projections. The exact legs are what a coarse tessellation needs — a
// thin facet's float determinant can sit inside the bound while its true area
// is plainly nonzero — and they are paid once per facet and axis, against the
// many queries that then read the answer.
func (pm *ParityMesh) BuildFacetBox(axis, u, v, ti int) ParityFacetBox {
	tri := pm.Tris[ti]
	a, b, c := pm.Verts[tri[0]], pm.Verts[tri[1]], pm.Verts[tri[2]]
	au, av := CoordOf(a, u), CoordOf(a, v)
	bu, bv := CoordOf(b, u), CoordOf(b, v)
	cu, cv := CoordOf(c, u), CoordOf(c, v)
	box := ParityFacetBox{
		MinU:  math.Min(au, math.Min(bu, cu)),
		MaxU:  math.Max(au, math.Max(bu, cu)),
		MinV:  math.Min(av, math.Min(bv, cv)),
		MaxV:  math.Max(av, math.Max(bv, cv)),
		Built: true,
	}
	if proofbound.IsNonFinite(box.MinU) || proofbound.IsNonFinite(box.MaxU) ||
		proofbound.IsNonFinite(box.MinV) || proofbound.IsNonFinite(box.MaxV) {
		return box
	}
	left, right := (bu-au)*(cv-av), (bv-av)*(cu-au)
	bound := ParityAreaErrCoef*(proof.Abs(left)+proof.Abs(right)) + ParityAreaFloor
	if det := left - right; det > bound || det < -bound {
		box.Nondegenerate = true
		return box
	}
	if s, ok := projectedAreaSign(au, av, bu, bv, cu, cv); ok {
		box.Nondegenerate = s != 0
		// Zero exact area with exactly one flat extent: all three corners
		// share one v (or one u) and not all three share the other, which is
		// the segment ParityFacetBox.Rejects states its proof for.
		box.AxisSegment = s == 0 && (box.MinU == box.MaxU) != (box.MinV == box.MaxV)
		return box
	}
	qa := pm.VertexProjection(axis, u, v, tri[0])
	qb := pm.VertexProjection(axis, u, v, tri[1])
	qc := pm.VertexProjection(axis, u, v, tri[2])
	box.Nondegenerate = Cross2xSign(qa, qb, qc) != 0
	return box
}

// projectedAreaSign is the exact sign of (b − a) × (c − a) for three finite
// projected float points, the value Cross2xSign returns over their exact
// projections, whenever the floats alone can decide it; ok is false
// otherwise. A projection's rationals are exactly its floats (newXP2FromFloats;
// -0 and +0 lift to the same zero and compare equal), so a float equality is
// an exact equality of the projected coordinates. Three points sharing one u
// or one v lie on one axis-parallel line, and two coincident points leave a
// degenerate triangle: either way the cross product is exactly zero. Anything
// else goes to proof.Orient2SignExpansion, exact whenever it is certain. Every
// answer this returns is therefore the exact sign itself, and an uncertain one
// leaves the caller on the rational path.
func projectedAreaSign(au, av, bu, bv, cu, cv float64) (int, bool) {
	if au == bu && bu == cu || av == bv && bv == cv {
		return 0, true
	}
	if au == bu && av == bv || au == cu && av == cv || bu == cu && bv == cv {
		return 0, true
	}
	return proof.Orient2SignExpansion(au, av, bu, bv, cu, cv)
}

// FacetBoxes returns the per-facet projected-box slice for one swept axis,
// allocating it on that axis's first sweep. Both rays of an axis project onto
// the same plane (AxisRays), so one slice serves both senses.
func (pm *ParityMesh) FacetBoxes(axis int) []ParityFacetBox {
	if pm.Boxes[axis] == nil {
		pm.Boxes[axis] = make([]ParityFacetBox, len(pm.Tris))
	}
	return pm.Boxes[axis]
}

// fillAxis fills everything MeshParityAllContext would otherwise fill as it goes along the rays of one axis. With all
// three axes filled its callers only read the mesh, so any number of them may ask at once.
// It stops when ctx ends, between its steps and every parityFillPoll items of a step, and leaves the axis as any query
// may: what is filled stays, and the rest fills as it is read.
func (pm *ParityMesh) fillAxis(ctx context.Context, axis int) {
	ray := AxisRays[2*axis]
	boxes := pm.FacetBoxes(axis)
	for t := range boxes {
		if t%parityFillPoll == 0 && ctx.Err() != nil {
			return
		}
		if !boxes[t].Built {
			boxes[t] = pm.BuildFacetBox(axis, ray.U, ray.V, t)
		}
	}
	for v := range pm.Verts {
		if v%parityFillPoll == 0 && ctx.Err() != nil {
			return
		}
		pm.VertexProjection(axis, ray.U, ray.V, v)
	}
	if ctx.Err() != nil {
		return
	}
	pm.parityIndex(axis, ray.U, ray.V)
}

// parityFillPoll is how many items fillAxis fills between two looks at its context.
const parityFillPoll = 1024

// allIndexed reports that a query reads an index on every axis, and so only the facets near its rays.
func (pm *ParityMesh) allIndexed() bool {
	return pm.index[0] != nil && pm.index[1] != nil && pm.index[2] != nil
}

// NewParityMesh prepares verts and tris for repeated parity queries. It stores
// the caller's buffers by reference and materializes no projection at all: an
// axis slice is allocated on that axis's first sweep, and a vertex's projection
// on its own first use.
func NewParityMesh(verts []r3.Vec, tris [][3]int) *ParityMesh {
	return &ParityMesh{Verts: verts, Tris: tris}
}

// VertexProjection returns vertex vi projected onto the (u, v) plane a ray
// sweeping axis leaves, constructing it on first use and caching it unchanged.
// The returned Xp2 is read-only: its rationals are the cache's own, so a caller
// must never make one the destination of an arithmetic operation. The
// rationals are the exact vertex coordinates, lifted by newXP2FromFloats; a
// non-finite coordinate panics.
func (pm *ParityMesh) VertexProjection(axis, u, v, vi int) Xp2 {
	slot := pm.Projections[axis]
	if slot == nil {
		slot = make([]Xp2, len(pm.Verts))
		pm.Projections[axis] = slot
	}
	if slot[vi].U == nil {
		vert := pm.Verts[vi]
		slot[vi] = newXP2FromFloats(CoordOf(vert, u), CoordOf(vert, v))
	}
	return slot[vi]
}

// meshParity reports, exactly, whether p lies inside the closed float-vertex
// mesh restricted to the given facet subset: the crossing parity of an
// axis-aligned ray. A ray the point's projection meets at a facet's projected
// boundary is ambiguous and the next axis is tried; a p exactly ON a facet is
// onBoundary. All six axes ambiguous falls back to the oblique rays
// (obliqueParity); all of those ambiguous too is a genuine failure — never a
// guess.
//
// This is the raw-buffer entry point: it prepares a single-use projection cache
// (singleUse) and answers one query through it. A caller holding an operand
// across many queries wants MeshParityPreparedContext with that operand's own
// cache.
func MeshParityContext(ctx context.Context, p proof.Xpt, verts []r3.Vec, tris [][3]int, subset []int) (bool, bool, error) {
	pm := NewParityMesh(verts, tris)
	pm.singleUse = true
	return MeshParityPreparedContext(ctx, p, pm, subset)
}

// MeshParityPreparedContext is MeshParityContext over a prepared mesh whose
// vertex projections persist between queries. The classification is identical:
// only where each projection's rationals come from changes, and the cache hands
// back the same value the per-facet construction built.
func MeshParityPreparedContext(ctx context.Context, p proof.Xpt, prepared *ParityMesh, subset []int) (bool, bool, error) {
	for _, ray := range AxisRays {
		crossings := 0
		ambiguous := false
		onBoundary := false
		// The query's projection depends only on the ray, so it is built once
		// per nonempty scan rather than once per facet, and read-only from
		// there — Cross2xSign and Cross2x never mutate an Xp2, so one shared
		// value classifies exactly as a per-facet copy did. Constructing it
		// inside the loop, after the periodic cancellation check, is what
		// keeps an empty subset paying nothing and a canceled context
		// returning before the first conversion.
		var pa Xp2
		// The projected-box rejection needs the query's own float coordinates,
		// so it can only be armed once pa exists, and its per-facet boxes are
		// allocated in the same place — an empty subset still pays nothing.
		var boxes []ParityFacetBox
		boxFilter := false
		for i, ti := range subset {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return false, false, err
				}
			}
			if i == 0 {
				pa = NewXP2(RatCoordOf(p, ray.U), RatCoordOf(p, ray.V))
				boxFilter = !prepared.Unfiltered && pa.FloatFinite
				if boxFilter && !prepared.singleUse {
					boxes = prepared.FacetBoxes(ray.Axis)
				}
			}
			if boxFilter {
				// A facet whose projection provably has area and provably does
				// not reach the query's projected coordinate classifies
				// STRICTLY OUTSIDE below, whichever way its three signs fall
				// (ParityFacetBox). Skipping it therefore removes three exact
				// sign tests and changes no answer, and because it is exactly
				// the facets that would `continue` that go, the subset's order
				// and the facet an ambiguity is first seen at are untouched. A
				// single-use cache builds the same box without storing it
				// (singleUse).
				var box ParityFacetBox
				switch {
				case prepared.singleUse:
					box = prepared.BuildFacetBox(ray.Axis, ray.U, ray.V, ti)
				case boxes[ti].Built:
					box = boxes[ti]
				default:
					box = prepared.BuildFacetBox(ray.Axis, ray.U, ray.V, ti)
					boxes[ti] = box
				}
				if box.Rejects(pa.Fu, pa.Fv) {
					continue
				}
			}
			switch prepared.classifyFacet(p, pa, ray.Axis, ray.U, ray.V, ray.Dir, ti) {
			case facetCrossing:
				crossings++
			case facetAmbiguous:
				ambiguous = true
			case facetOnBoundary:
				onBoundary = true
			}
			if ambiguous || onBoundary {
				break
			}
		}
		if onBoundary {
			return false, true, nil
		}
		if ambiguous {
			continue
		}
		return crossings%2 == 1, false, nil
	}
	inside, onBoundary, decided, err := prepared.obliqueParity(ctx, p, len(subset), func(i int) int { return subset[i] })
	if err != nil || decided {
		return inside, onBoundary, err
	}
	return false, false, fmt.Errorf(`%w: every parity ray was ambiguous`, decaderr.ErrBooleanFailed)
}

type facetOutcome int8

const (
	facetOutside facetOutcome = iota
	facetCrossing
	facetMiss
	facetAmbiguous
	facetOnBoundary
)

// classifyFacet is the exact per-facet step of the parity scan: facet ti
// against the query p (projected as pa) on one ray.
func (prepared *ParityMesh) classifyFacet(p proof.Xpt, pa Xp2, axis, u, v, dir, ti int) facetOutcome {
	tri := prepared.Tris[ti]
	qa := prepared.VertexProjection(axis, u, v, tri[0])
	qb := prepared.VertexProjection(axis, u, v, tri[1])
	qc := prepared.VertexProjection(axis, u, v, tri[2])
	s1 := Cross2xSign(qa, qb, pa)
	s2 := Cross2xSign(qb, qc, pa)
	if s1*s2 < 0 {
		return facetOutside
	}
	s3 := Cross2xSign(qc, qa, pa)
	neg := s1 < 0 || s2 < 0 || s3 < 0
	pos := s1 > 0 || s2 > 0 || s3 > 0
	if neg && pos {
		return facetOutside
	}
	if s1 == 0 || s2 == 0 || s3 == 0 {
		return facetAmbiguous
	}
	var xa, n proof.Xpt
	if len(prepared.exactVerts) == len(prepared.Verts) && len(prepared.exactNorms) == len(prepared.Tris) {
		xa = prepared.exactVerts[tri[0]]
		n = prepared.exactNorms[ti]
	} else {
		a, b, c := prepared.Verts[tri[0]], prepared.Verts[tri[1]], prepared.Verts[tri[2]]
		xb, xc := proof.XptOf(b), proof.XptOf(c)
		xa = proof.XptOf(a)
		n = proof.Xcross(proof.Xsub(xb, xa), proof.Xsub(xc, xa))
	}
	nAxis := XIntCoordOf(n, axis)
	if nAxis.Sign() == 0 {
		return facetAmbiguous
	}
	// The side of the facet's plane p lies on: the sign of n·(xa−p), read without building the difference.
	side := proof.XdotDiffSign(n, xa, p)
	switch {
	case side*nAxis.Sign()*dir > 0:
		return facetCrossing
	case side == 0:
		return facetOnBoundary
	}
	return facetMiss
}

// classifyQuery is classifyFacet of the query q.
func (prepared *ParityMesh) classifyQuery(q *parityPoint, pa Xp2, axis, u, v, dir, ti int) facetOutcome {
	if q.float {
		if outcome, decided := prepared.classifyFloat(q.at, u, v, dir, ti); decided {
			return outcome
		}
		pa = newXP2FromFloats(CoordOf(q.at, u), CoordOf(q.at, v))
	}
	return prepared.classifyFacet(q.xpt(), pa, axis, u, v, dir, ti)
}

// classifyFloat is classifyFacet for a float query where float arithmetic decides every sign.
func (prepared *ParityMesh) classifyFloat(p r3.Vec, u, v, dir, ti int) (facetOutcome, bool) {
	tri := prepared.Tris[ti]
	a, b, c := prepared.Verts[tri[0]], prepared.Verts[tri[1]], prepared.Verts[tri[2]]
	au, av := CoordOf(a, u), CoordOf(a, v)
	bu, bv := CoordOf(b, u), CoordOf(b, v)
	cu, cv := CoordOf(c, u), CoordOf(c, v)
	pu, pv := CoordOf(p, u), CoordOf(p, v)
	s1, ok1 := proof.Orient2SignExpansion(au, av, bu, bv, pu, pv)
	s2, ok2 := proof.Orient2SignExpansion(bu, bv, cu, cv, pu, pv)
	if !ok1 || !ok2 {
		return 0, false
	}
	if s1*s2 < 0 {
		return facetOutside, true
	}
	s3, ok3 := proof.Orient2SignExpansion(cu, cv, au, av, pu, pv)
	if !ok3 {
		return 0, false
	}
	if (s1 < 0 || s2 < 0 || s3 < 0) && (s1 > 0 || s2 > 0 || s3 > 0) {
		return facetOutside, true
	}
	if s1 == 0 || s2 == 0 || s3 == 0 {
		return facetAmbiguous, true
	}
	// The projected triangle holds the query strictly, so its area, the facet normal's coordinate along the ray's axis,
	// has the sign of s1. n·(a−p) is the negated orientation of p over the facet.
	side, certain := proof.OrientSignFloat(a, b, c, p)
	switch {
	case !certain:
		return 0, false
	case -side*s1*dir > 0:
		return facetCrossing, true
	case side == 0:
		return facetOnBoundary, true
	}
	return facetMiss, true
}

// MeshParityAllContext is MeshParityPreparedContext over every facet of the
// prepared mesh in index order, answered through the axis's parity index when
// one applies. The result, including the error text, is identical to
// MeshParityPreparedContext over the subset 0..n-1. The index is built once
// per ParityMesh and axis, on the first query after ParityIndexDeferScans
// completed finite, box-filtered plain scans on that axis (the mesh is
// single-goroutine). Those scans, and every query before them, use the plain
// facet scan; a later sweep may use the index. The deferral pays off because a
// mesh that answers only a few queries on an axis never repays the grid. The
// index lists, per grid cell, only the facets that can do more than continue;
// it is skipped for meshes under ParityIndexMinFacets and for any projection the
// grid cannot place. A listed facet runs the unchanged box filter and
// classifyFacet in ascending order. Three kinds of facet are left out of a
// cell, each because it ends strictly outside in the exact scan:
//
// A facet with nonzero projected area is left out of the cells its closed
// projected triangle, widened by the margin of ParityLineErrCoef, cannot
// reach: a query strictly outside the closed triangle gets both edge signs.
//
// A facet projecting to a segment is left out of the cells its whole line,
// widened by the margin, does not pass through: a query off the line gets both
// signs, and a query on the line is ambiguous.
//
// Of the segment facets on one axis-parallel line only the first in index
// order is listed: for a query on the line that first facet is ambiguous and
// ends the scan before any later one, and off the line each one continues.
//
// The grid only places facets into cells, outward by the margin and by one
// float step around every cell edge; it decides no sign.
func MeshParityAllContext(ctx context.Context, p proof.Xpt, prepared *ParityMesh) (bool, bool, error) {
	return prepared.parityAll(ctx, parityPoint{exact: p})
}

// MeshParityAllFloatContext is MeshParityAllContext of the finite float point p, answered alike without the exact forms
// that floats make needless.
func MeshParityAllFloatContext(ctx context.Context, p r3.Vec, prepared *ParityMesh) (bool, bool, error) {
	return prepared.parityAll(ctx, parityPoint{at: p, float: true})
}

// parityPoint is a query of parityAll: a finite float point where float is set, and its exact form once something reads
// it. A float query decides what it can in floats and answers as its exact form would.
type parityPoint struct {
	at    r3.Vec
	float bool
	exact proof.Xpt
}

func (q *parityPoint) xpt() proof.Xpt {
	if q.exact.W == nil {
		q.exact = proof.XptOf(q.at)
	}
	return q.exact
}

// projection is q on the plane of the coordinates u and v. A float query takes no rationals: its signs are read from
// floats, and classifyQuery builds them where those do not decide.
func (q *parityPoint) projection(u, v int) Xp2 {
	if q.float {
		fu, fv := cacheFloat(CoordOf(q.at, u)), cacheFloat(CoordOf(q.at, v))
		return Xp2{Fu: fu, Fv: fv, floatFromExact: true, FloatFinite: floatSafe(fu) && floatSafe(fv)}
	}
	return NewXP2(RatCoordOf(q.exact, u), RatCoordOf(q.exact, v))
}

func (prepared *ParityMesh) parityAll(ctx context.Context, q parityPoint) (bool, bool, error) {
	n := len(prepared.Tris)
	for _, ray := range AxisRays {
		if n == 0 {
			return false, false, nil
		}
		if err := ctx.Err(); err != nil {
			return false, false, err
		}
		pa := q.projection(ray.U, ray.V)
		boxFilter := !prepared.Unfiltered && pa.FloatFinite
		var boxes []ParityFacetBox
		var cands []int32
		indexed := false
		if boxFilter {
			boxes = prepared.FacetBoxes(ray.Axis)
			if prepared.plainScans[ray.Axis] >= ParityIndexDeferScans || prepared.indexBuilt[ray.Axis] {
				if idx := prepared.parityIndex(ray.Axis, ray.U, ray.V); idx != nil {
					cands, indexed = idx.candidates(pa.Fu, pa.Fv), true
				}
			}
		}
		count := n
		if indexed {
			count = len(cands)
		}
		crossings := 0
		ambiguous, onBoundary := false, false
		// The context is polled at every multiple of 256 in ORIGINAL facet
		// position, the schedule of MeshParityPreparedContext, whether or not
		// the facets between two listed ones were skipped.
		nextPoll := 256
		for i := range count {
			ti := i
			if indexed {
				ti = int(cands[i])
			}
			for ; nextPoll <= ti; nextPoll += 256 {
				if err := ctx.Err(); err != nil {
					return false, false, err
				}
			}
			if boxFilter {
				box := &boxes[ti]
				if !box.Built {
					*box = prepared.BuildFacetBox(ray.Axis, ray.U, ray.V, ti)
				}
				if box.Rejects(pa.Fu, pa.Fv) {
					continue
				}
			}
			switch prepared.classifyQuery(&q, pa, ray.Axis, ray.U, ray.V, ray.Dir, ti) {
			case facetCrossing:
				crossings++
			case facetAmbiguous:
				ambiguous = true
			case facetOnBoundary:
				onBoundary = true
			}
			if ambiguous || onBoundary {
				break
			}
		}
		if boxFilter && prepared.plainScans[ray.Axis] < ParityIndexDeferScans && !prepared.indexBuilt[ray.Axis] {
			prepared.plainScans[ray.Axis]++
		}
		if onBoundary {
			return false, true, nil
		}
		if ambiguous {
			continue
		}
		for ; nextPoll < n; nextPoll += 256 {
			if err := ctx.Err(); err != nil {
				return false, false, err
			}
		}
		return crossings%2 == 1, false, nil
	}
	inside, onBoundary, decided, err := prepared.obliqueParity(ctx, q.xpt(), n, func(i int) int { return i })
	if err != nil || decided {
		return inside, onBoundary, err
	}
	return false, false, fmt.Errorf(`%w: every parity ray was ambiguous`, decaderr.ErrBooleanFailed)
}
