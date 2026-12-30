package meshbool

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"sort"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ConformOnce inserts, into every facet edge, the mesh vertices that lie
// exactly in that edge's interior, re-triangulating the facet so the
// subdivision conforms. Returns whether anything split.
//
// bounds runs parallel to tris and each sub-triangle inherits its parent's
// entry. xbeta is per exact vertex: a vertex inserted into a facet's edge
// lies on that held facet, so it is raised to the facet's bound
// (agent-docs/faceted-vertex-bounds-design.md §3.3).
func ConformOnce(ctx context.Context, verts []proof.Xpt, tris *[][3]int, src *[]int, bounds *[]float64, xbeta []float64) (bool, error) {
	return conformOnceApprox(ctx, verts, nil, tris, src, bounds, xbeta)
}

// conformOnceApprox is ConformOnce with approx, when non-nil, holding
// verts[i].Vec() at index i, so a caller that runs several passes over the
// same immutable vertices rounds them once. The pass only reads approx.
func conformOnceApprox(ctx context.Context, verts []proof.Xpt, approx []r3.Vec, tris *[][3]int, src *[]int, bounds *[]float64, xbeta []float64) (bool, error) {
	// One counter spans the facet walk, the grid-cell candidate scan nested
	// under it, and the along-edge ordering: the candidate vertices a single
	// facet edge sweeps are the candidate operations §7.2 counts, not the
	// facets.
	return conformOnceBudget(ctx, proofbound.NewWorkBudget(ctx), verts, approx, tris, src, bounds, xbeta)
}

// conformOnceBudget is conformOnceApprox charging the given budget. The
// budget must poll ctx.
func conformOnceBudget(ctx context.Context, budget *proofbound.WorkBudget, verts []proof.Xpt, approx []r3.Vec,
	tris *[][3]int, src *[]int, bounds *[]float64, xbeta []float64) (bool, error) {
	var session conformSession
	return session.once(ctx, budget, verts, approx, tris, src, bounds, xbeta)
}

// conformSplitPass is one conforming pass over tris with scan, reading and filling
// memo (see conformEdgeMemo). When it splits, unsplit reports for each facet it
// leaves in tris whether that facet is one it was given.
func conformSplitPass(ctx context.Context, budget *proofbound.WorkBudget, scan *ConformScan, memo *conformEdgeMemo,
	verts []proof.Xpt, tris *[][3]int, src *[]int, bounds *[]float64, xbeta []float64, low *lowerClaims,
	settled func(ti, a, b int, tau2 float64) bool, inserted FlatBounds, approx []r3.Vec) (splitAny bool, unsplit []bool, err error) {
	var outTris [][3]int
	var outSrc []int
	var outBounds, outLow []float64
	for ti, tri := range *tris {
		if err := budget.Step(); err != nil {
			return false, nil, err
		}
		onEdge := [3][]int{}
		for k := range 3 {
			a, b := tri[k], tri[(k+1)%3]
			if settled != nil && settled(ti, a, b, scan.Tau2) {
				continue
			}
			hits, err := scan.edgeInteriorHitsMemo(budget, memo, a, b, tri)
			if err != nil {
				return false, nil, err
			}
			if len(hits) > 0 {
				if err := SortAlongEdge(budget, verts, a, b, hits); err != nil {
					return false, nil, err
				}
				onEdge[k] = hits
			}
		}
		if onEdge[0] == nil && onEdge[1] == nil && onEdge[2] == nil {
			if splitAny {
				unsplit = append(unsplit, true)
				outTris = append(outTris, tri)
				outSrc = append(outSrc, (*src)[ti])
				outBounds = append(outBounds, (*bounds)[ti])
				if low != nil {
					outLow = append(outLow, low.facet[ti])
				}
			}
			continue
		}
		if !splitAny {
			for range ti {
				unsplit = append(unsplit, true)
			}
			outTris = append(outTris, (*tris)[:ti]...)
			outSrc = append(outSrc, (*src)[:ti]...)
			outBounds = append(outBounds, (*bounds)[:ti]...)
			if low != nil {
				outLow = append(outLow, low.facet[:ti]...)
			}
		}
		splitAny = true
		for _, hits := range onEdge {
			for _, h := range hits {
				xbeta[h] = max(xbeta[h], (*bounds)[ti])
				if inserted != nil {
					inserted.add((*src)[ti], approx[h], (*bounds)[ti])
				}
				if low != nil {
					low.x[h] = max(low.x[h], low.facet[ti])
				}
			}
		}
		poly := []int{tri[0]}
		poly = append(poly, onEdge[0]...)
		poly = append(poly, tri[1])
		poly = append(poly, onEdge[1]...)
		poly = append(poly, tri[2])
		poly = append(poly, onEdge[2]...)
		newTris, err := TriangulatePlanarPolygon(ctx, verts, poly)
		if err != nil {
			return false, nil, err
		}
		for _, nt := range newTris {
			unsplit = append(unsplit, false)
			outTris = append(outTris, nt)
			outSrc = append(outSrc, (*src)[ti])
			outBounds = append(outBounds, (*bounds)[ti])
			if low != nil {
				outLow = append(outLow, low.facet[ti])
			}
		}
	}
	if splitAny {
		if low != nil {
			low.facet = outLow
		}
		*tris = outTris
		*src = outSrc
		*bounds = outBounds
	}
	return splitAny, unsplit, nil
}

// OnSegmentInterior3 reports, exactly, whether p lies strictly inside the 3D
// segment (a, b).
//
// The parameter t = ap[axis]/d[axis] is compared only against 0 and 1, which
// is decided with no division and no big.Rat: ap[axis] and d[axis] are raw
// homogeneous numerators over their own (possibly different) positive
// denominators ap.w and d.w, so "t < 1" cross-multiplies them
// (ap[axis]·d.w vs d[axis]·ap.w — never a sign flip, since both denominators
// are positive) and "t > 0" reads ap[axis]'s sign directly (ap.w is
// positive). Only the FINAL combination branches on d[axis]'s sign, the same
// rule stage A's version of this function established.
func OnSegmentInterior3(a, b, p proof.Xpt) bool {
	d := proof.Xsub(b, a)
	ap := proof.Xsub(p, a)
	cr := proof.Xcross(d, ap)
	if cr.X.Sign() != 0 || cr.Y.Sign() != 0 || cr.Z.Sign() != 0 {
		return false
	}
	axis := DominantAxis(d)
	dAxis := XIntCoordOf(d, axis)
	dSign := dAxis.Sign()
	if dSign == 0 {
		return false
	}
	apAxis := XIntCoordOf(ap, axis)
	cmp := new(big.Int).Mul(apAxis, d.W).Cmp(new(big.Int).Mul(dAxis, ap.W))
	if dSign > 0 {
		return apAxis.Sign() > 0 && cmp < 0
	}
	return apAxis.Sign() < 0 && cmp > 0
}

// DominantAxis picks the coordinate of d with the largest magnitude. d's
// three coordinates share one positive denominator, so their magnitudes
// compare directly as integers — no cross-multiplication needed.
func DominantAxis(d proof.Xpt) int {
	ax := new(big.Int).Abs(d.X)
	ay := new(big.Int).Abs(d.Y)
	az := new(big.Int).Abs(d.Z)
	if ax.Cmp(ay) >= 0 && ax.Cmp(az) >= 0 {
		return 0
	}
	if ay.Cmp(az) >= 0 {
		return 1
	}
	return 2
}

// ConformScan indexes the stitched vertices by their float approximations and
// retains the exact vertices for the on-edge predicate. Its reject-only filter
// threshold is derived from the approximation error, so pruning cannot miss an
// exact incidence.
type ConformScan struct {
	Verts      []proof.Xpt
	Approx     []r3.Vec
	points     heldBoxTree
	pointCells [][3]int
	Lo         r3.Vec
	Cell       float64
	Slack      float64
	Tau2       float64
	// Eta is LineFilterEta for the scan's vertices.
	Eta float64
}

func NewConformScan(budget *proofbound.WorkBudget, verts []proof.Xpt) (*ConformScan, error) {
	return newConformScanApprox(budget, verts, nil)
}

// newConformScanApprox is NewConformScan reusing approx, when non-nil, as the
// rounded vertices (approx[i] = verts[i].Vec()); the scan only reads it.
func newConformScanApprox(budget *proofbound.WorkBudget, verts []proof.Xpt, approx []r3.Vec) (*ConformScan, error) {
	lo, hi := r3.Vec{}, r3.Vec{}
	shared := approx != nil
	if !shared {
		approx = make([]r3.Vec, len(verts))
	}
	for i, p := range verts {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		var v r3.Vec
		if shared {
			v = approx[i]
		} else {
			v = p.Vec()
			approx[i] = v
		}
		if i == 0 {
			lo, hi = v, v
			continue
		}
		lo = r3.Vec{X: math.Min(lo.X, v.X), Y: math.Min(lo.Y, v.Y), Z: math.Min(lo.Z, v.Z)}
		hi = r3.Vec{X: math.Max(hi.X, v.X), Y: math.Max(hi.Y, v.Y), Z: math.Max(hi.Z, v.Z)}
	}
	diag := hi.Sub(lo).Len()
	if diag == 0 {
		return nil, fmt.Errorf(`%w: the stitched boundary has no extent`, decaderr.ErrBooleanFailed)
	}
	cell := diag / 64
	// maxAbs bounds every coordinate of every vertex, so the one threshold it
	// yields serves every segment and every candidate (SegAdmissionRadius2).
	maxAbs := math.Max(
		math.Max(math.Abs(lo.X), math.Abs(hi.X)),
		math.Max(math.Max(math.Abs(lo.Y), math.Abs(hi.Y)), math.Max(math.Abs(lo.Z), math.Abs(hi.Z))),
	)
	s := &ConformScan{
		Verts:  verts,
		Approx: approx,
		Lo:     lo,
		Cell:   cell,
		Slack:  diag*1e-9 + cell*1e-9,
	}
	s.Tau2 = SegAdmissionRadius2(s.Slack, maxAbs)
	s.Eta = LineFilterEta(maxAbs)
	boxes := make([][2]r3.Vec, len(verts))
	s.pointCells = make([][3]int, len(verts))
	for i := range verts {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		c := s.CellOf(approx[i].X, approx[i].Y, approx[i].Z)
		s.pointCells[i] = c
		boxes[i] = [2]r3.Vec{approx[i], approx[i]}
	}
	s.points = newBoxTree(boxes)
	return s, nil
}

func (s *ConformScan) CellOf(x, y, z float64) [3]int {
	return [3]int{
		int(math.Floor((x - s.Lo.X) / s.Cell)),
		int(math.Floor((y - s.Lo.Y) / s.Cell)),
		int(math.Floor((z - s.Lo.Z) / s.Cell)),
	}
}

// EdgeInteriorHits returns the mesh vertices lying exactly in the interior of
// facet edge (a, b), searched through the point boxes in a conservative
// expanded segment box.
// Both tree traversal and candidate checks step the budget.
//
// Every candidate meets the reject-only SegFilter and LineFilter before the
// exact predicate, and the exact predicate still decides every candidate they do
// not reject. The traversal itself is untouched by them: it still visits the
// whole slack box, which is a SUPERSET of the cells the edge can touch. Walking
// only the cells the segment really passes through would cut the candidate set
// at its source, but it would also owe a completeness proof a superset does not
// — and it measured no faster here, because the filter has already reduced what
// a visited cell costs to a handful of float operations.
func (s *ConformScan) EdgeInteriorHits(budget *proofbound.WorkBudget, a, b int, tri [3]int) ([]int, error) {
	pa, pb := s.Approx[a], s.Approx[b]
	filter := NewSegFilter(pa, pb, s.Tau2)
	line := NewLineFilter(pa, pb, s.Eta)
	var hits []int
	// An exact on-edge point's float approximation is within sqrt(Tau2) of
	// this float segment, by SegAdmissionRadius2. Querying that expanded segment
	// box is therefore a complete superset, even when subtracting Lo to find a
	// grid cell loses precision at large coordinate offsets.
	box := conformSegmentQueryBox(pa, pb, s.Tau2)
	if err := s.points.visitOverlaps(box, budget.Step, func(i int) error {
		if err := budget.Step(); err != nil {
			return err
		}
		if i == tri[0] || i == tri[1] || i == tri[2] || filter.TooFar(s.Approx[i]) || line.Off(s.Approx[i]) {
			return nil
		}
		if OnSegmentInterior3(s.Verts[a], s.Verts[b], s.Verts[i]) {
			hits = append(hits, i)
		}
		return nil
	}); err != nil {
		return nil, err
	}
	if len(hits) < 2 {
		return hits, nil
	}
	// Every tree candidate steps the budget before rejection. Order the hits
	// by grid cell and vertex index, independently of tree traversal order.
	s.sortHits(hits)
	return hits, nil
}

// sortHits orders hits by grid cell and vertex index, a total order.
func (s *ConformScan) sortHits(hits []int) {
	sort.Slice(hits, func(i, j int) bool {
		a, b := hits[i], hits[j]
		for axis := range 3 {
			if s.pointCells[a][axis] != s.pointCells[b][axis] {
				return s.pointCells[a][axis] < s.pointCells[b][axis]
			}
		}
		return a < b
	})
}

func conformSegmentQueryBox(pa, pb r3.Vec, tau2 float64) [2]r3.Vec {
	tau := math.Nextafter(math.Sqrt(tau2), math.Inf(1))
	return [2]r3.Vec{
		{X: math.Nextafter(math.Min(pa.X, pb.X)-tau, math.Inf(-1)), Y: math.Nextafter(math.Min(pa.Y, pb.Y)-tau, math.Inf(-1)), Z: math.Nextafter(math.Min(pa.Z, pb.Z)-tau, math.Inf(-1))},
		{X: math.Nextafter(math.Max(pa.X, pb.X)+tau, math.Inf(1)), Y: math.Nextafter(math.Max(pa.Y, pb.Y)+tau, math.Inf(1)), Z: math.Nextafter(math.Max(pa.Z, pb.Z)+tau, math.Inf(1))},
	}
}

// SortAlongEdge orders the inserted vertices by their exact parameter along
// (a, b). Each parameter is computed once and carried through the sort: the
// comparison is a leaf exact predicate, so recomputing an exact division inside
// it would make the pass quadratic in rational arithmetic rather than in
// comparisons, with the same ordering.
// SortAlongEdge-scoped param is one hit's own parameter numerator over its
// own positive denominator (ap[axis]/ap.w) — never divided by the shared
// dominant-axis component d[axis]/d.w, which is constant across every hit and
// so only decides whether the comparison below runs forward or reversed.
type EdgeParam struct{ Num, Den *big.Int }

// SortAlongEdge orders the inserted vertices by their exact parameter along
// (a, b). Each comparison cross-multiplies two hits' own (numerator,
// positive-denominator) pairs rather than dividing — recomputing a division
// inside the comparator would make the pass quadratic in rational arithmetic
// rather than in comparisons; cross-multiplying keeps every intermediate an
// integer product with no normalisation at all.
func SortAlongEdge(budget *proofbound.WorkBudget, verts []proof.Xpt, a, b int, hits []int) error {
	d := proof.Xsub(verts[b], verts[a])
	axis := DominantAxis(d)
	daSign := XIntCoordOf(d, axis).Sign()
	params := make([]EdgeParam, len(hits))
	for i, vi := range hits {
		if err := budget.Step(); err != nil {
			return err
		}
		ap := proof.Xsub(verts[vi], verts[a])
		params[i] = EdgeParam{Num: XIntCoordOf(ap, axis), Den: ap.W}
	}
	less := func(i, j int) bool {
		// Both denominators are positive, so this cross-multiplication never
		// needs a sign flip on its own; the shared divisor d[axis]/d.w this
		// parameter is implicitly measured against is what can be negative,
		// and it is constant across every hit, so it flips the WHOLE
		// ordering once rather than each comparison individually.
		lhs := new(big.Int).Mul(params[i].Num, params[j].Den)
		rhs := new(big.Int).Mul(params[j].Num, params[i].Den)
		if daSign < 0 {
			return lhs.Cmp(rhs) > 0
		}
		return lhs.Cmp(rhs) < 0
	}
	for i := 1; i < len(hits); i++ {
		for j := i; j > 0 && less(j, j-1); j-- {
			if err := budget.Step(); err != nil {
				return err
			}
			hits[j], hits[j-1] = hits[j-1], hits[j]
			params[j], params[j-1] = params[j-1], params[j]
		}
	}
	return nil
}

// TriangulatePlanarPolygon triangulates a planar polygon of mesh vertices
// (a facet boundary with collinear insertions) by exact ear clipping in the
// polygon's own plane, preserving orientation and using every vertex.
func TriangulatePlanarPolygon(ctx context.Context, verts []proof.Xpt, poly []int) ([][3]int, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	if len(poly) < 3 {
		return nil, fmt.Errorf(`%w: a conforming polygon lost its corners`, decaderr.ErrBooleanFailed)
	}
	// The polygon is a triangle with edge insertions: its normal is the
	// original facet's, recoverable from any strict corner.
	n := proof.Xpt{X: new(big.Int), Y: new(big.Int), Z: new(big.Int), W: big.NewInt(1)}
	found := false
	for i := 1; i+1 < len(poly); i++ {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		cand := proof.Xcross(proof.Xsub(verts[poly[i]], verts[poly[0]]), proof.Xsub(verts[poly[i+1]], verts[poly[0]]))
		if cand.X.Sign() != 0 || cand.Y.Sign() != 0 || cand.Z.Sign() != 0 {
			n = cand
			found = true
			break
		}
	}
	if !found {
		return nil, fmt.Errorf(`%w: a conforming polygon is degenerate`, decaderr.ErrBooleanFailed)
	}
	u, v := ProjAxes(n)
	pts := make([]Xp2, len(poly))
	idx := make([]int, len(poly))
	for i, vi := range poly {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		pts[i] = NewXP2(RatCoordOf(verts[vi], u), RatCoordOf(verts[vi], v))
		idx[i] = i
	}
	// Keep the projected orientation counter-clockwise so ear clipping and
	// the emitted winding agree with the facet's own.
	area, err := PolyArea2Sign(budget, pts)
	if err != nil {
		return nil, err
	}
	flip := area < 0
	if flip {
		for i, j := 0, len(idx)-1; i < j; i, j = i+1, j-1 {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			idx[i], idx[j] = idx[j], idx[i]
		}
	}
	tris2, err := EarClipX(budget, pts, idx)
	if err != nil {
		return nil, err
	}
	out := make([][3]int, 0, len(tris2))
	for _, t := range tris2 {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		a, b, c := poly[t[0]], poly[t[1]], poly[t[2]]
		if flip {
			b, c = c, b
		}
		out = append(out, [3]int{a, b, c})
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return out, nil
}
