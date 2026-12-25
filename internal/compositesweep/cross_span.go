package compositesweep

import (
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/r3"
)

// CrossSpanContactAudit checks only pairs whose triangles came from
// different spans. Each reduced span already audited its own facet pairs at
// VerifyBoundary; the shared grid introduces only these new pairs.
//
// It audits the pairs (i, j), i < j, of different spans that the box-gap
// skip below keeps, in ascending (i, j) order, and returns the first error
// that order meets. ListCrossSpanPairs finds them without reading every pair.
func CrossSpanContactAudit(budget *proofbound.WorkBudget, data []revolvemesh.RevolveAuditTri,
	triangles [][3]int, spanOf []int, delta float64) error {
	if len(data) != len(triangles) {
		return errCrossSpanRecords
	}
	boxes := make([][2]r3.Vec, len(data))
	for i := range data {
		boxes[i] = data[i].Box
	}
	pairs, err := ListCrossSpanPairs(budget, boxes, triangles, spanOf, delta)
	if err != nil {
		return err
	}
	return pairs.audit(budget, data, triangles, spanOf)
}

// CrossSpanPairs lists the pairs one cross-span audit has to test.
type CrossSpanPairs struct {
	rows   [][]int32 // per facet, the later facets of other spans it is tested against
	all    bool      // the margin gives no order to search by, so every pair is walked
	delta  float64
	margin float64
}

// ListCrossSpanPairs lists the pairs CrossSpanContactAudit tests on the facets
// whose bounding boxes are boxes, and refuses
// when their work passes the fixed proofbound.MaxFacetPairTestsPerCall ceiling.
// It runs no exact pair predicate.
//
// The ceiling counts every visit of the candidate search and one test for every
// listed pair. The box tests of the span filter are counted apart. A margin the search
// cannot order by (negative or NaN) walks every pair, and that walk is refused
// unless the full pair count fits the ceiling.
//
// revolvemesh.ContactCandidates returns per facet, ascending and without
// duplicates, every later facet the box-gap test does not separate and every
// later facet sharing a vertex with it. A pair it leaves out is one that
// BoxGapExceeds separates and that shares no vertex, so crossSpanPair would
// pass it over.
func ListCrossSpanPairs(budget *proofbound.WorkBudget, boxes [][2]r3.Vec,
	triangles [][3]int, spanOf []int, delta float64) (CrossSpanPairs, error) {
	if len(boxes) != len(triangles) || len(spanOf) != len(triangles) {
		return CrossSpanPairs{}, errCrossSpanRecords
	}
	margin := proofbound.ProductUpper(2, delta)
	out := CrossSpanPairs{delta: delta, margin: margin}
	if !(margin >= 0) {
		pairs, ok := proofbound.WallChoose2(uint64(len(triangles)))
		if !ok || pairs > proofbound.MaxFacetPairTestsPerCall {
			if ok {
				return CrossSpanPairs{}, crossSpanWorkLimit(pairs)
			}
			return CrossSpanPairs{}, errCrossSpanWorkLimit
		}
		out.all = true
		return out, nil
	}
	rows, err := crossSpanCandidates(budget, boxes, triangles, spanOf, margin)
	if err != nil {
		return CrossSpanPairs{}, err
	}
	out.rows = rows
	return out, nil
}

// AuditMesh tests the listed pairs on the mesh they were listed for. It reads
// a facet only where a pair names it, so a caller that leaves the audit for
// later keeps the vertices and no records.
func (p CrossSpanPairs) AuditMesh(budget *proofbound.WorkBudget, verts []r3.Vec, triangles [][3]int, spanOf []int) error {
	if p.all {
		data := make([]revolvemesh.RevolveAuditTri, len(triangles))
		for i := range triangles {
			if err := budget.Step(); err != nil {
				return err
			}
			var ok bool
			if data[i], ok = revolvemesh.NewRevolveAuditTri(verts, triangles[i]); !ok {
				return fmt.Errorf(`%w: composite sweep facet %d has a vertex that is not finite`, decaderr.ErrUnsupported, i)
			}
		}
		return p.audit(budget, data, triangles, spanOf)
	}
	// Every listed pair shares a vertex or has boxes the gap test does not separate.
	pairs := revolvemesh.NewFacetPairs(verts, triangles, p.delta)
	for i, row := range p.rows {
		for _, listed := range row {
			if err := budget.Step(); err != nil {
				return err
			}
			j := int(listed)
			shared, count := tessellation.SharedVertexIndices(triangles[i], triangles[j])
			if err := pairs.Audit(shared, count, i, j); err != nil {
				return err
			}
		}
	}
	return budget.Err()
}

func (p CrossSpanPairs) audit(budget *proofbound.WorkBudget, data []revolvemesh.RevolveAuditTri,
	triangles [][3]int, spanOf []int) error {
	if p.all {
		return crossSpanAllPairs(budget, data, triangles, spanOf, p.delta, p.margin)
	}
	for i, row := range p.rows {
		for _, listed := range row {
			if err := crossSpanPair(budget, data, triangles, spanOf, i, int(listed), p.delta, p.margin); err != nil {
				return err
			}
		}
	}
	return budget.Err()
}

var errCrossSpanRecords = fmt.Errorf(`%w: the composite sweep's facet audit has inconsistent triangle records`,
	decaderr.ErrUnsupported)

var errCrossSpanWorkLimit = fmt.Errorf(`%w: the composite sweep's facet-pair audit exceeds its fixed work ceiling`,
	decaderr.ErrUnsupported)

func crossSpanWorkLimit(observed uint64) error {
	return proofbound.WithWorkLimit(errCrossSpanWorkLimit, "facet_pairs", observed, proofbound.MaxFacetPairTestsPerCall)
}

// crossSpanCandidates lists revolvemesh.ContactCandidates' rows over the facets
// that crossSpanFacets keeps, with every same-span pair removed, since
// crossSpanPair skips those without a test. The search refuses once its visits
// reach the ceiling, and the kept cross-span pairs must fit what it left of it.
// It runs along the axis the search of every facet would take, so it never
// charges more than that one and the filter never makes a refusal.
func crossSpanCandidates(budget *proofbound.WorkBudget, facets [][2]r3.Vec,
	triangles [][3]int, spanOf []int, margin float64) ([][]int32, error) {
	ceiling := uint64(proofbound.MaxFacetPairTestsPerCall)
	kept, err := crossSpanFacets(budget, facets, spanOf, margin)
	if err != nil {
		return nil, err
	}
	boxes, tris := make([][2]r3.Vec, len(kept)), make([][3]int, len(kept))
	for k, i := range kept {
		boxes[k], tris[k] = facets[i], triangles[i]
	}
	found, scanned, err := revolvemesh.ContactCandidates(budget, boxes, tris,
		revolvemesh.ContactSweepAxis(facets), margin, ceiling)
	if errors.Is(err, proofbound.ErrWallWorkBudget) {
		return nil, crossSpanWorkLimit(ceiling + 1)
	}
	if err != nil {
		return nil, err
	}
	// kept ascends, so the rows keep the order of the whole mesh.
	rows := make([][]int32, len(triangles))
	var pairs uint64
	for k, row := range found {
		i := kept[k]
		out := row[:0]
		for _, l := range row {
			if j := kept[l]; spanOf[i] != spanOf[j] {
				out = append(out, j)
			}
		}
		rows[i] = out
		pairs += uint64(len(out))
	}
	if pairs > ceiling-scanned {
		return nil, crossSpanWorkLimit(scanned + pairs)
	}
	return rows, nil
}

// crossSpanFacets lists, ascending, the facets whose box comes within the
// margin of the box of another span. It charges budget nothing and has a
// ceiling of its own, past which it tests no box and drops nothing. A facet it
// leaves out has no pair to audit: a facet of another span that shares a vertex
// with it, or that the box-gap test does not separate from it, lies in a span
// box that the test does not separate from it either.
func crossSpanFacets(budget *proofbound.WorkBudget, facets [][2]r3.Vec, spanOf []int,
	margin float64) ([]int32, error) {
	boxes := map[int][2]r3.Vec{}
	var spans []int
	for i := range facets {
		box, seen := boxes[spanOf[i]]
		if !seen {
			spans, box = append(spans, spanOf[i]), facets[i]
		}
		boxes[spanOf[i]] = [2]r3.Vec{minVec(box[0], facets[i][0]), maxVec(box[1], facets[i][1])}
	}
	var tested uint64
	apart := func(a, b [2]r3.Vec) (bool, error) {
		if tested == proofbound.MaxFacetPairTestsPerCall {
			return false, nil
		}
		if tested++; tested%proofbound.WorkPollInterval == 0 {
			return revolvemesh.BoxGapExceeds(a, b, margin), budget.Err()
		}
		return revolvemesh.BoxGapExceeds(a, b, margin), nil
	}
	near := map[int][][2]r3.Vec{}
	for n, a := range spans {
		for _, b := range spans[n+1:] {
			gap, err := apart(boxes[a], boxes[b])
			if err != nil {
				return nil, err
			}
			if !gap {
				near[a], near[b] = append(near[a], boxes[b]), append(near[b], boxes[a])
			}
		}
	}
	var kept []int32
	for i := range facets {
		for _, box := range near[spanOf[i]] {
			gap, err := apart(facets[i], box)
			if err != nil {
				return nil, err
			}
			if !gap {
				kept = append(kept, int32(i))
				break
			}
		}
	}
	return kept, nil
}

func minVec(a, b r3.Vec) r3.Vec { return r3.NewVec(min(a.X, b.X), min(a.Y, b.Y), min(a.Z, b.Z)) }

func maxVec(a, b r3.Vec) r3.Vec { return r3.NewVec(max(a.X, b.X), max(a.Y, b.Y), max(a.Z, b.Z)) }

// crossSpanAllPairs walks every pair (i, j), i < j, in ascending order.
func crossSpanAllPairs(budget *proofbound.WorkBudget, data []revolvemesh.RevolveAuditTri,
	triangles [][3]int, spanOf []int, delta, margin float64) error {
	for i := range triangles {
		for j := i + 1; j < len(triangles); j++ {
			if err := crossSpanPair(budget, data, triangles, spanOf, i, j, delta, margin); err != nil {
				return err
			}
		}
	}
	return budget.Err()
}

// crossSpanPair audits one pair of different spans that the box-gap test does
// not separate, or that shares a vertex.
func crossSpanPair(budget *proofbound.WorkBudget, data []revolvemesh.RevolveAuditTri,
	triangles [][3]int, spanOf []int, i, j int, delta, margin float64) error {
	if spanOf[i] == spanOf[j] {
		return nil
	}
	if err := budget.Step(); err != nil {
		return err
	}
	shared, count := tessellation.SharedVertexIndices(triangles[i], triangles[j])
	if count == 0 && revolvemesh.BoxGapExceeds(data[i].Box, data[j].Box, margin) {
		return nil
	}
	return revolvemesh.AuditRevolvePair(data, triangles, shared, count, i, j, delta)
}
