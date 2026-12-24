package revolvemesh

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// SurroundsPoint reports whether the mesh surrounds the middle of its box so that no two facets meet outside the
// corners they share, whichever way every coordinate moves by up to the audit's displacement. The mesh must be
// closed, with every directed edge matched by one reverse. False proves nothing: Audit decides then. It polls the
// budget and charges it no pair work.
//
// Each facet must see the point on its inner side at every such displacement. Projected from the point onto a sphere,
// the closed mesh then covers every direction equally often, and moving the coordinates keeps that number. One ray
// that leaves through a single facet makes it one. The projected facets then tile the sphere, so two of them meet
// only at the corners or the edge they share, and so do the facets themselves.
func (a RevolveFacetAudit) SurroundsPoint(budget *proofbound.WorkBudget) (bool, error) {
	if len(a.tris) == 0 {
		return false, budget.Err()
	}
	lo, hi := a.boxes[0][0], a.boxes[0][1]
	for i := range a.boxes {
		if i%proofbound.WorkPollInterval == 0 {
			if err := budget.Err(); err != nil {
				return false, err
			}
		}
		b := &a.boxes[i]
		lo = r3.Vec{X: min(lo.X, b[0].X), Y: min(lo.Y, b[0].Y), Z: min(lo.Z, b[0].Z)}
		hi = r3.Vec{X: max(hi.X, b[1].X), Y: max(hi.Y, b[1].Y), Z: max(hi.Z, b[1].Z)}
	}
	// Any point and any ray may serve; rounding here only picks others.
	center := lo.Add(hi.Sub(lo).Scale(0.5))
	first := a.tris[0]
	ray := a.verts[first[0]].Add(a.verts[first[1]]).Add(a.verts[first[2]]).Scale(1.0 / 3).Sub(center)
	crossed := 0
	for i, tri := range a.tris {
		if i%proofbound.WorkPollInterval == 0 {
			if err := budget.Err(); err != nil {
				return false, err
			}
		}
		p, q, r := a.verts[tri[0]], a.verts[tri[1]], a.verts[tri[2]]
		// Twice the displacement covers an edge, whose two ends both move.
		normal := RevIvCross(widenedDiff(q, p, 2*a.delta), widenedDiff(r, p, 2*a.delta))
		height := RevIvDot(widenedDiff(p, center, a.delta), normal)
		if !(height.Lo > 0) || !height.Finite() {
			return false, nil
		}
		in, decided := coneHolds(ray, RevIvPointDiff(p, center), RevIvPointDiff(q, center), RevIvPointDiff(r, center))
		if !decided {
			return false, nil
		}
		if in {
			if crossed++; crossed > 1 {
				return false, nil
			}
		}
	}
	if err := budget.Err(); err != nil {
		return false, err
	}
	return crossed == 1, nil
}

// widenedDiff encloses p - q with each coordinate of the difference moved by up to by.
func widenedDiff(p, q r3.Vec, by float64) RevIvVec {
	d := RevIvPointDiff(p, q)
	for k := range d {
		d[k] = RevIvAdd(d[k], RevIv{Lo: -by, Hi: by})
	}
	return d
}

// coneHolds reports whether ray lies strictly inside the cone from the origin over the corners p, q and r, which turn
// counter-clockwise seen from outside. decided is false when it may lie on the cone's side.
func coneHolds(ray r3.Vec, p, q, r RevIvVec) (in, decided bool) {
	least := math.Inf(1)
	for _, side := range [3][2]*RevIvVec{{&p, &q}, {&q, &r}, {&r, &p}} {
		d := revIvPointDot(ray, RevIvCross(*side[0], *side[1]))
		if d.Hi < 0 {
			return false, true
		}
		least = min(least, d.Lo)
	}
	return least > 0, least > 0
}
