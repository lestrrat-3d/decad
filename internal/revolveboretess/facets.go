package revolveboretess

import (
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/r3"
)

// auditFacets checks that the facets meet only where they share corners, for every place of their corners within delta.
// closed says that they are a whole closed mesh, which one point that sees them all proves. Facets that ask for more work
// than one check may do are cut into halves, each checked by itself, and those again, cuts times at most.
func auditFacets(ctx context.Context, verts []r3.Vec, tris [][3]int, delta float64, closed bool, cuts int) error {
	facets, err := revolvemesh.PrepareRevolveFacetAudit(proofbound.NewWorkBudget(ctx), verts, tris, delta)
	if err != nil {
		return err
	}
	if closed {
		if apart, err := facets.SurroundsPoint(proofbound.NewWorkBudget(ctx)); apart || err != nil {
			return err
		}
	}
	_, err = facets.Audit(proofbound.NewWorkBudget(ctx), 0)
	if _, limit := errors.AsType[*proofbound.WorkLimitError](err); !limit || cuts == 0 || ctx.Err() != nil {
		return err
	}
	for _, half := range halves(verts, tris, proofbound.ProductUpper(2, delta)) {
		if len(half) == len(tris) {
			return err
		}
		if err := auditFacets(ctx, verts, half, delta, false, cuts-1); err != nil {
			return err
		}
	}
	return nil
}

// halves cuts a list of facets across its longest axis, where half of them have their middle on either side. The low half
// has every facet that starts at or below high, and the high half every facet that ends at or above low, which lies more
// than margin below high. A pair that no half holds is therefore a facet that starts above high and one that ends below low,
// and margin is less than what lies between them.
func halves(verts []r3.Vec, tris [][3]int, margin float64) [2][][3]int {
	var out [2][][3]int
	if len(tris) == 0 {
		return out
	}
	boxes, all := make([][2][3]float64, len(tris)), [2][3]float64{}
	for i, tri := range tris {
		box := meshbool.TriBox(verts, tri)
		boxes[i] = [2][3]float64{{box[0].X, box[0].Y, box[0].Z}, {box[1].X, box[1].Y, box[1].Z}}
		if i == 0 {
			all = boxes[i]
		}
		for k := range 3 {
			all[0][k], all[1][k] = min(all[0][k], boxes[i][0][k]), max(all[1][k], boxes[i][1][k])
		}
	}
	axis := 0
	for k := range 3 {
		if all[1][k]-all[0][k] > all[1][axis]-all[0][axis] {
			axis = k
		}
	}
	middles := make([]float64, len(boxes))
	for i, box := range boxes {
		middles[i] = box[0][axis]/2 + box[1][axis]/2
	}
	slices.Sort(middles)
	low := middles[len(middles)/2]
	high := math.Nextafter(low+margin, math.Inf(1))
	for i, tri := range tris {
		if boxes[i][0][axis] <= high {
			out[0] = append(out[0], tri)
		}
		if boxes[i][1][axis] >= low {
			out[1] = append(out[1], tri)
		}
	}
	return out
}
