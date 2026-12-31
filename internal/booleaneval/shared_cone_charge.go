package booleaneval

import (
	"maps"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// chargeMoved is mb with each named vertex moved, and every bound of it grown by what the move costs
// (agent-docs/shared-cone-join-design.md §3). The true body stays where it is, so the moved mesh is a slightly worse
// approximation of it:
//
//   - a true point within β of a facet lies within β + d of the moved facet, d the longest move of its corners;
//   - the solid changes only where the straight motion of the moved facets sweeps (sweptByMove);
//   - the area changes by the sum of the moved facets' own changes.
//
// other is the first operand's volume error. The result's error is the sum of the two operands'. When the move adds
// more than sharedConeVolumeLimit of that sum, chargeMoved asks ordinary for the sum the ordinary evaluation would start
// from, and returns errShiftDeclined when the moved pair's is larger. It also does when a moved facet turns over or
// collapses.
func chargeMoved(budget *proofbound.WorkBudget, mb *topo.Mesh, moves map[int]r3.Vec, other float64,
	ordinary func() (float64, error)) (*sharedConeMove, error) {
	out := *mb
	out.Owner, out.ReplayFaceBounds = nil, nil
	out.SetPlanarRecord(nil)
	out.Vertices = slices.Clone(mb.Vertices)
	beta, err := topobuild.VertexBounds(mb)
	if err != nil {
		return nil, err
	}
	out.VertexBound = slices.Clone(beta)
	charge := make(map[int]float64, len(moves))
	worst := 0.0
	for v, move := range moves {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		out.Vertices[v] = mb.Vertices[v].Add(move)
		if !proofbound.FiniteVec(out.Vertices[v]) {
			return nil, errShiftDeclined
		}
		d := proofbound.DvLenUpper(proofbound.HeldDelta(out.Vertices[v], mb.Vertices[v]))
		charge[v] = d
		out.VertexBound[v] = proofbound.AbsSumUpper(beta[v], d)
		worst = max(worst, d)
	}
	faceMove := map[*topo.Face]float64{}
	swept, area, terms := 0.0, 0.0, 0
	for t, tri := range mb.Triangles {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		d := max(charge[tri[0]], charge[tri[1]], charge[tri[2]])
		if d == 0 {
			continue
		}
		f := mb.Source[t]
		if f == nil || f.MeshPlaneSlab() != nil {
			return nil, errShiftDeclined
		}
		faceMove[f] = max(faceMove[f], d)
		from := [3]r3.Vec{mb.Vertices[tri[0]], mb.Vertices[tri[1]], mb.Vertices[tri[2]]}
		to := [3]r3.Vec{out.Vertices[tri[0]], out.Vertices[tri[1]], out.Vertices[tri[2]]}
		volume, change, ok := sweptByMove(from, to, d)
		if !ok {
			return nil, errShiftDeclined
		}
		swept += volume
		area += change
		terms++
	}
	swept = proofbound.UpRound(swept + proofbound.SumSlop(terms, swept))
	area = proofbound.UpRound(area + proofbound.SumSlop(terms, area))
	if proofbound.IsNonFinite(area) {
		return nil, errShiftDeclined
	}
	if !(swept <= sharedConeVolumeLimit*proofbound.AbsSumUpper(other, mb.SummedSymDiff())) {
		limit, err := ordinary()
		if err != nil {
			return nil, err
		}
		if !(proofbound.AbsSumUpper(other, mb.SummedSymDiff(), swept) <= limit) {
			return nil, errShiftDeclined
		}
	}
	out.FaceBound = maps.Clone(mb.FaceBound)
	for f, d := range faceMove {
		out.FaceBound[f] = proofbound.AbsSumUpper(mb.FaceBound[f], d)
		out.Bound = max(out.Bound, out.FaceBound[f])
	}
	out.CoordBound = proofbound.AbsSumUpper(mb.CoordBound, worst)
	out.VolSymDiff = proofbound.AbsSumUpper(mb.VolSymDiff, swept)
	out.Summed = topo.NewSummedError(proofbound.AbsSumUpper(mb.SummedSymDiff(), swept), out.VolSymDiff)
	out.AreaSlack = proofbound.AbsSumUpper(mb.AreaSlack, area)
	return &sharedConeMove{mesh: &out, unmoved: mb, distance: worst}, nil
}

// sweptMoveFloor (mm) is the least move sweptByMove charges. At this d, d³ is 2⁻⁶⁰⁰ and the slop is at least 2⁻⁴⁴⁴, where
// an underflow loses at most about 2⁻⁵³⁷ from a length and 2⁻¹⁰⁷⁴ from a product.
const sweptMoveFloor = 0x1p-200

// sweptByMove bounds the volume a facet sweeps when its corners go straight from one place to another, each by at most
// d, and how far its area changes. ok is false when the facet turns over or collapses.
//
// Let A be the facet's area vector, u and v two of its edges, and δ the moves. Along the motion the area vector is
// A + s·A₁ + s²·A₂ with |A₁| ≤ d·(|u| + |v|) and |A₂| ≤ 2d², since the edges change by at most 2d. A point's move is
// the corners' mean by its barycentric coordinates, so the volume swept is at most
//
//	Σ|δₖ·A|/3 + d·|A₁|/2 + d·|A₂|/3 ≤ Σ|δₖ·A|/3 + d²·(|u| + |v|) + d³.
//
// The last term of each sum covers the float error of the cross products, a few units in the last place of |u|·|v|.
// Both bounds grow with d, so a d below sweptMoveFloor is read as that: every term it enters then stays far above what
// a product that underflows loses.
func sweptByMove(from, to [3]r3.Vec, d float64) (float64, float64, bool) {
	d = max(d, sweptMoveFloor)
	u, v := from[1].Sub(from[0]), from[2].Sub(from[0])
	before := u.Cross(v)
	after := to[1].Sub(to[0]).Cross(to[2].Sub(to[0]))
	if !(before.Dot(after) > 0) {
		return 0, 0, false
	}
	lu, lv := proofbound.UpRound(u.Len()), proofbound.UpRound(v.Len())
	slop := (lu + 2*d) * (lv + 2*d) * 0x1p-46
	volume := 0.0
	for k := range from {
		volume += math.Abs(to[k].Sub(from[k]).Dot(before)) / 6
	}
	volume = proofbound.AbsSumUpper(volume, d*d*(lu+lv), d*d*d, d*slop)
	change := proofbound.AbsSumUpper(math.Abs(after.Len()-before.Len())/2, slop)
	return volume * (1 + 0x1p-40), change * (1 + 0x1p-40), true
}
