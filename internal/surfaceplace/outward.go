package surfaceplace

import (
	"context"
	"slices"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

const (
	// maxOutwardUses is the most coedge uses of one face that FaceOutward
	// reads; a face holding more is left as it is.
	maxOutwardUses = 1 << 20
	// outwardPollUses is how many uses FaceOutward reads between two polls.
	outwardPollUses = 256
)

// FaceOutward returns the indices of the loops of f that are proven to run
// against f's outward normal: an outer loop clockwise seen from outside, or a
// hole counter-clockwise. A copy of the face alone in a sheet runs them back
// (RunBack). It answers only for a planar face of a prism build
// (topo.Face.PrismConstruction) whose loops are all closed chains of straight
// edges, which are then the recorded section's simple polygons. It reads f and
// nothing else, so a replay under any placement decides the same.
func FaceOutward(ctx context.Context, f *topo.Face) ([]int, error) {
	if _, ok := f.PrismConstruction(); !ok || f.NormalBound != 0 {
		return nil, nil
	}
	if _, plane := f.Surface.(surfacegeom.Plane); !plane {
		return nil, nil
	}
	uses := 0
	for _, l := range f.Loops {
		uses += len(l.CoEdges)
		for _, ce := range l.CoEdges {
			if _, line := ce.Edge.Curve.(surfacegeom.Line3); !line {
				return nil, nil
			}
		}
	}
	if uses == 0 || uses > maxOutwardUses {
		return nil, nil
	}
	var against []int
	for i, l := range f.Loops {
		counter, known, err := polygonTurn(ctx, f, l)
		if err != nil {
			return nil, err
		}
		if known && counter != l.Outer {
			against = append(against, i)
		}
	}
	return against, nil
}

// polygonTurn reports whether the straight-edged loop l of planar face f runs
// counter-clockwise seen from outside. It takes twice the loop's vector area
// exactly over the held vertices and asks its sign about f's outward normal.
// known is false for a loop that does not close on its own vertices and for
// one whose area does not exceed what the vertex bounds and the normal's bound
// can move it by.
func polygonTurn(ctx context.Context, f *topo.Face, l *topo.Loop) (counter, known bool, err error) {
	n := len(l.CoEdges)
	if n < 3 {
		return false, false, nil
	}
	from := func(ce topo.CoEdge) *topo.Vertex {
		if ce.Forward {
			return ce.Edge.Start
		}
		return ce.Edge.End
	}
	to := func(ce topo.CoEdge) *topo.Vertex {
		if ce.Forward {
			return ce.Edge.End
		}
		return ce.Edge.Start
	}
	first := from(l.CoEdges[0])
	normal, err := topobuild.NormalAt(f, first.Position)
	if err != nil || !proofbound.FiniteVec(first.Position) {
		return false, false, nil //nolint:nilerr // a face with no normal here keeps its walk.
	}
	origin := proofarith.DyVec(first.Position)
	var area proofarith.DyV3
	perimeter, displacement := 0.0, 0.0
	for i, ce := range l.CoEdges {
		if i%outwardPollUses == 0 {
			if err := ctx.Err(); err != nil {
				return false, false, err
			}
		}
		a, b := from(ce), to(ce)
		if b != from(l.CoEdges[(i+1)%n]) || !proofbound.FiniteVec(a.Position) || !proofbound.FiniteVec(b.Position) {
			return false, false, nil
		}
		pa := proofarith.DvSub(proofarith.DyVec(a.Position), origin)
		pb := proofarith.DvSub(proofarith.DyVec(b.Position), origin)
		area = proofarith.DvAdd(area, proofarith.DvCross(pa, pb))
		edge := proofarith.DvSub(pb, pa)
		perimeter = proofbound.AbsSumUpper(perimeter, proofarith.DySqrtUp(proofarith.DvDot(edge, edge)))
		displacement = max(displacement, a.Bound.Base())
	}
	signed := proofarith.DvDot(area, proofarith.DyVec(normal.Value))
	// With every vertex q_i = p_i + d_i and |d_i| ≤ d, twice the area of the n
	// corners moves by Σ d_i×(p_{i+1} − p_{i−1}) + Σ d_i×d_{i+1}, at most
	// 2·perimeter·d + n·d². Offsets that turn a quarter from corner to corner
	// reach n·d². A normal within nb of the true one reads the area within
	// |area|·nb.
	held := proofarith.DySqrtUp(proofarith.DvDot(area, area))
	charge := proofbound.AbsSumUpper(
		proofbound.ProductUpper(held, normal.Bound.Base()),
		proofbound.ProductUpper(2, proofbound.ProductUpper(perimeter, displacement)),
		proofbound.ProductUpper(float64(n), proofbound.ProductUpper(displacement, displacement)),
	)
	limit, ok := proofarith.DyOf(charge)
	if !ok || proofarith.DyCmp(proofarith.DyAbs(signed), limit) <= 0 {
		return false, false, nil
	}
	return signed.Sign() > 0, true, nil
}

// RunBack reverses the loops of f that loops names, each from the same first
// use: the uses are taken in the opposite order and every one changes its
// direction. The face's surface, side, curves and vertices stay.
func RunBack(f *topo.Face, loops []int) {
	for _, i := range loops {
		walk := f.Loops[i].CoEdges
		if len(walk) == 0 {
			continue
		}
		slices.Reverse(walk[1:])
		for j := range walk {
			walk[j].Forward = !walk[j].Forward
		}
	}
}
