package coilshell

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// CutStock is the cylinder a groove's coil is cut from. Its length runs from the profile plane's origin along the axis,
// and nothing but its two ends interrupts the wall where the groove runs. A bore's body reaches past the groove's root.
type CutStock struct {
	External       bool // a rod, whose groove opens outward
	Radius, Length float64
	// Sagitta is the most the held cylinder's facets lie inside the true one. They never lie outside it.
	Sagitta float64
}

// CutFloor holds floors under the bounds of the body a groove's coil leaves in a cylinder. Zero proves nothing.
type CutFloor struct {
	Area  float64 // under the body's area bound
	Reach float64 // under its mesh's surface bound
}

// cutFloorStep is what each station step of one length adds.
type cutFloorStep struct {
	root, crest, own, reach float64
	parted                  bool // the held cylinder runs between the groove's root and its mouth
}

// CutFloor reads floors under the bounds of cp cut from stock, from the coil's record alone
// (agent-docs/thread-surface-design.md §7). It returns only a context error or a refusal of that record.
//
// The cut keeps a coil corner inside the stock with the bound the coil gave it, and gives a corner on the crest at least
// the sum of the slabs of the two facets that meet there (meshbool.RimBound). No plane or cylinder tightens the slab of a
// coil wall, so it is the facet's bound, which is the largest of its corners'.
//
// Those corners exist only where the root lies in the held stock and the mouth outside it. A step counts its root and
// crest sides only where both hold for whole chords, wherever between the true cylinder and Sagitta inside it the stock's
// facets lie. A step of a shallower groove adds the coil's own allowance alone.
//
// A flank facet that is cut off at the crest or an end has a corner there. So a facet with a side on the root's edge, on
// either side of it, is charged at least its own coil facet's bound times that side, and a facet with a side on the crest,
// on the flank or the land, at least the flank's. No facet has two of those sides. A face may be charged its largest bound
// times its perimeter instead, and that perimeter holds the same sides. The coil's own area allowance comes on top, and
// holds every cell's density term (MeshProofs).
//
// Both ends of a crest side lie in their stations' half-planes, on stock facets, so the side is at least as long as its
// trace across the axis at the stock's least radius. Its rise is not counted, because a clipped end moves along its flank
// and may lower it.
//
// A mesh's surface bound (facetedrecord.Payload.BoundaryBound) may restate a crest corner's, but not a kept root corner's.
//
// The departures and densities are the floats the cut itself charges. Only the chords and the sums round, and down.
func (cp Payload) CutFloor(ctx context.Context, stock CutStock) (CutFloor, error) {
	if err := ctx.Err(); err != nil {
		return CutFloor{}, err
	}
	rec, err := cp.Record()
	if err != nil {
		return CutFloor{}, err
	}
	if len(rec.Pts) != 4 || len(rec.LoopIdx) != 1 {
		return CutFloor{}, nil
	}
	capTris, err := triangulation.Triangulate(ctx, rec.Pts, rec.LoopIdx)
	if err != nil {
		return CutFloor{}, triangulation.WrapLoftError(err)
	}
	rec.turnable = slices.Contains(capTurns(rec, capTris, len(rec.Pts)), true)
	var rho, far, low, high [4]float64
	for i := range rho {
		rho[i], far[i] = proofbound.RatFloatDown(rec.Rho[i].Lo), proofbound.RatFloatUp(rec.Rho[i].Hi)
		low[i], high[i] = proofbound.RatFloatDown(rec.Zeta[i].Lo), proofbound.RatFloatUp(rec.Zeta[i].Hi)
	}
	// The root is the profile's side farthest into the stock. m1 and m2 are the mouth's corners before and after it.
	a := 0
	for i := range 4 {
		x, y := rho[i]+rho[(i+1)%4], rho[a]+rho[(a+1)%4]
		if stock.External && x < y || !stock.External && x > y {
			a = i
		}
	}
	b, m1, m2 := (a+1)%4, (a+3)%4, (a+2)%4
	// Each corner of the held coil and of the held stock is within slip of its exact place, along the axis and across it.
	// Every test below of where a chord lies in the stock leaves margin for the two and for its own rounding.
	slip := 0x1p-44 * (stock.Length + cp.Pitch*(cp.Turns+2) + stock.Radius + max(rho[a], rho[m1]) +
		cp.Frame.Origin().Len() + cp.Xform.Translation().Len())
	margin := 3 * slip
	inner := intervaljet.Down(stock.Radius - stock.Sagitta)
	past := func(r float64) bool { return r > stock.Radius == stock.External && r != stock.Radius }
	if !(inner > 0) || !(stock.Sagitta >= 0) || proofbound.IsNonFinite(slip) ||
		!past(rho[m1]) || !past(rho[m2]) || past(rho[a]) || past(rho[b]) {
		return CutFloor{}, nil
	}
	// The root and the mouth lie on either side of the held cylinder. A chord bows inward from its ends, so the pair
	// outside it is tested at its chords' middles.
	within, beyond := [2]int{a, b}, [2]int{m1, m2}
	if !stock.External {
		within, beyond = beyond, within
	}
	parted := func(turns float64) bool {
		bow := math.Cos(math.Pi*turns) * (1 - 0x1p-40)
		return max(far[within[0]], far[within[1]])+margin < inner && min(rho[beyond[0]], rho[beyond[1]])*bow-margin > stock.Radius
	}
	measure := func(dt *big.Rat) (cutFloorStep, error) {
		var s cutFloorStep
		dep, err := rec.departures(dt)
		if err != nil {
			return s, err
		}
		density, _, err := cellProofs(rec, [][2]int{{0, 1}, {1, 2}, {2, 3}, {3, 0}}, dt, 0)
		if err != nil {
			return s, err
		}
		for _, x := range density {
			s.own = sumDown(s.own, x)
		}
		turns := proofbound.RatFloatDown(dt)
		if turns > 0.25 {
			// Past half a turn a shorter step has the longer chord, so turns would not round the sine down.
			return s, nil
		}
		if s.parted = parted(proofbound.RatFloatUp(dt)); !s.parted {
			return s, nil
		}
		sin := 2 * math.Sin(math.Pi*turns) * (1 - 0x1p-40)
		across := func(r float64) float64 { return max(0, r*sin-2*slip) }
		chord := func(r float64) float64 { return max(0, math.Hypot(r*sin, cp.Pitch*turns)*(1-0x1p-40)-2*slip) }
		// Every facet of a wall has a corner on each of the wall's two edges, and a corner has the larger departure of the
		// two walls that meet there.
		at := func(v int) float64 { return max(dep[(v+3)%4], dep[v]) }
		before, root, after := max(at(m1), at(a)), max(at(a), at(b)), max(at(b), at(m2))
		s.root = (before+root)*chord(rho[a]) + (root+after)*chord(rho[b])
		s.crest = 2 * (before + after) * across(inner)
		s.reach = root
		return s, nil
	}
	var out CutFloor
	edge := 1e-6*cp.Pitch + margin
	steps := map[int64]cutFloorStep{}
	budget := proofbound.NewWorkBudget(ctx)
	for j := range rec.N {
		if err := budget.Step(); err != nil {
			return CutFloor{}, err
		}
		parts := rec.stepParts(j)
		s, ok := steps[parts]
		if !ok {
			if s, err = measure(rec.step(parts)); err != nil {
				return CutFloor{}, err
			}
			steps[parts] = s
		}
		from, to := proofbound.RatFloatDown(rec.Fraction(j)), proofbound.RatFloatUp(rec.Fraction(j+1))
		inside := func(v, w int) bool {
			return min(low[v], low[w])+cp.Pitch*from > edge && max(high[v], high[w])+cp.Pitch*to < stock.Length-edge
		}
		out.Area = sumDown(out.Area, s.own)
		if !s.parted || !inside(a, b) {
			continue
		}
		out.Area = sumDown(out.Area, s.root*(1-0x1p-50))
		out.Reach = max(out.Reach, s.reach)
		if inside(m1, m2) {
			out.Area = sumDown(out.Area, s.crest*(1-0x1p-50))
		}
	}
	if err := ctx.Err(); err != nil { // a shorter walk never polls
		return CutFloor{}, err
	}
	return out, nil
}

// sumDown is a lower bound on a + b.
func sumDown(a, b float64) float64 { return intervaljet.Down(a + b) }
