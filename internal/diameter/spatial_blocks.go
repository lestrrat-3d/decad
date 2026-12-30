package diameter

import (
	"cmp"
	"context"
	"math"
	"math/bits"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

type spatialPoint struct {
	value r3.Vec
	index int
}

type spatialBlock struct {
	box        pointBlock
	begin, end int
}

// spatialPointBlocks groups nearby witnesses so one box bound can reject all
// pairs in two leaves. The original indices stay with each point for tie order.
//
// Each node splits its segment at the middle of its widest axis's order, and
// each leaf lists its points in its parent's axis order. That order,
// spatialCompare, breaks coordinate ties by the distinct original index, so
// it is a total order and admits exactly one sorted arrangement. A node
// therefore needs only to SELECT its middle: which points fall in each half
// is fixed by the order, not by how the node arranged them, and every child
// arranges its own half from scratch. Sorting each leaf on its parent's axis
// then restores the one arrangement a full sort at every node produced, so
// ordered and blocks are unchanged and the pair scan's polls and result are
// those of the full sort.
func spatialPointBlocks(ctx context.Context, points []r3.Vec) ([]spatialPoint, []spatialBlock, error) {
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return nil, nil, err
	}
	ordered := make([]spatialPoint, len(points))
	for i, point := range points {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		ordered[i] = spatialPoint{value: point, index: i}
	}
	blocks, err := partitionSpatial(ctx, budget, ordered)
	if err != nil {
		return nil, nil, err
	}
	return ordered, blocks, nil
}

// reachSamples is how many points reachWorthwhile reads.
const reachSamples = 64

// reachWorthwhile reports whether spatialReachPoints is likely to drop enough
// points to repay its pass over all of them: a quarter of an even sample must
// fall below its threshold. The sample's widest radius is at most the widest of
// all points, so the sample never drops fewer points than the full pass would.
// The answer only chooses which of two scans with the same result runs.
func reachWorthwhile(points []r3.Vec, seed pairMaximum) bool {
	if !(seed.distance > 1e-100 && seed.distance < 1e100) || len(points) < reachSamples {
		return false
	}
	center := reachCenter(points, seed)
	var radius [reachSamples]float64
	widest := 0.0
	stride := len(points) / reachSamples
	for k := range radius {
		radius[k] = points[k*stride].Sub(center).Len()
		widest = max(widest, radius[k])
	}
	least := seed.distance*skipMargin - widest
	below := 0
	for _, r := range radius {
		if r < least {
			below++
		}
	}
	return below >= reachSamples/4
}

// reachCenter is the middle of seed's witness pair, the center from which
// spatialReachPoints measures.
func reachCenter(points []r3.Vec, seed pairMaximum) r3.Vec {
	return points[seed.i].Add(points[seed.j]).Scale(0.5)
}

// spatialReachPoints keeps, with their original indices, the points that can
// be part of a pair at least as far apart as seed's witness.
//
// For any center c, |p-q| <= |p-c| + |q-c|, so a point p with |p-c| plus the
// largest such radius below seed.distance*skipMargin is in no pair whose float
// Len reaches seed.distance: the rounding argument of skipMargin covers the
// few roundings in the two radii, their sum and the pair's Len. Those pairs
// can never win betterPair, and both seed points are kept, so the scan of the
// kept points returns what the scan of all points returns. The center is
// chosen only to keep few points. Outside skipMargin's range for seed.distance
// every point is kept.
func spatialReachPoints(ctx context.Context, points []r3.Vec, seed pairMaximum) ([]spatialPoint, error) {
	budget := proofbound.NewWorkBudget(ctx)
	center := reachCenter(points, seed)
	radius := make([]float64, len(points))
	widest := 0.0
	for i, p := range points {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		radius[i] = p.Sub(center).Len()
		widest = max(widest, radius[i])
	}
	least := 0.0
	if seed.distance > 1e-100 && seed.distance < 1e100 {
		least = seed.distance*skipMargin - widest
	}
	kept := 0
	for _, r := range radius {
		if r >= least {
			kept++
		}
	}
	ordered := make([]spatialPoint, 0, kept)
	for i, p := range points {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if radius[i] >= least {
			ordered = append(ordered, spatialPoint{value: p, index: i})
		}
	}
	return ordered, budget.Err()
}

// partitionSpatial arranges ordered into leaf blocks and returns them.
func partitionSpatial(ctx context.Context, budget *proofbound.WorkBudget, ordered []spatialPoint) ([]spatialBlock, error) {
	blocks := make([]spatialBlock, 0, (len(ordered)+pointBlockSize-1)/pointBlockSize)
	var partition func(int, int, int) error
	// parentAxis is the axis the enclosing node split on, or -1 at the root.
	partition = func(begin, end, parentAxis int) error {
		if err := budget.Err(); err != nil {
			return err
		}
		lo, hi := ordered[begin].value, ordered[begin].value
		for _, entry := range ordered[begin+1 : end] {
			if err := budget.Step(); err != nil {
				return err
			}
			p := entry.value
			lo.X, lo.Y, lo.Z = math.Min(lo.X, p.X), math.Min(lo.Y, p.Y), math.Min(lo.Z, p.Z)
			hi.X, hi.Y, hi.Z = math.Max(hi.X, p.X), math.Max(hi.Y, p.Y), math.Max(hi.Z, p.Z)
		}
		if end-begin <= pointBlockSize {
			if parentAxis >= 0 {
				if err := sortSpatialWithin(budget, ordered[begin:end], parentAxis); err != nil {
					return err
				}
			}
			blocks = append(blocks, spatialBlock{box: pointBlock{min: lo, max: hi}, begin: begin, end: end})
			return nil
		}
		axis := 0
		span := hi.X - lo.X
		if hi.Y-lo.Y > span {
			axis, span = 1, hi.Y-lo.Y
		}
		if hi.Z-lo.Z > span {
			axis = 2
		}
		mid := begin + (end-begin)/2
		if err := selectSpatial(budget, ordered[begin:end], mid-begin, axis); err != nil {
			return err
		}
		if err := partition(begin, mid, axis); err != nil {
			return err
		}
		return partition(mid, end, axis)
	}
	if err := partition(0, len(ordered), -1); err != nil {
		return nil, err
	}
	return blocks, budget.Err()
}

// spatialCompare orders points by their axis coordinate, then by original
// index. The scan reaches it only with finite coordinates, so two
// coordinates neither below nor above each other are equal (signed zeros
// included), and the distinct indices make the order total.
func spatialCompare(a, b spatialPoint, axis int) int {
	ca, cb := coordinate(a.value, axis), coordinate(b.value, axis)
	if ca < cb {
		return -1
	}
	if ca > cb {
		return 1
	}
	return cmp.Compare(a.index, b.index)
}

// selectSpatial rearranges s so that s[k] is the point a full sort under
// spatialCompare places there, every point before it orders below it and
// every point after it above it.
func selectSpatial(budget *proofbound.WorkBudget, s []spatialPoint, k, axis int) error {
	return selectSpatialRounds(budget, s, k, axis, 2*bits.Len(uint(len(s))))
}

// selectSpatialRounds is selectSpatial with at most limit partition rounds;
// a range still open after them is sorted whole, which bounds the work on
// inputs whose pivots split badly.
func selectSpatialRounds(budget *proofbound.WorkBudget, s []spatialPoint, k, axis, limit int) error {
	lo, hi := 0, len(s)-1
	for rounds := 0; lo < hi; rounds++ {
		if rounds == limit {
			return sortSpatialWithin(budget, s[lo:hi+1], axis)
		}
		// Median of three moved to hi, then a Lomuto partition around it.
		mid := lo + (hi-lo)/2
		if spatialCompare(s[mid], s[lo], axis) < 0 {
			s[mid], s[lo] = s[lo], s[mid]
		}
		if spatialCompare(s[hi], s[lo], axis) < 0 {
			s[hi], s[lo] = s[lo], s[hi]
		}
		if spatialCompare(s[mid], s[hi], axis) < 0 {
			s[mid], s[hi] = s[hi], s[mid]
		}
		pivot := s[hi]
		store := lo
		for j := lo; j < hi; j++ {
			if err := budget.Step(); err != nil {
				return err
			}
			if spatialCompare(s[j], pivot, axis) < 0 {
				s[store], s[j] = s[j], s[store]
				store++
			}
		}
		s[store], s[hi] = s[hi], s[store]
		switch {
		case k == store:
			return nil
		case k < store:
			hi = store - 1
		default:
			lo = store + 1
		}
	}
	return nil
}

// sortSpatialWithin sorts s, and stops where budget ends.
func sortSpatialWithin(budget *proofbound.WorkBudget, s []spatialPoint, axis int) error {
	return proofbound.SortWithin(budget, s, func(a, b spatialPoint) int { return spatialCompare(a, b, axis) })
}

func coordinate(p r3.Vec, axis int) float64 {
	switch axis {
	case 0:
		return p.X
	case 1:
		return p.Y
	default:
		return p.Z
	}
}

// The ordered box endpoints come from finite spatial witnesses. The two
// directed gaps sum to the interval widths, so the larger gap also
// bounds the magnitude of the smaller one.
func blockPairDistanceUpperSq(a, b pointBlock) float64 {
	dx := max(b.max.X-a.min.X, a.max.X-b.min.X)
	dy := max(b.max.Y-a.min.Y, a.max.Y-b.min.Y)
	dz := max(b.max.Z-a.min.Z, a.max.Z-b.min.Z)
	return dx*dx + dy*dy + dz*dz
}

// extremePair supplies a real witness distance before the block scan. It
// changes only pruning: the winning pair still gets the exact-rational read.
func extremePair(ctx context.Context, points []r3.Vec) (pairMaximum, error) {
	extremes := [6]int{}
	budget := proofbound.NewWorkBudget(ctx)
	for i, p := range points {
		if err := budget.Step(); err != nil {
			return pairMaximum{}, err
		}
		for axis := range 3 {
			if coordinate(p, axis) < coordinate(points[extremes[axis*2]], axis) {
				extremes[axis*2] = i
			}
			if coordinate(p, axis) > coordinate(points[extremes[axis*2+1]], axis) {
				extremes[axis*2+1] = i
			}
		}
	}
	best := pairMaximum{}
	for a, i := range extremes {
		for _, j := range extremes[a+1:] {
			if i == j {
				continue
			}
			first, second := min(i, j), max(i, j)
			candidate := pairMaximum{
				distance: points[first].Sub(points[second]).Len(), i: first, j: second,
			}
			if betterPair(candidate, best) {
				best = candidate
			}
		}
	}
	return best, budget.Err()
}

func betterPair(candidate, best pairMaximum) bool {
	return candidate.distance > best.distance ||
		candidate.distance == best.distance &&
			(candidate.i < best.i || candidate.i == best.i && candidate.j < best.j)
}
