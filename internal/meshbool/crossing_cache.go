package meshbool

import (
	"context"
	"sync"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// crossingCache hands the exact point where a facet edge crosses the other
// operand's facet plane from the first of the edge's two facets to the second,
// so one contact search builds each such point once and names it by one set of
// integers.
//
// Both facets would build the same integers. The plane's normal and origin
// come from the same facet, so the edge's ends have the same plane values, and
// proof.XplaneCrossing negates all four of its terms when the ends are swapped
// and then makes the weight positive. Whether a pair finds the point here
// therefore changes nothing but the work. A point is dropped once read: a
// closed mesh asks for it twice.
type crossingCache struct {
	shards [crossingShards]crossingShard
}

const crossingShards = 64

type crossingShard struct {
	mu     sync.Mutex
	points map[crossingKey]proof.Xpt
}

// crossingKey is an edge by its two vertices, lower first, and the facet of the
// other operand whose plane it crosses. second is set for an edge of the
// second operand.
type crossingKey struct {
	lo, hi, plane int
	second        bool
}

func (c *crossingCache) shard(k crossingKey) *crossingShard {
	return &c.shards[uint(k.lo*31+k.hi*17+k.plane)%crossingShards]
}

func (c *crossingCache) take(k crossingKey) (proof.Xpt, bool) {
	s := c.shard(k)
	s.mu.Lock()
	defer s.mu.Unlock()
	p, ok := s.points[k]
	if ok {
		delete(s.points, k)
	}
	return p, ok
}

func (c *crossingCache) put(k crossingKey, p proof.Xpt) {
	s := c.shard(k)
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.points == nil {
		s.points = map[crossingKey]proof.Xpt{}
	}
	s.points[k] = p
}

// pairCrossings is a crossingCache as one facet pair reads it. A nil
// *pairCrossings builds every point.
type pairCrossings struct {
	cache      *crossingCache
	pair       ContactPair
	triA, triB [3]int
}

// edges is the view for the pair's first facet crossing the second's plane,
// or, with second set, the reverse.
func (p *pairCrossings) edges(second bool) facetCrossings {
	if p == nil {
		return facetCrossings{}
	}
	if second {
		return facetCrossings{cache: p.cache, tri: p.triB, plane: p.pair.I, second: true}
	}
	return facetCrossings{cache: p.cache, tri: p.triA, plane: p.pair.J}
}

// facetCrossings reads and fills the cache for one facet against one plane.
type facetCrossings struct {
	cache  *crossingCache
	tri    [3]int
	plane  int
	second bool
}

// point returns the crossing of the edge from corner i to corner j, calling
// build when the cache does not hold it.
func (f facetCrossings) point(i, j int, build func() proof.Xpt) proof.Xpt {
	if f.cache == nil {
		return build()
	}
	k := crossingKey{lo: min(f.tri[i], f.tri[j]), hi: max(f.tri[i], f.tri[j]), plane: f.plane, second: f.second}
	if p, ok := f.cache.take(k); ok {
		return p
	}
	p := build()
	f.cache.put(k, p)
	return p
}

// sharedCrossingRunner is RunContactBatch with one crossingCache across all
// the batches it runs.
func sharedCrossingRunner() ContactBatchRunner {
	cache := &crossingCache{}
	classify := func(ma, mb *BoolMesh, pair ContactPair, axis *separatingAxis) ContactBatchResult {
		if contactPairSeparated(ma, mb, pair, axis) {
			return ContactBatchResult{Contact: TriContact{EdgeA: -1, EdgeB: -1}}
		}
		return classifyContactPairShared(ma, mb, pair,
			&pairCrossings{cache: cache, pair: pair, triA: ma.Tris[pair.I], triB: mb.Tris[pair.J]})
	}
	return func(ctx context.Context, ma, mb *BoolMesh, pairs []ContactPair, results []ContactBatchResult, workers int) error {
		return runContactBatch(ctx, ma, mb, pairs, results, workers, classify)
	}
}
