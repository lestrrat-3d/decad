package stackedrecord

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// sectionReads keeps the plane-local integrals one build of a stacked record
// works out, so a moved copy of the record reads them back. They hold nothing
// that depends on the frame or the placement. A reading is found by the bits of
// every segment it was integrated from, so a changed section integrates again.
// Only loops of lines, arcs and circles are kept: integrating them charges no
// free-form work. Filled by one build and read-only after it.
type sectionReads struct {
	regions []regionRead
	loops   []loopRead
}

// regionRead is the fields of a region's first-order integrals that regionPart reads.
type regionRead struct {
	key                                                   []loopKey
	coordUpper, area, areaBound, mu, muBound, mv, mvBound float64
}

type loopRead struct {
	key  loopKey
	area proofbound.BoundedScalar
}

type loopKey []sectionrecord.SegmentBits

func keyOfLoop(loop sectionrecord.LoopRecord) (loopKey, bool) {
	key := make(loopKey, len(loop.Segments))
	for i, segment := range loop.Segments {
		bits, ok := sectionrecord.BitsOf(segment)
		if !ok {
			return nil, false
		}
		key[i] = bits
	}
	return key, true
}

func keyOfRegion(region momentinput.Profile) ([]loopKey, bool) {
	keys := make([]loopKey, 1+len(region.Holes))
	for i := range keys {
		loop := region.Outer
		if i > 0 {
			loop = region.Holes[i-1]
		}
		key, ok := keyOfLoop(loop)
		if !ok {
			return nil, false
		}
		keys[i] = key
	}
	return keys, true
}

// sectionKeeper is one build's view of the reads: held is what an earlier build
// kept, and fresh collects this build's own readings when none are held. The
// zero value keeps and finds nothing.
type sectionKeeper struct {
	held, fresh *sectionReads
}

func keeperOf(held *sectionReads) sectionKeeper {
	if held != nil {
		return sectionKeeper{held: held}
	}
	return sectionKeeper{fresh: &sectionReads{}}
}

// kept is the reads the built payload carries.
func (k sectionKeeper) kept() *sectionReads {
	if k.held != nil {
		return k.held
	}
	return k.fresh
}

func (k sectionKeeper) regionIntegrals(ctx context.Context, region momentinput.Profile,
	work *freeform.FreeformWork) (momentinput.Integrals, error) {
	var key []loopKey
	keyed := false
	if k.kept() != nil {
		key, keyed = keyOfRegion(region)
	}
	if keyed && k.held != nil {
		for _, r := range k.held.regions {
			if slices.EqualFunc(r.key, key, slices.Equal[loopKey]) {
				if err := ctx.Err(); err != nil {
					return momentinput.Integrals{}, err
				}
				return momentinput.Integrals{CoordUpper: r.coordUpper, Area: r.area, AreaBound: r.areaBound,
					Mu: r.mu, MuBound: r.muBound, Mv: r.mv, MvBound: r.mvBound}, nil
			}
		}
	}
	ig, err := region.EvaluatorIntegralsContext(ctx, freeform.MomentFirstOrder, work)
	if err == nil && keyed && k.fresh != nil {
		k.fresh.regions = append(k.fresh.regions, regionRead{key: key, coordUpper: ig.CoordUpper,
			area: ig.Area, areaBound: ig.AreaBound, mu: ig.Mu, muBound: ig.MuBound, mv: ig.Mv, mvBound: ig.MvBound})
	}
	return ig, err
}

func (k sectionKeeper) loopArea(ctx context.Context, loop sectionrecord.LoopRecord) (proofbound.BoundedScalar, error) {
	var key loopKey
	keyed := false
	if k.kept() != nil {
		key, keyed = keyOfLoop(loop)
	}
	if keyed && k.held != nil {
		for _, l := range k.held.loops {
			if slices.Equal(l.key, key) {
				return l.area, ctx.Err()
			}
		}
	}
	area, err := momentinput.LoopEnclosedArea(ctx, loop)
	if err == nil && keyed && k.fresh != nil {
		k.fresh.loops = append(k.fresh.loops, loopRead{key: key, area: area})
	}
	return area, err
}

// WithReadsOf is sp carrying the section reads built's build kept.
func (sp Payload) WithReadsOf(built Payload) Payload {
	sp.reads = built.reads
	return sp
}
