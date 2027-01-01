package filletband

import (
	"math"
	"slices"
	"sync"

	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// poleEntry is one kept PoleRead. Its readers share terms.Normal and must not write it.
type poleEntry struct {
	walks []survey2d.SideWalk
	terms PoleTerms
	ok    bool
	why   string
}

// keptPoleRead is poleRead, computed once per loop, walk and radius within one
// operation: one loop fillet asks it dozens of times for each pole arc.
func keptPoleRead(memo *sync.Map, walks []survey2d.SideWalk, i int, r float64) (PoleTerms, bool, string) {
	key := [4]uint64{uint64(i), math.Float64bits(r), math.Float64bits(walks[i].StartU), math.Float64bits(walks[i].StartV)}
	if kept, found := memo.Load(key); found {
		if p, is := kept.(*poleEntry); is && slices.EqualFunc(p.walks, walks, sameWalk) {
			return p.terms, p.ok, p.why
		}
	}
	terms, ok, why := poleRead(walks, i, r)
	memo.Store(key, &poleEntry{walks: slices.Clone(walks), terms: terms, ok: ok, why: why})
	return terms, ok, why
}

// sameWalk compares every field of two walks' geometry, each float by its bits:
// PoleTerms returns them verbatim, -0 included. A walk holding spans matches none.
func sameWalk(a, b survey2d.SideWalk) bool {
	x, y := walkFloats(a), walkFloats(b)
	return slices.EqualFunc(x[:], y[:], func(p, q float64) bool { return math.Float64bits(p) == math.Float64bits(q) }) &&
		a.Closed == b.Closed && a.Kind == b.Kind && a.Reversed == b.Reversed && a.FitInterpolated == b.FitInterpolated &&
		len(a.Spans) == 0 && len(b.Spans) == 0 && slices.Equal(a.Segs, b.Segs)
}

func walkFloats(w survey2d.SideWalk) [29]float64 {
	return [...]float64{w.StartU, w.StartV, w.EndU, w.EndV, w.StartBound.U, w.StartBound.V, w.EndBound.U, w.EndBound.V,
		w.TanInU, w.TanInV, w.TanOutU, w.TanOutV, w.TanInBound, w.TanOutBound, w.Length, w.LengthBound, w.LengthUpper,
		w.CoordUpper, w.AxisRadiusUpper, w.AxisMomentUpper, w.StartVBound, w.EndVBound, w.CVBound,
		w.CU, w.CV, w.Radius, w.RadiusBound, w.Th0, w.Th1}
}
