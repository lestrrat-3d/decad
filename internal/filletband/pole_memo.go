package filletband

import (
	"slices"
	"sync"

	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// poleKey picks the kept PoleRead to compare against.
type poleKey struct {
	i       int
	r, u, v float64
}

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
	key := poleKey{i: i, r: r, u: walks[i].StartU, v: walks[i].StartV}
	if kept, found := memo.Load(key); found {
		if p, is := kept.(*poleEntry); is && slices.EqualFunc(p.walks, walks, sameWalk) {
			return p.terms, p.ok, p.why
		}
	}
	terms, ok, why := poleRead(walks, i, r)
	memo.Store(key, &poleEntry{walks: slices.Clone(walks), terms: terms, ok: ok, why: why})
	return terms, ok, why
}

// sameWalk compares every field of two walks' geometry. A walk holding spans
// matches none.
func sameWalk(a, b survey2d.SideWalk) bool {
	return a.StartU == b.StartU && a.StartV == b.StartV && a.EndU == b.EndU && a.EndV == b.EndV &&
		a.StartBound == b.StartBound && a.EndBound == b.EndBound && a.Closed == b.Closed &&
		a.TanInU == b.TanInU && a.TanInV == b.TanInV && a.TanOutU == b.TanOutU && a.TanOutV == b.TanOutV &&
		a.TanInBound == b.TanInBound && a.TanOutBound == b.TanOutBound && a.Length == b.Length &&
		a.LengthBound == b.LengthBound && a.LengthUpper == b.LengthUpper && a.CoordUpper == b.CoordUpper &&
		a.AxisRadiusUpper == b.AxisRadiusUpper && a.AxisMomentUpper == b.AxisMomentUpper &&
		a.StartVBound == b.StartVBound && a.EndVBound == b.EndVBound && a.CVBound == b.CVBound &&
		a.Kind == b.Kind && a.CU == b.CU && a.CV == b.CV && a.Radius == b.Radius &&
		a.RadiusBound == b.RadiusBound && a.Th0 == b.Th0 && a.Th1 == b.Th1 &&
		len(a.Spans) == 0 && len(b.Spans) == 0 && a.Reversed == b.Reversed &&
		a.FitInterpolated == b.FitInterpolated && slices.Equal(a.Segs, b.Segs)
}
