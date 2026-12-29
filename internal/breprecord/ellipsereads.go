package breprecord

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/filletband"
)

// ellipseRead is the length of one LF4 corner ellipse with the radius and
// kappa enclosures it was worked out from.
type ellipseRead struct {
	r, kappa    filletband.Interval
	held, bound float64
}

// ellipseKeeper is one build's view of the corner ellipse lengths: held is what
// earlier builds kept on the payload, and fresh collects what this build works
// out. A length depends on the two enclosures alone, found again by their exact
// endpoints, so a moved copy of the record reads it back. The kept slice is
// never written, so copies of one body may build at once. A nil keeper keeps
// nothing.
type ellipseKeeper struct {
	held, fresh []ellipseRead
}

// quarterLength is filletband.QuarterEllipseLength as an edge holds it, worked
// out once for each pair of enclosures.
func (k *ellipseKeeper) quarterLength(r, kappa filletband.Interval) (float64, float64, error) {
	same := func(a, b filletband.Interval) bool { return a.Lo.Cmp(b.Lo) == 0 && a.Hi.Cmp(b.Hi) == 0 }
	match := func(e ellipseRead) bool { return same(e.r, r) && same(e.kappa, kappa) }
	if k != nil {
		for _, reads := range [][]ellipseRead{k.held, k.fresh} {
			if i := slices.IndexFunc(reads, match); i >= 0 {
				return reads[i].held, reads[i].bound, nil
			}
		}
	}
	length, err := filletband.QuarterEllipseLength(r, kappa)
	if err != nil {
		return 0, 0, err
	}
	held, bound := heldOf(length)
	if k != nil {
		k.fresh = append(k.fresh, ellipseRead{r: r, kappa: kappa, held: held, bound: bound})
	}
	return held, bound, nil
}

// kept is the reads the built payload carries.
func (k *ellipseKeeper) kept() []ellipseRead {
	if len(k.fresh) == 0 {
		return k.held
	}
	return append(slices.Clip(k.held), k.fresh...)
}
