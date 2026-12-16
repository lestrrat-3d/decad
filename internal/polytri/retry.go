package polytri

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// The limits of the second cutting, and how often it looks at the context. A
// unit of work is an ear tip looked at or a place of the ring read for it.
const (
	maxRetryRing = 1 << 12 // places of the joined ring
	maxRetryWork = 1 << 27 // units
	retryPoll    = 1 << 12 // units between two Err calls
)

// turnFloor is the least sum of the two products' magnitudes at which turn
// trusts their float difference: underflow costs far less than the margin.
const turnFloor = 0x1p-900

// retry cuts the joined ring of a refused face a second time with exact signs.
// It does so only where outer and holes are exactly well formed, the ring has
// at most maxRing places, and within the lesser of twice the first cutting's
// units and maxWork. Nil triangles with a nil error keep the refusal; the only
// error is the context's.
func retry(ctx context.Context, points []Point, ring []int, outer []Point, holes [][]Point,
	first uint64, maxRing int, maxWork uint64) ([][3]int, error) {
	tris, _, err := retryForm(ctx, points, ring, outer, holes, first, maxRing, maxWork)
	return tris, err
}

// ringForm says what is known of whether a face's rings are exactly well formed.
type ringForm int

const (
	formUnknown ringForm = iota
	formSound
	formBroken
)

// retryForm is retry, and says what it found of the rings.
func retryForm(ctx context.Context, points []Point, ring []int, outer []Point, holes [][]Point,
	first uint64, maxRing int, maxWork uint64) ([][3]int, ringForm, error) {
	if len(ring) > maxRing {
		return nil, formUnknown, nil
	}
	if err := ctx.Err(); err != nil {
		return nil, formUnknown, err
	}
	ok, err := wellFormed(ctx, outer, holes)
	if err != nil {
		return nil, formUnknown, err
	}
	if !ok {
		return nil, formBroken, nil
	}
	tris, err := clipExact(points, ring, &meter{poll: ctx.Err, limit: min(2*first, maxWork)})
	return tris, formSound, err
}

// wellFormed reports whether every ring is simple with no point repeated in a
// row, no two rings meet, every hole lies inside the outline and outside the
// other holes, the outline runs counter-clockwise and the holes clockwise,
// exactly on the given coordinates. They MUST be finite.
func wellFormed(ctx context.Context, outer []Point, holes [][]Point) (bool, error) {
	loops := make([][]r3.Vec, 0, 1+len(holes))
	for _, ring := range append([][]Point{outer}, holes...) {
		loop := make([]r3.Vec, len(ring))
		for i, p := range ring {
			// Regions drops a repeated point, so it is looked for here.
			if p == ring[(i+1)%len(ring)] {
				return false, nil
			}
			loop[i] = r3.Vec{X: p[0], Y: p[1]}
		}
		loops = append(loops, loop)
	}
	// With this origin and these axes the plane coordinates are x and y.
	regions, err := meshslice.Regions(ctx, r3.Vec{}, r3.Vec{Z: 1}, r3.Vec{X: 1}, loops)
	if errors.Is(err, meshslice.ErrNesting) {
		return false, nil
	}
	if err != nil {
		return false, err
	}
	// Regions leaves out a ring whose points lie on one line, which the count of
	// holes shows.
	return len(regions) == 1 && regions[0].Outer == 0 && len(regions[0].Holes) == len(holes), nil
}

// meter counts the units of a cutting against its limit and polls the context
// before the first unit and before the unit after every retryPoll of them. It
// polls only when a further unit is asked for, so a cutting or a pass that ends
// on such a unit makes no poll there. Where the limit falls on that unit too and
// more work is asked for, it polls once and then stops.
type meter struct {
	poll        func() error
	used, limit uint64
}

// grant returns how many units may be spent before the next call, 0 at the
// limit. It is called only when at least one more unit is wanted.
func (m *meter) grant() (int, error) {
	if m.used%retryPoll == 0 {
		if err := m.poll(); err != nil {
			return 0, err
		}
	}
	return int(min(m.limit-m.used, retryPoll-m.used%retryPoll)), nil
}

// clipExact is clip with the turn of the ear tip, the point-in-ear test and the
// turn of the last triangle exact, so every triangle it gives is
// counter-clockwise. It does at most m.limit units. Nil triangles with a nil
// error say the ring was not cut: no ear, the limit, or a dropped last
// triangle that overcovers refuses. The only error is m.poll's.
func clipExact(points []Point, joined []int, m *meter) ([][3]int, error) {
	ring := append([]int(nil), joined...)
	var tris [][3]int
	for len(ring) > 3 {
		found := false
		for i := range ring {
			prev, cur, next := ring[(i+len(ring)-1)%len(ring)], ring[i], ring[(i+1)%len(ring)]
			a, b, c := points[prev], points[cur], points[next]
			n, err := m.grant()
			if n == 0 {
				return nil, err
			}
			m.used++
			if turn(a, b, c) <= 0 {
				continue
			}
			blocked := false
			for at := 0; at < len(ring) && !blocked; {
				n, err := m.grant()
				if n == 0 {
					return nil, err
				}
				end := min(at+n, len(ring))
				if k := blocker(points, ring[at:end], [3]int{prev, cur, next}); k >= 0 {
					blocked, end = true, at+k+1
				}
				m.used += uint64(end - at)
				at = end
			}
			if blocked {
				continue
			}
			tris = append(tris, [3]int{prev, cur, next})
			ring = append(ring[:i], ring[i+1:]...)
			found = true
			break
		}
		if !found {
			return nil, nil
		}
	}
	last := [3]int{ring[0], ring[1], ring[2]}
	if turn(points[last[0]], points[last[1]], points[last[2]]) > 0 {
		return append(tris, last), nil
	}
	if overcovers(points, joined, last) {
		return nil, nil
	}
	return tris, nil
}

// blocker returns the first place of places whose point blocks the
// counter-clockwise ear, one in the closed triangle that is not a corner, or -1.
func blocker(points []Point, places []int, ear [3]int) int {
	a, b, c := points[ear[0]], points[ear[1]], points[ear[2]]
	lo := Point{min(a[0], b[0], c[0]), min(a[1], b[1], c[1])}
	hi := Point{max(a[0], b[0], c[0]), max(a[1], b[1], c[1])}
	for k, other := range places {
		p := points[other]
		if other == ear[0] || other == ear[1] || other == ear[2] || p == a || p == b || p == c {
			continue
		}
		if p[0] < lo[0] || p[0] > hi[0] || p[1] < lo[1] || p[1] > hi[1] {
			continue
		}
		if turn(a, b, p) >= 0 && turn(b, c, p) >= 0 && turn(c, a, p) >= 0 {
			return k
		}
	}
	return -1
}

// turn is the exact sign of (b - a) x (c - a). Every coordinate MUST be finite.
func turn(a, b, c Point) int {
	// float64() stops a fused multiply-add, which the bound below does not cover.
	l := float64((b[0] - a[0]) * (c[1] - a[1]))
	r := float64((b[1] - a[1]) * (c[0] - a[0]))
	d, s := l-r, math.Abs(l)+math.Abs(r)
	if s >= turnFloor && math.Abs(d) > s*0x1p-50 {
		if d > 0 {
			return 1
		}
		return -1
	}
	if sign, ok := proof.Orient2SignExpansion(a[0], a[1], b[0], b[1], c[0], c[1]); ok {
		return sign
	}
	ax, ay := proof.DyOfFinite(a[0]), proof.DyOfFinite(a[1])
	return proof.DyCmp(
		proof.DyMul(proof.DySubScalar(proof.DyOfFinite(b[0]), ax), proof.DySubScalar(proof.DyOfFinite(c[1]), ay)),
		proof.DyMul(proof.DySubScalar(proof.DyOfFinite(b[1]), ay), proof.DySubScalar(proof.DyOfFinite(c[0]), ax)))
}
