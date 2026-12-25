package smoothloft

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// stationRounding holds how far the ring corners of one mesh lie from their exact places
// (agent-docs/loft-sections-design.md §3.1). The zero value has rounded nothing.
type stationRounding struct {
	gap *big.Rat // the largest rounding of one coordinate
}

// hold returns the float nearest to q and keeps the rounding.
func (r *stationRounding) hold(q *big.Rat) (float64, error) {
	f, exact := q.Float64()
	if math.IsInf(f, 0) {
		return 0, fmt.Errorf("%w: a smooth loft station exceeds float64", decaderr.ErrUnsupported)
	}
	if !exact {
		if gap := abs(sub(rf(f), q)); r.gap == nil || gap.Cmp(r.gap) > 0 {
			r.gap = gap
		}
	}
	return f, nil
}

// charge adds what moving every corner by its rounding can change to the proven bounds of a mesh of count triangles.
// diameter must bound the length of every triangle edge of the exact mesh.
func (r *stationRounding) charge(count int, mesh, volume, area, diameter *big.Rat) (meshBound, volumeGap, areaGap, reach *big.Rat) {
	if r.gap == nil {
		return mesh, volume, area, diameter
	}
	shift := mul(rint(2), r.gap) // over the square root of 3 coordinates
	reach = add(diameter, mul(rint(2), shift))
	n := rint(int64(count))
	return add(mesh, shift),
		add(volume, div(mul(n, mul(shift, mul(reach, reach))), rint(2))),
		add(area, mul(n, mul(mul(rint(2), shift), add(reach, shift)))),
		reach
}

// sectionLevels are the drawn heights of sections at equal steps of the curve parameter.
type sectionLevels struct {
	at      []*big.Rat
	largest *big.Rat // the largest step
	equal   bool     // the steps are exactly equal
}

// readLevels admits ascending levels that are equally spaced up to the rounding of the levels themselves: a + i*s for
// some a and s, give or take one ulp of the largest level.
func readLevels(planes []sectionrecord.PlaneRecord) (sectionLevels, bool) {
	l := sectionLevels{at: make([]*big.Rat, len(planes)), equal: true}
	size := 0.0
	for i, plane := range planes {
		l.at[i] = rf(plane.Origin.Z)
		size = max(size, math.Abs(plane.Origin.Z))
	}
	for i := range len(planes) - 1 {
		step := l.step(i)
		if step.Sign() <= 0 {
			return sectionLevels{}, false
		}
		l.equal = l.equal && step.Cmp(l.step(0)) == 0
		if l.largest == nil || step.Cmp(l.largest) > 0 {
			l.largest = step
		}
	}
	if l.equal {
		return l, true
	}
	// A start exists for the step s exactly when no two levels ask for different ones, and each pair bounds s.
	above := math.Nextafter(size, math.Inf(1))
	if math.IsInf(above, 0) {
		return sectionLevels{}, false // no float spacing is left to read a rounding from
	}
	slack := mul(rint(2), sub(rf(above), rf(size)))
	var low, high *big.Rat
	for i := range l.at {
		for j := range i {
			apart, run := sub(l.at[i], l.at[j]), rint(int64(i-j))
			if least := div(sub(apart, slack), run); low == nil || least.Cmp(low) > 0 {
				low = least
			}
			if most := div(add(apart, slack), run); high == nil || most.Cmp(high) < 0 {
				high = most
			}
		}
	}
	return l, low.Cmp(high) <= 0
}

func (l sectionLevels) step(i int) *big.Rat { return sub(l.at[i+1], l.at[i]) }

// height bounds the distance between the end levels, as if every step were the largest.
func (l sectionLevels) height() *big.Rat { return mul(rint(int64(len(l.at)-1)), l.largest) }

// lowHeight is height with the smallest step in place of the largest.
func (l sectionLevels) lowHeight() *big.Rat {
	least := l.step(0)
	for i := 1; i < len(l.at)-1; i++ {
		if s := l.step(i); s.Cmp(least) < 0 {
			least = s
		}
	}
	return mul(rint(int64(len(l.at)-1)), least)
}

// level is the height at the parameter t of the whole loft. It runs linearly between two drawn levels, so every drawn
// section keeps its own.
func (l sectionLevels) level(t *big.Rat) *big.Rat {
	spans := int64(len(l.at) - 1)
	whole := mul(t, rint(spans))
	i := min(new(big.Int).Quo(whole.Num(), whole.Denom()).Int64(), spans-1)
	return add(l.at[i], mul(sub(whole, rint(i)), l.step(int(i))))
}
