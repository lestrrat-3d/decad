package rimbevel

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// minHoleStations is the fewest stations a hole's ring holds.
const minHoleStations = 8

// holeRing is the stations of one round hole, clockwise, so that its wall faces out of the material. bend[i] bounds the
// second derivative of the arc from station i to the next one, run at unit time and constant speed.
type holeRing struct {
	at   []sectionrecord.Point2
	bend []float64
}

// holeRings places the stations of every hole of in, and returns how far a held station lies from its circle at most.
//
// A station stands for the point of its circle on the same ray from the centre. The angles are even steps of a full turn
// to rounding, far below one step, so the arcs between those points go once around the circle.
func holeRings(ctx context.Context, in Input, stations int) ([]holeRing, float64, error) {
	out := make([]holeRing, len(in.Holes))
	round := 0.0
	for h, hole := range in.Holes {
		if err := ctx.Err(); err != nil {
			return nil, 0, err
		}
		radius := hole.Radius.Base()
		if !(radius > 0) || math.Abs(hole.TEnd-hole.TStart) != 1 {
			return nil, 0, declined("a hole is not a whole circle")
		}
		// radius·Δ²/8, the departure of a chord of angle Δ, stays at or below the target.
		n := max(minHoleStations, int(math.Ceil(math.Pi*math.Sqrt(radius/(2*in.Target)))))
		if stations += n; n > MaxStations || stations > MaxStations {
			return nil, 0, declined("the holes need too many stations")
		}
		center := pointOf(hole.Center)
		ring := holeRing{at: make([]sectionrecord.Point2, n), bend: make([]float64, n)}
		off := make([]float64, n)
		for i := range n {
			sin, cos := math.Sincos(-2 * math.Pi * float64(i) / float64(n))
			q := sectionrecord.Point2{U: hole.Center.U + radius*cos, V: hole.Center.V + radius*sin}
			from := pointOf(q).sub(center)
			length, ok := from[0].Sq().Add(from[1].Sq()).Sqrt()
			if !ok {
				return nil, 0, declined("a hole station has no distance from its centre")
			}
			ring.at[i], off[i] = q, length.Sub(intervaljet.Point(radius)).Abs()
			round = max(round, off[i])
		}
		for i := range n {
			j := (i + 1) % n
			chord := proofbound.AbsSumUpper(distance(ring.at[i], ring.at[j]).Hi, off[i], off[j])
			// The arc's angle is 2·asin(chord / 2radius), and asin(x) is at most x/√(1−x²).
			x, ok := intervaljet.Point(chord).Div(intervaljet.Point(2 * radius))
			if !ok || !(x.Hi < 0.5) {
				return nil, 0, declined("a hole's arc is too wide")
			}
			root, ok := intervaljet.Point(1).Sub(x.Sq()).Sqrt()
			if !ok {
				return nil, 0, declined("a hole's arc is too wide")
			}
			angle, ok := intervaljet.Point(2).Mul(x).Div(root)
			if !ok {
				return nil, 0, declined("a hole's arc is too wide")
			}
			ring.bend[i] = angle.Sq().Mul(intervaljet.Point(radius)).Hi
		}
		out[h] = ring
	}
	return out, round, nil
}

// distance encloses the distance between a and b.
func distance(a, b sectionrecord.Point2) interval {
	d := pointOf(b).sub(pointOf(a))
	root, ok := d[0].Sq().Add(d[1].Sq()).Sqrt()
	if !ok {
		return interval{Lo: 0, Hi: math.Inf(1)}
	}
	return root
}

func pointOf(q sectionrecord.Point2) point {
	return point{intervaljet.Point(q.U), intervaljet.Point(q.V)}
}

// segmentGap bounds from below the distance from c to the segment a-b. Each of two lower bounds serves: no point of the
// segment lies farther from a than b does, and none lies nearer to c than the segment's whole line.
func segmentGap(c, a, b sectionrecord.Point2) float64 {
	length := distance(a, b)
	gap := intervaljet.Down(distance(c, a).Lo - length.Hi)
	edge, from := pointOf(b).sub(pointOf(a)), pointOf(c).sub(pointOf(a))
	cross := edge[0].Mul(from[1]).Sub(edge[1].Mul(from[0]))
	if off, ok := cross.Div(length); ok {
		gap = max(gap, off.Lo, -off.Hi)
	}
	return gap
}

// holesClear proves that no held hole wall meets the held offset polygon, whose stations are cols' points of curve 1,
// nor another hole wall. A held ring lies within round of the disc of its hole.
//
// It does not place a hole inside the offset: the caller has proven that of the true curves (Input).
func holesClear(ctx context.Context, holes []sectionrecord.CircleSeg, cols []column, round float64) error {
	for h, hole := range holes {
		if err := ctx.Err(); err != nil {
			return err
		}
		center := hole.Center
		reach := proofbound.AbsSumUpper(hole.Radius.Base(), round)
		for i := range cols {
			a, b := cols[i].at[1], cols[(i+1)%len(cols)].at[1]
			if !(segmentGap(center, a, b) > reach) {
				return declined("a hole comes too close to the bevel")
			}
		}
		for _, other := range holes[:h] {
			if !(distance(center, other.Center).Lo > proofbound.AbsSumUpper(reach, other.Radius.Base(), round)) {
				return declined("two holes come too close")
			}
		}
	}
	return nil
}
