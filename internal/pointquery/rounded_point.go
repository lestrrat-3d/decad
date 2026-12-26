package pointquery

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file answers the sign tests of the exact routes in floats with a proven error first
// (agent-docs/point-containment-design.md §7.5). A sign it is not certain of sends the point to the exact test.

// nearRat encloses x in floats. The range is not finite when x is too large, and no sign read from it is certain.
func nearRat(x *big.Rat) intervaljet.Interval {
	f, exact := x.Float64()
	if exact {
		return intervaljet.Point(f)
	}
	return intervaljet.Interval{Lo: intervaljet.Down(f), Hi: intervaljet.Up(f)}
}

// nearPoint encloses a planePoint of a record.
type nearPoint struct{ u, v intervaljet.Interval }

// kept is p with its enclosure, for a point the rounded tests read again and again.
func (p planePoint) kept() planePoint {
	p.near = &nearPoint{u: nearRat(p.u), v: nearRat(p.v)}
	return p
}

// disk is a closed disk read exactly, with its enclosure.
type disk struct {
	center        planePoint
	radiusSquared *big.Rat
	near          intervaljet.Interval
}

func newDisk(center planePoint, radiusSquared *big.Rat) disk {
	return disk{center: center.kept(), radiusSquared: radiusSquared, near: nearRat(radiusSquared)}
}

// roundedPoint is a query point known only to lie in u × v. Each sign it reports is the sign of the exact point's test, or
// uncertain is set and everything read since then says nothing. A sign of zero is never certain.
type roundedPoint struct {
	u, v      intervaljet.Interval
	uncertain bool
	// oblique counts heights along a slanted direction instead of v.
	oblique bool
}

func (q *roundedPoint) sign(x intervaljet.Interval) int {
	if x.FiniteOrdered() {
		switch {
		case x.Lo > 0:
			return 1
		case x.Hi < 0:
			return -1
		}
	}
	q.uncertain = true
	return 0
}

func (q *roundedPoint) sideOf(a, b planePoint) int {
	if a.near == nil || b.near == nil {
		q.uncertain = true
		return 0
	}
	du, dv := b.near.u.Sub(a.near.u), b.near.v.Sub(a.near.v)
	return q.sign(du.Mul(q.v.Sub(a.near.v)).Sub(dv.Mul(q.u.Sub(a.near.u))))
}

func (q *roundedPoint) spanOf(a, b planePoint) int {
	if a.near == nil || b.near == nil {
		q.uncertain = true
		return 0
	}
	return q.sign(q.u.Sub(a.near.u).Mul(q.u.Sub(b.near.u)).Add(q.v.Sub(a.near.v).Mul(q.v.Sub(b.near.v))))
}

func (q *roundedPoint) heightOf(a planePoint) int {
	if a.near == nil {
		q.uncertain = true
		return 0
	}
	height := q.v.Sub(a.near.v)
	if q.oblique {
		height = height.Add(q.u.Sub(a.near.u).Mul(intervaljet.Point(0.6180339887)))
	}
	return q.sign(height)
}

// locateRounded is locate for a point known only as a range. A point level with a corner has no certain height over it, so
// such a point is asked again along a slanted direction: a loop winds about a point as often seen from any side.
func (pr profileRing) locateRounded(budget *proofbound.WorkBudget, q *roundedPoint) (regionClass, error) {
	class, err := pr.locate(budget, q)
	if err != nil || !q.uncertain {
		return class, err
	}
	q.uncertain, q.oblique = false, true
	return pr.locate(budget, q)
}

func (q *roundedPoint) radialOf(d disk) int {
	if d.center.near == nil {
		q.uncertain = true
		return 0
	}
	return q.sign(q.u.Sub(d.center.near.u).Sq().Add(q.v.Sub(d.center.near.v).Sq()).Sub(d.near))
}

// partMap carries a world point into a record's own coordinates: it solves matrix·x = p − offset. adjugate and det are
// matrix's, and near* enclose the matrix, its inverse and the offset. stretch bounds how far matrix's length factor lies
// from 1 (massmoment.MapCharge).
type partMap struct {
	adjugate    [3][3]*big.Rat
	det         *big.Rat
	offset      ratVec
	nearMatrix  [3][3]intervaljet.Interval
	nearInverse [3][3]intervaljet.Interval
	nearOffset  [3]intervaljet.Interval
	stretch     float64
}

// newPartMap reports false for a singular matrix.
func newPartMap(matrix [3][3]*big.Rat, offset ratVec) (partMap, bool) {
	out := partMap{det: massmoment.Determinant(matrix), offset: offset}
	if out.det.Sign() == 0 {
		return partMap{}, false
	}
	out.stretch = proofbound.RatFloatUp(massmoment.OrthonormalityDefect(matrix))
	for i := range 3 {
		out.nearOffset[i] = nearRat(offset[i])
		for j := range 3 {
			out.nearMatrix[i][j] = nearRat(matrix[i][j])
			// The cofactor of entry (j, i), its cyclic minor.
			a, b, c, d := (j+1)%3, (j+2)%3, (i+1)%3, (i+2)%3
			out.adjugate[i][j] = new(big.Rat).Sub(
				proofbound.RatMul(matrix[a][c], matrix[b][d]), proofbound.RatMul(matrix[a][d], matrix[b][c]))
			out.nearInverse[i][j] = nearRat(new(big.Rat).Quo(out.adjugate[i][j], out.det))
		}
	}
	return out, true
}

// exact is p in the record's coordinates.
func (m partMap) exact(p r3.Vec) ratVec {
	from := subtract(exactVec(p), m.offset)
	var out ratVec
	for i := range out {
		out[i] = dot(m.adjugate[i], from)
		out[i].Quo(out[i], m.det)
	}
	return out
}

// rounded encloses exact(p).
func (m partMap) rounded(p r3.Vec) [3]intervaljet.Interval {
	from := [3]intervaljet.Interval{intervaljet.Point(p.X), intervaljet.Point(p.Y), intervaljet.Point(p.Z)}
	for i := range from {
		from[i] = from[i].Sub(m.nearOffset[i])
	}
	var out [3]intervaljet.Interval
	for i, row := range m.nearInverse {
		out[i] = row[0].Mul(from[0]).Add(row[1].Mul(from[1])).Add(row[2].Mul(from[2]))
	}
	return out
}
