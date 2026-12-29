package meshslice

import (
	"context"
	"errors"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbody"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// ErrRange marks a reading whose enclosure leaves the float range.
var ErrRange = errors.New("meshslice: a section reading is not representable")

// Exact is a plane cut whose readings are taken over the exact cut points
// (agent-docs/section-outline-design.md §7).
type Exact struct {
	// Outlines are the loops, each point the exact cut point rounded to the
	// nearest float in each coordinate.
	Outlines []Outline
	// AreaLow and AreaHigh enclose the sum of the loops' signed areas seen
	// from the unit normal: outer loops positive and holes negative.
	AreaLow, AreaHigh *big.Rat
	// PerimeterLow and PerimeterHigh enclose the sum of the loops' lengths.
	PerimeterLow, PerimeterHigh *big.Rat
}

// exactCut is the exact cut point P of one crossed edge, held as P = q/w and
// P − origin = shifted/w with w > 0.
type exactCut struct {
	q, shifted proofarith.DyV3
	w          proofarith.Dyadic
}

// exactSlicer holds one SliceExact call's exact plane and caches.
type exactSlicer struct {
	verts  []r3.Vec
	origin proofarith.DyV3
	normal proofarith.DyV3
	cuts   map[edgeKey]exactCut
}

// SliceExact cuts the triangles with the plane through origin whose normal is
// normal, as Slice does, but decides every vertex's side by the exact sign of
// normal·(v − origin), and reads the cut's area and perimeter from the exact
// cut points. A vertex on the plane counts as on the normal's side. A
// zero-area triangle (meshbody.IsDegenerate) contributes no segment, as it
// joins no edge of a closed mesh. Outlines run as Slice's do.
//
// Each cut point is the exact rational (b·d_a − a·d_b)/(d_a − d_b) of its edge
// (a, b), with d the exact distance along normal. A loop point is that
// rational rounded once to the nearest float per coordinate. Each segment's
// area and length term is enclosed by directed float rounding and the terms
// are summed exactly, so AreaLow ≤ area ≤ AreaHigh and PerimeterLow ≤
// perimeter ≤ PerimeterHigh hold for the exact polygons.
//
// A mesh whose cut leaves a loose end is ErrOpen, an enclosure end that is not
// a finite float is ErrRange, and a canceled context returns its error. verts
// must be finite, every triangle index in range and normal nonzero and finite,
// which SliceExact does not recheck.
func SliceExact(ctx context.Context, verts []r3.Vec, tris [][3]int, origin, normal r3.Vec) (Exact, error) {
	s := &exactSlicer{
		verts:  verts,
		origin: proofarith.DyVec(origin),
		normal: proofarith.DyVec(normal),
		cuts:   make(map[edgeKey]exactCut),
	}
	above, err := s.sides(ctx, origin, normal)
	if err != nil {
		return Exact{}, err
	}
	var links chainer
	for ti, tri := range tris {
		if ti%4096 == 0 {
			if err := links.settle(); err != nil {
				return Exact{}, err
			}
			if err := ctx.Err(); err != nil {
				return Exact{}, err
			}
		}
		if a := above[tri[0]]; a == above[tri[1]] && a == above[tri[2]] {
			continue // all corners on one side: no edge crosses
		}
		// As in Slice: walking the triangle counter-clockwise seen from
		// outside, the outline runs from the down crossing to the up crossing.
		var up, down edgeKey
		crossings := 0
		for k := range tri {
			a, b := tri[k], tri[(k+1)%3]
			if above[a] == above[b] {
				continue
			}
			crossings++
			if above[b] {
				up = keyOf(a, b)
			} else {
				down = keyOf(a, b)
			}
		}
		if crossings != 2 {
			continue
		}
		a, b, c := proofarith.DyVec(verts[tri[0]]), proofarith.DyVec(verts[tri[1]]), proofarith.DyVec(verts[tri[2]])
		if meshbody.IsDegenerate(tri, proofarith.DvCross(proofarith.DvSub(b, a), proofarith.DvSub(c, a))) {
			continue
		}
		links.segments = append(links.segments, segment{from: down, to: up})
	}
	if err := links.settle(); err != nil {
		return Exact{}, err
	}
	loops, err := links.chain(ctx)
	if err != nil {
		return Exact{}, err
	}
	return s.readings(ctx, links.keys(loops))
}

// sides reports, for every vertex, whether it lies on the normal's side of
// the plane or on it. A normal along one axis leaves a comparison of that one
// coordinate with the origin's, which is exact. Otherwise a float enclosure of
// normal·(v − origin) decides almost every vertex. Only one the enclosure
// leaves undecided pays for the exact sign, so the filter never changes an
// answer.
func (s *exactSlicer) sides(ctx context.Context, origin, normal r3.Vec) ([]bool, error) {
	if axis, ok := soleAxis(normal); ok {
		return s.axisSides(ctx, axis, origin, normal)
	}
	n := [3]float64{normal.X, normal.Y, normal.Z}
	cLo, cHi := proofarith.DotSubPointEnclosure(n, [3]float64{origin.X, origin.Y, origin.Z}, 0, 0)
	above := make([]bool, len(s.verts))
	for i, v := range s.verts {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		lo, hi := proofarith.DotSubPointEnclosure([3]float64{v.X, v.Y, v.Z}, n, cLo, cHi)
		switch {
		case lo >= 0:
			above[i] = true
		case hi < 0:
			above[i] = false
		default:
			above[i] = s.distance(i).Sign() >= 0
		}
	}
	return above, nil
}

// soleAxis returns the axis of the only nonzero component of normal, and false
// when normal has more than one.
func soleAxis(normal r3.Vec) (int, bool) {
	switch {
	case normal.Y == 0 && normal.Z == 0:
		return 0, true
	case normal.X == 0 && normal.Z == 0:
		return 1, true
	case normal.X == 0 && normal.Y == 0:
		return 2, true
	}
	return 0, false
}

// axisSides is sides for a normal along one axis. normal·(v − origin) is then
// that component times the difference of the two coordinates, so its sign
// follows from comparing them, at every finite magnitude.
func (s *exactSlicer) axisSides(ctx context.Context, axis int, origin, normal r3.Vec) ([]bool, error) {
	o := [3]float64{origin.X, origin.Y, origin.Z}[axis]
	positive := [3]float64{normal.X, normal.Y, normal.Z}[axis] > 0
	above := make([]bool, len(s.verts))
	for i, v := range s.verts {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		c := v.X
		switch axis {
		case 1:
			c = v.Y
		case 2:
			c = v.Z
		}
		if positive {
			above[i] = c >= o
		} else {
			above[i] = c <= o
		}
	}
	return above, nil
}

// distance is the exact normal·(v − origin) of vertex i.
func (s *exactSlicer) distance(i int) proofarith.Dyadic {
	return proofarith.DvDot(s.normal, proofarith.DvSub(proofarith.DyVec(s.verts[i]), s.origin))
}

// cut returns the exact cut point of the crossed edge k, cached by edge.
func (s *exactSlicer) cut(k edgeKey) exactCut {
	if c, ok := s.cuts[k]; ok {
		return c
	}
	a, b := proofarith.DyVec(s.verts[k[0]]), proofarith.DyVec(s.verts[k[1]])
	da, db := s.distance(k[0]), s.distance(k[1])
	// P = (b·d_a − a·d_b)/(d_a − d_b). The ends lie on opposite sides, so
	// d_a ≠ d_b; negate both parts to keep the denominator positive.
	q := proofarith.DvSub(proofarith.DvScale(b, da), proofarith.DvScale(a, db))
	w := proofarith.DySubScalar(da, db)
	if w.Sign() < 0 {
		q = proofarith.DvScale(q, proofarith.DyInt(-1))
		w = proofarith.DyNeg(w)
	}
	c := exactCut{q: q, w: w, shifted: proofarith.DvSub(q, proofarith.DvScale(s.origin, w))}
	s.cuts[k] = c
	return c
}

// lift is the exact value of an enclosure end, or ErrRange for an end that is
// not a finite float.
func lift(f float64) (proofarith.Dyadic, error) {
	d, ok := proofarith.DyOf(f)
	if !ok {
		return proofarith.Dyadic{}, ErrRange
	}
	return d, nil
}

// readings builds the float outlines and encloses the area and perimeter of
// the exact loops.
func (s *exactSlicer) readings(ctx context.Context, chains [][]edgeKey) (Exact, error) {
	var out Exact
	var areaLow, areaHigh, perimeterLow, perimeterHigh proofarith.DyAcc
	steps := 0
	out.Outlines = slices.Grow(out.Outlines, len(chains))
	for _, keys := range chains {
		points := make([]r3.Vec, len(keys))
		var from exactCut
		for i, k := range keys {
			if steps%4096 == 0 {
				if err := ctx.Err(); err != nil {
					return Exact{}, err
				}
			}
			steps++
			if i == 0 {
				from = s.cut(k)
			}
			to := s.cut(keys[(i+1)%len(keys)])
			// One rounding of the exact coordinate q/w, never shifted/w
			// plus origin, which would round twice.
			qx, qy, qz := from.q[0], from.q[1], from.q[2]
			points[i] = r3.Vec{X: proofarith.DyQuoFloat64(qx, from.w), Y: proofarith.DyQuoFloat64(qy, from.w),
				Z: proofarith.DyQuoFloat64(qz, from.w)}
			den := proofarith.DyMul(from.w, to.w)
			if err := addAreaTerm(&areaLow, &areaHigh, s.normal, from, to, den); err != nil {
				return Exact{}, err
			}
			if err := addLengthTerm(&perimeterLow, &perimeterHigh, from, to, den); err != nil {
				return Exact{}, err
			}
			from = to
		}
		out.Outlines = append(out.Outlines, Outline{Points: points})
	}
	area, err := areaEnclosure(areaLow.Dyadic(), areaHigh.Dyadic(), s.normal)
	if err != nil {
		return Exact{}, err
	}
	out.AreaLow, out.AreaHigh = area[0], area[1]
	out.PerimeterLow, out.PerimeterHigh = perimeterLow.Rat(), perimeterHigh.Rat()
	return out, nil
}

// addAreaTerm adds an enclosure of normal·((from − O) × (to − O)), twice the
// segment's area about the origin times |normal|, to low and high.
func addAreaTerm(low, high *proofarith.DyAcc, normal proofarith.DyV3, from, to exactCut, den proofarith.Dyadic) error {
	num := proofarith.DvDot(normal, proofarith.DvCross(from.shifted, to.shifted))
	if num.IsZero() {
		return nil
	}
	lo := proofarith.DyQuoFloatDown(num, den)
	var hi float64
	if num.Sign() > 0 {
		hi = proofarith.DyQuoFloatUp(num, den)
	} else {
		// DyQuoFloatUp's contract is a nonnegative numerator; negation is
		// exact, so the ceiling of n/d is −floor(−n/d).
		hi = -proofarith.DyQuoFloatDown(proofarith.DyNeg(num), den)
	}
	return addEnds(low, high, lo, hi)
}

// addLengthTerm adds an enclosure of |to − from| to low and high.
func addLengthTerm(low, high *proofarith.DyAcc, from, to exactCut, den proofarith.Dyadic) error {
	// to − from = (shifted_to·w_from − shifted_from·w_to)/(w_from·w_to).
	d := proofarith.DvSub(proofarith.DvScale(to.shifted, from.w), proofarith.DvScale(from.shifted, to.w))
	square := proofarith.DvDot(d, d)
	if square.IsZero() {
		return nil
	}
	rootDown, rootUp := proofarith.DySqrtBounds(square)
	rootLow, err := lift(rootDown)
	if err != nil {
		return err
	}
	rootHigh, err := lift(rootUp)
	if err != nil {
		return err
	}
	return addEnds(low, high, proofarith.DyQuoFloatDown(rootLow, den), proofarith.DyQuoFloatUp(rootHigh, den))
}

// addEnds lifts the float ends lo and hi and adds them to low and high.
func addEnds(low, high *proofarith.DyAcc, lo, hi float64) error {
	l, err := lift(lo)
	if err != nil {
		return err
	}
	h, err := lift(hi)
	if err != nil {
		return err
	}
	low.Add(l)
	high.Add(h)
	return nil
}

// areaEnclosure turns the enclosed sum [low, high] of normal-weighted twice
// areas into the enclosed area seen from the unit normal: [low/2, high/2]
// divided by an enclosure [nLo, nHi] of |normal|.
func areaEnclosure(low, high proofarith.Dyadic, normal proofarith.DyV3) ([2]*big.Rat, error) {
	square := proofarith.DvDot(normal, normal)
	nLoF, nHiF := proofarith.DySqrtDown(square), proofarith.DySqrtUp(square)
	nLo, err := lift(nLoF)
	if err != nil {
		return [2]*big.Rat{}, err
	}
	nHi, err := lift(nHiF)
	if err != nil {
		return [2]*big.Rat{}, err
	}
	if nLo.Sign() <= 0 {
		return [2]*big.Rat{}, ErrRange
	}
	lo, hi := proofarith.DyShift(low, -1).Rat(), proofarith.DyShift(high, -1).Rat()
	loRat, hiRat := nLo.Rat(), nHi.Rat()
	// Dividing by a positive interval: the low end is the smaller of low over
	// either end of |normal|, the high end the larger of high over either.
	a, b := proofarith.QuoRat(new(big.Rat), lo, hiRat), proofarith.QuoRat(new(big.Rat), lo, loRat)
	c, d := proofarith.QuoRat(new(big.Rat), hi, loRat), proofarith.QuoRat(new(big.Rat), hi, hiRat)
	if proofarith.CmpRat(b, a) < 0 {
		a = b
	}
	if proofarith.CmpRat(d, c) > 0 {
		c = d
	}
	return [2]*big.Rat{a, c}, nil
}

// HorizontalChord rounds each endpoint of one exact +Z triangle cut once.
func HorizontalChord(tri [3]r3.Vec, z float64) (out [2]r3.Vec, ok bool) {
	s := exactSlicer{verts: tri[:], origin: proofarith.DyVec(r3.Vec{Z: z}),
		normal: proofarith.DyVec(r3.Vec{Z: 1}), cuts: make(map[edgeKey]exactCut)}
	n := 0
	for i, a := range tri {
		j := (i + 1) % 3
		if (a.Z >= z) != (tri[j].Z >= z) {
			p := s.cut(keyOf(i, j))
			out[n] = r3.Vec{X: proofarith.DyQuoFloat64(p.q[0], p.w), Y: proofarith.DyQuoFloat64(p.q[1], p.w), Z: z}
			n++
		}
	}
	return out, n == 2
}
