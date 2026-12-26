package survey2d

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// A witness is an empty disk that touches the boundary at two opposite points, so
// the thinnest wall is at most as wide as it. It is built from two edges or corners
// in exact arithmetic, never from a candidate's computed centre or radius.
//
// Two corners, or a corner and its foot on a straight edge, are boundary points p
// and q. The disk whose diameter is pq is a witness when no edge comes nearer to
// its middle than |pq|/2. No tangency has to be shown: an edge that crosses the
// circle at p would come nearer.
//
// Two straight edges that face each other at an angle theta use a point p of one
// and its foot q on the other. With t = 1/(1+cos theta), the point m' of pq at
// t|pq| from p is equally far from both lines, by r' = (1-t)|pq|. It lies
// (t-1/2)|pq| from the middle, and the two add up to |pq|/2: its disk lies inside
// the disk on pq. So it is enough that every other edge clears that disk, and that
// both feet of m' lie on their edges.
//
// Two arcs with the same centre have the disk between their circles, along a
// direction that lies inside both.
//
// The point tested for material is any point of the empty disk: no boundary lies
// between it and the centre.

const (
	witnessSin   = 1e-6 // greatest sine between edges taken as facing
	witnessAlpha = 2e-6 // least allowance for them, above their angle
	witnessTrim  = 1e-6 // how far inside an arc's range a direction must lie
)

type ratPoint [2]*big.Rat

func exactPoint(p [2]float64) ratPoint {
	return ratPoint{proofarith.FloatRat(p[0]), proofarith.FloatRat(p[1])}
}

func (p ratPoint) minus(q ratPoint) ratPoint {
	return ratPoint{new(big.Rat).Sub(p[0], q[0]), new(big.Rat).Sub(p[1], q[1])}
}

// along is p + u*d.
func (p ratPoint) along(d ratPoint, u *big.Rat) ratPoint {
	return ratPoint{new(big.Rat).Add(p[0], new(big.Rat).Mul(u, d[0])), new(big.Rat).Add(p[1], new(big.Rat).Mul(u, d[1]))}
}

func (p ratPoint) dot(q ratPoint) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(p[0], q[0]), new(big.Rat).Mul(p[1], q[1]))
}

func (p ratPoint) cross(q ratPoint) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(p[0], q[1]), new(big.Rat).Mul(p[1], q[0]))
}

func (p ratPoint) float() (float64, float64) {
	x, _ := p[0].Float64()
	y, _ := p[1].Float64()
	return x, y
}

// foot is where p falls on the line from a to b, as a share of ab.
func foot(p, a, b ratPoint) *big.Rat {
	d := b.minus(a)
	return new(big.Rat).Quo(p.minus(a).dot(d), d.dot(d))
}

// onPiece reports a share from 0 to 1.
func onPiece(u *big.Rat) bool { return u.Sign() >= 0 && u.Cmp(big.NewRat(1, 1)) <= 0 }

// pieceDistance2 is the exact squared distance of p from the piece ab.
func pieceDistance2(p, a, b ratPoint) *big.Rat {
	u := foot(p, a, b)
	switch {
	case u.Sign() < 0:
		u.SetInt64(0)
	case !onPiece(u):
		u.SetInt64(1)
	}
	w := p.minus(a.along(b.minus(a), u))
	return w.dot(w)
}

// floatAbove is the least float64 not below q, one unit more at most.
func floatAbove(q *big.Rat) float64 {
	f, _ := q.Float64()
	if v := proofarith.FloatRat(f); v != nil && v.Cmp(q) < 0 {
		f = math.Nextafter(f, math.Inf(1))
	}
	return f
}

// rootAbove is a float64 not below the root of q, and the root itself where that is
// a float64.
func rootAbove(q *big.Rat) float64 {
	f, _ := q.Float64()
	f = math.Sqrt(f)
	for range 4 {
		v := proofarith.FloatRat(f)
		if v == nil {
			return math.Inf(1)
		}
		if v.Mul(v, v).Cmp(q) >= 0 {
			return f
		}
		f = math.Nextafter(f, math.Inf(1))
	}
	return math.Inf(1)
}

// witness builds the disk of the items i < j that a candidate at (x, y) points to
// and returns a width that the thinnest wall does not exceed, or +Inf.
func (s *thinSearch) witness(i, j int, x, y float64) (float64, error) {
	none := math.Inf(1)
	if s.k.HasWedge() {
		return none, nil
	}
	e, f := s.items[i], s.items[j]
	ne := len(s.k.Elems)
	switch {
	case e.plain && f.plain && !e.corner && !f.corner:
		return s.facingWitness(i, j)
	case e.plain && f.corner && !e.corner:
		p, a, b := exactPoint(f.a), exactPoint(e.a), exactPoint(e.b)
		u := foot(p, a, b)
		if !s.lineEnd(f.a) || !onPiece(u) {
			return none, nil
		}
		return s.chordWitness(p, a.along(b.minus(a), u), -1)
	case e.corner && f.corner:
		if !s.lineEnd(e.a) || !s.lineEnd(f.a) {
			return none, nil
		}
		return s.chordWitness(exactPoint(e.a), exactPoint(f.a), -1)
	case j < ne && !e.plain && !f.plain:
		return s.ringWitness(i, j, x, y)
	}
	return none, nil
}

// lineEnd reports that v is the end of a straight edge, so a point of the boundary.
func (s *thinSearch) lineEnd(v [2]float64) bool {
	for _, it := range s.items[:len(s.k.Elems)] {
		if it.plain && (it.a == v || it.b == v) {
			return true
		}
	}
	return false
}

func (s *thinSearch) facingWitness(i, j int) (float64, error) {
	none := math.Inf(1)
	e, f := s.items[i], s.items[j]
	a, b, c, d := exactPoint(e.a), exactPoint(e.b), exactPoint(f.a), exactPoint(f.b)
	de, df := b.minus(a), d.minus(c)
	ee, ff := de.dot(de), df.dot(df)
	cross := de.cross(df)
	sin2 := cross.Mul(cross, cross)
	sin2.Quo(sin2, new(big.Rat).Mul(ee, ff))
	most := proofarith.FloatRat(witnessSin)
	if sin2.Cmp(most.Mul(most, most)) > 0 || s.k.Alpha < witnessAlpha {
		return none, nil
	}
	// The middle of the overlap. Its rounding only moves p along the edge.
	share := func(p [2]float64) float64 {
		dx, dy := e.b[0]-e.a[0], e.b[1]-e.a[1]
		return ((p[0]-e.a[0])*dx + (p[1]-e.a[1])*dy) / (dx*dx + dy*dy)
	}
	u0, u1 := share(f.a), share(f.b)
	u := proofarith.FloatRat((max(0, min(u0, u1)) + min(1, max(u0, u1))) / 2)
	if u == nil || !onPiece(u) {
		return none, nil
	}
	p := a.along(de, u)
	v := foot(p, c, d)
	if !onPiece(v) {
		return none, nil
	}
	q := c.along(df, v)
	// The foot of m' on the first edge is at most |pq| sin theta from p.
	pq := q.minus(p)
	off2 := new(big.Rat).Mul(pq.dot(pq), sin2)
	for _, end := range []ratPoint{a, b} {
		if w := p.minus(end); w.dot(w).Cmp(off2) < 0 {
			return none, nil
		}
	}
	return s.chordWitness(p, q, i)
}

// chordWitness is the disk whose diameter is pq. The edge skip, if any, is one
// that the caller has shown to clear the disk that counts.
func (s *thinSearch) chordWitness(p, q ratPoint, skip int) (float64, error) {
	none := math.Inf(1)
	half := big.NewRat(1, 2)
	pq := q.minus(p)
	len2 := pq.dot(pq)
	width := rootAbove(len2)
	if width <= 8*s.k.Tol || width > s.fits() {
		return none, nil
	}
	m, r2 := p.along(pq, half), new(big.Rat).Mul(len2, big.NewRat(1, 4))
	x, y := m.float()
	for i, e := range s.k.Elems {
		if err := WallBudgetStep(s.budget); err != nil {
			return none, err
		}
		if i == skip || s.clearance(i, x, y) >= width/2 {
			continue
		}
		if e.Kind != SurveyLine || pieceDistance2(m, exactPoint(s.items[i].a), exactPoint(s.items[i].b)).Cmp(r2) < 0 {
			return none, nil
		}
	}
	return s.inMaterial(x, y, width)
}

// ringWitness is the disk between two arcs with the same centre, in the direction
// of (x, y).
func (s *thinSearch) ringWitness(i, j int, x, y float64) (float64, error) {
	none := math.Inf(1)
	in, out := s.k.Elems[i], s.k.Elems[j]
	if in.Rr > out.Rr {
		in, out = out, in
	}
	if in.Qx != out.Qx || in.Qy != out.Qy || in.Rr+in.RrBound >= out.Rr-out.RrBound {
		return none, nil
	}
	th := math.Atan2(y-in.Qy, x-in.Qx)
	if !in.wellInside(th) || !out.wellInside(th) {
		return none, nil
	}
	width := new(big.Rat)
	for _, v := range []float64{out.Rr, -in.Rr, out.RrBound, in.RrBound} {
		r := proofarith.FloatRat(v)
		if r == nil {
			return none, nil
		}
		width.Add(width, r)
	}
	w := floatAbove(width)
	if w <= 8*s.k.Tol || w > s.fits() {
		return none, nil
	}
	// The centre is off by half of both radius bounds, and by its rounding, which
	// clearance covers.
	mid, off := (in.Rr+out.Rr)/2, in.RrBound+out.RrBound
	cx, cy := in.Qx+mid*math.Cos(th), in.Qy+mid*math.Sin(th)
	for l := range s.k.Elems {
		if err := WallBudgetStep(s.budget); err != nil {
			return none, err
		}
		if l != i && l != j && s.clearance(l, cx, cy) < w/2+off {
			return none, nil
		}
	}
	if off >= w/4 {
		return none, nil
	}
	return s.inMaterial(cx, cy, w)
}

// wellInside reports a direction inside the arc's range by more than its rounding.
func (e SurveyElem) wellInside(th float64) bool {
	if e.Closed {
		return true
	}
	lo, hi := e.ArcRange()
	at := Mod2pi(th - lo)
	return at >= witnessTrim && hi-lo-at >= witnessTrim
}

// fits is the widest ball that the prism's height surely holds.
func (s *thinSearch) fits() float64 {
	if s.fit.Asked {
		return s.fit.From
	}
	return s.k.FitMax
}

func (s *thinSearch) inMaterial(x, y, width float64) (float64, error) {
	inside, ok, err := s.k.Contains(x, y, s.budget)
	if err != nil || !ok || !inside {
		return math.Inf(1), err
	}
	return width, nil
}

// clearance is a proven lower bound of a point's distance from an edge. Its slack
// is 2^13 units in the last place of the section's size, for a few rounded
// operations on values no larger than that size, the point's own rounding included.
func (s *thinSearch) clearance(i int, x, y float64) float64 {
	e, slack := s.k.Elems[i], 0x1p-40*s.k.Scale
	if e.Kind == SurveyLine {
		at := [2]float64{x, y}
		return pieceDistance(s.items[i], tripleItem{a: at, b: at, corner: true, plain: true}) - slack
	}
	circle := math.Abs(math.Hypot(x-e.Qx, y-e.Qy)-e.Rr) - e.RrBound
	b := s.boxes[i] // already widened
	return math.Max(circle, math.Hypot(max(b[0]-x, x-b[2], 0), max(b[1]-y, y-b[3], 0))) - slack
}

// answer is the reading between the least lower end and the witness. known is false
// where the full survey has to answer.
func (s *thinSearch) answer() (span, bound float64, has, known bool) {
	if s.cut || s.open <= s.hi && !math.IsInf(s.open, 1) || s.spans.Unbounded {
		return 0, 0, false, false
	}
	if s.spans.Empty() {
		return 0, 0, false, true
	}
	if !s.close() {
		return 0, 0, false, false
	}
	span, bound, ok := ExtremeAggregate{Lo: s.spans.Lo, Hi: proofarith.FloatRat(s.hi)}.Resolve()
	return span, bound, ok, ok
}

// close reports that a witness lies within 2^-10 of the least lower end.
func (s *thinSearch) close() bool {
	if !s.seen || s.spans.Lo == nil {
		return false
	}
	hi := proofarith.FloatRat(s.hi)
	gap := new(big.Rat).Sub(hi, s.spans.Lo)
	return gap.Sign() >= 0 && gap.Cmp(hi.Mul(hi, big.NewRat(1, 1024))) <= 0
}

// widest answers a FitQuestion from the full survey.
func widest(out WallSurveyOut, ask FitQuestion) proofbound.SurvAdmission {
	if !out.Ok || !ask.Asked {
		return proofbound.SurvStraddle
	}
	return proofbound.AdmitAbove(proofbound.MeasuredScalar(out.Inradius, out.InradiusBound), ask.Radius)
}
