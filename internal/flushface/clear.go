// Package flushface decides whether the held outlines of two coplanar faces keep their arrangement under every move
// their bounds allow (agent-docs/flush-contact-design.md §4.4): every part of either outline that may move either
// stays farther than its own radius plus the other outline's reach from every edge of the other outline, or is a
// straight edge that crosses such an edge robustly, so the crossing survives every move of the endpoints. It reads
// held data only: box separations bound distances from below, and orientations are exact rationals.
package flushface

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Circle is the exact circle an outline edge's true counterpart lies on (agent-docs/flush-contact-design.md §4.4.1):
// the centre C and radius R of a PlaneRim record whose plane is the face's plane, and the plane's normal N. Bound is the
// record's Bound: the true counterpart lies within it of the circle. Out is the sign of N·outward, outward the normal
// of the face the outline bounds: +1 or -1.
type Circle struct {
	C, N  r3.Vec
	R     float64
	Bound float64
	Out   int8
}

// same reports whether two records name one circle: the same centre and radius.
func (c Circle) same(d Circle) bool { return c.C == d.C && c.R == d.R }

// Edge is one held outline edge of a face lying exactly in a plane. RA and RB bound how far the true endpoints lie
// from A and B. Line marks an edge whose true counterpart lies on the held edge's own line (both endpoints exact, or a
// line two exact planes fix), so only its endpoints move, along that line. Straight marks an edge whose true
// counterpart is the segment between the true endpoints (both faces sharing it are planar). Circle, when set, states
// that the true counterpart lies on that circle (flush §4.4.1).
//
// Monotone, when nonzero, is a direction no line parallel to which meets the edge's true counterpart twice: a
// section of a cone whose meridian radius moves strictly one way (agent-docs/flush-contact-design.md §4.9). Such an
// edge crosses a Straight edge whose true counterpart runs exactly along Monotone (graphCross). Ruling, when nonzero,
// is that exact direction for a Straight edge lying on one ruling of a cylinder.
//
// W, when positive, bounds how far the true counterpart lies from the held edge across it: its tube half-width, the
// larger endpoint vertex bound (agent-docs/flush-contact-design.md §4.2). RA and RB also cover a corner sliding along
// its true edge, so W can be far smaller at a corner. A zero W on an edge that is not Line reads as max(RA, RB).
type Edge struct {
	A, B     r3.Vec
	RA, RB   float64
	Line     bool
	Straight bool
	Monotone r3.Vec
	Ruling   r3.Vec
	W        float64
	Circle   *Circle
}

// width is how far the edge's true counterpart lies from it (F2).
func (e Edge) width() float64 { return max(e.RA, e.RB) }

// Outline is one face's held outline in its plane. Axis is the coordinate dropped to project the plane: the
// largest component of its normal.
type Outline struct {
	Edges []Edge
	Axis  int
}

// Reach returns the largest distance any point of the outline's true counterpart lies from the held outline.
func (o Outline) Reach() float64 {
	r := 0.0
	for _, e := range o.Edges {
		r = max(r, e.RA, e.RB)
	}
	return r
}

func (o Outline) hasCircle() bool {
	for _, e := range o.Edges {
		if e.Circle != nil {
			return true
		}
	}
	return false
}

// Verdict is Clear's answer: whether the outlines are clear, Cross, the largest bound of a robust crossing's true
// point from its held point (zero when no approximate part crosses), and Zones, one per crossing of two circle
// intervals the outlines are clear by (flush §4.4.1).
type Verdict struct {
	Clear bool
	Cross float64
	Zones []*Zone
}

// Clear decides a and b. It steps budget once per box comparison and once per crossing test.
func Clear(budget *proofbound.WorkBudget, a, b Outline) (Verdict, error) {
	ra, rb := a.Reach(), b.Reach()
	if !finiteBound(ra) || !finiteBound(rb) {
		return Verdict{}, nil
	}
	circles := a.hasCircle() && b.hasCircle()
	var fails []failure
	cross := 0.0
	for k, o := range [2][2]Outline{{a, b}, {b, a}} {
		c, ok, err := scan(budget, o[0], o[1], k, circles, &fails)
		if err != nil || !ok {
			return Verdict{}, err
		}
		cross = max(cross, c)
	}
	if len(fails) == 0 {
		return Verdict{Clear: true, Cross: cross}, nil
	}
	zones, ok, err := admitIntervals(budget, [2]Outline{a, b}, fails)
	if err != nil || !ok {
		return Verdict{}, err
	}
	return Verdict{Clear: true, Cross: cross, Zones: zones}, nil
}

func finiteBound(r float64) bool { return r >= 0 && !math.IsInf(r, 0) && !math.IsNaN(r) }

type partKind int8

const (
	partA partKind = iota
	partB
	partEdge
)

// failure is a moving part of one outline that stays within its pad of an edge of the other and is no robust
// crossing. face is the outline (0 for a, 1 for b) that holds the part, m its edge, and e the edge of the other.
type failure struct {
	face int
	m    int
	part partKind
	e    int
	pad  float64
}

// scan checks the parts of x that may move against every edge of y, face being x's index (0 for a, 1 for b). With
// collect set it gathers every failing pair into fails; otherwise it stops at the first.
func scan(budget *proofbound.WorkBudget, x, y Outline, face int, collect bool, fails *[]failure) (float64, bool, error) {
	cross := 0.0
	if len(y.Edges) == 0 {
		return cross, true, nil
	}
	reachY := y.Reach()
	whole := segBox(y.Edges[0].A, y.Edges[0].B)
	for _, e := range y.Edges[1:] {
		whole = join(whole, segBox(e.A, e.B))
	}
	// check tests one moving part of radius r against every edge of y: a point (seg nil) or a straight-capable edge.
	check := func(m int, part partKind, box [2]r3.Vec, r float64, seg *Edge) (bool, error) {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if !within(box, whole, padOf(r, reachY)) {
			return true, nil
		}
		ok := true
		for k := range y.Edges {
			e := &y.Edges[k]
			if err := budget.Step(); err != nil {
				return false, err
			}
			pad := padOf(r, e.width())
			if !within(box, segBox(e.A, e.B), pad) {
				continue
			}
			apart, err := apartBeyond(budget, box, seg, e, x.Axis, pad)
			if err != nil {
				return false, err
			}
			if apart {
				continue
			}
			if seg != nil && crossable(*seg, *e) {
				if ok, bound := robustCross(*seg, *e, x.Axis); ok {
					cross = max(cross, bound)
					continue
				}
			}
			if !collect {
				return false, nil
			}
			*fails = append(*fails, failure{face: face, m: m, part: part, e: k, pad: pad})
			ok = false
		}
		return ok, nil
	}
	for k := range x.Edges {
		e := &x.Edges[k]
		for _, end := range [2]struct {
			part partKind
			p    r3.Vec
			r    float64
		}{{partA, e.A, e.RA}, {partB, e.B, e.RB}} {
			if end.r == 0 {
				continue
			}
			done, err := check(k, end.part, [2]r3.Vec{end.p, end.p}, end.r, nil)
			if err != nil {
				return 0, false, err
			}
			if !done && !collect {
				return 0, false, nil
			}
		}
		if e.Line {
			continue
		}
		r := e.width()
		if r == 0 {
			continue
		}
		done, err := check(k, partEdge, segBox(e.A, e.B), r, e)
		if err != nil {
			return 0, false, err
		}
		if !done && !collect {
			return 0, false, nil
		}
	}
	// A collected failure is not yet a refusal: admitIntervals decides.
	return cross, true, nil
}

// padOf is r + reach, rounded up and widened by a relative 1e-9.
func padOf(r, reach float64) float64 {
	pad := proofbound.AbsSumUpper(r, reach)
	return proofbound.AbsSumUpper(pad, proofbound.ProductUpper(pad, 1e-9))
}

// robustCross reports whether segments s and e cross properly and keep crossing under every move of their endpoints
// within RA and RB, and bounds the distance between the held and the true crossing point. Projected to the plane that
// drops axis, the orientation of each segment's endpoints against the other must keep a strict, opposite sign: its
// exact value must exceed the largest change the moves can make (orientation is bilinear in the points).
//
// Either edge may instead be a Monotone section that graphCross pairs with the other. Its true counterpart is then a
// curve within w = max(RA, RB) of the held edge, so the other edge's endpoints must clear the strip of half-width w
// about the section's line, on opposite sides: the other true segment then crosses that strip inside itself, and the
// section, which runs from one side of that segment's line to the other, meets it there exactly once.
func robustCross(s, e Edge, axis int) (bool, float64) {
	a, b, c, d := rat2(s.A, axis), rat2(s.B, axis), rat2(e.A, axis), rat2(e.B, axis)
	o1 := orient(c, d, a)
	o2 := orient(c, d, b)
	o3 := orient(a, b, c)
	o4 := orient(a, b, d)
	if o1.Sign()*o2.Sign() >= 0 || o3.Sign()*o4.Sign() >= 0 {
		return false, 0
	}
	lenCD, lenAB := lenUp(c, d), lenUp(a, b)
	lenCA, lenCB, lenAC, lenAD := lenUp(c, a), lenUp(c, b), lenUp(a, c), lenUp(a, d)
	m := func(len1, e1, len2, e2 float64) float64 {
		// |Δ cross(q−p, r−p)| ≤ |q−p|(εr+εp) + (εq+εp)|r−p| + (εq+εp)(εr+εp)
		t1 := proofbound.ProductUpper(len1, e1)
		t2 := proofbound.ProductUpper(e2, len2)
		return proofbound.AbsSumUpper(t1, t2, proofbound.ProductUpper(e2, e1))
	}
	// Against an edge whose true counterpart lies on its held line, only the tested point moves off that line.
	against := func(line bool, lenPQ, eR, eP, lenPR, eQ float64) float64 {
		if line {
			return proofbound.ProductUpper(lenPQ, eR)
		}
		return m(lenPQ, proofbound.AbsSumUpper(eR, eP), lenPR, proofbound.AbsSumUpper(eQ, eP))
	}
	need := []struct {
		o   *big.Rat
		lim float64
	}{
		{o1, against(e.Line, lenCD, s.RA, e.RA, lenCA, e.RB)},
		{o2, against(e.Line, lenCD, s.RB, e.RA, lenCB, e.RB)},
		{o3, against(s.Line, lenAB, e.RA, s.RA, lenAC, s.RB)},
		{o4, against(s.Line, lenAB, e.RB, s.RA, lenAD, s.RB)},
	}
	if !s.Straight {
		w := max(s.RA, s.RB)
		need[2].lim = proofbound.ProductUpper(lenAB, proofbound.AbsSumUpper(e.RA, w))
		need[3].lim = proofbound.ProductUpper(lenAB, proofbound.AbsSumUpper(e.RB, w))
	}
	if !e.Straight {
		w := max(e.RA, e.RB)
		need[0].lim = proofbound.ProductUpper(lenCD, proofbound.AbsSumUpper(s.RA, w))
		need[1].lim = proofbound.ProductUpper(lenCD, proofbound.AbsSumUpper(s.RB, w))
	}
	for _, n := range need {
		if !finiteBound(n.lim) || new(big.Rat).Abs(n.o).Cmp(new(big.Rat).SetFloat64(n.lim)) <= 0 {
			return false, 0
		}
	}
	// The true segments lie within w1 and w2 of the held ones' lines, so their crossing lies within (w1 + w2)/sin θ
	// of the held crossing. sin θ ≥ |cross(b−a, d−c)| / (|b−a|·|d−c|), the projected cross product bounding the full one
	// from below. The orientation tests above prove the true counterparts cross; each lies inside its tube, so the
	// crossing lies where the two tubes meet.
	width := func(x Edge) float64 {
		if x.Line {
			return 0
		}
		r := max(x.RA, x.RB)
		if x.W > 0 {
			return min(x.W, r)
		}
		return r
	}
	w := proofbound.AbsSumUpper(width(s), width(e))
	cr := new(big.Rat).Abs(cross(sub(b, a), sub(d, c)))
	crLo, _ := cr.Float64()
	crLo = math.Nextafter(crLo, 0)
	den := proofbound.ProductUpper(lenAB, lenCD)
	if !(crLo > 0) || !finiteBound(den) {
		return false, 0
	}
	sinLo := math.Nextafter(crLo/den, 0)
	if !(sinLo > 0) {
		return false, 0
	}
	// The projection that drops the normal's largest axis shortens a distance in the plane by at most √3.
	bound := proofbound.ProductUpper(proofbound.UpRound(w/sinLo), 1.7320508075688776)
	if !finiteBound(bound) {
		return false, 0
	}
	return true, bound
}

// crossable reports whether a robust crossing of held edges s and e is the only crossing of their true counterparts:
// both are straight, or one is a cone section crossed by a straight edge along its Monotone direction.
func crossable(s, e Edge) bool {
	return s.Straight && e.Straight || graphCross(s, e) || graphCross(e, s)
}

// graphCross reports whether s is a Monotone section and e a Straight edge whose true counterpart runs exactly along
// s.Monotone, so the line through it meets the section at most once: a Line edge whose held direction does, or a
// ruling edge whose Ruling does.
func graphCross(s, e Edge) bool {
	if s.Straight || s.Monotone == (r3.Vec{}) || !e.Straight {
		return false
	}
	var d [3]*big.Rat
	switch {
	case e.Ruling != (r3.Vec{}):
		d = [3]*big.Rat{ratSub(e.Ruling.X, 0), ratSub(e.Ruling.Y, 0), ratSub(e.Ruling.Z, 0)}
	case e.Line:
		d = [3]*big.Rat{ratSub(e.B.X, e.A.X), ratSub(e.B.Y, e.A.Y), ratSub(e.B.Z, e.A.Z)}
	default:
		return false
	}
	m := [3]*big.Rat{new(big.Rat).SetFloat64(s.Monotone.X), new(big.Rat).SetFloat64(s.Monotone.Y),
		new(big.Rat).SetFloat64(s.Monotone.Z)}
	if d[0].Sign() == 0 && d[1].Sign() == 0 && d[2].Sign() == 0 {
		return false
	}
	for i := range 3 {
		j, k := (i+1)%3, (i+2)%3
		if new(big.Rat).Mul(d[j], m[k]).Cmp(new(big.Rat).Mul(d[k], m[j])) != 0 {
			return false
		}
	}
	return true
}

func ratSub(p, q float64) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).SetFloat64(p), new(big.Rat).SetFloat64(q))
}

type rv [2]*big.Rat

func rat2(p r3.Vec, axis int) rv {
	c := [3]float64{p.X, p.Y, p.Z}
	var out rv
	k := 0
	for i := range 3 {
		if i == axis {
			continue
		}
		out[k] = new(big.Rat).SetFloat64(c[i])
		k++
	}
	return out
}

func sub(p, q rv) rv {
	return rv{proof.SubRat(new(big.Rat), p[0], q[0]), proof.SubRat(new(big.Rat), p[1], q[1])}
}

func cross(u, v rv) *big.Rat {
	x, y := proof.MulRat(new(big.Rat), u[0], v[1]), proof.MulRat(new(big.Rat), u[1], v[0])
	return proof.SubRat(x, x, y)
}

func orient(p, q, r rv) *big.Rat { return cross(sub(q, p), sub(r, p)) }

// lenUp is an upper bound of the projected distance between p and q.
func lenUp(p, q rv) float64 {
	d := sub(q, p)
	s := new(big.Rat).Add(new(big.Rat).Mul(d[0], d[0]), new(big.Rat).Mul(d[1], d[1]))
	f, _ := s.Float64()
	return proofbound.UpRound(math.Sqrt(math.Nextafter(f, math.Inf(1))))
}

func segBox(a, b r3.Vec) [2]r3.Vec { return join([2]r3.Vec{a, a}, [2]r3.Vec{b, b}) }

func join(a, b [2]r3.Vec) [2]r3.Vec {
	return [2]r3.Vec{
		{X: math.Min(a[0].X, b[0].X), Y: math.Min(a[0].Y, b[0].Y), Z: math.Min(a[0].Z, b[0].Z)},
		{X: math.Max(a[1].X, b[1].X), Y: math.Max(a[1].Y, b[1].Y), Z: math.Max(a[1].Z, b[1].Z)},
	}
}

// within reports whether boxes a and b come within slack of each other on every axis. A rounded difference is within
// half an ulp of the exact one, so the next float toward minus infinity bounds the exact gap from below: a pair this
// calls apart is apart by more than slack, and rounding can only call more pairs within.
func within(a, b [2]r3.Vec, slack float64) bool {
	apart := func(lo, hi float64) bool { return math.Nextafter(lo-hi, math.Inf(-1)) > slack }
	return !(apart(b[0].X, a[1].X) || apart(a[0].X, b[1].X) ||
		apart(b[0].Y, a[1].Y) || apart(a[0].Y, b[1].Y) ||
		apart(b[0].Z, a[1].Z) || apart(a[0].Z, b[1].Z))
}
