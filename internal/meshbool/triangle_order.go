package meshbool

import (
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// crossingOrder is where two triangles' crossings of each other's plane lie
// along the planes' common line, decided without building one crossing point.
//
// Let L be the common line, directed along d = nA×nB. A triangle with no
// corner on the other's plane has one corner alone on its side, so exactly two
// edges, both from that corner, cross the plane. Take a crossing X on A's edge
// from its lone corner p to q, and a crossing Y on B's edge from its lone
// corner r to s. Write Y−X = λ·d. Then r−p equals Y−X up to multiples of q−p
// and s−r, so
//
//	det[q−p, r−p, s−p] = det[q−p, Y−X, s−r] = λ·((q−p)·nB)·((s−r)·nA).
//
// q lies on the other side of B's plane from p, so (q−p)·nB has the sign
// opposite p's, and (s−r)·nA the sign opposite r's. The sign of λ is therefore
// the orientation of (p, q, r, s) times the plane-side signs of p and r: one
// orientation sign orders one crossing of A against one of B. This is the
// construction-free interval test of Guigue and Devillers ("Fast and Robust
// Triangle-Triangle Overlap Test Using Orientation Predicates", 2003).
//
// The two crossings of one triangle are ordered by its winding. For A with its
// lone corner p and the crossings X1 on the edge to the next corner and X2 on
// the edge to the one before, (X1−p)×(X2−p) is a positive multiple of nA, which
// puts p to the left of X1→X2 in A's plane. Moving left of d inside A's plane
// lowers the side value against B, because nB·(nA×d) = −|d|², so X1→X2 runs
// along d exactly when p lies below B's plane. For B the two normals trade
// places, d changes sign, and Y1→Y2 runs along d exactly when r lies above A's.
type crossingOrder struct {
	// miss reports that the two intervals are disjoint. Nothing below is set.
	miss bool
	// edgeA and edgeB are the edges, by first corner, that hold each triangle's
	// lower and upper crossing along d.
	edgeA, edgeB [2]int
	// loCmp orders B's lower crossing against A's, hiCmp B's upper one against
	// A's, and point reports that the overlap is one point.
	loCmp, hiCmp int
	point        bool
}

// orderCrossings orders the crossings of two non-coplanar triangles whose
// corners all lie strictly off the other's plane. sa and sb are the exact
// plane-side signs. It answers false, deciding nothing, when a corner lies on a
// plane or when the float orientation cannot decide a sign it needs.
func orderCrossings(ta, tb [3]r3.Vec, sa, sb [3]int) (crossingOrder, bool) {
	p, ok := loneCorner(sa)
	if !ok {
		return crossingOrder{}, false
	}
	r, ok := loneCorner(sb)
	if !ok {
		return crossingOrder{}, false
	}
	// The corner at the other end of the edge that holds each crossing, lower
	// crossing first.
	farA := [2]int{(p + 1) % 3, (p + 2) % 3}
	if sa[p] > 0 {
		farA[0], farA[1] = farA[1], farA[0]
	}
	farB := [2]int{(r + 1) % 3, (r + 2) % 3}
	if sb[r] < 0 {
		farB[0], farB[1] = farB[1], farB[0]
	}
	side := sa[p] * sb[r]
	// cmp orders B's crossing j against A's crossing i.
	cmp := func(j, i int) (int, bool) {
		sign, decided := proof.OrientSignFloat(ta[p], ta[farA[i]], tb[r], tb[farB[j]])
		return sign * side, decided
	}
	const lo, hi = 0, 1
	above, ok := cmp(hi, lo)
	if !ok {
		return crossingOrder{}, false
	}
	if above < 0 {
		return crossingOrder{miss: true}, true
	}
	below, ok := cmp(lo, hi)
	if !ok {
		return crossingOrder{}, false
	}
	if below > 0 {
		return crossingOrder{miss: true}, true
	}
	out := crossingOrder{point: above == 0 || below == 0}
	if out.loCmp, ok = cmp(lo, lo); !ok {
		return crossingOrder{}, false
	}
	if out.hiCmp, ok = cmp(hi, hi); !ok {
		return crossingOrder{}, false
	}
	for k := range 2 {
		out.edgeA[k], out.edgeB[k] = edgeBetween(p, farA[k]), edgeBetween(r, farB[k])
	}
	return out, true
}

// loneCorner is the corner strictly on the other side of the plane from the
// other two, and false when a corner lies on the plane. The three signs are
// not all equal: the caller has returned such a pair.
func loneCorner(s [3]int) (int, bool) {
	if s[0] == 0 || s[1] == 0 || s[2] == 0 {
		return 0, false
	}
	switch {
	case s[1] == s[2]:
		return 0, true
	case s[0] == s[2]:
		return 1, true
	default:
		return 2, true
	}
}

// edgeBetween names the edge joining corners i and j of a triangle by its first
// corner in winding order.
func edgeBetween(i, j int) int {
	if (i+1)%3 == j {
		return i
	}
	return j
}

// kind is the kind of an overlap that is not a miss.
func (o *crossingOrder) kind() ContactKind {
	if o.point {
		return ContactPoint
	}
	return ContactSegment
}

// fill writes the overlap into span: the points the exact ordering of all four
// crossings would keep, A's where two coincide. It builds only those points.
func (o *crossingOrder) fill(span *classifiedContactSpan, xta, xtb [3]proof.Xpt, na, nb proof.Xpt) {
	a := planeCrosser{xt: xta, origin: xtb[0], normal: nb}
	b := planeCrosser{xt: xtb, origin: xta[0], normal: na}
	if o.loCmp > 0 {
		span.P0 = b.at(o.edgeB[0])
	} else {
		span.P0 = a.at(o.edgeA[0])
	}
	boundary := &span.boundary
	boundary.edgeA, boundary.edgeB = -1, -1
	boundary.p0A, boundary.p1A = o.loCmp <= 0, o.hiCmp >= 0
	boundary.p0B, boundary.p1B = o.loCmp >= 0, o.hiCmp <= 0
	span.Kind = o.kind()
	if o.point {
		span.P1 = span.P0
		boundary.p0A = boundary.p0A || boundary.p1A
		boundary.p0B = boundary.p0B || boundary.p1B
		boundary.p1A, boundary.p1B = boundary.p0A, boundary.p0B
		return
	}
	if o.hiCmp < 0 {
		span.P1 = b.at(o.edgeB[1])
	} else {
		span.P1 = a.at(o.edgeA[1])
	}
}
