package revolvemesh

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file runs the facet-contact audit's pair tests on float intervals alone.
// It builds no exact record: a pair the intervals prove apart needs none, and
// any other pair is left to AuditRevolvePair, which decides it as before.
//
// Every reading here encloses the exact one of the same axis, and every length
// here is an upper bound on the exact length. So an accepted pair is proven by
// the argument AuditRevolvePair's comment gives, on the same axes.

// revolveFloatTri is the float part of a RevolveAuditTri.
type revolveFloatTri struct {
	p      [3]r3.Vec
	n      RevIvVec // encloses (p1−p0) × (p2−p0)
	nProj  [2]float64
	length [3]float64 // bounds |p1−p0|, |p2−p0| and |p2−p1| from above
}

func (t *revolveFloatTri) fill(verts []r3.Vec, tri [3]int) {
	t.p = [3]r3.Vec{verts[tri[0]], verts[tri[1]], verts[tri[2]]}
	u, v, w := RevIvPointDiff(t.p[1], t.p[0]), RevIvPointDiff(t.p[2], t.p[0]), RevIvPointDiff(t.p[2], t.p[1])
	t.n = RevIvCross(u, v)
	t.nProj[0], t.nProj[1] = revIvProject(&t.p, &t.n)
	t.length = [3]float64{revIvLenUpper(&u), revIvLenUpper(&v), revIvLenUpper(&w)}
}

// revIvLenUpper bounds the length of every vector in v from above.
func revIvLenUpper(v *RevIvVec) float64 {
	var sum float64
	for i := range v {
		m := max(-v[i].Lo, v[i].Hi)
		sum = RevUp(sum + RevUp(float64(m*m)))
	}
	return RevUp(math.Sqrt(sum))
}

// revolveFloatVec is a vector the pair's corners build, enclosed, with an upper
// bound on its length and on how far it moves over the displaced family.
type revolveFloatVec struct {
	f             RevIvVec
	length, drift float64
}

// edge is the offset from corner from to corner to, which moves by at most e.
func (t *revolveFloatTri) edge(from, to int, e float64) revolveFloatVec {
	return revolveFloatVec{f: RevIvPointDiff(t.p[to], t.p[from]), length: t.length[from+to-1], drift: e}
}

func (t *revolveFloatTri) normal(e float64) revolveFloatVec {
	return revolveFloatVec{
		f:      t.n,
		length: proofbound.ProductUpper(t.length[0], t.length[1]),
		drift:  PerturbBilinearAllow(t.length[0], t.length[1], e, e),
	}
}

func (a *revolveFloatVec) cross(b *revolveFloatVec) revolveFloatVec {
	return revolveFloatVec{
		f:      RevIvCross(a.f, b.f),
		length: proofbound.ProductUpper(a.length, b.length),
		drift:  PerturbBilinearAllow(a.length, b.length, a.drift, b.drift),
	}
}

// side is the sign a·b keeps over the whole displaced family, or 0 when the
// intervals do not prove one.
func (a *revolveFloatVec) side(b *revolveFloatVec) int {
	s, ok := RevIvSide(RevIvDot(a.f, b.f), PerturbBilinearAllow(a.length, b.length, a.drift, b.drift))
	if !ok {
		return 0
	}
	return s
}

// revolvePairFloat reports whether the intervals prove that the two facets meet
// only where their shared vertex indices say. False decides nothing.
func revolvePairFloat(a *revolveFloatTri, ta [3]int, b *revolveFloatTri, tb [3]int, shared [3]int, count int, delta float64) bool {
	e := proofbound.ProductUpper(2, delta)
	switch count {
	case 0:
		return revolveSeparatedFloatTris(a, b, e)
	case 1:
		ai, bi := TriangleVertexSlot(ta, shared[0]), TriangleVertexSlot(tb, shared[0])
		return ai >= 0 && bi >= 0 && revolveVertexFloat(a, ai, b, bi, e)
	case 2:
		return revolveEdgeFloat(a, ta, b, tb, shared, e) || revolveEdgeFloat(b, tb, a, ta, shared, e)
	default:
		return false
	}
}

// revolveVertexFloat tries revolveVertexIsolated's axes, those of both facets.
func revolveVertexFloat(a *revolveFloatTri, ai int, b *revolveFloatTri, bi int, e float64) bool {
	a1, a2 := (ai+1)%3, (ai+2)%3
	b1, b2 := (bi+1)%3, (bi+2)%3
	offA := [2]revolveFloatVec{a.edge(ai, a1, e), a.edge(ai, a2, e)}
	offB := [2]revolveFloatVec{b.edge(bi, b1, e), b.edge(bi, b2, e)}
	na, nb := a.normal(e), b.normal(e)
	// both is the common side of both offsets, or 0.
	both := func(ax *revolveFloatVec, off *[2]revolveFloatVec) int {
		s := ax.side(&off[0])
		if s == 0 || ax.side(&off[1]) != s {
			return 0
		}
		return s
	}
	if both(&na, &offB) != 0 || both(&nb, &offA) != 0 {
		return true
	}
	fan := func(n *revolveFloatVec, own, other *[2]revolveFloatVec, chord revolveFloatVec) bool {
		for k := range 2 {
			ax := n.cross(&own[k])
			if want := both(&ax, other); want != 0 && ax.side(&own[1-k]) == -want {
				return true
			}
		}
		ax := n.cross(&chord)
		want := both(&ax, other)
		return want != 0 && both(&ax, own) == -want
	}
	if fan(&na, &offA, &offB, a.edge(a2, a1, e)) || fan(&nb, &offB, &offA, b.edge(b2, b1, e)) {
		return true
	}
	for k := range 2 {
		for m := range 2 {
			ax := offA[k].cross(&offB[m])
			if s := ax.side(&offA[1-k]); s != 0 && ax.side(&offB[1-m]) == -s {
				return true
			}
		}
	}
	return false
}

// revolveEdgeFloat tries RevolveEdgeIsolated's two axes, built from a.
func revolveEdgeFloat(a *revolveFloatTri, ta [3]int, b *revolveFloatTri, tb [3]int, shared [3]int, e float64) bool {
	p0, p1 := TriangleVertexSlot(ta, shared[0]), TriangleVertexSlot(ta, shared[1])
	q0, q1 := TriangleVertexSlot(tb, shared[0]), TriangleVertexSlot(tb, shared[1])
	if p0 < 0 || p1 < 0 || q0 < 0 || q1 < 0 || p0 == p1 || q0 == q1 {
		return false
	}
	apex := b.edge(q0, 3-q0-q1, e)
	n := a.normal(e)
	if n.side(&apex) != 0 {
		return true
	}
	d, u := a.edge(p0, p1, e), a.edge(p0, 3-p0-p1, e)
	du := d.cross(&u)
	ax := du.cross(&d)
	return ax.side(&apex) < 0
}

// revolveSeparatedFloatTris is revolveSeparatedFloat without the exact records.
func revolveSeparatedFloatTris(a, b *revolveFloatTri, margin float64) bool {
	if proofbound.IsNonFinite(margin) {
		return false
	}
	ea := [3]revolveFloatVec{a.edge(0, 1, 0), a.edge(0, 2, 0), a.edge(1, 2, 0)}
	eb := [3]revolveFloatVec{b.edge(0, 1, 0), b.edge(0, 2, 0), b.edge(1, 2, 0)}
	na, nb := a.normal(0), b.normal(0)
	apart := func(aLo, aHi, bLo, bHi, length float64) bool {
		need := proofbound.ProductUpper(margin, length)
		gap := math.Max(RevDown(bLo-aHi), RevDown(aLo-bHi))
		return !proofbound.IsNonFinite(need) && !proofbound.IsNonFinite(gap) && gap > need
	}
	bLo, bHi := revIvProject(&b.p, &a.n)
	if apart(a.nProj[0], a.nProj[1], bLo, bHi, na.length) {
		return true
	}
	aLo, aHi := revIvProject(&a.p, &b.n)
	if apart(aLo, aHi, b.nProj[0], b.nProj[1], nb.length) {
		return true
	}
	try := func(x, y *revolveFloatVec) bool {
		g := RevIvCross(x.f, y.f)
		aLo, aHi := revIvProject(&a.p, &g)
		bLo, bHi := revIvProject(&b.p, &g)
		return apart(aLo, aHi, bLo, bHi, proofbound.ProductUpper(x.length, y.length))
	}
	// The order revolveSeparatedFloat found to settle most pairs early.
	if try(&ea[0], &eb[0]) || try(&na, &ea[0]) {
		return true
	}
	for x := range 3 {
		for y := range 3 {
			if x+y != 0 && try(&ea[x], &eb[y]) {
				return true
			}
		}
	}
	return try(&na, &ea[1]) || try(&na, &ea[2]) || try(&nb, &eb[0]) || try(&nb, &eb[1]) || try(&nb, &eb[2])
}

// FacetPairs answers the pair tests of one mesh from its stored vertices. It
// builds exact records only for a pair the intervals do not decide.
type FacetPairs struct {
	verts []r3.Vec
	tris  [][3]int
	delta float64
	float []revolveFloatTri
	// slot is one more than a facet's index in float, and 0 where the facet has
	// no record yet. It is nil when float holds every facet in order.
	slot []int32
	// fans is certifiedRevolveFans' answer for the vertices it reaches.
	fans []bool
}

// NewFacetPairs reads a facet when a pair first names it, so it serves a caller
// whose pairs name few of the facets. Its calls must not overlap.
func NewFacetPairs(verts []r3.Vec, tris [][3]int, delta float64) *FacetPairs {
	return &FacetPairs{verts: verts, tris: tris, delta: delta, slot: make([]int32, len(tris))}
}

// newAllFacetPairs reads every facet at once, whose vertices the caller has
// proven finite. Its calls may overlap.
func newAllFacetPairs(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, delta float64) (*FacetPairs, error) {
	p := &FacetPairs{verts: verts, tris: tris, delta: delta, float: make([]revolveFloatTri, len(tris))}
	for i, tri := range tris {
		if i%proofbound.WorkPollInterval == 0 {
			if err := budget.Err(); err != nil {
				return nil, err
			}
		}
		p.float[i].fill(verts, tri)
	}
	p.fans = p.certifiedFans()
	return p, nil
}

// certifiedFans runs certifiedRevolveFans on the facets around the vertices it
// reads, which are the only ones it needs exact records of. Such a vertex keeps
// all its facets, and any other vertex keeps too few to be read.
func (p *FacetPairs) certifiedFans() []bool {
	count := make([]int32, len(p.verts))
	for _, tri := range p.tris {
		for _, v := range tri {
			count[v]++
		}
	}
	var data []RevolveAuditTri
	var tris [][3]int
	for _, tri := range p.tris {
		if max(count[tri[0]], count[tri[1]], count[tri[2]]) < revolveFanMinFacets {
			continue
		}
		data, tris = append(data, RevolveAuditTri{}), append(tris, tri)
		data[len(data)-1].fill(p.verts, tri)
	}
	return certifiedRevolveFans(data, tris, p.delta)
}

func (p *FacetPairs) index(i int) (int32, error) {
	if p.slot == nil {
		return int32(i), nil
	}
	if p.slot[i] == 0 {
		for _, v := range p.tris[i] {
			if !proofbound.FiniteVec(p.verts[v]) {
				return 0, revolveFacetNonFinite(i)
			}
		}
		p.float = append(p.float, revolveFloatTri{})
		p.float[len(p.float)-1].fill(p.verts, p.tris[i])
		p.slot[i] = int32(len(p.float))
	}
	return p.slot[i] - 1, nil
}

// Audit is AuditRevolvePair on facets i and j.
func (p *FacetPairs) Audit(shared [3]int, count, i, j int) error {
	if count == 1 && shared[0] < len(p.fans) && p.fans[shared[0]] {
		return nil
	}
	a, err := p.index(i)
	if err != nil {
		return err
	}
	b, err := p.index(j)
	if err != nil {
		return err
	}
	if revolvePairFloat(&p.float[a], p.tris[i], &p.float[b], p.tris[j], shared, count, p.delta) {
		return nil
	}
	var pair [2]RevolveAuditTri
	pair[0].fill(p.verts, p.tris[i])
	pair[1].fill(p.verts, p.tris[j])
	return auditRevolvePairOf(&pair[0], &pair[1], p.tris[i], p.tris[j], shared, count, i, j, p.delta)
}
