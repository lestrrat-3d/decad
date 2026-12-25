package meshbool

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// StitchOperand is one operand's held mesh as the Boolean read it, with what
// the stitch that built it proved. Settled is used only when it names Verts
// and Tris.
type StitchOperand struct {
	Verts   []r3.Vec
	Tris    [][3]int
	Settled *topo.Settled
}

func operandSide(second bool) int {
	if second {
		return 1
	}
	return 0
}

// settle records, for a stitch whose rounding welded, dropped and split
// nothing, which of its vertices and facets the next stitch may take as
// already scanned. exact is the number of exact vertices and tris the facets
// the needle flip and the rounding were given, after the flip.
func (m *StitchedMesh) settle(exact int, tris [][3]int, keys []string) {
	defer func() {
		if m.Settled != nil && len(m.area) == len(m.Tris) {
			m.Settled.Area = m.area
		}
		m.scanned, m.area = nil, nil
	}()
	if m.scanned == nil || len(m.Verts) != exact || len(m.Tris) != len(tris) || len(m.split) != 0 {
		m.Settled = topo.NewSettled(m.Verts, m.Tris, nil, nil)
		return
	}
	ok := make([]bool, len(m.Verts))
	for v := range ok {
		ok[v] = m.moved == nil || !m.moved[v]
	}
	facet := make([]bool, len(m.Tris))
	for t, tri := range m.Tris {
		facet[t] = ok[tri[0]] && ok[tri[1]] && ok[tri[2]] && (m.flips == 0 || m.scanned[t] == tris[t])
	}
	m.Settled = topo.NewSettled(m.Verts, m.Tris, ok, facet)
	// With no weld, held vertex v stands for exact vertex v, and one the
	// rounding left alone has that exact vertex's key.
	if m.Settled != nil && len(keys) == len(m.Verts) {
		for v := range keys {
			if !ok[v] {
				keys[v] = ""
			}
		}
		m.Settled.Keys = keys
	}
}

// wholeWeld welds the corners of uncut operand facets by their operand vertex
// numbers and keeps what settledEdges reads of them.
type wholeWeld struct {
	ops [2]StitchOperand
	// at is one more than the stitched index of each operand vertex welded.
	at [2][]int
	// class holds, per stitched vertex and operand s, bit 4<<s when the
	// vertex is a vertex of s and bit 1<<s when s's record has it Exact.
	class []uint8
	// trust is one more than the operand whose record settles each stitched
	// facet, or zero.
	trust []uint8
}

func newWholeWeld(ops [2]StitchOperand) *wholeWeld {
	w := &wholeWeld{ops: ops}
	for s := range ops {
		w.ops[s].Settled = ops[s].Settled.Of(ops[s].Verts, ops[s].Tris)
		if ops[s].Tris != nil {
			w.at[s] = make([]int, len(ops[s].Verts))
		}
	}
	return w
}

// weld returns the stitched corners of the Whole kept facet f of operand
// side, which becomes stitched facet ti.
func (w *wholeWeld) weld(side int, f KeptFacet, ti int, addVert func(proof.Xpt, string) int) (int, int, int) {
	t := w.ops[side].Tris[f.Facet]
	if f.Flipped {
		t[1], t[2] = t[2], t[1]
	}
	settled := w.ops[side].Settled
	var at [3]int
	for k, v := range t {
		if w.at[side][v] == 0 {
			w.at[side][v] = addVert(f.V[k], f.Keys[k]) + 1
		}
		at[k] = w.at[side][v] - 1
		if settled == nil || settled.Exact == nil {
			continue
		}
		for len(w.class) <= at[k] {
			w.class = append(w.class, 0)
		}
		w.class[at[k]] |= 4 << side
		if settled.Exact[v] {
			w.class[at[k]] |= 1 << side
		}
	}
	if settled != nil && settled.Facet != nil && settled.Facet[f.Facet] {
		for len(w.trust) < ti {
			w.trust = append(w.trust, 0)
		}
		w.trust = append(w.trust, uint8(side)+1)
	}
	return at[0], at[1], at[2]
}

// settledEdges returns the test conformRounds skips edges by, or nil when no
// operand brought a record. approx holds the stitched vertices and n is the
// number of stitched facets.
//
// An operand's record says that none of its Exact vertices lies inside an
// edge of one of its Facet facets. A Whole facet of that operand keeps its
// corners, so its edges can only hold a vertex the record does not cover:
// one of the operand's own that is not Exact, one of the other operand, or a
// new cut point. Those are boxed in two groups per operand. An edge whose
// search box, the one the scan itself uses, meets neither box holds no vertex.
func (w *wholeWeld) settledEdges(approx []r3.Vec, n int) func(ti, a, b int, tau2 float64) bool {
	if len(w.trust) == 0 {
		return nil
	}
	for len(w.class) < len(approx) {
		w.class = append(w.class, 0)
	}
	for len(w.trust) < n {
		w.trust = append(w.trust, 0)
	}
	var boxes [2][2][2]r3.Vec
	var has [2][2]bool
	for i, p := range approx {
		for s := range 2 {
			if w.class[i]&(1<<s) != 0 {
				continue
			}
			g := 1
			if w.class[i]&(4<<s) != 0 {
				g = 0
			}
			if !has[s][g] {
				boxes[s][g], has[s][g] = [2]r3.Vec{p, p}, true
				continue
			}
			b := &boxes[s][g]
			b[0] = r3.Vec{X: math.Min(b[0].X, p.X), Y: math.Min(b[0].Y, p.Y), Z: math.Min(b[0].Z, p.Z)}
			b[1] = r3.Vec{X: math.Max(b[1].X, p.X), Y: math.Max(b[1].Y, p.Y), Z: math.Max(b[1].Z, p.Z)}
		}
	}
	return func(ti, a, b int, tau2 float64) bool {
		s := w.trust[ti]
		if s == 0 {
			return false
		}
		box := conformSegmentQueryBox(approx[a], approx[b], tau2)
		for g := range 2 {
			if has[s-1][g] && BoxesOverlap(box, boxes[s-1][g]) {
				return false
			}
		}
		return true
	}
}

// stitchFrom relates a stitch's exact vertices to the first operand's, so
// that a result facet with the three corners of an operand facet, bit for bit
// and in order, takes what the operand's record holds of that facet.
type stitchFrom struct {
	op StitchOperand
	// vert is one more than the operand vertex each exact vertex was welded
	// from, or zero.
	vert []int32
	// first and around list the operand's facets by their first corner.
	first  []int32
	around []int32
}

// from returns the relation to the first operand, or nil when its record holds
// nothing to carry.
func (w *wholeWeld) from() *stitchFrom {
	op := w.ops[0]
	if op.Settled == nil || op.Settled.Area == nil || len(w.at[0]) == 0 {
		return nil
	}
	f := &stitchFrom{op: op}
	for v, at := range w.at[0] {
		if at == 0 {
			continue
		}
		for len(f.vert) < at {
			f.vert = append(f.vert, 0)
		}
		f.vert[at-1] = int32(v) + 1
	}
	f.first = make([]int32, len(op.Verts)+1)
	for _, t := range op.Tris {
		f.first[t[0]+1]++
	}
	for v := range op.Verts {
		f.first[v+1] += f.first[v]
	}
	f.around = make([]int32, len(op.Tris))
	fill := slices.Clone(f.first[:len(op.Verts)])
	for i, t := range op.Tris {
		f.around[fill[t[0]]] = int32(i)
		fill[t[0]]++
	}
	return f
}

// preArea is the pre-round area bound of the facets welded over out's held
// vertices, and each facet's term when keep is set. remap gives each exact
// vertex's held vertex.
func (f *stitchFrom) preArea(out *StitchedMesh, remap []int, welded [][3]int, keep bool) (float64, []proofbound.AreaTerm) {
	if f == nil {
		if !keep {
			return proofbound.PerturbedAreaUpper(out.Verts, welded, out.Round), nil
		}
		return proofbound.PerturbedAreaUpperCarried(out.Verts, welded, out.Round, func(int) (proofbound.AreaTerm, bool) {
			return proofbound.AreaTerm{}, false
		})
	}
	// held is one more than the operand vertex a held vertex equals, or zero.
	held := make([]int32, len(out.Verts))
	for i, v := range f.vert {
		if v != 0 && out.Verts[remap[i]] == f.op.Verts[v-1] {
			held[remap[i]] = v
		}
	}
	area, terms := proofbound.PerturbedAreaUpperCarried(out.Verts, welded, out.Round, func(i int) (proofbound.AreaTerm, bool) {
		t := welded[i]
		a, b, c := int(held[t[0]])-1, int(held[t[1]])-1, int(held[t[2]])-1
		if a < 0 || b < 0 || c < 0 {
			return proofbound.AreaTerm{}, false
		}
		for _, o := range f.around[f.first[a]:f.first[a+1]] {
			if f.op.Tris[o] == [3]int{a, b, c} {
				return f.op.Settled.Area[o], true
			}
		}
		return proofbound.AreaTerm{}, false
	})
	if !keep {
		terms = nil
	}
	return area, terms
}
