package revolvemesh

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// revolveFanMinFacets is the facet count from which a vertex's facets are read
// as one fan. A pole's fan holds one facet per angular sample, so its pairs
// grow with the square of that count. Below this count the pair tests are
// cheap enough on their own.
const revolveFanMinFacets = 8

// certifiedRevolveFans names the vertices around which every two facets that
// share no edge provably meet only at that vertex, over the whole displaced
// family. It returns nil when it names none. A vertex it leaves out says
// nothing: the pair tests still decide its facets.
//
// All of a vertex p's facets must form one closed ring, each facet (p, a, b)
// followed by the one that starts at b. The proof looks along one fixed
// direction d:
//
//   - Every facet normal reads strictly positive on d, past the most the
//     displacement can move the reading. So each facet projects along d one to
//     one, onto a sector at p's image that turns from a's ray to b's by an
//     angle strictly between 0 and π, in every member of the family.
//   - The rays therefore turn one way round p's image, and close. The number of
//     turns is an integer that depends continuously on the vertices, so it is
//     the same for the whole family. At the stored vertices it is 1.
//
// With one turn the sectors cover the plane once: two that share no ray meet
// only at p's image, and p is the only point of either facet there.
func certifiedRevolveFans(data []RevolveAuditTri, tris [][3]int, delta float64) []bool {
	verts := 0
	for _, tri := range tris {
		verts = max(verts, tri[0]+1, tri[1]+1, tri[2]+1)
	}
	count := make([]int32, verts)
	for _, tri := range tris {
		for _, v := range tri {
			count[v]++
		}
	}
	fans := make(map[int][]int32)
	for v, n := range count {
		if n >= revolveFanMinFacets {
			fans[v] = make([]int32, 0, n)
		}
	}
	if len(fans) == 0 {
		return nil
	}
	for i, tri := range tris {
		for _, v := range tri {
			if count[v] >= revolveFanMinFacets {
				fans[v] = append(fans[v], int32(i))
			}
		}
	}
	var certified []bool
	for v, facets := range fans {
		if !revolveFanEmbedded(data, tris, v, facets, delta) {
			continue
		}
		if certified == nil {
			certified = make([]bool, verts)
		}
		certified[v] = true
	}
	return certified
}

// revolveFanEmbedded is certifiedRevolveFans' proof for vertex p and the facets
// that touch it.
func revolveFanEmbedded(data []RevolveAuditTri, tris [][3]int, p int, facets []int32, delta float64) bool {
	// startingAt maps a facet's first outer vertex to the facet, in the facet's
	// own winding.
	startingAt := make(map[int]int32, len(facets))
	var sum r3.Vec
	for _, i := range facets {
		at := TriangleVertexSlot(tris[i], p)
		a := tris[i][(at+1)%3]
		if _, twice := startingAt[a]; twice || a == p || tris[i][(at+2)%3] == p {
			return false
		}
		startingAt[a] = i
		n := &data[i].Fn
		sum = sum.Add(r3.Vec{X: n[0].Lo, Y: n[1].Lo, Z: n[2].Lo})
	}
	if !proofbound.FiniteVec(sum) {
		return false
	}
	d := proofarith.DyVec(sum)
	along := RevolveOffsetOf(d, RevIvPoint(sum))
	// across is orthogonal to d exactly, so its reading of an offset is a
	// reading of the offset's image along d.
	across := revolveAcross(d, sum)
	if proofarith.DvIsZero(across) {
		return false
	}

	first := facets[0]
	at := first
	turns, lower := 0, false
	for step := range len(facets) + 1 {
		slot := TriangleVertexSlot(tris[at], p)
		ray := cornerOffset(&data[at], slot, (slot+1)%3)
		below := proofarith.DvDot(ray, across).Sign() < 0
		if step > 0 && lower && !below {
			turns++
		}
		lower = below
		if step == len(facets) {
			break
		}
		if side, ok := RevolveNormalAxis(data[at], delta).SideOf(along, 0); !ok || side < 0 {
			return false
		}
		next, ok := startingAt[tris[at][(slot+2)%3]]
		if !ok || (next == first) != (step == len(facets)-1) {
			return false
		}
		at = next
	}
	return turns == 1
}

// cornerOffset is the exact offset from corner from of t to corner to.
func cornerOffset(t *RevolveAuditTri, from, to int) proofarith.DyV3 {
	return proofarith.DvSub(t.P[to], t.P[from])
}

// revolveAcross is an exact vector orthogonal to d, held as v: d's two largest
// components, swapped, one of them negated.
func revolveAcross(d proofarith.DyV3, v r3.Vec) proofarith.DyV3 {
	least := 0
	for i := 1; i < 3; i++ {
		if math.Abs(VecComponent(v, i)) < math.Abs(VecComponent(v, least)) {
			least = i
		}
	}
	i, j := (least+1)%3, (least+2)%3
	var out proofarith.DyV3
	out[i] = d[j]
	out[j] = proofarith.DyNeg(d[i])
	return out
}
