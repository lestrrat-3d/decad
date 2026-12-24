package joinedwall

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
)

const (
	// rulingTilt is the largest sine between a wall's axis and a mesh edge that
	// DropInner takes for a piece of one of its rulings. It only selects: what a
	// refill moves is charged.
	rulingTilt = 1e-9
	// flatFacet is the ratio of a facet's double area to its longest edge squared
	// under which a refill counts the facet as flat. The corners of one cut across
	// the rulings lie on a line, and a facet with every corner there is rounding.
	flatFacet = 1e-9
	// maxFan is the most facets around a vertex DropInner refills. The fill reads
	// every triple of the fan's corners.
	maxFan = 64
)

// DropInner removes from fp each vertex that lies inside a retained cylinder's
// facets, where the mesher cut a wall's rulings at the levels of the faces
// beside it. The blend writes a face from its boundary alone and refuses a face
// with a vertex inside. The vertex's two neighbours on its ruling are joined,
// and the facets each side of it are filled again from the corners they had, so
// a facet still spans two neighbouring rulings and no other vertex moves. The
// volume and area between the old and the new facets, which are rounding alone,
// go to fp's volume allowance and area slack.
//
// pieces is the facets' sources before the join, and the returned slice states
// them for the new facets. dropped is false when no vertex went; fp is then
// unchanged. A vertex with no such refill stays.
func DropInner(ctx context.Context, fp facetedrecord.Payload, pieces []int) (facetedrecord.Payload, []int, bool, error) {
	m := innerMesh{fp: fp, tris: slices.Clone(fp.Tris), src: slices.Clone(fp.Src), pieces: slices.Clone(pieces),
		at: make([][]int, len(fp.Verts)), gone: make([]bool, len(fp.Tris))}
	for t, tri := range m.tris {
		for _, v := range tri {
			m.at[v] = append(m.at[v], t)
		}
	}
	dropped := false
	for v := range m.at {
		if v%256 == 0 && ctx.Err() != nil {
			return fp, pieces, false, ctx.Err()
		}
		dropped = m.drop(v) || dropped
	}
	if !dropped {
		return fp, pieces, false, nil
	}
	out, left := m.payload()
	return out, left, true, nil
}

type innerMesh struct {
	fp     facetedrecord.Payload
	tris   [][3]int
	src    []int
	pieces []int
	at     [][]int // the live facets at each vertex
	gone   []bool

	volume, area float64 // what the refills moved, rounded up
}

// drop removes v and fills its facets again, and reports whether it did.
func (m *innerMesh) drop(v int) bool {
	facets := m.at[v]
	if len(facets) < 3 || len(facets) > maxFan {
		return false
	}
	group := m.src[facets[0]]
	wall, ok := m.fp.Groups[group].Surface.(surfacegeom.Cylinder)
	if !ok || !m.fp.Groups[group].Retained {
		return false
	}
	ring, ok := m.ring(v, group)
	if !ok {
		return false
	}
	up, down := m.onRuling(v, ring, wall.Axis), m.onRuling(v, ring, wall.Axis.Scale(-1))
	if up < 0 || down < 0 || m.joined(ring[up], ring[down], v) {
		return false
	}

	// Each side is a run of the ring from one neighbour on the ruling to the other.
	turned := append(slices.Clone(ring[up:]), ring[:up]...)
	k := (down - up + len(ring)) % len(ring)
	sides := [2][]int{turned[:k+1], append(slices.Clone(turned[k:]), turned[0])}
	var fill [][3]int
	var volume proof.Dyadic
	var before, after [2]float64 // twice the fan's area, bounded below and above
	at := proof.DyVec(m.fp.Verts[v])
	for _, side := range sides {
		var normal proof.DyV3
		for i := range side[1:] {
			c := m.cross(at, side[i], side[i+1])
			normal = proof.DvAdd(normal, c)
			addArea(&before, c)
		}
		tris, ok := m.fill(side, v)
		if !ok {
			return false
		}
		for _, t := range tris {
			corner := proof.DyVec(m.fp.Verts[t[0]])
			c := m.cross(corner, t[1], t[2])
			if proof.DvDot(c, normal).Sign() <= 0 {
				return false
			}
			addArea(&after, c)
			volume = proof.DyAdd(volume, proof.DyAbs(proof.DvDot(proof.DvSub(corner, at), c)))
		}
		fill = append(fill, tris...)
	}
	pieces, ok := m.piecesOf(v, fill)
	if !ok {
		return false
	}

	m.volume = proofbound.AbsSumUpper(m.volume, proofbound.UpRound(proof.DyFloatUp(volume)/6))
	m.area = proofbound.AbsSumUpper(m.area,
		proofbound.UpRound(math.Max(0, proofbound.UpRound(math.Max(after[1]-before[0], before[1]-after[0])))/2))
	for _, t := range facets {
		m.gone[t] = true
		for _, n := range m.tris[t] {
			if n != v {
				m.at[n] = slices.DeleteFunc(m.at[n], func(x int) bool { return x == t })
			}
		}
	}
	m.at[v] = nil
	for i, t := range fill {
		for _, n := range t {
			m.at[n] = append(m.at[n], len(m.tris))
		}
		m.tris, m.src, m.pieces = append(m.tris, t), append(m.src, group), append(m.pieces, pieces[i])
		m.gone = append(m.gone, false)
	}
	return true
}

// ring is v's neighbours in the order its facets turn, where those facets are
// of group and close one fan round v.
func (m *innerMesh) ring(v, group int) ([]int, bool) {
	next := map[int]int{}
	for _, t := range m.at[v] {
		if m.src[t] != group {
			return nil, false
		}
		tri := m.tris[t]
		k := slices.Index(tri[:], v)
		next[tri[(k+1)%3]] = tri[(k+2)%3]
	}
	first := m.tris[m.at[v][0]]
	start := first[(slices.Index(first[:], v)+1)%3]
	ring := []int{start}
	for n, ok := next[start]; n != start; n, ok = next[n] {
		if !ok || len(ring) == len(m.at[v]) {
			return nil, false
		}
		ring = append(ring, n)
	}
	return ring, len(ring) == len(m.at[v])
}

// onRuling is the position in ring of v's neighbour along dir, or -1.
func (m *innerMesh) onRuling(v int, ring []int, dir r3.Vec) int {
	best, tilt := -1, rulingTilt
	for i, n := range ring {
		step := m.fp.Verts[n].Sub(m.fp.Verts[v])
		size := step.Len() * dir.Len()
		if step.Dot(dir) <= 0 || !(size > 0) {
			continue
		}
		if s := step.Cross(dir).Len() / size; s <= tilt {
			best, tilt = i, s
		}
	}
	return best
}

// joined reports whether a facet without v holds both a and b.
func (m *innerMesh) joined(a, b, v int) bool {
	return slices.ContainsFunc(m.at[a], func(t int) bool {
		tri := m.tris[t][:]
		return slices.Contains(tri, b) && !slices.Contains(tri, v)
	})
}

func (m *innerMesh) cross(from proof.DyV3, a, b int) proof.DyV3 {
	return proof.DvCross(proof.DvSub(proof.DyVec(m.fp.Verts[a]), from), proof.DvSub(proof.DyVec(m.fp.Verts[b]), from))
}

// fill triangulates the polygon side so that its flattest facet is as wide as it
// can be. ok is false when every triangulation has a flat facet or needs an edge
// the mesh holds elsewhere.
func (m *innerMesh) fill(side []int, v int) ([][3]int, bool) {
	n := len(side)
	if n < 3 {
		return nil, false
	}
	width := func(i, j, k int) float64 {
		a, b, c := m.fp.Verts[side[i]], m.fp.Verts[side[j]], m.fp.Verts[side[k]]
		long := max(b.Sub(a).Len(), c.Sub(b).Len(), a.Sub(c).Len())
		return b.Sub(a).Cross(c.Sub(a)).Len() / (long * long)
	}
	// best[i][k] is the width of the run i..k closed by its chord, and apex its
	// facet on that chord.
	best, apex := make([][]float64, n), make([][]int, n)
	for i := range n {
		best[i], apex[i] = make([]float64, n), make([]int, n)
		if i+1 < n {
			best[i][i+1] = math.Inf(1)
		}
	}
	for span := 2; span < n; span++ {
		for i := 0; i+span < n; i++ {
			k := i + span
			if span < n-1 && m.joined(side[i], side[k], v) {
				continue
			}
			for j := i + 1; j < k; j++ {
				if w := min(best[i][j], best[j][k], width(i, j, k)); w > best[i][k] {
					best[i][k], apex[i][k] = w, j
				}
			}
		}
	}
	if !(best[0][n-1] > flatFacet) {
		return nil, false
	}
	var out [][3]int
	runs := [][2]int{{0, n - 1}}
	for len(runs) > 0 {
		r := runs[len(runs)-1]
		runs = runs[:len(runs)-1]
		if r[1]-r[0] < 2 {
			continue
		}
		j := apex[r[0]][r[1]]
		out = append(out, [3]int{side[r[0]], side[j], side[r[1]]})
		runs = append(runs, [2]int{r[0], j}, [2]int{j, r[1]})
	}
	return out, true
}

// piecesOf is the source of each facet of fill: that of the facet of v whose
// edge of the ring it takes over, an edge on the group's boundary first. ok is
// false when a facet takes over two boundary edges of different sources.
func (m *innerMesh) piecesOf(v int, fill [][3]int) ([]int, bool) {
	type edge struct {
		piece    int
		boundary bool
	}
	edges := map[[2]int]edge{}
	for _, t := range m.at[v] {
		tri := m.tris[t]
		k := slices.Index(tri[:], v)
		a, b := tri[(k+1)%3], tri[(k+2)%3]
		inside := slices.ContainsFunc(m.at[a], func(o int) bool {
			return o != t && slices.Contains(m.tris[o][:], b) && m.src[o] == m.src[t]
		})
		edges[[2]int{a, b}] = edge{m.pieces[t], !inside}
	}
	out := make([]int, len(fill))
	for i, t := range fill {
		out[i] = m.pieces[m.at[v][0]]
		found := edge{}
		for k := range 3 {
			e, ok := edges[[2]int{t[k], t[(k+1)%3]}]
			switch {
			case !ok || found.boundary && !e.boundary:
				continue
			case found.boundary && e.piece != found.piece:
				return nil, false
			}
			found, out[i] = e, e.piece
		}
	}
	return out, true
}

// payload is fp over the vertices and facets left, with the refills charged.
func (m *innerMesh) payload() (facetedrecord.Payload, []int) {
	out := m.fp
	out.Verts, out.VertexBound, out.Tris, out.Src = nil, nil, nil, nil
	var pieces []int
	index := make([]int, len(m.at))
	for v, facets := range m.at {
		index[v] = len(out.Verts)
		if len(facets) > 0 {
			out.Verts = append(out.Verts, m.fp.Verts[v])
			out.VertexBound = append(out.VertexBound, m.fp.VertexBound[v])
		}
	}
	for t, tri := range m.tris {
		if m.gone[t] {
			continue
		}
		out.Tris = append(out.Tris, [3]int{index[tri[0]], index[tri[1]], index[tri[2]]})
		out.Src = append(out.Src, m.src[t])
		pieces = append(pieces, m.pieces[t])
	}
	out.MeshBound = facetproof.FacetBoundMax(out.Tris, out.VertexBound)
	out.VolSymDiff = proofbound.AbsSumUpper(m.fp.VolSymDiff, m.volume)
	out.AreaSlack = proofbound.AbsSumUpper(m.fp.AreaSlack, m.area)
	return out, pieces
}

// addArea adds the length of cross to the bounds in sum.
func addArea(sum *[2]float64, cross proof.DyV3) {
	low, high := proof.DySqrtBounds(proof.DvDot(cross, cross))
	sum[0] = math.Max(0, proof.NextDown(sum[0]+low))
	sum[1] = proofbound.UpRound(sum[1] + high)
}
