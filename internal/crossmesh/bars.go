package crossmesh

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// The faces of a union, after the thickest bar's Wall, Start and End: for each further bar its two ends and the two pieces of
// its wall, from FirstBore + barFaces·i on. Near is the side its axis starts on. A side it stops on has neither.
const (
	nearEnd = iota
	farEnd
	nearWall
	farWall
	barFaces
)

// BuildBars meshes the union of bars that cross the thickest one, or the common part of two (agent-docs/bored-shaft-design.md,
// "Crossing bars"). m is the thickest bar with the others as its bores, and tol the chord tolerance of the thickest bar and then
// of each other one. It declines what Build does.
//
// The corners, the mouths' chords and their charges are those of the cut.
func BuildBars(ctx context.Context, m boredshaft.Model, common bool, tol []float64) (*Mesh, error) {
	b, err := newBuilder(m, tol)
	if err != nil {
		return nil, err
	}
	b.out.bars, b.out.common, b.inside = true, common, common
	budget := proofbound.NewWorkBudget(ctx)
	if !common {
		b.out.Facets = make([][][3]int, FirstBore+barFaces*len(m.Cuts))
		b.rims()
		for i, c := range m.Cuts {
			if err := b.bar(budget, FirstBore+barFaces*i, c, tol[i+1]); err != nil {
				return nil, err
			}
		}
		return b.walls(ctx, budget)
	}
	c := m.Cuts[0]
	if err := b.bore(budget, FirstBore, c, tol[1]); err != nil {
		return nil, err
	}
	tube, floor := b.out.Facets[FirstBore], b.out.Facets[FirstBore+1]
	// The bar's wall and its end inside face the other way than the bore's, and the thicker bar's wall lies on the other side
	// of the chords.
	for _, facets := range [2][][3]int{tube, floor} {
		for i, t := range facets {
			facets[i] = [3]int{t[0], t[2], t[1]}
		}
	}
	if err := b.turnChains(budget); err != nil {
		return nil, err
	}
	out, err := b.walls(ctx, budget)
	if err != nil {
		return nil, err
	}
	axis := r3.NewVec(mid(c.Axis[0]), mid(c.Axis[1]), mid(c.Axis[2]))
	var patches [2][][3]int
	for _, t := range out.Facets[Wall] {
		side := 0
		if b.facing[t[0]].Dot(axis) > 0 {
			side = 1
		}
		patches[side] = append(patches[side], t)
	}
	// The faces are the thicker bar's wall inside each mouth, the near one first, the thinner bar's wall, and its end inside.
	out.Facets = nil
	for _, facets := range [4][][3]int{patches[0], patches[1], tube, floor} {
		if len(facets) != 0 {
			out.Facets = append(out.Facets, facets)
		}
	}
	return out, nil
}

// turnChains turns the mouths' chords round, and charges what lies between the thicker bar's wall inside the mouths and its
// chords: in each cell the segment of the bar over the heights that the mouth has there.
func (b *builder) turnChains(budget *proofbound.WorkBudget) error {
	r := b.Radius.Hi
	sliver := up(r * r / 2 * segment(b.q))
	for j, next := range b.next {
		if next == nil {
			continue
		}
		turned := make(map[int]int, len(next))
		lo, hi := math.Inf(1), math.Inf(-1)
		for from, to := range next {
			if _, taken := turned[to]; taken {
				return declined("two mouths meet in one strip of the wall")
			}
			turned[to] = from
			for _, v := range [2]int{from, to} {
				lo, hi = min(lo, b.at[v].Z), max(hi, b.at[v].Z)
			}
		}
		b.next[j] = turned
		// A mouth lies within near of its chords, and a corner's true place within move of the one it is read at.
		lo, hi = lo-b.near[j]-b.move, hi+b.near[j]+b.move
		var at [4]r3.Vec
		for i, z := range [2]float64{lo, hi} {
			for k, l := range [2][2]iv{b.lines[j], b.lines[(j+1)%b.n]} {
				at[2*i+k], _ = b.World([3]iv{b.Radius.Mul(l[0]), b.Radius.Mul(l[1]), {Lo: z, Hi: z}})
			}
		}
		volume := up(sliver * (hi - lo))
		b.out.Volume += volume
		var err error
		if b.out.Cells, err = topo.AppendSliver(budget, b.out.Cells, at[0], at[1], at[2], at[3], up(b.sag+2*b.move), volume, 1); err != nil {
			return err
		}
	}
	b.out.Volume = up(b.out.Volume)
	return nil
}

// bar adds the wall of c's bar outside the shaft, from its mouths to its ends, and the ends there. Its faces start at first.
func (b *builder) bar(budget *proofbound.WorkBudget, first int, c boredshaft.Cut, tol float64) error {
	ends := rails{{b: b, cut: c, side: 0}, {b: b, cut: c, side: 1}}
	at, err := b.stations(ends, tol)
	if err != nil {
		return err
	}
	ring, err := mouths(ends, at, [2]bool{stops(c, 0), stops(c, 1)})
	if err != nil {
		return err
	}
	for side, s := range sides { // the far mouth first
		if stops(c, side) {
			continue
		}
		h, wall, end := c.Ends[1], first+farWall, first+farEnd
		if s < 0 {
			h, wall, end = c.Ends[0], first+nearWall, first+nearEnd
		}
		if err := b.piece(budget, c, at, ring, side, h, wall, end); err != nil {
			return err
		}
	}
	b.out.Volume = up(b.out.Volume)
	return nil
}

// piece adds c's wall between the mouth on the given side and the flat end at the place h along the axis, and that end. Both
// face the mouth's way out of the shaft: h lies past the mouth on a bar's outer piece, and before it in a blind hole, whose
// wall then faces its axis.
func (b *builder) piece(budget *proofbound.WorkBudget, c boredshaft.Cut, at [][2]station, ring [][2]int, side int, h iv, wall, end int) error {
	n, u := len(at), along(c)
	upright := r3.NewVec(-mid(c.Cos)*mid(u[0]), -mid(c.Cos)*mid(u[1]), mid(c.Sin))
	normal := r3.NewVec(mid(c.Normal[0]), mid(c.Normal[1]), 0)
	r := c.Radius.Hi
	s := sides[side]
	rim := make([]int, n)
	for k, pair := range at {
		// The point at (x, y) of the section and at h along the axis is Foot + x·Normal + y·upright + h·Axis.
		st := pair[side]
		g, w := c.Offset.Add(st.x), h.Mul(c.Sin).Sub(st.y.Mul(c.Cos))
		rim[k] = b.endVertex([3]iv{g.Mul(c.Normal[0]).Add(w.Mul(u[0])), g.Mul(c.Normal[1]).Add(w.Mul(u[1])),
			c.Foot[2].Add(h.Mul(c.Cos)).Add(st.y.Mul(c.Sin))}, 0)
	}
	for k := range at {
		next := (k + 1) % n
		from, to := at[k][side], at[next][side]
		q, middle, short := arc(c.Radius, from, to)
		x, y := span(c.Radius, from, to)
		w, ok := mouth{c, s}.w(x, b.Radius)
		if !short || !ok {
			return declined("a mouth has no bound")
		}
		m0, m1 := ring[k][side], ring[next][side]
		quad := [4]int{m0, m1, rim[next], rim[k]}
		if s < 0 {
			quad = [4]int{rim[k], rim[next], m1, m0}
		}
		share := [4]float64{-1, 1, 1, -1}
		if edge := (1 - 0x1p-20) * r * q; !(from.beside(middle).Hi < -edge) || !(to.beside(middle).Lo > edge) {
			share = [4]float64{1, 1, 1, 1}
		}
		b.quad(wall, quad, normal.Scale(middle[0]).Add(upright.Scale(middle[1])), q, share)

		// The sliver between the quad and the bar's wall runs from the end to the mouth, which is at (y·Cos + w)/Sin.
		place, _ := y.Mul(c.Cos).Add(w).Div(c.Sin)
		long := h.Sub(place)
		deep := up(r * (q*q + q*q*q*q) / 2)
		if err := b.mouthChord(c, side, from, to, [2]int{m0, m1}, quad, q, deep); err != nil {
			return err
		}
		volume := up(long.Abs() * r * r / 2 * segment(q))
		b.out.Volume += volume
		var err error
		if b.out.Cells, err = topo.AppendSliver(budget, b.out.Cells, b.out.Verts[m0], b.out.Verts[m1], b.out.Verts[rim[k]], b.out.Verts[rim[next]],
			up(deep+place.Width()+2*b.move), volume, 1); err != nil {
			return err
		}
		b.out.Area += up(r * r / 2 * segment(q)) // the flat end's own sliver
		for _, v := range quad {
			b.out.Bound[v] = max(b.out.Bound[v], b.out.Bound[m0], b.out.Bound[m1], deep)
		}
	}
	flat := func(i, j, k int) {
		if s < 0 {
			i, k = k, i
		}
		b.tri(end, rim[i], rim[j], rim[k], r3.Vec{}, 0, [3]float64{})
	}
	for lo, hi := 0, n-1; lo+1 < hi; {
		flat(hi, lo, lo+1)
		if lo++; lo+1 < hi {
			flat(hi-1, hi, lo)
			hi--
		}
	}
	return nil
}

// barFace is the face of m that f stands for. before are the faces of its body ahead of f. The walls come in the order of the
// constants above, and so do the ends after the thickest bar's two.
func (m *Mesh) barFace(f *topo.Face, before []*topo.Face) int {
	s, flat := f.Surface.(surfacegeom.Plane)
	place := 0
	for _, g := range before {
		if _, alike := g.Surface.(surfacegeom.Plane); alike == flat {
			place++
		}
	}
	if m.common {
		return len(before)
	}
	if flat && place < 2 {
		off := func(end int) float64 {
			return math.Abs(m.Verts[m.Facets[end][0][0]].Sub(s.Frame.Origin()).Dot(s.Frame.N()))
		}
		if off(Start) <= off(End) {
			return Start
		}
		return End
	}
	var alike []int
	kinds := [2]int{nearWall, farWall}
	if flat {
		alike, kinds = []int{Start, End}, [2]int{nearEnd, farEnd}
	} else {
		alike = []int{Wall}
	}
	for first := FirstBore; first < len(m.Facets); first += barFaces {
		for _, kind := range kinds {
			if len(m.Facets[first+kind]) != 0 {
				alike = append(alike, first+kind)
			}
		}
	}
	if place >= len(alike) {
		return len(m.Facets) // Body declines it
	}
	return alike[place]
}
