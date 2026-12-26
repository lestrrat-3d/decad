package crossmesh

import (
	"cmp"
	"context"
	"maps"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// bend is how far the points of a shaft line are moved into the strip, as a share of its width, for the clipper alone.
// Three points of one line are then never one facet, and none of them is passed over.
const bend = 0x1p-20

// cell adds the facets of the shaft's wall between line j and the next one. A point's place there is its distance along
// the strip's chord and its height, which is the projection across the chord.
func (b *builder) cell(ctx context.Context, j int) error {
	left, right := b.on[j], b.on[(j+1)%b.n]
	s, c := math.Sincos(b.off + (float64(j)+0.5)*b.step)
	out := r3.NewVec(c, s, 0)
	if b.inside && b.next[j] == nil {
		return nil
	}
	if b.next[j] == nil && len(left) == 2 && len(right) == 2 && b.kept != nil {
		b.out.Facets[b.wall] = append(b.out.Facets[b.wall], b.kept[j]...)
		return nil
	}
	if b.next[j] == nil && len(left) == 2 && len(right) == 2 {
		b.quad(b.wall, [4]int{left[0], right[0], right[1], left[1]}, out, b.q, [4]float64{-1, 1, 1, -1})
		return nil
	}
	if len(left)%2 != 0 || len(right)%2 != 0 {
		return declined("a mouth meets a shaft line once")
	}
	for _, on := range [2][]int{left, right} {
		slices.SortFunc(on, func(x, y int) int { return cmp.Compare(b.at[x].Z, b.at[y].Z) })
	}
	// Along a line the wall lies between a rim and a mouth, and between one mouth and the next.
	var edges [][2]int
	if !b.inside {
		edges = append(edges, [2]int{left[0], right[0]}, [2]int{right[len(right)-1], left[len(left)-1]})
	}
	around := slices.Concat(right, left)
	slices.Reverse(around[len(right):])
	for edge := range slices.Chunk(around, 2) {
		edges = append(edges, [2]int(edge))
	}
	for _, e := range edges {
		if err := b.link(j, e[0], e[1]); err != nil {
			return err
		}
	}
	points, loops, corners, err := b.loops(j, c, s)
	if err != nil {
		return err
	}
	for _, v := range corners {
		b.out.Bound[v] = max(b.out.Bound[v], b.near[j])
	}
	for _, region := range loops {
		tris, err := triangulation.Triangulate(ctx, points, region)
		if err != nil {
			return err
		}
		// The triangulation that keeps no three corners at one place is taken where its facets pass, and else the other.
		level := 4 * bend * mid(b.Radius) * b.q
		plain := slices.Clone(tris)
		if err := swapStrip(ctx, points, tris, level, true); err != nil {
			return err
		}
		refusal := b.turned(tris, corners, out, c, s)
		if refusal != nil {
			if err := swapStrip(ctx, points, plain, level, false); err != nil {
				return err
			}
			if b.turned(plain, corners, out, c, s) != nil {
				return refusal
			}
			tris = plain
		}
		for _, t := range tris {
			x, y, z := corners[t[0]], corners[t[1]], corners[t[2]]
			var at [3]float64
			for i, v := range [3]int{x, y, z} {
				at[i] = (b.at[v].Y*c - b.at[v].X*s) / (mid(b.Radius) * b.q)
			}
			b.tri(b.wall, x, y, z, out, b.q, at)
		}
	}
	return nil
}

// swapStrip swaps the diagonals of a strip's triangles. Of two diagonals the one that crosses less of the strip lies nearer
// the wall: a later Boolean that cuts a facet beside a long one tilts its parts, and refuses its operand where they tilt
// too far from the wall. level is the width two diagonals may differ by and count the same.
//
// With unflat, three corners within level of one place across the strip, such as the ends of three mouths one above the
// next, are taken for no facet. A swap then goes first by how many such facets it leaves, which it must lower, and by the
// widths only where neither side of the swap has one, so no two diagonals are each preferred to the other.
func swapStrip(ctx context.Context, points []triangulation.Point2, tris [][3]int, level float64, unflat bool) error {
	flat := func(x, y, z triangulation.Point2) int {
		if unflat && max(x.U, y.U, z.U)-min(x.U, y.U, z.U) <= level {
			return 1
		}
		return 0
	}
	return triangulation.SwapEdgesWhere(ctx, points, tris, func(from, to, c, d triangulation.Point2) bool {
		before, after := flat(from, to, c)+flat(from, to, d), flat(c, d, from)+flat(c, d, to)
		if after < before {
			return true
		}
		return before == 0 && after == 0 && math.Abs(c.U-d.U) < math.Abs(from.U-to.U)-level
	})
}

// turned refuses a strip's triangles where one faces into the wall, or against the bore beside its mouth. corners are the
// mesh's vertices the triangles' corners stand for, and out, c and s the direction of the strip.
func (b *builder) turned(tris [][3]int, corners []int, out r3.Vec, c, s float64) error {
	for _, t := range tris {
		x, y, z := corners[t[0]], corners[t[1]], corners[t[2]]
		normal := b.at[y].Sub(b.at[x]).Cross(b.at[z].Sub(b.at[x]))
		if !(normal.Dot(out) > 0) {
			return declined("a facet of the wall comes out turned over")
		}
		for _, v := range [3]int{x, y, z} {
			if way, ok := b.facing[v]; ok && !(normal.Dot(way) > 0) {
				return declined("a facet beside a mouth faces against the bore")
			}
		}
	}
	return nil
}

// loops walks cell j's boundary chains. Each region is an outer loop and the holes inside it, as indices into points;
// corners are the mesh's vertices they stand for.
func (b *builder) loops(j int, c, s float64) (points []triangulation.Point2, regions [][][]int, corners []int, err error) {
	next := b.next[j]
	width := mid(b.Radius) * 2 * math.Sin(b.step/2)
	// The walk starts from each vertex in the order it was made, so the mesh does not depend on a map's order.
	var holes [][]int
	for _, from := range slices.Sorted(maps.Keys(next)) {
		if _, open := next[from]; !open {
			continue // an earlier walk took it
		}
		var loop []int
		for v, first := from, true; first || v != from; first = false {
			to, ok := next[v]
			if !ok {
				return nil, nil, nil, declined("a strip of the wall has an open edge")
			}
			delete(next, v)
			p := triangulation.Point2{U: b.at[v].Y*c - b.at[v].X*s, V: b.at[v].Z}
			h := p.V / mid(b.Height)
			if in := bend * width * 4 * h * (1 - h); slices.Contains(b.on[j], v) {
				p.U += in
			} else if slices.Contains(b.on[(j+1)%b.n], v) {
				p.U -= in
			}
			loop = append(loop, len(points))
			points, corners = append(points, p), append(corners, v)
			v = to
		}
		if triangulation.SignedLoopArea(points, loop) > 0 {
			regions = append(regions, [][]int{loop})
		} else {
			holes = append(holes, loop)
		}
	}
	for _, hole := range holes {
		at := slices.IndexFunc(regions, func(r [][]int) bool { return inside(points, r[0], points[hole[0]]) })
		if at < 0 {
			return nil, nil, nil, declined("a mouth lies in no strip of the wall")
		}
		regions[at] = append(regions[at], hole)
	}
	return points, regions, corners, nil
}

// inside reports whether p lies in loop.
func inside(points []triangulation.Point2, loop []int, p triangulation.Point2) bool {
	in := false
	for i := range loop {
		a, b := points[loop[i]], points[loop[(i+1)%len(loop)]]
		if (a.V > p.V) != (b.V > p.V) && p.U < a.U+(b.U-a.U)*(p.V-a.V)/(b.V-a.V) {
			in = !in
		}
	}
	return in
}
