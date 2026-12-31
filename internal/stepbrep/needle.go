package stepbrep

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// SplitNeedles removes the needles of a closed triangle mesh that is about to be written as STEP faces. A needle
// (meshbool.NeedleEdge) has a corner within a few float steps of its longest side, so a reader merges that corner into
// the side and rejects the face. The triangle across the long side is split at the corner into two that take the
// needle's place and its own, keeping its label. The mesh stays closed, no vertex moves, and the surface moves by at
// most the needle's height. A needle whose neighbour is a needle too, whose split would repeat a side or make a new
// needle, or whose split could move the surface past another facet (splitClear), is left.
//
// Where a needle is removed the result is a copy, with labels renumbered from 0 by first appearance, since a needle can
// be its label's only triangle. Otherwise triangles and labels come back as they are.
func SplitNeedles(ctx context.Context, vertices []r3.Vec, triangles [][3]int, labels []int) ([][3]int, []int, error) {
	var needles []int
	for i, tri := range triangles {
		if i%1024 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, nil, err
			}
		}
		if _, needle := meshbool.NeedleEdge(vertices, tri); needle {
			needles = append(needles, i)
		}
	}
	if len(needles) == 0 {
		return triangles, labels, nil
	}
	out, outLabels := slices.Clone(triangles), slices.Clone(labels)
	uses := edgetable.New(3 * len(out))
	uses.SetFacets(out, 0)
	split := false
	for _, t := range needles {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		tri := out[t]
		k, needle := meshbool.NeedleEdge(vertices, tri)
		if !needle {
			continue
		}
		u, w, apex := tri[k], tri[(k+1)%3], tri[(k+2)%3]
		o, ok := uses.Get(w, u)
		if !ok || o == t {
			continue
		}
		if _, both := meshbool.NeedleEdge(vertices, out[o]); both {
			continue
		}
		far := out[o][0]
		for _, v := range out[o] {
			if v != u && v != w {
				far = v
			}
		}
		if _, taken := uses.Get(apex, far); taken || far == apex {
			continue
		}
		if _, taken := uses.Get(far, apex); taken {
			continue
		}
		left, right := [3]int{w, apex, far}, [3]int{apex, u, far}
		if _, thin := meshbool.NeedleEdge(vertices, left); thin {
			continue
		}
		if _, thin := meshbool.NeedleEdge(vertices, right); thin {
			continue
		}
		clear, err := splitClear(ctx, vertices, out, t, o, [3]int{u, w, apex}, far, left, right)
		if err != nil {
			return nil, nil, err
		}
		if !clear {
			continue
		}
		for _, old := range [][3]int{tri, out[o]} {
			for j := range 3 {
				uses.Delete(old[j], old[(j+1)%3])
			}
		}
		out[t], out[o] = left, right
		outLabels[t] = outLabels[o]
		for _, i := range []int{t, o} {
			for j := range 3 {
				uses.Set(out[i][j], out[i][(j+1)%3], i)
			}
		}
		split = true
	}
	if !split {
		return triangles, labels, nil
	}
	numbers := make(map[int]int)
	for i, label := range outLabels {
		n, ok := numbers[label]
		if !ok {
			n = len(numbers)
			numbers[label] = n
		}
		outLabels[i] = n
	}
	return out, outLabels, nil
}

// splitClear reports whether replacing facets t and o by left and right, which share their four corners (needle and
// far), is proven to leave the rest of the mesh where it was. The surface sweeps the tetrahedron of those corners, so
// another facet reaches that volume only by meeting left or right away from a shared corner or side, or by having a
// corner inside it. Both tests are exact, and they only refuse: corners that lie in one plane are not proven clear.
func splitClear(
	ctx context.Context, vertices []r3.Vec, triangles [][3]int, t, o int, needle [3]int, far int, left, right [3]int,
) (bool, error) {
	ids := [4]int{needle[0], needle[1], needle[2], far}
	var corner [4]proof.Xpt
	lo, hi := vertices[ids[0]], vertices[ids[0]]
	for i, v := range ids {
		p := vertices[v]
		corner[i] = proof.XptOf(p)
		lo = r3.Vec{X: min(lo.X, p.X), Y: min(lo.Y, p.Y), Z: min(lo.Z, p.Z)}
		hi = r3.Vec{X: max(hi.X, p.X), Y: max(hi.Y, p.Y), Z: max(hi.Z, p.Z)}
	}
	side := proof.OrientSignExact(corner[0], corner[1], corner[2], corner[3])
	if side == 0 {
		return false, nil
	}
	for v, p := range vertices {
		if p.X < lo.X || p.X > hi.X || p.Y < lo.Y || p.Y > hi.Y || p.Z < lo.Z || p.Z > hi.Z ||
			slices.Contains(ids[:], v) {
			continue
		}
		x, inside := proof.XptOf(p), true
		for i := 0; i < 4 && inside; i++ {
			at := corner
			at[i] = x
			inside = proof.OrientSignExact(at[0], at[1], at[2], at[3]) != -side
		}
		if inside {
			return false, nil
		}
	}

	// The facets whose boxes reach the swept volume, with left and right, under the fold scan.
	box := [2]r3.Vec{lo, hi}
	held := meshbool.HeldRounding{}
	index := map[int]int{}
	add := func(tri [3]int, replaced bool) {
		var local [3]int
		for j, v := range tri {
			n, ok := index[v]
			if !ok {
				n = len(held.Verts)
				index[v] = n
				held.Verts = append(held.Verts, vertices[v])
				held.Moved = append(held.Moved, false)
			}
			local[j] = n
			held.Moved[n] = held.Moved[n] || replaced
		}
		held.Tris = append(held.Tris, local)
	}
	add(left, true)
	add(right, true)
	for i, tri := range triangles {
		if i == t || i == o {
			continue
		}
		a, b, c := vertices[tri[0]], vertices[tri[1]], vertices[tri[2]]
		if meshbool.BoxesOverlap(box, [2]r3.Vec{
			{X: min(a.X, b.X, c.X), Y: min(a.Y, b.Y, c.Y), Z: min(a.Z, b.Z, c.Z)},
			{X: max(a.X, b.X, c.X), Y: max(a.Y, b.Y, c.Y), Z: max(a.Z, b.Z, c.Z)},
		}) {
			add(tri, false)
		}
	}
	held.Movable = make([]bool, len(held.Verts))
	folded, err := meshbool.HasHeldFold(ctx, held)
	return !folded, err
}
