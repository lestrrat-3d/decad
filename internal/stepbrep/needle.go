package stepbrep

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/r3"
)

// SplitNeedles removes the needles of a closed triangle mesh that is about to be written as STEP faces. A needle
// (meshbool.NeedleEdge) has a corner within a few float steps of its longest side, so a reader merges that corner into
// the side and rejects the face. The triangle across the long side is split at the corner into two that take the
// needle's place and its own, keeping its label. The mesh stays closed, no vertex moves, and the surface moves by at
// most the needle's height. A needle whose neighbour is a needle too, or whose split would repeat a side or make a new
// needle, is left.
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
