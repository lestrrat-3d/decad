package export

import (
	"context"
	"errors"
	"slices"

	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/polytri"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/r3"
)

// stepFacet is one planar face of a faceted solid: its outer loop, then its holes, each a chain of mesh vertex
// indices with the face on its left about normal.
type stepFacet struct {
	loops     [][]int
	normal    r3.Vec
	label     int
	component int
}

// stepFacets is the faces a faceted solid is written with. A vertex in dropped lay inside a straight side or inside a
// face and no face names it.
type stepFacets struct {
	faces   []stepFacet
	dropped []bool
}

// triangleFacets states one face per triangle of the plan.
func triangleFacets(plan stepPlan, normals []r3.Vec) stepFacets {
	faces := make([]stepFacet, len(plan.triangles))
	for i := range plan.triangles {
		faces[i] = stepFacet{loops: [][]int{plan.triangles[i][:]}, normal: normals[i],
			label: plan.faceLabels[i], component: plan.components[i]}
	}
	return stepFacets{faces: faces, dropped: make([]bool, len(plan.vertices))}
}

// facets is the faces plan writes its faceted solids with.
func (plan stepPlan) facets(ctx context.Context, normals []r3.Vec) (stepFacets, error) {
	if plan.wholeFlat {
		return flatFacets(ctx, plan, normals)
	}
	return triangleFacets(plan, normals), nil
}

// flatFacets states the faces of the plan's mesh with each flat source face whole: the connected triangles of one
// source face that lie exactly on one plane, wound one way, become one face bounded by the triangles' outline. A vertex
// left between two sides of one straight line is dropped from both faces that meet there. Every other triangle stays a
// face. The faces cover the same surface as the triangles. Faces follow the order of their first
// triangles. The mesh must have passed checkMesh.
func flatFacets(ctx context.Context, plan stepPlan, normals []r3.Vec) (stepFacets, error) {
	vertices, triangles := plan.vertices, plan.triangles
	uses := edgetable.New(len(triangles) * 3)
	for i, tri := range triangles {
		for j := range 3 {
			uses.Set(tri[j], tri[(j+1)%3], i)
		}
	}
	out := triangleFacets(plan, normals)
	out.faces = out.faces[:0]
	region := make([]int, len(triangles)) // one past the first triangle of the region, zero until reached
	merged := false
	var members []int
	for first := range triangles {
		if err := ctx.Err(); err != nil {
			return stepFacets{}, err
		}
		if region[first] != 0 {
			continue
		}
		region[first] = first + 1
		members = append(members[:0], first)
		for k := 0; k < len(members); k++ {
			tri := triangles[members[k]]
			for j := range 3 {
				other, ok := uses.Get(tri[(j+1)%3], tri[j])
				if ok && region[other] == 0 && plan.faceLabels[other] == plan.faceLabels[first] {
					region[other] = first + 1
					members = append(members, other)
				}
			}
		}
		slices.Sort(members)
		if len(members) > 1 {
			if normal, ok := flatRegion(vertices, triangles, members); ok {
				if loops, ok := regionLoops(vertices, triangles, members, normal, func(u, v int) bool {
					other, ok := uses.Get(v, u)
					return !ok || region[other] != first+1
				}); ok {
					merged = true
					out.faces = append(out.faces, stepFacet{loops: loops, normal: normal,
						label: plan.faceLabels[first], component: plan.components[first]})
					continue
				}
			}
		}
		for _, i := range members {
			out.faces = append(out.faces, stepFacet{loops: [][]int{triangles[i][:]}, normal: normals[i],
				label: plan.faceLabels[i], component: plan.components[i]})
		}
	}
	if !merged {
		return triangleFacets(plan, normals), nil
	}
	dropStraightVertices(vertices, out)
	ok, err := facetsReadBack(ctx, vertices, out)
	if err != nil {
		return stepFacets{}, err
	}
	if !ok {
		return triangleFacets(plan, normals), nil
	}
	return out, nil
}

// facetsReadBack reports whether the reader splits every face of more than three corners into triangles that cover it.
// The reader works in floating point, where a hole far smaller than its distance from the face's first corner can lose
// its direction, so the writer asks the reader's own triangulation and requires one triangle per corner, two more per
// hole, less two, each wound the face's way by exact arithmetic. The check only rejects: a plan with one face that fails
// it is written as triangles.
func facetsReadBack(ctx context.Context, vertices []r3.Vec, facets stepFacets) (bool, error) {
	for _, face := range facets.faces {
		if len(face.loops) == 1 && len(face.loops[0]) == 3 {
			continue
		}
		rings := make([][]r3.Vec, len(face.loops))
		corners := 0
		for l, loop := range face.loops {
			rings[l] = make([]r3.Vec, len(loop))
			for k, v := range loop {
				rings[l][k] = vertices[v]
			}
			corners += len(loop)
		}
		// The reader normalizes the axis it reads, which the writer states as face.normal.
		normal, ok := face.normal.Normalize()
		if !ok {
			return false, nil
		}
		points, tris, err := stepbrep.TriangulatePlanar(ctx, rings[0], rings[1:], normal)
		if errors.Is(err, polytri.ErrDegenerate) {
			return false, nil
		}
		if err != nil {
			return false, err
		}
		if len(tris) != corners+2*(len(face.loops)-1)-2 {
			return false, nil
		}
		across := proof.DyVec(normal)
		for _, t := range tris {
			a := proof.DyVec(points[t[0]])
			side := proof.DvCross(proof.DvSub(proof.DyVec(points[t[1]]), a), proof.DvSub(proof.DyVec(points[t[2]]), a))
			if proof.DvDot(side, across).Sign() <= 0 {
				return false, nil
			}
		}
	}
	return true, nil
}

// flatRegion reports whether every corner of the member triangles lies exactly on the first one's plane and every one of
// them winds the same way about it, and returns that side's unit normal.
func flatRegion(vertices []r3.Vec, triangles [][3]int, members []int) (r3.Vec, bool) {
	base := triangles[members[0]]
	origin := proof.DyVec(vertices[base[0]])
	cross := func(tri [3]int) proof.DyV3 {
		a := proof.DyVec(vertices[tri[0]])
		return proof.DvCross(proof.DvSub(proof.DyVec(vertices[tri[1]]), a), proof.DvSub(proof.DyVec(vertices[tri[2]]), a))
	}
	plane := cross(base)
	for _, i := range members {
		for _, v := range triangles[i] {
			if proof.DvDot(plane, proof.DvSub(proof.DyVec(vertices[v]), origin)).Sign() != 0 {
				return r3.Vec{}, false
			}
		}
		if proof.DvDot(plane, cross(triangles[i])).Sign() <= 0 {
			return r3.Vec{}, false
		}
	}
	return exactTriangleNormal(plane)
}

// regionLoops chains the outline of a flat region, the sides that boundary reports, into its loops, the outer one first.
// It refuses a region whose outline passes one vertex twice, and one without exactly one loop running counter-clockwise
// about normal.
func regionLoops(
	vertices []r3.Vec, triangles [][3]int, members []int, normal r3.Vec, boundary func(u, v int) bool,
) ([][]int, bool) {
	next := make(map[int]int)
	var starts []int
	for _, i := range members {
		tri := triangles[i]
		for j := range 3 {
			u, v := tri[j], tri[(j+1)%3]
			if !boundary(u, v) {
				continue
			}
			if _, taken := next[u]; taken {
				return nil, false
			}
			next[u] = v
			starts = append(starts, u)
		}
	}
	var loops [][]int
	outer := -1
	across := proof.DyVec(normal)
	var area proof.DyAcc
	for _, start := range starts {
		if _, open := next[start]; !open {
			continue
		}
		var loop []int
		for v := start; ; {
			loop = append(loop, v)
			to, ok := next[v]
			if !ok {
				return nil, false
			}
			delete(next, v)
			if to == start {
				break
			}
			v = to
		}
		area.Reset()
		origin := proof.DyVec(vertices[loop[0]])
		for k := 1; k+1 < len(loop); k++ {
			area.AddDot(proof.DvCross(proof.DvSub(proof.DyVec(vertices[loop[k]]), origin),
				proof.DvSub(proof.DyVec(vertices[loop[k+1]]), origin)), across)
		}
		switch {
		case area.Sign() == 0:
			return nil, false
		case area.Sign() > 0:
			if outer >= 0 {
				return nil, false
			}
			outer = len(loops)
		}
		loops = append(loops, loop)
	}
	if outer < 0 {
		return nil, false
	}
	loops[0], loops[outer] = loops[outer], loops[0]
	return loops, true
}

// dropStraightVertices removes, from every loop that names it, a vertex whose two neighbours are its only ones and lie
// exactly opposite each other on one line through it. It keeps a vertex where removing it would leave a loop of two
// sides or make a second side between the two neighbours.
func dropStraightVertices(vertices []r3.Vec, facets stepFacets) {
	type loopRef struct{ face, loop int }
	neighbours := make([][]int, len(vertices))
	through := make([][]loopRef, len(vertices))
	length := make(map[loopRef]int)
	link := func(u, v int) {
		if !slices.Contains(neighbours[u], v) {
			neighbours[u] = append(neighbours[u], v)
		}
	}
	for f, face := range facets.faces {
		for l, loop := range face.loops {
			ref := loopRef{f, l}
			length[ref] = len(loop)
			for k, u := range loop {
				v := loop[(k+1)%len(loop)]
				link(u, v)
				link(v, u)
				through[u] = append(through[u], ref)
			}
		}
	}
	changed := make(map[loopRef]bool)
	for v := range vertices {
		if len(neighbours[v]) != 2 {
			continue
		}
		a, b := neighbours[v][0], neighbours[v][1]
		if slices.Contains(neighbours[a], b) ||
			slices.ContainsFunc(through[v], func(r loopRef) bool { return length[r] <= 3 }) {
			continue
		}
		at := proof.DyVec(vertices[v])
		toA, toB := proof.DvSub(proof.DyVec(vertices[a]), at), proof.DvSub(proof.DyVec(vertices[b]), at)
		if !proof.DvIsZero(proof.DvCross(toA, toB)) || proof.DvDot(toA, toB).Sign() >= 0 {
			continue
		}
		facets.dropped[v] = true
		neighbours[a][slices.Index(neighbours[a], v)] = b
		neighbours[b][slices.Index(neighbours[b], v)] = a
		for _, r := range through[v] {
			length[r]--
			changed[r] = true
		}
	}
	for r := range changed {
		loops := facets.faces[r.face].loops
		loops[r.loop] = slices.DeleteFunc(loops[r.loop], func(v int) bool { return facets.dropped[v] })
	}
}
