package planar

import (
	"cmp"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/pair"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// PlanarDeepVertex reports whether a vertex of either audited solid lies
// strictly inside the other solid, farther than margin from its boundary.
// Such a vertex proves the interiors overlap after moving each solid by any
// map that displaces its points by at most mA and mB with mA + mB <= margin:
// the ball of radius margin around the vertex lies in the other solid, so its
// moved image still holds the moved vertex in that solid's interior, and every
// neighbourhood of a boundary vertex meets its own solid's interior. The
// rotating sweep (agent-docs/multibody-dynamics-design.md §10.1) uses it to carry a
// float-pose overlap to the ideal path. margin must be nonnegative; poll is
// charged once per exact predicate group.
func PlanarDeepVertex(a, b *PlanarSolid, margin proof.Dyadic, poll func() error) (bool, error) {
	return planarDeepVertex(a, b, margin, deepVertexScanFirst, poll)
}

// deepVertexScanFirst is how many vertices of each side PlanarDeepVertex reads
// by a scan over every triangle before it reads the rest through box trees.
// The trees cost about as much to build as that many scans, so a call that
// stops early, at a deep vertex, pays no more than before for them.
const deepVertexScanFirst = 32

// planarDeepVertex is PlanarDeepVertex with the number of vertices per side
// read by the plain scan (deepInsideScan) given as scanFirst; the rest are read
// through box trees (deepInside). Both give the same answer.
func planarDeepVertex(a, b *PlanarSolid, margin proof.Dyadic, scanFirst int, poll func() error) (bool, error) {
	marginSquared := proof.DyMul(margin, margin)
	pa, pb := preparePlanar(a), preparePlanar(b)
	// The float boxes turn on deepInside's gap pre-test, box trees and indexed
	// casts, and the scan's pre-tests (planar_prune.go); none changes an answer.
	pa.floatBoxes()
	pb.floatBoxes()
	_, marginUp := proof.FloatBounds(marginSquared)
	marginRadius := margin
	if marginRadius.Sign() < 0 {
		marginRadius = proof.DyAbs(marginRadius)
	}
	_, marginRadiusUp := proof.FloatBounds(marginRadius)
	k := &planarKernel{a: pa, b: pb, poll: poll}
	if apart, err := k.supportsApart(pa, pb, marginRadius); err != nil || apart {
		return false, err
	}
	for _, side := range [][2]*planarPrep{{pa, pb}, {pb, pa}} {
		from, to := side[0], side[1]
		for v, point := range from.s.Verts {
			read := k.deepInside
			if v < scanFirst {
				read = k.deepInsideScan
			}
			deep, err := read(point, from.vertBox[v], to, marginSquared, marginUp, marginRadiusUp)
			if err != nil || deep {
				return deep, err
			}
		}
	}
	return false, nil
}

// deepInside reports whether p lies strictly inside solid with every
// boundary triangle farther than sqrt(marginSquared) away. pb is p's outward
// float box; marginUp bounds marginSquared above, and marginRadiusUp bounds
// the nonnegative distance margin above.
//
// A point whose box misses the solid's box lies outside it and is not deep.
// Otherwise the box tree hands over, in index order, the triangles the gap
// pre-test keeps, and the cast reads only the triangles its axis pre-test
// keeps (castIndexed): the triangles tested exactly are those deepInsideScan
// tests, in the same order, so the answer is its answer. It polls once for the
// box test, once per query and once per triangle kept. Without the solid's
// float boxes it is deepInsideScan.
func (k *planarKernel) deepInside(
	p proof.DyV3, pb floatBox, solid *planarPrep, marginSquared proof.Dyadic, marginUp, marginRadiusUp float64,
) (bool, error) {
	if solid.triBox == nil {
		return k.deepInsideScan(p, pb, solid, marginSquared, marginUp, marginRadiusUp)
	}
	if err := k.poll(); err != nil {
		return false, err
	}
	tree := solid.boxTree()
	if len(tree.nodes) == 0 || floatApart(pb, tree.nodes[0].box) {
		return false, nil
	}
	expanded := expandFloatBox(pb, marginRadiusUp)
	k.near = tree.queryWithin(pb, marginUp, k.near)
	for _, t := range k.near {
		if err := k.poll(); err != nil {
			return false, err
		}
		if withinMargin(p, solid, t, expanded, marginSquared) {
			return false, nil
		}
	}
	result, err := k.castIndexed(p, solid)
	return result == castInside, err
}

// deepInsideScan is deepInside over every triangle, then a cast over every
// triangle. With the solid's float boxes, a triangle the gap pre-test puts
// past the margin is skipped after its poll, and the cast runs its axis
// pre-test.
func (k *planarKernel) deepInsideScan(
	p proof.DyV3, pb floatBox, solid *planarPrep, marginSquared proof.Dyadic, marginUp, marginRadiusUp float64,
) (bool, error) {
	boxed := solid.triBox != nil
	var expanded floatBox
	if boxed {
		expanded = expandFloatBox(pb, marginRadiusUp)
	}
	for t := range solid.s.Tris {
		if err := k.poll(); err != nil {
			return false, err
		}
		if boxed && gapSquaredBelowLimit(pb, solid.triBox[t], marginUp) > marginUp {
			continue
		}
		if withinMargin(p, solid, t, expanded, marginSquared) {
			return false, nil
		}
	}
	result, err := k.cast(p, solid)
	return result == castInside, err
}

// withinMargin reports whether triangle t lies within the margin of p, which
// then is not deep. expanded is p's float box grown by the margin when the
// solid carries float boxes; separation from it proves the exact triangle
// farther than the margin on one axis.
func withinMargin(p proof.DyV3, solid *planarPrep, t int, expanded floatBox, marginSquared proof.Dyadic) bool {
	if solid.triBox != nil && floatApart(expanded, solid.triBox[t]) {
		return false
	}
	lo, hi := solid.triangleBounds(t)
	if proof.DyCmp(boxGapSquared(p, p, lo, hi), marginSquared) > 0 {
		return false
	}
	d := pointTriangle(solid, t, p)
	return proof.DyCmp(d.num, proof.DyMul(marginSquared, d.den)) <= 0
}

// expandFloatBox outward-expands b by radius on each axis. radius must be a
// nonnegative float upper bound on the exact distance margin.
func expandFloatBox(b floatBox, radius float64) floatBox {
	var out floatBox
	for axis := range 3 {
		out.lo[axis] = subDown(b.lo[axis], radius)
		out.hi[axis] = addUp(b.hi[axis], radius)
	}
	return out
}

// pointTriangle is the exact squared distance from x to the closed triangle
// t: the plane distance when x projects inside it, else the nearest edge.
func pointTriangle(solid *planarPrep, t int, x proof.DyV3) frac {
	tri := solid.s.Tris[t]
	normal := solid.normal[t]
	inside := true
	for i := range 3 {
		if edgeSide(normal, solid.s.Verts[tri[i]], solid.s.Verts[tri[(i+1)%3]], dyPoint(x)) < 0 {
			inside = false
			break
		}
	}
	if inside {
		height := proof.DvDot(normal, proof.DvSub(x, solid.s.Verts[tri[0]]))
		return frac{num: proof.DyMul(height, height), den: proof.DvDot(normal, normal)}
	}
	best := pointSegment(x, solid.s.Verts[tri[0]], solid.s.Verts[tri[1]])
	for i := 1; i < 3; i++ {
		if d := pointSegment(x, solid.s.Verts[tri[i]], solid.s.Verts[tri[(i+1)%3]]); fracCmp(d, best) < 0 {
			best = d
		}
	}
	return best
}

// shallowTrials bounds the translations PlanarShallowOverlap tries, each a
// full ClassifyPlanar of the pair.
const shallowTrials = 3

// PlanarShallowOverlap reports whether a translation of a, no longer than
// margin, leaves the two audited solids touching or separated, when result is
// their Overlapping relation. Such a translation v bounds the overlap's depth:
// a point x inside both interiors has x + v outside b's interior, since a + v
// and b share no interior point, so the segment from x to x + v leaves b and
// x lies within |v| of b's boundary; and x − v lies outside a's interior for
// the same reason, so x lies within |v| of a's boundary too. A false result
// proves nothing.
//
// The tried directions are the outward normals of the crossing facets, b's
// as they are and a's reversed, most frequent first: the ways a backs out of
// the facets the overlap crosses. Floats only pick a direction; the offset is
// the exact lift of its float components, admitted when its exact length is at
// most margin. A trial that reaches ClassifyPlanar's work limit ends the
// search. margin must be nonnegative; poll is charged as ClassifyPlanar
// charges it.
func PlanarShallowOverlap(a, b *PlanarSolid, result PlanarResult, margin proof.Dyadic,
	poll func() error) (bool, error) {
	if result.Relation != pair.Overlapping || margin.Sign() <= 0 {
		return false, nil
	}
	length, _ := proof.FloatBounds(margin)
	// The float scale stays below margin by far more than the rounding of a
	// unit direction and its product with length.
	length *= 1 - 0x1p-20
	marginSquared := proof.DyMul(margin, margin)
	directions := shallowDirections(result.preparedFor(a), result.preparedFor(b), result.Crossings)
	for _, direction := range directions[:min(len(directions), shallowTrials)] {
		var offset proof.DyV3
		admitted := true
		for axis := range 3 {
			component, ok := proof.DyOf(direction[axis] * length)
			if !ok {
				admitted = false
				break
			}
			offset[axis] = component
		}
		if !admitted || proof.DvIsZero(offset) || proof.DyCmp(proof.DvDot(offset, offset), marginSquared) > 0 {
			continue
		}
		moved := translatedPlanar(a, offset)
		trial, err := classifyPlanar(&moved, b, PlanarHint{}, true, poll)
		if errors.Is(err, ErrWorkLimit) {
			return false, nil
		}
		if err != nil {
			return false, err
		}
		if trial.Relation == pair.Separated || trial.Relation == pair.Touching {
			return true, nil
		}
	}
	return false, nil
}

// shallowDirections returns the float unit directions that back a out of the
// crossing facets, most frequent first and in first-seen order on a tie: each
// facet of b a crossing names gives its outward normal, and each facet of a
// gives its inward one. Directions within float rounding of one another count
// as one.
func shallowDirections(pa, pb *planarPrep, crossings []PlanarCrossing) [][3]float64 {
	type tally struct {
		direction [3]float64
		count     int
		first     int
	}
	seen := make(map[[3]int64]*tally)
	var order []*tally
	add := func(normal proof.DyV3, sign float64) {
		var direction [3]float64
		for axis := range 3 {
			c := normal[axis]
			f, _ := c.Float64()
			direction[axis] = sign * f
		}
		norm := math.Hypot(math.Hypot(direction[0], direction[1]), direction[2])
		if norm == 0 || math.IsInf(norm, 0) || math.IsNaN(norm) {
			return
		}
		var key [3]int64
		for axis := range 3 {
			direction[axis] /= norm
			key[axis] = int64(math.Round(direction[axis] * 0x1p30))
		}
		if entry, ok := seen[key]; ok {
			entry.count++
			return
		}
		entry := &tally{direction: direction, count: 1, first: len(order)}
		seen[key] = entry
		order = append(order, entry)
	}
	for _, crossing := range crossings {
		for _, side := range [2]struct {
			part CrossingPart
			prep *planarPrep
			sign float64
		}{{crossing.A, pa, -1}, {crossing.B, pb, 1}} {
			add(side.prep.normal[side.part.Facets[0]], side.sign)
			if side.part.Facets[1] != side.part.Facets[0] {
				add(side.prep.normal[side.part.Facets[1]], side.sign)
			}
		}
	}
	slices.SortStableFunc(order, func(x, y *tally) int {
		if c := cmp.Compare(y.count, x.count); c != 0 {
			return c
		}
		return cmp.Compare(x.first, y.first)
	})
	out := make([][3]float64, len(order))
	for i, entry := range order {
		out[i] = entry.direction
	}
	return out
}

// translatedPlanar returns s moved by offset. A translation keeps every
// triangle normal and the signed volume, so the moved solid passes the audit s
// passed, and it reuses s's topology and normals when s carries them.
func translatedPlanar(s *PlanarSolid, offset proof.DyV3) PlanarSolid {
	moved := PlanarSolid{Verts: make([]proof.DyV3, len(s.Verts)), Tris: s.Tris, Faces: s.Faces}
	for i, v := range s.Verts {
		moved.Verts[i] = proof.DvAdd(v, offset)
	}
	if d := s.pose; d != nil && d.serves(s) {
		moved.pose = newPlanarPose(&moved, d.topo, d.normal)
	}
	return moved
}
