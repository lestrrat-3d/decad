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

// DeepVertex is PlanarDeepVertex over the derived data r's classification of a and b already built.
func (r PlanarResult) DeepVertex(a, b *PlanarSolid, margin proof.Dyadic, poll func() error) (bool, error) {
	return deepVertexOf(r.preparedFor(a), r.preparedFor(b), margin, deepVertexScanFirst, poll)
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
	return deepVertexOf(preparePlanar(a), preparePlanar(b), margin, scanFirst, poll)
}

// deepVertexOf is planarDeepVertex over the derived data of the two solids.
func deepVertexOf(pa, pb *planarPrep, margin proof.Dyadic, scanFirst int, poll func() error) (bool, error) {
	marginSquared := proof.DyMul(margin, margin)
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
// relation scan of the pair (shallowTrial).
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
// most margin. The answer is fullShallowSearch's over those offsets, in which a
// trial that reaches ClassifyPlanar's work limit ends the search. margin must be nonnegative; poll is charged once per exact predicate
// group.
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
	pa, pb := result.preparedFor(a), result.preparedFor(b)
	directions := shallowDirections(pa, pb, result.Crossings)
	var offsets []proof.DyV3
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
		if admitted && !proof.DvIsZero(offset) && proof.DyCmp(proof.DvDot(offset, offset), marginSquared) <= 0 {
			offsets = append(offsets, offset)
		}
	}
	// The answer is the one whole classifications of the offsets give in order (fullShallowSearch), which stops with
	// false at the first that reaches the work limit and counts a positive gap only where it has a float root.
	// shallowTrial never clears an offset the whole classification does not, so its false stands. Its true stands only
	// where every offset up to the clearing one is proven to read the same both ways.
	rooted := rootableCoordinates(pa.s.Verts...) && rootableCoordinates(pb.s.Verts...)
	same := true
	for _, offset := range offsets {
		moved := translatedPlanar(a, offset)
		cleared, bounded, err := shallowTrial(preparePlanar(&moved), pb, result.Crossings, poll)
		if errors.Is(err, ErrWorkLimit) {
			return false, nil
		}
		if err != nil {
			return false, err
		}
		same = same && bounded && rooted && rootableCoordinates(offset)
		if cleared {
			if same {
				return true, nil
			}
			return fullShallowSearch(a, b, offsets, poll)
		}
	}
	return false, nil
}

// fullShallowSearch is PlanarShallowOverlap's search with each trial a whole ClassifyPlanar of the moved solid: every
// crossing recorded and every distance read. A trial that reaches the work limit ends it.
func fullShallowSearch(a, b *PlanarSolid, offsets []proof.DyV3, poll func() error) (bool, error) {
	for _, offset := range offsets {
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

// rootableCoordinates reports that every coordinate is a multiple of 2^-200 below 2^100 in magnitude. A positive
// squared distance between solids of such coordinates, one moved by an offset of such coordinates included, is a squared
// height over a squared normal, at least about 2^-1610 and at most 2^206, so fracSqrtReading has floats on both sides
// of its root.
func rootableCoordinates(points ...proof.DyV3) bool {
	for _, point := range points {
		for _, c := range point {
			if !c.IsZero() && (c.Exp() < -200 || c.Exp()+c.MantissaBitLen() > 100) {
				return false
			}
		}
	}
	return true
}

// shallowTrial reports whether ClassifyPlanar answers Separated or Touching for pa and pb, where pa is a translate of
// the solid whose crossings with pb are known. Each part gives ClassifyPlanar's answer to that question, apart from a
// positive gap with no float root (rootableCoordinates) and the work limit:
//
//   - An edge that still passes through the interior of a facet is a certified crossing, so the answer is Overlapping
//     and no scan runs. An overlap that a trial does not clear mostly keeps some of its crossings.
//   - Any one crossing proves Overlapping, so the scan stops at the first (stopAtCross).
//   - The distance scan reads only box pairs with no gap between them (a zero cap). A positive minimum needs no value,
//     and every zero-distance site lies in such a pair, so the contact sites and their local tests are the same.
//
// bounded reports that the whole ClassifyPlanar stays within the work limit too: a pair with a crossing ends after the
// crossing scan, and any other pair charges what this call charged plus at most the whole distance scan.
func shallowTrial(pa, pb *planarPrep, crossings []PlanarCrossing,
	poll func() error) (cleared, bounded bool, err error) {
	va, ea, ta := len(pa.s.Verts), len(pa.edges), len(pa.s.Tris)
	vb, eb, tb := len(pb.s.Verts), len(pb.edges), len(pb.s.Tris)
	crossingScan := ea*(1+tb) + eb*(1+ta) + ta*(1+tb)
	for _, crossing := range crossings {
		if err := poll(); err != nil {
			return false, false, err
		}
		edges, tris, edge, t := pa, pb, crossing.A, crossing.B.Facets[0]
		if crossing.B.Edge {
			edges, tris, edge, t = pb, pa, crossing.B, crossing.A.Facets[0]
		}
		if edge.Edge && edgePierces(tris, t, edges, edge.Ends) {
			return false, crossingScan <= stepLimit, nil
		}
	}
	steps := 0
	limited := func() error {
		if steps++; steps > stepLimit {
			return ErrWorkLimit
		}
		return poll()
	}
	zero := frac{num: proof.DyZero(), den: proof.DyInt(1)}
	k := &planarKernel{a: pa, b: pb, poll: limited, noSeed: true, relationOnly: true, stopAtCross: true,
		cap: zero, capUp: fracAbove(zero), capLo: fracBelow(zero), hasCap: true}
	trial, err := k.classify()
	if err != nil {
		return false, false, err
	}
	if len(trial.Crossings) > 0 {
		return false, crossingScan <= stepLimit, nil
	}
	distanceScan := va*(1+tb) + vb*(1+ta) + ea*(1+eb)
	return trial.Relation == pair.Separated || trial.Relation == pair.Touching, steps+distanceScan <= stepLimit, nil
}

// edgePierces is the crossing scan's transversal test of an edge and facet t, read exactly without float boxes.
func edgePierces(tris *planarPrep, t int, edges *planarPrep, edge [2]int) bool {
	tri := tris.s.Tris[t]
	p, q := edges.s.Verts[edge[0]], edges.s.Verts[edge[1]]
	at := tris.s.Verts[tri[0]]
	sp := proof.DvDot(tris.normal[t], proof.DvSub(p, at)).Sign()
	if sp == 0 || sp*proof.DvDot(tris.normal[t], proof.DvSub(q, at)).Sign() >= 0 {
		return false
	}
	d := proof.DvSub(q, p)
	sign := 0
	for i := range 3 {
		u, w := tris.s.Verts[tri[i]], tris.s.Verts[tri[(i+1)%3]]
		s := proof.DvDot(d, proof.DvCross(proof.DvSub(u, p), proof.DvSub(w, p))).Sign()
		if s == 0 || (sign != 0 && s != sign) {
			return false
		}
		sign = s
	}
	return true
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
// passed, and it reuses s's topology, normals and box corners when s carries them.
func translatedPlanar(s *PlanarSolid, offset proof.DyV3) PlanarSolid {
	moved := PlanarSolid{Verts: make([]proof.DyV3, len(s.Verts)), Tris: s.Tris, Faces: s.Faces}
	for i, v := range s.Verts {
		moved.Verts[i] = proof.DvAdd(v, offset)
	}
	if d := s.pose; d != nil && d.serves(s) {
		moved.pose = &planarPose{topo: d.topo, verts: moved.Verts, normal: d.normal,
			triLo: d.triLo, triHi: d.triHi, edgeLo: d.edgeLo, edgeHi: d.edgeHi}
	}
	return moved
}
