// Package retainedblend builds Fillet and Chamfer of an edge between two
// retained faces of a mesh Boolean result (agent-docs/modify-design.md Part E).
// It rewrites the held mesh near the edge so the new faces lie on exact
// surfaces computed from the two retained tags.
package retainedblend

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

const (
	ulp = 0x1p-52
	// parallelTol is the largest |axis × normal| for which the cylinder axis
	// and the plane normal count as one direction.
	parallelTol = 1e-9
)

// blendSpec is the size of one blend: a fillet's radius, or a chamfer's two
// setbacks, along the plane and along the wall.
type blendSpec struct {
	fillet bool
	r      float64
	dA, dB float64
	// asym is set for a two-distance chamfer: dA is then the positional
	// distance, and assign gives dA and dB their per-edge meaning.
	asym *asymSpec
	// tangent proves the C3 arc ends of a fillet (FilletTangent); nil reads none.
	tangent TangentEnds
}

// asymSpec is a two-distance chamfer's second distance and the reference face
// of each selected edge.
type asymSpec struct {
	refs  map[*topo.Edge]*topo.Face
	other float64
}

func (s blendSpec) planeSetback() float64 {
	if s.fillet {
		return s.r
	}
	return s.dA
}

func (s blendSpec) wallSetback() float64 {
	if s.fillet {
		return s.r
	}
	return s.dB
}

func (s blendSpec) otherSize() float64 {
	if s.asym == nil {
		return 0
	}
	return s.asym.other
}

// refTag is the retained tag of a reference face. Face indices change between
// the steps of a multi-edge blend, so each step finds its reference by the tag
// bit for bit; the two faces of an edge carry distinct tags
// (agent-docs/modify-design.md Part M §4.1).
type refTag struct {
	surface  surfacegeom.Surface
	reversed bool
}

func tagOf(f *topo.Face) refTag { return refTag{surface: f.Surface, reversed: f.Reversed} }

// is reports whether f carries the tag. Retained faces are planes, cylinders
// and spheres, whose values compare by field.
func (t refTag) is(f *topo.Face) bool { return f.Reversed == t.reversed && f.Surface == t.surface }

// assign returns the spec of one step: dA is the setback along f1 and dB the
// setback along f2, where ref is the tag of the edge's reference face. The
// faces are the two the class reader names, plane then wall for R2-R4.
func (s blendSpec) assign(ref refTag, f1, f2 *topo.Face) (blendSpec, error) {
	if s.asym == nil {
		return s, nil
	}
	d, other := s.dA, s.asym.other
	switch {
	case ref.is(f1):
		s.dA, s.dB = d, other
	case ref.is(f2):
		s.dA, s.dB = other, d
	default:
		return s, fmt.Errorf("%w: the reference face is not a face of the selected edge", decaderr.ErrUnsupported)
	}
	return s, nil
}

// rim is a closed circular edge between a retained plane and a coaxial
// retained cylinder, read from the two tags (§4.2). sphereRim embeds it for a
// plane-sphere rim (§4.5): the frame, kappa, side and convexity read the same,
// and radius is the rim's, not the sphere's.
type rim struct {
	center, n, u, w r3.Vec
	radius          float64
	// kappa is +1 when the plane face lies outside the rim (ρ > radius) and
	// -1 when it lies inside.
	kappa float64
	// side is +1 when the wall extends toward the plane's outward normal and
	// -1 when it extends into the material.
	side       float64
	convex     bool
	matOutside bool
	// twoSided is set when the whole wall face lies on both sides of the rim's
	// plane and side was read from the wall facets along the rim alone
	// (readSide). Only a route that cuts the wall by a local band accepts it.
	twoSided  bool
	planeFace *topo.Face
	wallFace  *topo.Face
	scale     float64
	// charge is the plane and wall displacement the rim's and end planes add to slack.
	charge float64
	// wallDelta is the wall tag's stated displacement, charged by cylCharge and
	// by rimAreaCharge.
	wallDelta float64
}

// slack is the arithmetic allowance for a value computed from the tags.
func (r rim) slack() float64 { return chargedSlack(r.scale, r.charge) }

// looksLikeRim reports whether edge is a candidate for this route: a closed
// retained Circle3 between exactly one retained Plane and one retained
// Cylinder, neither with a stated tag departure. It reads no mesh and refuses
// nothing.
func looksLikeRim(edge *topo.Edge) bool {
	if edge == nil || edge.Start == nil || edge.Start != edge.End {
		return false
	}
	_, ok := edge.Curve.(surfacegeom.Circle3)
	return ok && planeAndWall(edge)
}

// looksLikeArc reports whether edge is a candidate for the open-arc route: a
// retained Arc3 between exactly one retained Plane and one retained Cylinder,
// with two distinct ends.
func looksLikeArc(edge *topo.Edge) bool {
	if edge == nil || edge.Start == nil || edge.End == nil || edge.Start == edge.End {
		return false
	}
	_, ok := edge.Curve.(surfacegeom.Arc3)
	return ok && planeAndWall(edge)
}

// planeAndWall reports whether edge is a retained curve between exactly one
// retained Plane and one retained Cylinder, neither with a stated tag
// departure. The wall may state a displacement (wallRecord), which the rim route
// charges; a plane's displacement is read by the plane rule (tagIsRecord).
func planeAndWall(edge *topo.Edge) bool {
	if !edge.RetainedCurve || len(edge.Faces) != 2 {
		return false
	}
	planes, cylinders := 0, 0
	for _, f := range edge.Faces {
		if f == nil || !f.RetainedTag || f.TagDeparture != 0 {
			return false
		}
		switch f.Surface.(type) {
		case surfacegeom.Plane:
			if !tagIsRecord(f) {
				return false
			}
			planes++
		case surfacegeom.Cylinder:
			if !wallRecord(f) {
				return false
			}
			cylinders++
		default:
			if !tagIsRecord(f) {
				return false
			}
		}
	}
	return planes == 1 && cylinders == 1
}

// circleOf is the centre and radius of a circle or an arc curve.
func circleOf(curve surfacegeom.Curve) (r3.Vec, units.Value, bool) {
	switch c := curve.(type) {
	case surfacegeom.Circle3:
		return c.Center, c.Radius, true
	case surfacegeom.Arc3:
		return c.Center, c.Radius, true
	}
	return r3.Vec{}, units.Value{}, false
}

// readRim reads the rim of edge from its two tags and the held wall. It
// refuses (SR1, SR6) an edge whose tags and held mesh do not describe one rim.
func readRim(edge *topo.Edge, fp facetedrecord.Payload, faceIndex map[*topo.Face]int) (rim, error) {
	return readRimSide(edge, fp, faceIndex, false)
}

// readRimSide is readRim, which reads a wall that lies on both sides of the
// plane by its facets along the rim when local is set (readSide).
func readRimSide(edge *topo.Edge, fp facetedrecord.Payload, faceIndex map[*topo.Face]int, local bool) (rim, error) {
	var r rim
	for _, f := range edge.Faces {
		if _, ok := f.Surface.(surfacegeom.Plane); ok {
			r.planeFace = f
		} else {
			r.wallFace = f
		}
	}
	plane, planeOK := r.planeFace.Surface.(surfacegeom.Plane)
	cyl, cylOK := r.wallFace.Surface.(surfacegeom.Cylinder)
	circleCentre, circleRadiusValue, circleOK := circleOf(edge.Curve)
	if !planeOK || !cylOK || !circleOK {
		return rim{}, fmt.Errorf("%w: the rim's faces or curve changed kind", decaderr.ErrUnsupported)
	}
	radius, err := cyl.Radius.In(units.Millimeter)
	if err != nil || !(radius > 0) || math.IsInf(radius, 0) {
		return rim{}, fmt.Errorf("%w: the rim's cylinder has no finite radius", decaderr.ErrUnsupported)
	}
	n, ok := plane.Frame.N().Normalize()
	if !ok {
		return rim{}, fmt.Errorf("%w: the rim's plane has no normal", decaderr.ErrUnsupported)
	}
	if r.planeFace.Reversed {
		n = n.Scale(-1)
	}
	axis, ok := cyl.Axis.Normalize()
	if !ok || axis.Cross(n).Len() > parallelTol {
		return rim{}, fmt.Errorf("%w: the rim's cylinder axis is not normal to its plane", decaderr.ErrUnsupported)
	}
	r.scale = 1
	for _, v := range fp.Verts {
		r.scale = max(r.scale, math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
	}
	o := plane.Frame.Origin()
	center := cyl.Origin.Add(axis.Scale(n.Dot(o.Sub(cyl.Origin)) / n.Dot(axis)))
	circleRadius, err := circleRadiusValue.In(units.Millimeter)
	if err != nil {
		return rim{}, fmt.Errorf("%w: the rim's circle has no radius", decaderr.ErrUnsupported)
	}
	r.center, r.n, r.radius = center, n, radius
	planeDelta, deltaOK := faceDelta(r.planeFace)
	if !deltaOK {
		return rim{}, fmt.Errorf("%w: the rim's plane states no usable displacement", decaderr.ErrUnsupported)
	}
	r.charge = proofbound.ProductUpper(planeAmp, planeDelta)
	wallDelta, wallOK := faceDelta(r.wallFace)
	if !wallOK {
		return rim{}, fmt.Errorf("%w: the rim's wall states no usable displacement", decaderr.ErrUnsupported)
	}
	r.wallDelta = wallDelta
	if wallDelta != 0 {
		r.charge = proofbound.AbsSumUpper(r.charge, cylCharge(wallDelta))
	}
	slack := r.slack()
	if center.Sub(circleCentre).Len() > slack || math.Abs(circleRadius-radius) > slack {
		return rim{}, fmt.Errorf("%w: the rim's circle is not the meeting of its two tags", decaderr.ErrUnsupported)
	}
	r.u, ok = perpendicular(n)
	if !ok {
		return rim{}, fmt.Errorf("%w: the rim's plane has no frame", decaderr.ErrUnsupported)
	}
	r.w = n.Cross(r.u)
	r.matOutside = r.wallFace.Reversed
	if err := r.readSide(edge, fp, faceIndex[r.wallFace], local); err != nil {
		return rim{}, err
	}
	return r, nil
}

// readSide sets the side the wall face extends to from the held mesh, and
// with it the rim's convexity and the side of the rim the plane face lies on.
// The wall extends away from the plane's outward normal into the material (a
// hole, a shaft end, a ball's cap) or toward it (a boss, a pocket floor). It
// refuses a wall on both sides, unless local is set and the wall's facets along
// the rim decide the side (localSide), and a convexity the edge's flag
// contradicts.
func (r *rim) readSide(edge *topo.Edge, fp facetedrecord.Payload, wall int, local bool) error {
	below, above := faceSideCounts(fp, wall, r.height, r.slack())
	switch {
	case below > 0 && above == 0:
		r.side = -1
	case above > 0 && below == 0:
		r.side = 1
	case below > 0 && above > 0 && local:
		side, err := r.localSide(fp, wall)
		if err != nil {
			return err
		}
		r.side, r.twoSided = side, true
	default:
		return fmt.Errorf("%w: the rim's wall does not lie on one side of its plane", decaderr.ErrUnsupported)
	}
	r.convex = r.side < 0
	if edge.Convex != r.convex {
		return fmt.Errorf("%w: the rim's convexity disagrees with its two tags", decaderr.ErrUnsupported)
	}
	// The plane face lies outside the rim when the solid near the rim is the
	// intersection of the two material sides (a convex rim) and the wall's
	// material lies outside it, or their union (a concave rim) and the wall's
	// material lies inside it.
	r.kappa = -1
	if r.convex == r.matOutside {
		r.kappa = 1
	}
	return nil
}

// faceSideCounts counts the corners of face's facets that lie below and above the plane height measures, a corner
// within its bound and slack of the plane counting for neither.
func faceSideCounts(fp facetedrecord.Payload, face int, height func(r3.Vec) float64, slack float64) (int, int) {
	below, above := 0, 0
	for i, tri := range fp.Tris {
		if fp.FaceOf[i] != face {
			continue
		}
		for _, vi := range tri {
			z := height(fp.Verts[vi])
			switch {
			case z < -slack-fp.VertexBound[vi]:
				below++
			case z > slack+fp.VertexBound[vi]:
				above++
			}
		}
	}
	return below, above
}

// localSide reads the side of the rim's plane the wall extends to, for a wall
// that lies on both sides of it, from the wall's own facets along the rim: the
// facets that hold a boundary edge of the wall face with both ends on the rim
// circle. The rim is a boundary edge of the wall between the wall and the
// plane, and a solid's wall cannot lie on both sides of the plane along such an
// edge, so the true wall piece of a facet on it lies on the wall's side near the
// rim. The facet's third vertex lies on that side when its height exceeds its
// bound plus the slack. A vertex that close to the plane decides nothing. At
// least one facet must decide and every deciding one must agree; any other
// outcome refuses with the whole-face text. The convexity check that follows
// stays the falsifier.
func (r *rim) localSide(fp facetedrecord.Payload, wall int) (float64, error) {
	refuse := fmt.Errorf("%w: the rim's wall does not lie on one side of its plane", decaderr.ErrUnsupported)
	slack := r.slack()
	uses := map[[2]int]int{}
	var facets []int
	for i, tri := range fp.Tris {
		if fp.FaceOf[i] != wall {
			continue
		}
		facets = append(facets, i)
		for k := range 3 {
			a, b := tri[k], tri[(k+1)%3]
			uses[[2]int{min(a, b), max(a, b)}]++
		}
	}
	onRim := func(v int) bool { return r.onRim(fp.Verts[v], fp.VertexBound[v]) }
	below, above := 0, 0
	for _, i := range facets {
		tri := fp.Tris[i]
		for k := range 3 {
			a, b, c := tri[k], tri[(k+1)%3], tri[(k+2)%3]
			if uses[[2]int{min(a, b), max(a, b)}] != 1 || !onRim(a) || !onRim(b) {
				continue
			}
			switch z := r.height(fp.Verts[c]); {
			case z < -slack-fp.VertexBound[c]:
				below++
			case z > slack+fp.VertexBound[c]:
				above++
			}
		}
	}
	switch {
	case below > 0 && above == 0:
		return -1, nil
	case above > 0 && below == 0:
		return 1, nil
	}
	return 0, refuse
}

// perpendicular is a unit vector perpendicular to n, which must be a unit
// vector: it picks the axis from n's X component, so a shorter n can pick an
// axis parallel to it, and then the vector is zero and the result false.
func perpendicular(n r3.Vec) (r3.Vec, bool) {
	pick := r3.NewVec(1, 0, 0)
	if math.Abs(n.X) > 0.9 {
		pick = r3.NewVec(0, 1, 0)
	}
	return n.Cross(pick).Normalize()
}

// height is the signed distance of p from the rim's plane, along the plane's
// outward normal.
func (r rim) height(p r3.Vec) float64 { return r.n.Dot(p.Sub(r.center)) }

// radial is the distance of p from the rim's axis.
func (r rim) radial(p r3.Vec) float64 {
	q := p.Sub(r.center)
	return q.Sub(r.n.Scale(q.Dot(r.n))).Len()
}

// angle is the counter-clockwise angle of p about the axis, from r.u.
func (r rim) angle(p r3.Vec) float64 {
	q := p.Sub(r.center)
	return math.Atan2(q.Dot(r.w), q.Dot(r.u))
}

// at is the point at radial distance rho, angle phi and height z.
func (r rim) at(rho, phi, z float64) r3.Vec {
	return r.center.Add(r.u.Scale(rho * math.Cos(phi))).Add(r.w.Scale(rho * math.Sin(phi))).Add(r.n.Scale(z))
}

// onRim reports whether the held vertex v lies within its bound of the rim
// circle (the falsifier of retention §10.1 E6).
func (r rim) onRim(v r3.Vec, bound float64) bool {
	return math.Hypot(r.radial(v)-r.radius, r.height(v)) <= bound+r.slack()
}

// checkSize refuses a blend that has no regular surface (SR3).
func (r rim) checkSize(s blendSpec) error {
	ta, tb := s.planeSetback(), s.wallSetback()
	if !(ta > 0) || !(tb > 0) || math.IsInf(ta, 0) || math.IsInf(tb, 0) {
		return fmt.Errorf("%w: a blend needs a positive finite size", decaderr.ErrDegenerate)
	}
	if r.kappa < 0 && !(r.radius-ta > r.slack()) {
		return fmt.Errorf("%w: the blend reaches the rim's axis: setback %g mm against radius %g mm",
			decaderr.ErrDegenerate, ta, r.radius)
	}
	return nil
}

// rimKey identifies a rim across rewrites of the mesh: its centre, axis and
// radius.
type rimKey struct {
	center, n r3.Vec
	radius    float64
}

func (r rim) key() rimKey { return rimKey{r.center, r.n, r.radius} }

// findRim returns the retained-circle edge of body that satisfies ok and whose
// circle is key's, and false when there is none or more than one.
func findRim(body *topo.Body, key rimKey, slack float64, ok func(*topo.Edge) bool) (*topo.Edge, bool) {
	var found *topo.Edge
	for _, e := range topobuild.Edges(body) {
		c, isCircle := e.Curve.(surfacegeom.Circle3)
		if !isCircle || !ok(e) {
			continue
		}
		radius, err := c.Radius.In(units.Millimeter)
		if err != nil || math.Abs(radius-key.radius) > slack || c.Center.Sub(key.center).Len() > slack {
			continue
		}
		if found != nil {
			return nil, false
		}
		found = e
	}
	return found, found != nil
}

// faceIndexOf maps each face of body to its index in topobuild.Faces order,
// which facetedrecord.Payload.FaceOf uses.
func faceIndexOf(body *topo.Body) map[*topo.Face]int {
	out := map[*topo.Face]int{}
	for i, f := range topobuild.Faces(body) {
		out[f] = i
	}
	return out
}

// checkFinite refuses non-finite parameters.
func checkFinite(vals ...float64) error {
	if slices.ContainsFunc(vals, proofbound.IsNonFinite) {
		return fmt.Errorf("%w: a blend parameter is not finite", decaderr.ErrDegenerate)
	}
	return nil
}

// findLine returns the retained straight edge of body whose corners are key's,
// and false when there is none or more than one.
func findLine(body *topo.Body, key lineKey, slack float64) (*topo.Edge, bool) {
	return findEdge(body, key, slack, looksLikeLine)
}

// findEdge returns the edge of body that satisfies ok and whose corners are
// key's, and false when there is none or more than one.
func findEdge(body *topo.Body, key lineKey, slack float64, ok func(*topo.Edge) bool) (*topo.Edge, bool) {
	var found *topo.Edge
	for _, e := range topobuild.Edges(body) {
		if !ok(e) {
			continue
		}
		p, q := e.Start.Position, e.End.Position
		near := func(a, b r3.Vec) bool { return a.Sub(b).Len() <= slack+e.Start.Bound.Base() }
		forward := near(p, key.p0) && near(q, key.p1)
		backward := near(p, key.p1) && near(q, key.p0)
		if !forward && !backward {
			continue
		}
		if found != nil {
			return nil, false
		}
		found = e
	}
	return found, found != nil
}

// rimDepth is the signed distance past the setback plane, at height t, of a held vertex of the rim (rimVertices),
// whose true height is zero. h is its held height on the wall's side. The cut of a held edge lies on the setback plane
// when each end is read at its own height, so a rim vertex below the setback is read there. A height within slack of the
// rim's plane is the plane's. At or past the setback the vertex has moved by more than the blend's size and its held
// height would keep it; the rim's own height then cuts the held edge at the fraction where the setback plane cuts the
// true edge, so the cut lies within the facet's bound of the true cut.
func rimDepth(h, t, slack float64) float64 {
	if math.Abs(h) <= slack || h >= t {
		return -t
	}
	return h - t
}

// rimVertices are the vertices a face shares with the face across the rim, whose index is across. A held vertex is a
// rim vertex when it is one of them and its bound reaches the rim; a vertex that is only near the rim keeps its own
// height, however large its bound.
func (w *work) rimVertices(across int) map[int]bool {
	out := map[int]bool{}
	for _, f := range facetsOfFace(w.fp.FaceOf, across) {
		for _, v := range w.fp.Tris[f] {
			out[v] = true
		}
	}
	return out
}
