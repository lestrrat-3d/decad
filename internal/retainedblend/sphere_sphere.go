package retainedblend

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// sphereSphereRim is a closed circular edge between two retained spheres that cross (agent-docs/modify-design.md
// Part E §4.5b, R6b). The embedded rim is the frame of the circle where the spheres cross: centre, n the unit axis from
// the first sphere's centre to the second's, u and w, radius the circle's ρ0, and convex. Its scale is the held mesh's
// coordinate scale widened by Rmax/ρ0 (retention §10.1 E14), the amplification of the rounding of the circle's
// centre. Its side, kappa, matOutside, charge and wallDelta stay zero: each sphere's own side, material side and tag
// are the arrays below, and a sphere tag states no displacement.
type sphereSphereRim struct {
	rim
	face   [2]*topo.Face // face[k] lies on sphere k
	centre [2]r3.Vec
	radius [2]float64 // the spheres' radii; the rim's own is rim.radius
	// matOutside[k] is face[k]'s Reversed flag: its material lies outside sphere k.
	matOutside [2]bool
	// side[k] is the side of the radical plane, along n, that face[k] lies on.
	side [2]float64
	// published is the key of the edge's own Circle3, which findRim matches after an earlier blend rebuilt the body.
	published rimKey
}

// key identifies the rim across rewrites of the mesh by the circle the edge publishes, not by the frame read from
// the tags: the two agree to rounding, and a rebuilt body publishes the same circle bit for bit.
func (s sphereSphereRim) key() rimKey { return s.published }

// looksLikeSphereSphereRim reports whether edge is a candidate for the sphere-sphere rim route: a closed retained
// Circle3 between exactly two distinct retained Spheres, each read as its record, neither with a stated tag
// departure. It reads no mesh and refuses nothing.
func looksLikeSphereSphereRim(edge *topo.Edge) bool {
	if edge == nil || edge.Start == nil || edge.Start != edge.End || !edge.RetainedCurve || len(edge.Faces) != 2 ||
		edge.Faces[0] == edge.Faces[1] {
		return false
	}
	if _, ok := edge.Curve.(surfacegeom.Circle3); !ok {
		return false
	}
	for _, f := range edge.Faces {
		if f == nil || !f.RetainedTag || f.TagDeparture != 0 {
			return false
		}
		sph, ok := f.Surface.(surfacegeom.Sphere)
		if !ok || sphereIsRecord(f, sph) != nil {
			return false
		}
	}
	return true
}

// readSphereSphereRim reads the rim of edge from its two tags and the held mesh. It refuses (SR1, SR5) a sphere with
// no finite radius, two spheres that cross at a grazing angle, a published circle that is not the meeting of the two
// tags, a face that does not lie on one side of the rim's radical plane, and a convexity the edge's flag contradicts.
func readSphereSphereRim(edge *topo.Edge, fp facetedrecord.Payload,
	faceIndex map[*topo.Face]int) (sphereSphereRim, error) {
	var s sphereSphereRim
	circleCentre, circleRadiusValue, circleOK := circleOf(edge.Curve)
	if !circleOK {
		return sphereSphereRim{}, fmt.Errorf("%w: the rim's curve changed kind", decaderr.ErrUnsupported)
	}
	for k, f := range edge.Faces {
		sph, ok := f.Surface.(surfacegeom.Sphere)
		if !ok {
			return sphereSphereRim{}, fmt.Errorf("%w: the rim's faces changed kind", decaderr.ErrUnsupported)
		}
		radius, err := sph.Radius.In(units.Millimeter)
		// units.Value.In returns ErrNotFinite for an infinite or NaN magnitude, so err != nil already refuses an
		// infinite radius and the math.IsInf leg is unreachable. It stays as a guard in case In stops checking, and
		// no test can exercise it for that reason.
		if err != nil || !(radius > 0) || math.IsInf(radius, 0) {
			return sphereSphereRim{}, fmt.Errorf("%w: the rim's sphere has no finite radius", decaderr.ErrUnsupported)
		}
		s.face[k], s.centre[k], s.radius[k], s.matOutside[k] = f, sph.Center, radius, f.Reversed
	}
	centre, axis, rho0, sine, ok := facetedrecord.SphereSphereCircle(s.centre[0], s.radius[0], s.centre[1], s.radius[1])
	if !ok || !(sine >= minSine) {
		return sphereSphereRim{}, fmt.Errorf("%w: the two spheres meet at a grazing angle", decaderr.ErrUnsupported)
	}
	s.center, s.n, s.rim.radius = centre, axis, rho0
	if s.u, ok = perpendicular(axis); !ok {
		return sphereSphereRim{}, fmt.Errorf("%w: the rim's axis has no frame", decaderr.ErrUnsupported)
	}
	s.w = axis.Cross(s.u)
	s.scale = 1
	for _, v := range fp.Verts {
		s.scale = max(s.scale, math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
	}
	s.scale *= 1 + max(s.radius[0], s.radius[1])/rho0
	circleRadius, err := circleRadiusValue.In(units.Millimeter)
	if err != nil {
		return sphereSphereRim{}, fmt.Errorf("%w: the rim's circle has no radius", decaderr.ErrUnsupported)
	}
	slack := s.slack()
	if centre.Sub(circleCentre).Len() > slack || math.Abs(circleRadius-rho0) > slack {
		return sphereSphereRim{}, fmt.Errorf("%w: the rim's circle is not the meeting of its two tags",
			decaderr.ErrUnsupported)
	}
	s.published = rimKey{center: circleCentre, n: axis, radius: circleRadius}
	for k := range 2 {
		below, above := faceSideCounts(fp, faceIndex[s.face[k]], s.height, slack)
		switch {
		case below > 0 && above == 0:
			s.side[k] = -1
		case above > 0 && below == 0:
			s.side[k] = 1
		default:
			return sphereSphereRim{}, fmt.Errorf("%w: the rim's sphere face does not lie on one side of the rim's plane",
				decaderr.ErrUnsupported)
		}
	}
	// The two faces meet convexly when the second's tangent into its face points against the first's outward normal.
	_, u, w := s.meridianFrame()
	outward := u[0]
	if s.matOutside[0] {
		outward = outward.Scale(-1)
	}
	s.convex = outward.Dot(w[1]) < 0
	if edge.Convex != s.convex {
		return sphereSphereRim{}, fmt.Errorf("%w: the rim's convexity disagrees with its two tags", decaderr.ErrUnsupported)
	}
	return s, nil
}

// meridianFrame is the rim's point K at azimuth 0, the unit radial direction u[k] from each sphere's centre to K, and
// the unit tangent w[k] of sphere k's meridian circle at K that points into face k, all in the meridian plane (u, n).
func (s sphereSphereRim) meridianFrame() (r3.Vec, [2]r3.Vec, [2]r3.Vec) {
	k0 := s.center.Add(s.u.Scale(s.rim.radius))
	var u, w [2]r3.Vec
	for k := range 2 {
		uk := k0.Sub(s.centre[k]).Scale(1 / s.radius[k])
		a, b := uk.Dot(s.u), uk.Dot(s.n)
		u[k] = uk
		w[k] = s.u.Scale(-b).Add(s.n.Scale(a)).Scale(s.side[k])
	}
	return k0, u, w
}

// checkSize refuses a blend size that is not positive and finite (SR3). The size's fit is the section's to decide.
func (sphereSphereRim) checkSize(spec blendSpec) error {
	if !(spec.r > 0) || math.IsInf(spec.r, 0) {
		return fmt.Errorf("%w: a blend needs a positive finite size", decaderr.ErrDegenerate)
	}
	return nil
}

// section solves the fillet in the rim's meridian at azimuth 0 (§4.5b): the meridian circles of the two spheres are
// R5's two circles, solved by cylCyl.solveSection behind pre-checks worded for spheres. The second result is each
// face's setback tb[k], the height of its tangent point above the radical plane toward the face.
func (s sphereSphereRim) section(spec blendSpec, tau float64) (meridian, [2]float64, error) {
	var m meridian
	var tb [2]float64
	r := spec.r
	margin := tau + s.slack()
	var rho [2]float64
	for k := range 2 {
		kappa := -1.0
		if s.convex == s.matOutside[k] {
			kappa = 1
		}
		rho[k] = s.radius[k] + kappa*r
		if !(rho[k] > margin) {
			return m, tb, fmt.Errorf("%w: the blend's ball does not fit inside a sphere: radius %g mm against sphere "+
				"radius %g mm", decaderr.ErrDegenerate, r, s.radius[k])
		}
	}
	d := s.centre[1].Sub(s.centre[0]).Len()
	if !(d > margin) {
		return m, tb, fmt.Errorf("%w: the two spheres share a centre", decaderr.ErrUnsupported)
	}
	if !(d > math.Abs(rho[0]-rho[1])) || !(d < rho[0]+rho[1]) {
		return m, tb, fmt.Errorf("%w: no ball of that radius touches both spheres", decaderr.ErrDegenerate)
	}
	k0, u, w := s.meridianFrame()
	pair := cylCyl{
		wall: [2]cylWall{
			{face: s.face[0], origin: s.centre[0], radius: s.radius[0], matOutside: s.matOutside[0]},
			{face: s.face[1], origin: s.centre[1], radius: s.radius[1], matOutside: s.matOutside[1]},
		},
		axis:  s.w,
		scale: s.scale,
	}
	sec, err := pair.solveSection(spec, k0, s.centre, u, w, s.convex, tau, margin)
	if err != nil {
		return m, tb, err
	}
	at := func(p r3.Vec) (float64, float64) {
		q := p.Sub(s.center)
		return q.Dot(s.u), q.Dot(s.n)
	}
	m.rhoA, m.zA = at(sec.t[0])
	m.rhoB, m.zB = at(sec.t[1])
	if !(m.rhoA > margin) || !(m.rhoB > margin) {
		return m, tb, fmt.Errorf("%w: the blend reaches past a sphere's pole on the rim's axis", decaderr.ErrDegenerate)
	}
	m.r = r
	m.rhoC, m.zC = at(sec.centre)
	m.phi = sec.phi
	m.rhoHi = max(m.rhoA, m.rhoB)
	for _, p := range sec.rows[1 : len(sec.rows)-1] {
		rowRho, z := at(p)
		if !(rowRho > margin) {
			return m, tb, fmt.Errorf("%w: the blend reaches the rim's axis", decaderr.ErrDegenerate)
		}
		m.rows = append(m.rows, [2]float64{rowRho, z})
		m.rhoHi = max(m.rhoHi, rowRho)
	}
	m.trueArea = torusPatchArea(sec.centre, sec.t[0], sec.t[1], s.u, r, sec.phi, m.rhoC)
	tb = [2]float64{s.side[0] * m.zA, s.side[1] * m.zB}
	if !(tb[0] > 0) || !(tb[1] > 0) {
		return m, tb, fmt.Errorf("%w: the blend's tangent point does not lie on a wall's face", decaderr.ErrUnsupported)
	}
	return m, tb, nil
}

// checkOtherEdges refuses (SR5) a blend whose cut would take another edge of either sphere face: every vertex of a
// boundary loop of the face but its rim loop must stand beyond the setback tb[k]. One that does so by no more than its
// bound, the slack and tau is left to verification (fits). The rim loop is the first loop whose every vertex lies on the
// rim; a face with none checks all its loops, the rim's own loop among them, which then refuses. The refusal is
// ErrUnsupported even when the bounds prove the vertex inside the zone, because a blend may still exist across that edge.
func (s sphereSphereRim) checkOtherEdges(w *work, faceIndex map[*topo.Face]int, tb [2]float64) error {
	fp, slack := w.fp, s.slack()
	for k := range 2 {
		loops, err := boundaryLoops(fp.Tris, facetsOfFace(fp.FaceOf, faceIndex[s.face[k]]))
		if err != nil {
			return err
		}
		skipped := false
		for _, loop := range loops {
			if !skipped && s.wholeOnRim(fp, loop, w.beta) {
				skipped = true
				continue
			}
			for _, v := range loop {
				gap := s.side[k]*s.height(fp.Verts[v]) - tb[k]
				if !(gap > 0) {
					return fmt.Errorf("%w: the blend of the sphere-sphere rim reaches another edge of a sphere face at %s",
						decaderr.ErrUnsupported, selectorquery.RenderVec(fp.Verts[v]))
				}
				if err := w.fits(gap, w.beta[v]+slack+w.tau, "a sphere face"); err != nil {
					return err
				}
			}
		}
	}
	return nil
}

// wholeOnRim reports whether every vertex of loop lies on the rim within its bound.
func (s sphereSphereRim) wholeOnRim(fp facetedrecord.Payload, loop []int, beta []float64) bool {
	for _, v := range loop {
		if !s.onRim(fp.Verts[v], beta[v]) {
			return false
		}
	}
	return true
}

// meridianOf is p in the rim's meridian coordinates: its distance from the axis and its height above the radical plane.
func (s sphereSphereRim) meridianOf(p r3.Vec) (float64, float64) {
	return s.radial(p), s.height(p)
}

// rewriteSphereSphereRim blends one sphere-sphere rim and builds the body over the rewritten mesh: each sphere loses
// the zone out to its setback circle, and the strip of rows joins the two cut rings (§4.5b).
func rewriteSphereSphereRim(ctx context.Context, env topo.Env, fp facetedrecord.Payload, s sphereSphereRim,
	spec blendSpec, role string, ord int, faceIndex map[*topo.Face]int) (*topo.Body, error) {
	if err := s.checkSize(spec); err != nil {
		return nil, err
	}
	w := newWork(fp, s.rim, spec)
	// The rows between the two cut rings state twice tau, as R6's fillet rows do (§6.3, Strip triangles).
	w.share = w.tau
	w.rowTau = 2 * w.tau
	w.dir = 1
	m, tb, err := s.section(spec, w.tau)
	if err != nil {
		return nil, err
	}
	if err := s.checkOtherEdges(w, faceIndex, tb); err != nil {
		return nil, err
	}
	dist := func(p r3.Vec) float64 { return m.dist(s.meridianOf(p)) }
	zB := [2]float64{m.zA, m.zB}
	rhoB := [2]float64{m.rhoA, m.rhoB}
	var rings [2][]ringPt
	var groups [2]int
	for k := range 2 {
		// The wall's cut vertices lie on the sphere's held facets, which the cut plane meets at a slant (cutOffset).
		w.sphereWall = &sphereWall{radius: s.radius[k], zS: s.height(s.centre[k]), rhoB: rhoB[k], zB: zB[k]}
		rings[k], groups[k], err = w.rewriteWallSide(faceIndex[s.face[k]], faceIndex[s.face[1-k]], s.side[k], tb[k],
			s.radius[k], dist)
		if err != nil {
			return nil, err
		}
	}
	n, err := ringCount(m.rhoHi, w.share, spec.size())
	if err != nil {
		return nil, err
	}
	w.rowAngles = make([]float64, n)
	for j := range n {
		w.rowAngles[j] = 2 * math.Pi * float64(j) / float64(n)
	}
	return w.finishRim(ctx, env, torusTagOf(s.rim, spec, m), rings[0], rings[1], groups, role, ord, faceIndex)
}
