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
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// sphereArc is an open arc between a retained plane and a retained sphere (route R6a,
// agent-docs/modify-design.md Part E §4.6). arcRim carries the rim frame of sphereRim, the ends, sign,
// theta0 and span; its cyl entries are nil.
type sphereArc struct {
	arcRim
	sphere       r3.Vec
	sphereRadius float64
	// root[i] is the index (0: β + off, 1: β − off) of the ringAzimuths root that end i takes at the rim radius
	// (e_i = +1 for 0 and −1 for 1). The span's signs read it (endSigns).
	root [2]int
	// perp[i] is set when end i lies on a retained cylinder perpendicular to the axis (§4.6, "Ends on a cylinder
	// perpendicular to the axis"); ends[i].g is then the end's trace plane at height 0, the plane through the line
	// A ∩ G along the axis' normal. It is nil for a plane end.
	perp [2]*perpEnd
}

// perpEnd is an arc end on a retained cylinder G perpendicular to the rim's axis. In the plane at height z the
// cylinder is the two lines {e·(p − c) = h(z)} parallel to its axis, h(z) = y_G ± √(R_G² − (z − z_G)²): the end
// takes the branch σ that holds the corner V at z = 0.
type perpEnd struct {
	face *topo.Face
	// axis is G's unit axis a, and e = n × a (up to sign, see orient) the in-plane direction across it.
	axis, e r3.Vec
	// g0 is the axis point whose coordinate along a equals the held corner's, so that G's tilt off the
	// perpendicular acts only through the distance along a from V.
	g0 r3.Vec
	// rG is G's radius, zG and yG the height and the e-offset of its axis in the rim's frame, and sigma the branch.
	rG, zG, yG, sigma float64
	// d is the sense in which A's chain along G leaves V, a unit vector along ±a, set by the rewrite.
	d r3.Vec
	// eps is the axis' tilt |a·n| and eV the bound of the rounding and the tilt of V's root.
	eps, eV float64
}

// hOf is h(z), the signed offset along e of G's branch from the axis at height z. It is NaN where the plane at
// height z misses G.
func (p *perpEnd) hOf(z float64) float64 {
	dz := z - p.zG
	return p.yG + p.sigma*math.Sqrt(p.rG*p.rG-dz*dz)
}

// hPrime is dh/dz = −σ·(z − z_G)/√(R_G² − (z − z_G)²).
func (p *perpEnd) hPrime(z float64) float64 {
	dz := z - p.zG
	return -p.sigma * dz / math.Sqrt(p.rG*p.rG-dz*dz)
}

// planeAt is the plane the end meets the rows in at height z: normal e through c + h(z)·e. A circle at that
// height meets it where it meets G.
func (p *perpEnd) planeAt(c r3.Vec, z float64) plane {
	return plane{n: p.e, o: c.Add(p.e.Scale(p.hOf(z)))}
}

// orient turns e, and with it y_G, σ and h, so that the trace plane at height 0 has a negative offset at mid, a
// point of the arc's sector: the sector and the lost region of the plane then lie on its negative side. The plane
// stays the same plane.
func (p *perpEnd) orient(c, mid r3.Vec) {
	if p.e.Dot(mid.Sub(c))-p.hOf(0) > 0 {
		p.e, p.yG, p.sigma = p.e.Scale(-1), -p.yG, -p.sigma
	}
}

// foot is F(z), the point of the end's foot line at height z: c + z·n + h(z)·e. A point of G at height z is
// F(z) + T·a.
func (a sphereArc) foot(i int, z float64) r3.Vec {
	p := a.perp[i]
	return a.center.Add(a.n.Scale(z)).Add(p.e.Scale(p.hOf(z)))
}

// endAzimuthAtHeight is the signed angle at which the circle of radius rho at height z meets end i, within π of ref:
// the root nearest ref, as endAzimuthsAt picks it. A plane end ignores z, and a perpendicular end meets the rows in
// the per-row plane of height z. It is false where the circle misses the end.
func (a sphereArc) endAzimuthAtHeight(i int, rho, z, ref float64) (float64, bool) {
	p := a.perp[i]
	if p == nil {
		return a.endAzimuthsAt(i, 0, rho, ref)
	}
	h := p.hOf(z)
	if math.IsNaN(h) {
		return 0, false
	}
	roots, ok := a.ringAzimuths(rho, p.planeAt(a.center, z), ref)
	if !ok {
		return 0, false
	}
	t := roots[0]
	if math.Abs(roots[1]-ref) < math.Abs(roots[0]-ref) {
		t = roots[1]
	}
	return t, true
}

// sphereRowAngles is rowAngles for a row of the arc's profile p at s: its end azimuths, within π of ref.
func (a sphereArc) sphereRowAngles(p arcProfile, s float64, ref [2]float64) ([2]float64, error) {
	rho, z := p(s)
	var out [2]float64
	for i := range 2 {
		t, ok := a.endAzimuthAtHeight(i, rho, z, ref[i])
		if !ok {
			return out, fmt.Errorf("%w: a blend circle does not reach an end face", decaderr.ErrUnsupported)
		}
		out[i] = t
	}
	return out, nil
}

// looksLikeSphereArc reports whether edge is a candidate for R6a: Start and End non-nil and distinct, Curve an
// Arc3, RetainedCurve, exactly two faces, each RetainedTag with TagDeparture 0, one Plane with tagIsRecord and one
// Sphere. Whether the sphere's tag is its record is readSphereRim's to refuse, with a message that names the
// failing leaf. It reads no mesh and refuses nothing.
func looksLikeSphereArc(edge *topo.Edge) bool {
	if edge == nil || edge.Start == nil || edge.End == nil || edge.Start == edge.End || !edge.RetainedCurve ||
		len(edge.Faces) != 2 {
		return false
	}
	if _, ok := edge.Curve.(surfacegeom.Arc3); !ok {
		return false
	}
	planes, spheres := 0, 0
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
		case surfacegeom.Sphere:
			spheres++
		}
	}
	return planes == 1 && spheres == 1
}

// readSphereArc reads the open arc of edge from its tags and the held mesh. It runs readSphereRim, which applies
// R6's exact-record rule, crossing gate, circle check, one-sided wall and convexity, then reads the two end planes
// as an R4 arc does (arcRim.planeEnd) and refuses what R6a does not build.
func readSphereArc(edge *topo.Edge, fp facetedrecord.Payload, faceIndex map[*topo.Face]int) (sphereArc, error) {
	sr, err := readSphereRim(edge, fp, faceIndex)
	if err != nil {
		return sphereArc{}, err
	}
	if sr.convex {
		return sphereArc{}, fmt.Errorf("%w: a convex plane-sphere arc is not built", decaderr.ErrUnsupported)
	}
	if sr.charge > 0 {
		return sphereArc{}, errArcDisplaced()
	}
	frame := arcRim{rim: sr.rim}
	a := sphereArc{arcRim: frame, sphere: sr.sphere, sphereRadius: sr.sphereRadius}
	arc, ok := edge.Curve.(surfacegeom.Arc3)
	if !ok {
		return sphereArc{}, fmt.Errorf("%w: the edge's curve changed kind", decaderr.ErrUnsupported)
	}
	// planeEnd, ringAzimuths and atTheta read sign, so it is set before the ends.
	a.sign = 1
	if arc.Axis.Dot(a.n) < 0 {
		a.sign = -1
	}
	fa, fb := faceIndex[a.planeFace], faceIndex[a.wallFace]
	for i, vertex := range []*topo.Vertex{edge.Start, edge.End} {
		var end lineEnd
		if end.v, end.face, err = cornerOf(vertex, fp, faceIndex, fa, fb); err != nil {
			return sphereArc{}, err
		}
		if g, ok := retainedPlane(end.face); ok {
			if end, err = a.planeEnd(end, g, fp); err != nil {
				return sphereArc{}, err
			}
			if a.charge > 0 {
				return sphereArc{}, errArcDisplaced()
			}
		} else if _, cyl := end.face.Surface.(surfacegeom.Cylinder); cyl && end.face.RetainedTag {
			if end, a.perp[i], err = a.readPerpEnd(end, fp); err != nil {
				return sphereArc{}, err
			}
		} else {
			return sphereArc{}, fmt.Errorf("%w: an end of a plane-sphere arc meets a face that is neither a retained "+
				"plane nor a retained cylinder", decaderr.ErrUnsupported)
		}
		a.ends[i] = end
	}
	if a.ends[0].face == a.ends[1].face {
		return sphereArc{}, fmt.Errorf("%w: both ends of the arc meet one face", decaderr.ErrUnsupported)
	}
	a.theta0 = a.sign * a.angle(a.ends[0].exact)
	span := a.sign*a.angle(a.ends[1].exact) - a.theta0
	span = math.Mod(span, 2*math.Pi)
	if span < 0 {
		span += 2 * math.Pi
	}
	if !(span > minSine) || !(span < 2*math.Pi-minSine) {
		return sphereArc{}, fmt.Errorf("%w: the arc's ends coincide", decaderr.ErrUnsupported)
	}
	if !(span < math.Pi-minSine) {
		return sphereArc{}, fmt.Errorf("%w: a plane-sphere arc that spans half a turn or more is not built",
			decaderr.ErrUnsupported)
	}
	a.span = span
	// A cylinder end's trace plane is turned so that the sector lies on its negative side. The roots read below
	// follow that plane.
	mid := a.atTheta(a.radius, a.theta0+a.span/2, 0)
	for i, p := range a.perp {
		if p == nil {
			continue
		}
		p.orient(a.center, mid)
		a.ends[i].g = p.planeAt(a.center, 0)
	}
	// planeEnd kept the root nearest the held vertex, which is the one at the exact end point it recorded.
	for i := range 2 {
		idx, ok := a.ringRootIndex(a.radius, a.ends[i].g, a.sign*a.angle(a.ends[i].exact))
		if !ok {
			return sphereArc{}, fmt.Errorf("%w: an arc end face does not cut the rim", decaderr.ErrUnsupported)
		}
		a.root[i] = idx
	}
	return a, nil
}

func errArcDisplaced() error {
	return fmt.Errorf("%w: a plane-sphere arc on a plane that states a displacement is not built", decaderr.ErrUnsupported)
}

// rimView is the arc's sphereRim, for section() and tag().
func (a sphereArc) rimView() sphereRim {
	return sphereRim{rim: a.rim, sphere: a.sphere, sphereRadius: a.sphereRadius}
}

// findSphereArc returns the R6a edge of body whose ends are key's.
func findSphereArc(body *topo.Body, key lineKey, slack float64) (*topo.Edge, bool) {
	return findEdge(body, key, slack, looksLikeSphereArc)
}

// endOffset is the signed distance h̃_i of end plane i from the axis, the quantity ringAzimuths reads: the
// circle of radius ρ meets the plane at the angles β_i ± acos(h̃_i/ρ).
func (a sphereArc) endOffset(i int) float64 {
	g := a.ends[i].g
	return g.n.Dot(g.o.Sub(a.center)) / math.Hypot(g.n.Dot(a.u), g.n.Dot(a.w))
}

// endSigns are σ_0 and σ_1, the signs with which acos(h̃_i/ρ) enters the span of a row at radius ρ:
//
//	Δθ(ρ) = span + Σ_i σ_i·(acos(h̃_i/ρ) − acos(h̃_i/ρ0)),
//
// σ_1 = sign·e_1 and σ_0 = −sign·e_0, where e_i = +1 when root[i] = 0 and −1 when it is 1.
func (a sphereArc) endSigns() [2]float64 {
	e := func(i int) float64 {
		if a.root[i] == 0 {
			return 1
		}
		return -1
	}
	return [2]float64{-a.sign * e(0), a.sign * e(1)}
}

// acosIntegral is ∫ acos(h/√(R² − ζ²)) dζ up to the constant, for a sphere of radius R and an end plane at
// signed distance h from the axis, on |ζ| < A = √(R² − h²):
//
//	ζ·acos(h/√(R² − ζ²)) − h·asin(ζ/A) + R·atan(h·ζ/(R·√(A² − ζ²))).
//
// ζ = z − zS is the height above the sphere's centre. The result is NaN where |ζ| > A.
func acosIntegral(radius, h, zeta float64) float64 {
	a2 := radius*radius - h*h
	aa := math.Sqrt(a2)
	rho := math.Sqrt(radius*radius - zeta*zeta)
	return zeta*math.Acos(h/rho) - h*math.Asin(zeta/aa) + radius*math.Atan(h*zeta/(radius*math.Sqrt(a2-zeta*zeta)))
}

// wallZoneArea is the area of the sphere face's zone 0 ≤ z ≤ zB inside the arc's sector (Part E §4.6, D6) with its
// plane ends' terms: R_s·span·zB plus wallZoneTerm of each plane end. A cylinder end's term (perpWallTerm) is
// bracketed and added by the caller. The area element on a sphere is R_s·dθ·dz (Archimedes), so with
// ρ_s(z) = √(R_s² − (z − zS)²) the zone is R_s·∫_0^{zB} Δθ(ρ_s(z), z) dz.
func (a sphereArc) wallZoneArea(zB float64) float64 {
	total := a.sphereRadius * a.span * zB
	for i := range 2 {
		if a.perp[i] == nil {
			total += a.wallZoneTerm(i, zB)
		}
	}
	return total
}

// wallZoneTerm is plane end i's part of the zone's area,
//
//	R_s·σ_i·(I_i(zB − zS) − I_i(−zS) − acos(h̃_i/ρ0)·zB),
//
// I_i the antiderivative of acos(h̃_i/ρ_s) (acosIntegral). It needs every row circle of the zone to reach the end
// plane (|h̃_i| < ρ_s(z) on it); a zone that does not gives NaN, which callers refuse.
func (a sphereArc) wallZoneTerm(i int, zB float64) float64 {
	rs := a.sphereRadius
	zS := a.height(a.sphere)
	h := a.endOffset(i)
	sig := a.endSigns()[i]
	return rs * sig * (acosIntegral(rs, h, zB-zS) - acosIntegral(rs, h, -zS) - math.Acos(h/a.radius)*zB)
}

// wallInG is ∫_0^{zB} X_w dz for end plane i: the area of the sphere's section by that plane, on one side of
// the axis's foot, between the rim's plane and the height zB, where X_w = √(A_i² − (z − zS)²) is the section's half-width and
// A_i = √(R_s² − h̃_i²). It equals ½·[ζ·√(A_i² − ζ²) + A_i²·asin(ζ/A_i)] taken from ζ = −zS to ζ = zB − zS.
func (a sphereArc) wallInG(i int, zB float64) float64 {
	h := a.endOffset(i)
	a2 := a.sphereRadius*a.sphereRadius - h*h
	aa := math.Sqrt(a2)
	zS := a.height(a.sphere)
	prim := func(zeta float64) float64 {
		return (zeta*math.Sqrt(a2-zeta*zeta) + a2*math.Asin(zeta/aa)) / 2
	}
	return prim(zB-zS) - prim(-zS)
}

// readPerpEnd reads end.face, a retained cylinder, as the end of the arc on a cylinder perpendicular to the axis
// (§4.6, D5.2). Every refusal is ErrUnsupported. The returned end has its exact corner and a trace plane at height
// 0 that readSphereArc turns once the arc's sector is known.
func (a *sphereArc) readPerpEnd(end lineEnd, fp facetedrecord.Payload) (lineEnd, *perpEnd, error) {
	f := end.face
	notKind := fmt.Errorf("%w: an end of a plane-sphere arc meets a face that is neither a retained plane nor a retained "+
		"cylinder", decaderr.ErrUnsupported)
	cyl, ok := f.Surface.(surfacegeom.Cylinder)
	if !ok || !f.RetainedTag {
		return lineEnd{}, nil, notKind
	}
	delta, deltaOK := faceDelta(f)
	if f.TagDeparture != 0 || !wallRecord(f) || !deltaOK || delta != 0 {
		return lineEnd{}, nil, fmt.Errorf("%w: a cylinder end face that states a displacement is not built",
			decaderr.ErrUnsupported)
	}
	rG, err := cyl.Radius.In(units.Millimeter)
	if err != nil || !(rG > 0) || math.IsInf(rG, 0) {
		return lineEnd{}, nil, notKind
	}
	axis, ok := cyl.Axis.Normalize()
	if !ok {
		return lineEnd{}, nil, notKind
	}
	if f.Reversed {
		return lineEnd{}, nil, fmt.Errorf("%w: a cylinder end face whose material lies outside it is not built",
			decaderr.ErrUnsupported)
	}
	eps := math.Abs(axis.Dot(a.n))
	if !(eps <= parallelTol) {
		return lineEnd{}, nil, fmt.Errorf("%w: an end of a plane-sphere arc meets a cylinder whose axis is not "+
			"perpendicular to the arc's axis", decaderr.ErrUnsupported)
	}
	e, ok := a.n.Cross(axis).Normalize()
	if !ok {
		return lineEnd{}, nil, notKind
	}
	held := fp.Verts[end.v]
	g0 := cyl.Origin.Add(axis.Scale(axis.Dot(held.Sub(cyl.Origin))))
	q := g0.Sub(a.center)
	pe := &perpEnd{face: f, axis: axis, e: e, g0: g0, rG: rG, zG: a.n.Dot(q), yG: e.Dot(q), eps: eps}
	// The rows meet the end at a real angle at z = 0 (D5.2 gate 4).
	if !(math.Abs(pe.zG) <= rG*math.Sqrt(1-minSine*minSine)) {
		return lineEnd{}, nil, errPerpGrazing()
	}
	slack := a.slack()
	sFar := a.scale + a.center.Len() + cyl.Origin.Len() + g0.Len() + a.radius + rG
	root := math.Sqrt(rG*rG - pe.zG*pe.zG)
	ref := a.sign * a.angle(held)
	bound := fp.VertexBound[end.v] + slack

	// G's tilt (§4.6, "The tilt of a cylinder end"): at a point of the plane z = 0 whose coordinate along a is α from
	// the held corner's, G sits at height z_G off by up to dA = 2·ε·(|α| + ε·R_G), and its trace there leaves the
	// line e·(p − c) = h by up to dA·(2·R_G + dA)/root. α never exceeds reach on the rim's circle, so tiltH bounds
	// the trace's departure wherever a root can lie.
	reach := a.radius + math.Abs(axis.Dot(a.center.Sub(held)))
	dA := 2 * eps * (reach + eps*rG)
	if !(dA <= root*root/(4*rG)) {
		return lineEnd{}, nil, errPerpTilt()
	}
	tiltH := dA * (2*rG + dA) / root

	// Each branch's roots at z = 0, their distances from the held corner, and the bound of each root's rounding and
	// tilt.
	type branch struct {
		sigma, h float64
		eV       [2]float64
		points   [2]r3.Vec
		dist     [2]float64
		ok       bool
	}
	var br [2]branch
	for k, sigma := range []float64{1, -1} {
		b := branch{sigma: sigma, h: pe.yG + sigma*root}
		roots, ok := a.ringAzimuths(a.radius, plane{n: e, o: a.center.Add(e.Scale(b.h))}, ref)
		if ok {
			q := math.Sqrt((a.radius-math.Abs(b.h))*(a.radius+math.Abs(b.h))) / a.radius
			b.ok = q > 0
			// The trace moves each root along the circle by at most 2/q times its departure there, while that stays
			// within R·q²/8, and adds no root elsewhere.
			if b.ok && !(tiltH <= a.radius*q*q/8) {
				return lineEnd{}, nil, errPerpTilt()
			}
			round := 64 * ulp * sFar * (1 + rG/root) / q
			// A root's α is at most its distance from the held corner, so its tilt shift s obeys
			// s ≤ kT·(dist + round + s + ε·R_G).
			kT := 4 * eps * (2*rG + dA) / (root * q)
			for j, t := range roots {
				b.points[j] = a.atTheta(a.radius, t, 0)
				b.dist[j] = b.points[j].Sub(held).Len()
				b.eV[j] = round + kT*(b.dist[j]+round+eps*rG)/(1-kT)
			}
		}
		// A branch that misses or only touches the rim's circle by less than the tilt can move it may cross it. The
		// touching case (q == 0 where ringAzimuths found roots) needs |h| to round to R and has no test input.
		if !b.ok && tiltH > 0 && !(math.Abs(b.h)-a.radius > tiltH) {
			return lineEnd{}, nil, errPerpTilt()
		}
		br[k] = b
	}
	best, bj := -1, 0
	for k, b := range br {
		if !b.ok {
			continue
		}
		for j := range 2 {
			if best < 0 || b.dist[j] < br[best].dist[bj] {
				best, bj = k, j
			}
		}
	}
	if best < 0 {
		return lineEnd{}, nil, fmt.Errorf("%w: an arc end face does not cut the rim", decaderr.ErrUnsupported)
	}
	mine, other := br[best], br[1-best]
	// The end crosses the rim at a real angle (the plane end's grazing gate).
	if !(math.Abs(mine.h)+64*ulp*sFar <= a.radius*math.Sqrt(1-minSine*minSine)) {
		return lineEnd{}, nil, fmt.Errorf("%w: an arc end face meets the cylinder at a grazing angle", decaderr.ErrUnsupported)
	}
	if !(mine.dist[bj] <= bound+mine.eV[bj]) {
		return lineEnd{}, nil, fmt.Errorf("%w: an arc end is not where its three tags meet", decaderr.ErrUnsupported)
	}
	// The branch's other root must lie farther from the held corner than its bound and the roots' rounding.
	if !(mine.dist[1-bj] > bound+mine.eV[1-bj]) {
		return lineEnd{}, nil, fmt.Errorf("%w: an arc end lies between two meetings of its tags", decaderr.ErrUnsupported)
	}
	// The other branch's roots must lie farther by twice the rounding: the corner is on one side of the cylinder.
	if other.ok {
		for j, d := range other.dist {
			if !(d > bound+2*max(mine.eV[bj], other.eV[j])) {
				return lineEnd{}, nil, fmt.Errorf("%w: the corner lies between the two sides of a cylinder end face",
					decaderr.ErrUnsupported)
			}
		}
	}
	pe.sigma, pe.eV = mine.sigma, mine.eV[bj]
	end.exact = mine.points[bj]
	end.g = pe.planeAt(a.center, 0)
	return end, pe, nil
}

func errPerpTilt() error {
	return fmt.Errorf("%w: a cylinder end face's axis tilt moves the corner too far to read", decaderr.ErrUnsupported)
}

func errPerpGrazing() error {
	return fmt.Errorf("%w: a cylinder end face meets the blend's rows at a grazing angle", decaderr.ErrUnsupported)
}

// perpSection is the end curve the profile tp cuts on cylinder end i, over the band 0 ≤ z ≤ zB, for the
// certificate certifyBound of arc_section.go (D5.2). It refuses a band that meets the cylinder at a grazing angle
// at z = zB and a profile circle that does not reach it at s ∈ {0, s*, 1, s_G}.
func (a sphereArc) perpSection(spec blendSpec, i int, tp tubeProfile, zB float64) (endSection, error) {
	p := a.perp[i]
	if !(math.Abs(zB-p.zG) <= p.rG*math.Sqrt(1-minSine*minSine)) {
		return endSection{}, errPerpGrazing()
	}
	pc := &perpCurve{end: p, r: spec.r, phi: tp.tube}
	if tp.turn > 0 && tp.turn < 1 {
		pc.splits = append(pc.splits, tp.turn)
	}
	if p.zG > 0 && p.zG < zB {
		sG := math.Acos(clampUnit(1-p.zG/spec.r)) / tp.tube
		if sG > 0 && sG < 1 {
			pc.splits = append(pc.splits, sG)
		}
	}
	at := append([]float64{0, 1}, pc.splits...)
	rhoHi, zHi := 0.0, 0.0
	for _, s := range at {
		rho, z := tp.p(s)
		if !(math.Abs(p.hOf(z)) < rho) {
			return endSection{}, fmt.Errorf("%w: a blend circle does not reach an end face", decaderr.ErrUnsupported)
		}
		rhoHi, zHi = max(rhoHi, rho), max(zHi, math.Abs(z))
	}
	pc.size = rhoHi + 2*(math.Abs(p.yG)+p.rG) + zHi + math.Abs(p.zG)
	pc.tSpan = rhoHi
	e := endSection{p: tp.p, kappa: a.kappa, side: a.side, slope: tp.slope, turn: tp.turn, perp: pc}
	// The smallest margin any piece can have is the formula at q = 1 and stretch = 1; the pre-check of sectionGrid
	// then refuses exactly when no piece could certify.
	e.margin = up(64*ulp*pc.size + 2*p.eps*(pc.tSpan+p.rG))
	return e, nil
}

// spanAtHeight is Δθ(ρ, z), how far theta grows along the circle of radius ρ at height z between the end faces:
// span + Σ σ_i·(acos(h_i(z)/ρ) − acos(h_i(0)/ρ0)), with h_i(z) the end's offset from the axis there.
func (a sphereArc) spanAtHeight(rho, z float64) float64 {
	sig := a.endSigns()
	d := a.span
	for i := range 2 {
		h := a.endOffset(i)
		if p := a.perp[i]; p != nil {
			d += sig[i] * (math.Acos(p.hOf(z)/rho) - math.Acos(h/a.radius))
			continue
		}
		d += sig[i] * (math.Acos(h/rho) - math.Acos(h/a.radius))
	}
	return d
}

// hErr bounds the rounding of h(z) over heights within dzMax of z_G: the rounding of z − z_G and of the root is
// amplified by R_G/√(R_G² − dz²) (agent-docs/modify-design.md Part E §6.3, "Variation-bounded areas").
func (p *perpEnd) hErr(dzMax float64) float64 {
	root := math.Sqrt((p.rG - dzMax) * (p.rG + dzMax))
	return proofbound.ProductUpper(16*ulp, proofbound.AbsSumUpper(math.Abs(p.yG), p.rG)*(1+p.rG/root))
}

// pieceBreaks are the breakpoints of [lo, hi] at which the end's terms turn: lo, the points of cuts that lie
// strictly inside, in order, and hi.
func pieceBreaks(lo, hi float64, cuts ...float64) []float64 {
	out := []float64{lo}
	inside := []float64{}
	for _, c := range cuts {
		if c > lo && c < hi {
			inside = append(inside, c)
		}
	}
	slices.Sort(inside)
	for _, c := range inside {
		if c > out[len(out)-1] {
			out = append(out, c)
		}
	}
	return append(out, hi)
}

// errAreaNotFinite refuses an area that is not finite or that no bracket covers.
func errAreaNotFinite() error {
	return fmt.Errorf("%w: the plane-sphere arc's areas are not finite", decaderr.ErrUnsupported)
}

// perpWallTerm is cylinder end i's part of the sphere zone's area,
//
//	R_s·σ_i·∫_0^{zB} (acos(h_i(z)/ρ_s(z)) − acos(h_i(0)/ρ0)) dz,
//
// and the charge that covers its quadrature and evaluation error. h_i is monotone between z_G and ρ_s between zS,
// so the pieces split there, and the variation of a piece comes from its end values (D6).
func (a sphereArc) perpWallTerm(i int, zB float64) (float64, float64, error) {
	p := a.perp[i]
	rs, zS := a.sphereRadius, a.height(a.sphere)
	sig := a.endSigns()[i]
	c0 := math.Acos(a.endOffset(i) / a.radius)
	rhoS := func(z float64) float64 { return math.Sqrt((rs - (z - zS)) * (rs + (z - zS))) }
	breaks := pieceBreaks(0, zB, p.zG, zS)
	dzMax := math.Max(math.Abs(p.zG), math.Abs(zB-p.zG))
	total, charge := 0.0, 0.0
	for k := range len(breaks) - 1 {
		z0, z1 := breaks[k], breaks[k+1]
		h0, h1 := p.hOf(z0), p.hOf(z1)
		r0, r1 := rhoS(z0), rhoS(z1)
		hmax, rlo := math.Max(math.Abs(h0), math.Abs(h1)), math.Min(r0, r1)
		xhi := hmax / rlo
		if !(xhi < 1) {
			return 0, 0, errAreaNotFinite()
		}
		q := math.Sqrt((1 - xhi) * (1 + xhi))
		tvx := proofbound.AbsSumUpper(math.Abs(h1-h0)/rlo, hmax*math.Abs(1/r1-1/r0))
		tv := proofbound.DivUpper(tvx, q)
		f := func(z float64) float64 { return math.Acos(p.hOf(z)/rhoS(z)) - c0 }
		v, c := bracketIntegralTV([]tvTerm{{f: f, tv: tv, max: 2 * math.Pi}}, z0, z1, bracketSteps)
		// The computed acos reads x = h/ρ_s, whose error is that of h and of ρ_s, amplified by 1/q.
		dx := proofbound.AbsSumUpper(proofbound.DivUpper(p.hErr(dzMax), rlo), 16*ulp)
		ferr := proofbound.AbsSumUpper(proofbound.DivUpper(dx, q), 8*ulp*math.Pi)
		total += v
		charge = proofbound.AbsSumUpper(charge, proofbound.ProductUpper(rs, proofbound.AbsSumUpper(c, 2*(z1-z0)*ferr)))
	}
	total *= rs * sig
	if math.IsNaN(total) || math.IsInf(total, 0) || math.IsInf(charge, 0) {
		return 0, 0, errAreaNotFinite()
	}
	return total, charge, nil
}

// perpBlendArea is the blend face's area r·φ·∫_0^1 ρ(s)·Δθ(ρ(s), z(s)) ds when an end is a cylinder, with the
// charge of its quadrature (D6). The pieces split at s* and at every cylinder end's s_G, where ρ and h turn. A
// plane end's terms and the base term are monotone on a piece, a cylinder end's σ_i·ρ·acos(h_i(z)/ρ) is bracketed
// by its variation: TV(ρ·acos x) ≤ TV(ρ)·π + ρ_hi·TV(x)/√(1 − x_hi²), TV(h/ρ) ≤ TV(h)/ρ_lo + |h|_max·TV(1/ρ).
func (a sphereArc) perpBlendArea(tp tubeProfile, sec meridian, evalRho float64) (float64, float64, error) {
	r, phi := sec.r, sec.phi
	rhoOf := func(s float64) float64 { rho, _ := tp.p(s); return rho }
	zOf := func(s float64) float64 { _, z := tp.p(s); return z }
	sig := a.endSigns()
	var h [2]float64
	base := a.span
	cuts := []float64{tp.turn}
	dzMax := 0.0
	for i := range 2 {
		h[i] = a.endOffset(i)
		base -= sig[i] * math.Acos(h[i]/a.radius)
		if p := a.perp[i]; p != nil {
			if p.zG > 0 && p.zG < sec.zB {
				cuts = append(cuts, math.Acos(clampUnit(1-p.zG/r))/phi)
			}
			dzMax = math.Max(dzMax, math.Max(math.Abs(p.zG), math.Abs(sec.zB-p.zG)))
		}
	}
	breaks := pieceBreaks(0, 1, cuts...)
	total, charge := 0.0, 0.0
	for k := range len(breaks) - 1 {
		s0, s1 := breaks[k], breaks[k+1]
		rho0, rho1 := rhoOf(s0), rhoOf(s1)
		rhoLo, rhoHi := math.Min(rho0, rho1), math.Max(rho0, rho1)
		terms := []tvTerm{monotoneTV(func(s float64) float64 { return base * rhoOf(s) }, s0, s1)}
		pieceErr := proofbound.ProductUpper(proofbound.ProductUpper(16*ulp, proofbound.AbsSumUpper(a.span, 4*math.Pi, 2/qOf(a.radius, h[0], h[1]))), rhoHi)
		pieceErr = proofbound.AbsSumUpper(pieceErr, proofbound.ProductUpper(math.Abs(base),
			proofbound.AbsSumUpper(evalRho, 2*ulp*rhoHi)))
		for i := range 2 {
			sg := sig[i]
			if p := a.perp[i]; p != nil {
				ha := func(s float64) float64 { return p.hOf(zOf(s)) }
				h0, h1 := ha(s0), ha(s1)
				hmax := math.Max(math.Abs(h0), math.Abs(h1))
				xhi := hmax / rhoLo
				if !(xhi < 1) {
					return 0, 0, errAreaNotFinite()
				}
				q := math.Sqrt((1 - xhi) * (1 + xhi))
				tvx := proofbound.AbsSumUpper(math.Abs(h1-h0)/rhoLo, hmax*math.Abs(1/rho1-1/rho0))
				tv := proofbound.AbsSumUpper(proofbound.ProductUpper(math.Abs(rho1-rho0), math.Pi),
					proofbound.ProductUpper(rhoHi, proofbound.DivUpper(tvx, q)))
				term := func(s float64) float64 { rho := rhoOf(s); return sg * rho * math.Acos(ha(s)/rho) }
				terms = append(terms, tvTerm{f: term, tv: tv, max: math.Pi * rhoHi})
				dx := proofbound.AbsSumUpper(proofbound.DivUpper(proofbound.AbsSumUpper(p.hErr(dzMax), proofbound.ProductUpper(xhi, evalRho)), rhoLo), 16*ulp)
				amp := proofbound.AbsSumUpper(math.Pi, proofbound.DivUpper(rhoHi, q))
				pieceErr = proofbound.AbsSumUpper(pieceErr, proofbound.ProductUpper(proofbound.AbsSumUpper(evalRho, 16*ulp*rhoHi), amp),
					proofbound.ProductUpper(dx, proofbound.DivUpper(rhoHi, q)))
				continue
			}
			hi := h[i]
			f := func(s float64) float64 { rho := rhoOf(s); return sg * rho * math.Acos(hi/rho) }
			if hi >= 0 {
				terms = append(terms, monotoneTV(f, s0, s1))
			} else {
				ah := -hi
				terms = append(terms,
					monotoneTV(func(s float64) float64 { return sg * math.Pi * rhoOf(s) }, s0, s1),
					monotoneTV(func(s float64) float64 { rho := rhoOf(s); return -sg * rho * math.Acos(ah/rho) }, s0, s1))
			}
			q := qOf(rhoLo, hi, hi)
			amp := proofbound.AbsSumUpper(math.Pi, 2/q)
			pieceErr = proofbound.AbsSumUpper(pieceErr, proofbound.ProductUpper(proofbound.AbsSumUpper(evalRho, 16*ulp*rhoHi), amp))
		}
		v, c := bracketIntegralTV(terms, s0, s1, bracketSteps)
		total += v
		charge = proofbound.AbsSumUpper(charge, proofbound.ProductUpper(r*phi, proofbound.AbsSumUpper(c, 2*(s1-s0)*pieceErr)))
	}
	if math.IsNaN(total) || math.IsInf(total, 0) || math.IsInf(charge, 0) {
		return 0, 0, errAreaNotFinite()
	}
	return r * phi * total, charge, nil
}
