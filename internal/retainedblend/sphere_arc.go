package retainedblend

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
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
		g, ok := retainedPlane(end.face)
		if !ok {
			return sphereArc{}, fmt.Errorf("%w: an end of a plane-sphere arc meets a face that is not a retained plane",
				decaderr.ErrUnsupported)
		}
		if end, err = a.planeEnd(end, g, fp); err != nil {
			return sphereArc{}, err
		}
		if a.charge > 0 {
			return sphereArc{}, errArcDisplaced()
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

// spanAt is Δθ(ρ), how far theta grows along the circle of radius ρ between the end planes (the rows' span):
// span + Σ σ_i·(acos(h̃_i/ρ) − acos(h̃_i/ρ0)).
func (a sphereArc) spanAt(rho float64) float64 {
	sig := a.endSigns()
	d := a.span
	for i := range 2 {
		h := a.endOffset(i)
		d += sig[i] * (math.Acos(h/rho) - math.Acos(h/a.radius))
	}
	return d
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

// wallZoneArea is the area of the sphere face's zone 0 ≤ z ≤ zB inside the arc's sector (Part E §4.6, D6). The
// area element on a sphere is R_s·dθ·dz (Archimedes), so with ρ_s(z) = √(R_s² − (z − zS)²) the zone is
//
//	R_s·[(span − Σ σ_i·acos(h̃_i/ρ0))·zB + Σ σ_i·(I_i(zB − zS) − I_i(−zS))],
//
// I_i the antiderivative of acos(h̃_i/ρ_s) (acosIntegral). It needs every row circle of the zone to reach both
// end planes (|h̃_i| < ρ_s(z) on it); a zone that does not gives NaN, which callers refuse.
func (a sphereArc) wallZoneArea(zB float64) float64 {
	rs := a.sphereRadius
	zS := a.height(a.sphere)
	sig := a.endSigns()
	base, sum := a.span, 0.0
	for i := range 2 {
		h := a.endOffset(i)
		base -= sig[i] * math.Acos(h/a.radius)
		sum += sig[i] * (acosIntegral(rs, h, zB-zS) - acosIntegral(rs, h, -zS))
	}
	return rs * (base*zB + sum)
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
