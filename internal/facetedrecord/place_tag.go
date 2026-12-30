package facetedrecord

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// placedTagMaxDefect is the largest orthonormality defect of a placement for
// which the normal charge below is stated. Any real frame is far below it
// (r3 admits 1e-9); a placement past it keeps the trivial bound of 2.
const placedTagMaxDefect = 1e-3

// PlacedTagDeparture returns the normal departure a retained tag gains when
// the body is placed by delta, and whether the tag keeps a stated bound at all
// (agent-docs/faceted-source-retention-design.md §3.4). tag is the tag before the
// placement, moved its float image (surfaceplace.TransformSurface), and verts
// and reach the held mesh before the placement with the distance of any true
// boundary point from a held vertex. A Cone declines: its bound needs a lower
// bound on the distance from the axis that the placement does not have.
//
// The true placed solid is A(S) for the linear map B and translation t of
// delta, read as exact rationals, and B departs from orthonormal by e.
//
//   - Plane. (B·U)×(B·V) = det(B)·B⁻ᵀ(U×V), so the exact image of the tag is
//     the true normal's line, and the departure is only the float rounding of
//     the moved frame vectors. With a the largest distance of a moved vector
//     from its exact image, the crossed normal moves by under 3a, and
//     normalising by a length of at least 0.99 gives under 7a. The charge is
//     8a. The origin's rounding gap and 4e are charged as well, though the
//     normal does not need them, so that a zero bound still means the tag is
//     the exact image plane under an exactly orthonormal map (MirrorFace reads
//     that).
//   - Cylinder, Sphere, Torus. The true normal is B⁻ᵀn and the tag's is B·n,
//     and (B⁻ᵀ−B)n = B⁻ᵀ(I−BᵀB)n has length at most e/σ with σ² ≥ 1−e the
//     smallest singular value squared, so the unit normals differ by at most
//     2e/σ² ≤ 4e. The surface itself sits away from the moved tag by the
//     origin's rounding gap P, plus (a + 2e)·D for the moved axis and the
//     stretch, D the distance from the tag's origin to any true point. That
//     displacement enters the held term of §3.3 at twice its size.
//
// For a translation or a signed permutation e and a are zero, so the charge is
// the origin's rounding alone.
func PlacedTagDeparture(tag, moved surfacegeom.Surface, delta r3.Transform, verts []r3.Vec,
	reach float64) (float64, bool) {
	return placedTagDepartureUnder(tag, moved, delta, verts, reach, nil)
}

func placedTagDepartureUnder(tag, moved surfacegeom.Surface, delta r3.Transform, verts []r3.Vec,
	reach float64, tagTrue func() bool) (float64, bool) {
	linear, err := massmoment.PlacementRotation(delta)
	if err != nil {
		return 0, false
	}
	charge, err := massmoment.MapChargeOf(linear)
	if err != nil {
		return 0, false
	}
	translation, ok := massmoment.ExactVec(delta.Translation())
	if !ok {
		return 0, false
	}
	return placedTagDeparture(tag, moved, linear, translation, charge.Stretch, verts, reach, tagTrue)
}

// PlacedTagDepartureBy is PlacedTagDeparture for a placement given as the exact
// rational linear map and translation, with e the orthonormality defect of the
// linear map. moved is the float image of tag; its distance to the exact image
// under linear and translation is what the charge covers, so the placement
// the copy denotes may differ from the float one that produced moved. An
// exactly orthogonal rational rotation passes e = 0 (the 4e and 2e terms then
// vanish and a and P cover the float rounding and the gap between the float
// delta and the rotation). A defect above the
// stated range, or a non-finite one, keeps no bound.
func PlacedTagDepartureBy(tag, moved surfacegeom.Surface, linear [3][3]*big.Rat, translation [3]*big.Rat,
	e float64, verts []r3.Vec, reach float64) (float64, bool) {
	return placedTagDeparture(tag, moved, linear, translation, e, verts, reach, nil)
}

// TagOnCapPlane reports whether tag is a Plane lying exactly on the plane that
// face's CapRecord denotes. A producer rounds the tag's origin, so a zero
// AxialDelta, which is relative to the record, does not say this.
func TagOnCapPlane(face *topo.Face, tag surfacegeom.Surface) bool {
	plane, ok := tag.(surfacegeom.Plane)
	if !ok {
		return false
	}
	exact, ok := capplane.OfFace(face)
	return ok && exact.HoldsFrame(plane.Frame)
}

// groupOnCapPlane is TagOnCapPlane for a group's cap record and source tag.
func groupOnCapPlane(record *topo.CapRecord, axial float64, hasAxial bool, tag surfacegeom.Surface) func() bool {
	return func() bool {
		return TagOnCapPlane(&topo.Face{CapRecord: record, AxialDelta: axial, HasAxialDelta: hasAxial}, tag)
	}
}

// placedTagDeparture is PlacedTagDepartureBy. tagTrue, when not nil, reports
// whether the source tag is the true plane of its face. Where it is, a Plane
// whose moved tag is the exact image plane states zero (samePlaneImage).
func placedTagDeparture(tag, moved surfacegeom.Surface, linear [3][3]*big.Rat, translation [3]*big.Rat,
	e float64, verts []r3.Vec, reach float64, tagTrue func() bool) (float64, bool) {
	if !(e <= placedTagMaxDefect) {
		return 0, false
	}
	switch t := tag.(type) {
	case surfacegeom.Plane:
		m, isPlane := moved.(surfacegeom.Plane)
		if !isPlane {
			return 0, false
		}
		a := max(imageGap(linear, t.Frame.U(), m.Frame.U()), imageGap(linear, t.Frame.V(), m.Frame.V()))
		p := pointGap(linear, translation, t.Frame.Origin(), m.Frame.Origin())
		if a == 0 && e == 0 {
			// The moved frame vectors are the exact images under an exactly
			// orthogonal map, so the moved plane is parallel to the exact image
			// plane, and only the origin's gap along the normal moves it.
			p = min(p, offsetAlong(linear, translation, t.Frame.Origin(), m.Frame.Origin(),
				m.Frame.U(), m.Frame.V(), false))
		}
		out := proofbound.AbsSumUpper(proofbound.ProductUpper(8, a), proofbound.ProductUpper(4, e), p)
		if out != 0 && tagTrue != nil && samePlaneImage(linear, translation, t.Frame, m.Frame) && tagTrue() {
			return 0, true
		}
		return out, true
	case surfacegeom.Cylinder:
		m, isCyl := moved.(surfacegeom.Cylinder)
		if !isCyl {
			return 0, false
		}
		a := imageGap(linear, t.Axis, m.Axis)
		p := pointGap(linear, translation, t.Origin, m.Origin)
		if a == 0 && e == 0 {
			// The moved axis is the exact image under an exactly orthogonal
			// map, so only the origin's gap across the axis moves the cylinder.
			p = min(p, offsetAlong(linear, translation, t.Origin, m.Origin, m.Axis, r3.Vec{}, true))
		}
		return curvedDeparture(tag, e, a, p, t.Origin, verts, reach)
	case surfacegeom.Sphere:
		m, isSphere := moved.(surfacegeom.Sphere)
		if !isSphere {
			return 0, false
		}
		return curvedDeparture(tag, e, 0, pointGap(linear, translation, t.Center, m.Center), t.Center, verts, reach)
	case surfacegeom.Torus:
		m, isTorus := moved.(surfacegeom.Torus)
		if !isTorus {
			return 0, false
		}
		return curvedDeparture(tag, e, imageGap(linear, t.Axis, m.Axis),
			pointGap(linear, translation, t.Center, m.Center), t.Center, verts, reach)
	}
	return 0, false
}

// PlacedBuiltDeparture returns the departure the tag of a built analytic face
// carries from its true surface when its body is placed by composed, and
// whether the tag keeps a stated bound at all
// (agent-docs/faceted-source-retention-design.md §3.5). unplaced is the face's
// tag in the same record built at the identity placement, placed its tag in the
// body placed by composed, and verts and reach the placed body's held mesh with
// the distance of any true boundary point from a held vertex.
//
// The placed body denotes its record carried through composed read as exact
// rationals, so its true surface is the exact image of unplaced under composed.
// The charge is PlacedTagDeparture's for that image: zero when every position
// parameter of placed is that exact image, and otherwise at least the rounding
// of the moved origin. Its D, the distance from unplaced's origin to any true
// point, is read from the placed mesh: a true point lies within far of the
// placed origin, which lies within the origin's rounding gap P of the exact
// image of unplaced's origin, and the inverse map stretches by at most
// 1/σ ≤ 2 for a defect up to 10⁻³, so D ≤ 2·(far + P).
//
// A plane built under a reflection is compared with its axes swapped back
// (unmirroredPlane).
//
// The two tags must be the same variant with equal radii; a mismatch, a Cone
// that is not its exact image under an exactly orthonormal map, and a
// placement PlacedTagDeparture declines keep no bound.
func PlacedBuiltDeparture(unplaced, placed surfacegeom.Surface, composed r3.Transform, verts []r3.Vec,
	reach float64) (float64, bool) {
	return PlacedBuiltDepartureWith(unplaced, placed, composed, massmoment.MapChargeOf, nil, verts, reach)
}

// PlacedBuiltDepartureWith is PlacedBuiltDeparture reading the map charge of composed's linear part through chargeOf.
// tagTrue is placedTagDeparture's, asked about unplaced.
func PlacedBuiltDepartureWith(unplaced, placed surfacegeom.Surface, composed r3.Transform,
	chargeOf func([3][3]*big.Rat) (massmoment.MapCharge, error), tagTrue func() bool,
	verts []r3.Vec, reach float64) (float64, bool) {
	linear, err := massmoment.PlacementRotation(composed)
	if err != nil {
		return 0, false
	}
	charge, err := chargeOf(linear)
	if err != nil {
		return 0, false
	}
	translation, ok := massmoment.ExactVec(composed.Translation())
	if !ok {
		return 0, false
	}
	var from, to r3.Vec
	switch u := unplaced.(type) {
	case surfacegeom.Plane:
		p, same := placed.(surfacegeom.Plane)
		if !same {
			return 0, false
		}
		from, to = u.Frame.Origin(), p.Frame.Origin()
		placed = unmirroredPlane(linear, u, p)
	case surfacegeom.Cylinder:
		p, same := placed.(surfacegeom.Cylinder)
		if !same || u.Radius != p.Radius {
			return 0, false
		}
		from, to = u.Origin, p.Origin
	case surfacegeom.Sphere:
		p, same := placed.(surfacegeom.Sphere)
		if !same || u.Radius != p.Radius {
			return 0, false
		}
		from, to = u.Center, p.Center
	case surfacegeom.Torus:
		p, same := placed.(surfacegeom.Torus)
		if !same || u.Major != p.Major || u.Minor != p.Minor {
			return 0, false
		}
		from, to = u.Center, p.Center
	case surfacegeom.Cone:
		p, same := placed.(surfacegeom.Cone)
		exact := same && charge.Stretch == 0 && u.Radius == p.Radius && u.HalfAngle == p.HalfAngle &&
			pointGap(linear, translation, u.Origin, p.Origin) == 0 && imageGap(linear, u.Axis, p.Axis) == 0
		return 0, exact
	default:
		return 0, false
	}
	far := farFrom(verts, to, reach)
	gap := pointGap(linear, translation, from, to)
	d := proofbound.ProductUpper(2, proofbound.AbsSumUpper(far, gap))
	return placedTagDeparture(unplaced, placed, linear, translation, charge.Stretch, nil, d, tagTrue)
}

// unmirroredPlane is p with its U and V axes swapped where that is nearer the
// image of u under linear. A record face is turned to its outward normal by that
// swap (prismrecord.Payload.CapFrame), so a build under a reflection swaps the
// axes of the unplaced frame. Both frames span one plane, and the face states
// its outward side for itself.
func unmirroredPlane(linear [3][3]*big.Rat, u, p surfacegeom.Plane) surfacegeom.Plane {
	gap := func(first, second r3.Vec) float64 {
		return max(imageGap(linear, u.Frame.U(), first), imageGap(linear, u.Frame.V(), second))
	}
	if gap(p.Frame.V(), p.Frame.U()) >= gap(p.Frame.U(), p.Frame.V()) {
		return p
	}
	frame, err := r3.NewFrame(p.Frame.Origin(), p.Frame.V(), p.Frame.U())
	if err != nil {
		return p
	}
	return surfacegeom.Plane{Frame: frame}
}

// offsetAlong bounds how far the exact image B·p + t of the point p lies from
// moved, measured only where it moves the surface. With across false it is
// the component along the normal u × v of a plane; with across true the
// component across the axis u of a cylinder. Every product is exact rational
// arithmetic; an exactly zero component answers 0, and a nonzero one rounds
// upward over a lower bound on the direction's length.
func offsetAlong(linear [3][3]*big.Rat, translation [3]*big.Rat, p, moved, u, v r3.Vec, across bool) float64 {
	coords := [3]float64{p.X, p.Y, p.Z}
	got := [3]float64{moved.X, moved.Y, moved.Z}
	var g [3]*big.Rat
	for i := range g {
		g[i] = new(big.Rat).Set(translation[i])
		for j := range coords {
			g[i].Add(g[i], pointPlaneMul(linear[i][j], ratOfPointPlane(coords[j])))
		}
		g[i].Sub(g[i], ratOfPointPlane(got[i]))
	}
	dir := ratVecOf(u)
	if !across {
		dir = ratCross(dir, ratVecOf(v))
	}
	length2 := ratDot(dir, dir)
	lengthLow := math.Nextafter(math.Sqrt(proofbound.RatFloatDown(length2)), 0)
	if !(lengthLow > 0) {
		return math.Inf(1)
	}
	var num float64
	if across {
		c := ratCross(g, dir)
		num2 := ratDot(c, c)
		if num2.Sign() == 0 {
			return 0
		}
		num = math.Nextafter(math.Sqrt(proofbound.RatFloatUp(num2)), math.Inf(1))
	} else {
		d := ratDot(g, dir)
		if d.Sign() == 0 {
			return 0
		}
		num = proofbound.RatFloatUp(d.Abs(d))
	}
	return proofbound.DivUpper(num, lengthLow)
}

// samePlaneImage reports whether moved is a plane with a coordinate-axis normal
// that is exactly the image of the plane of tag under p ↦ linear·p +
// translation. It compares the two point sets in rational arithmetic: the
// normals are parallel and the image of tag's origin lies on moved. A tilted
// plane is left to its charge.
func samePlaneImage(linear [3][3]*big.Rat, translation [3]*big.Rat, tag, moved r3.Frame) bool {
	image := func(v r3.Vec) [3]*big.Rat {
		in := ratVecOf(v)
		var out [3]*big.Rat
		for i := range out {
			out[i] = ratDot(linear[i], in)
		}
		return out
	}
	normal := ratCross(ratVecOf(moved.U()), ratVecOf(moved.V()))
	zeros := 0
	for _, c := range normal {
		if c.Sign() == 0 {
			zeros++
		}
	}
	if zeros != 2 {
		return false
	}
	for _, c := range ratCross(ratCross(image(tag.U()), image(tag.V())), normal) {
		if c.Sign() != 0 {
			return false
		}
	}
	gap := image(tag.Origin())
	at := ratVecOf(moved.Origin())
	for i := range gap {
		gap[i].Add(gap[i], translation[i])
		gap[i].Sub(gap[i], at[i])
	}
	return ratDot(gap, normal).Sign() == 0
}

func ratVecOf(v r3.Vec) [3]*big.Rat {
	return [3]*big.Rat{ratOfPointPlane(v.X), ratOfPointPlane(v.Y), ratOfPointPlane(v.Z)}
}

func ratCross(a, b [3]*big.Rat) [3]*big.Rat {
	var out [3]*big.Rat
	for i := range out {
		j, k := (i+1)%3, (i+2)%3
		out[i] = new(big.Rat).Sub(pointPlaneMul(a[j], b[k]), pointPlaneMul(a[k], b[j]))
	}
	return out
}

func ratDot(a, b [3]*big.Rat) *big.Rat {
	out := new(big.Rat)
	for i := range a {
		out.Add(out, pointPlaneMul(a[i], b[i]))
	}
	return out
}

// farFrom bounds the distance from origin to any true point: reach plus the distance of the farthest vertex. A
// true point lies within reach of a held vertex. No vertices leave reach itself.
//
// The floats only pick which vertices to measure exactly. Each float squared distance is within a relative 1e-12 of
// the true one while the largest is a normal number, so the farthest vertex is always among those kept.
func farFrom(verts []r3.Vec, origin r3.Vec, reach float64) float64 {
	if len(verts) == 0 {
		return reach
	}
	square := func(v r3.Vec) float64 {
		x, y, z := v.X-origin.X, v.Y-origin.Y, v.Z-origin.Z
		return x*x + y*y + z*z
	}
	top := 0.0
	for _, v := range verts {
		top = max(top, square(v)) // max keeps a NaN, so the gate below sees one
	}
	floor := top * (1 - 1e-12)
	if !(top >= 1e-200 && top <= math.MaxFloat64) {
		floor = -1 // under or past the normal range: measure every vertex
	}
	farthest := 0.0
	for _, v := range verts {
		if d := square(v); d < floor {
			continue
		}
		farthest = max(farthest, proofbound.DvLenUpper(proofbound.HeldDelta(v, origin)))
	}
	return proofbound.AbsSumUpper(reach, farthest)
}

// curvedDeparture is the Cylinder, Sphere and Torus charge of
// PlacedTagDeparture: 4e for the normal map plus the held term of the
// displacement 2·(P + (a + 2e)·D).
func curvedDeparture(tag surfacegeom.Surface, e, a, p float64, origin r3.Vec, verts []r3.Vec,
	reach float64) (float64, bool) {
	// D is read only where the axis or the map moved: a translation or a signed permutation skips the vertices.
	turn, far := proofbound.AbsSumUpper(a, 2*e), 0.0
	if turn > 0 {
		far = farFrom(verts, origin, reach)
	}
	shift := proofbound.AbsSumUpper(p, proofbound.ProductUpper(turn, far))
	term, ok := HeldNormalTerm(tag, proofbound.ProductUpper(2, shift), 0)
	if !ok {
		return 0, false
	}
	return proofbound.AbsSumUpper(proofbound.ProductUpper(4, e), term), true
}

// imageGap bounds the distance of the float image moved from the exact image
// of the direction w under the linear map: B·w with B and w read as rationals.
func imageGap(linear [3][3]*big.Rat, w, moved r3.Vec) float64 {
	return pointGap(linear, [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)}, w, moved)
}

// pointGap bounds the distance of the float image moved from the exact image
// B·p + t of the point p, with B, t and p read as rationals.
func pointGap(linear [3][3]*big.Rat, translation [3]*big.Rat, p, moved r3.Vec) float64 {
	coords := ratVecOf(p)
	got := [3]float64{moved.X, moved.Y, moved.Z}
	gap := 0.0
	var term big.Rat
	for i := range got {
		gap = max(gap, proofbound.RatAbsDiff(imageCoord(linear[i], translation[i], coords, &term), got[i]))
	}
	return proofbound.Radius3D(gap)
}

// imageCoord is the exact value of row·coords + t, in lowest terms. term is
// caller scratch for one product and holds no result afterwards.
func imageCoord(row [3]*big.Rat, t *big.Rat, coords [3]*big.Rat, term *big.Rat) *big.Rat {
	exact := new(big.Rat).Set(t)
	for j := range coords {
		proofarith.AddRat(exact, exact, proofarith.MulRat(term, row[j], coords[j]))
	}
	return exact
}
