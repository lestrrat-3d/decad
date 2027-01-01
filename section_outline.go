package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/decad/internal/outlineclear"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// SectionOutline is the closed outlines where a body's tessellation meets a
// plane (agent-docs/section-outline-design.md). It is a reading of the mesh,
// not of the exact solid, and it is not a sketch: nothing in it can enter a
// feature as an exact profile. [Body.SectionOutline] returns one for a body,
// and [MeshBody.Section] one for a mesh body, whose triangles are its own
// boundary.
type SectionOutline struct {
	// Plane is the cutting plane. Its normal decides each outline's direction.
	Plane r3.Frame
	// Loops are the closed polylines, in world coordinates in millimetres, the
	// last point joining the first. An outer loop runs counter-clockwise seen
	// from the tip of the plane's normal and a hole runs clockwise.
	Loops [][]r3.Vec
	// OffSurface bounds how far every point of every loop lies from the body's
	// true boundary and from the plane: the mesh's proven displacement bound
	// plus the rounding of the cut's own arithmetic.
	OffSurface units.Value
}

// PolygonArea returns the area the loops enclose, an outer loop counted
// positive and a hole negative. It is the area of the polygons, so it differs
// from the true section's area by an amount OffSurface does not bound: the true
// section can differ in outline by far more than OffSurface where the plane
// meets the surface at a shallow angle.
func (s SectionOutline) PolygonArea() units.Value {
	normal := s.Plane.N()
	total := 0.0
	for _, loop := range s.Loops {
		total += (meshslice.Outline{Points: loop}).Area(normal)
	}
	return units.SquareMillimeters(total)
}

// SectionRegion is one material region of a section outline: an outer loop and
// the holes directly inside it (agent-docs/section-outline-design.md §8).
type SectionRegion struct {
	// Outer runs counter-clockwise seen from the tip of the plane's normal.
	Outer []r3.Vec
	// Holes each run clockwise seen from the tip of the plane's normal.
	Holes [][]r3.Vec
}

// Regions groups the outline's loops into regions with holes
// (agent-docs/section-outline-design.md §8). A counter-clockwise loop seen
// from the tip of the plane's normal is an outer loop and a clockwise loop a
// hole, and each loop's parent is the smallest loop containing it. Regions
// come one per outer loop in Loops order, each with its direct holes in Loops
// order, so an island in a hole is a region of its own. The loops are copied
// unchanged.
//
// It is a pure reading of the loops' stored points, decided exactly in the
// plane's coordinates. Consecutive equal points are ignored, and a loop whose
// points are all collinear seen along the normal encloses nothing and joins no
// region. Loops that share a point, with each other or with themselves beyond
// the common end of adjacent segments, are ErrUnsupported: move the plane off
// the touching vertex. An outer loop inside an odd number of loops, or a hole
// inside an even number, is ErrUnsupported too: an outer loop directly inside
// an outer loop, a hole directly inside a hole, or a hole outside every outer
// loop. No loops give no regions and no error.
//
// A nil context, an invalid plane or a point that is not finite is
// ErrDegenerate, and a canceled context returns its error. The context is
// taken because the nesting search can be quadratic in the number of loops.
func (s SectionOutline) Regions(ctx context.Context) ([]SectionRegion, error) {
	if ctx == nil || !s.Plane.IsValid() {
		return nil, fmt.Errorf(`%w: section regions need a context and a valid plane`, ErrDegenerate)
	}
	for _, loop := range s.Loops {
		for _, p := range loop {
			if !proofbound.FiniteVec(p) {
				return nil, fmt.Errorf(`%w: a loop point is not finite`, ErrDegenerate)
			}
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if len(s.Loops) == 0 {
		return nil, nil
	}
	found, err := meshslice.Regions(ctx, s.Plane.Origin(), s.Plane.N(), s.Plane.U(), s.Loops)
	if errors.Is(err, meshslice.ErrNesting) {
		return nil, fmt.Errorf(`%w: %s`, ErrUnsupported, err)
	}
	if err != nil {
		return nil, err
	}
	out := make([]SectionRegion, len(found))
	for i, r := range found {
		out[i].Outer = slices.Clone(s.Loops[r.Outer])
		for _, h := range r.Holes {
			out[i].Holes = append(out[i].Holes, slices.Clone(s.Loops[h]))
		}
	}
	return out, nil
}

// SectionOutline cuts this solid's verified tessellation with plane and returns
// the closed outlines of the cut (agent-docs/section-outline-design.md). It
// reaches bodies [Body.Section] refuses, a mesh Boolean result among them, and
// states the result as a reading of the mesh: each point of each loop lies
// within OffSurface of the body's true boundary, and the loops are exact for
// the mesh up to rounding. A plane that misses the body gives no loop.
//
// A point of the mesh on the plane counts as on the side of the plane's
// normal, so a plane through a face reads as the cut just behind it along the
// normal. tol is the positive tessellation chord tolerance. Retired bodies
// remain readable. A nil body or context, or an invalid plane, is ErrDegenerate.
// A sheet or unsound solid is ErrNotSolid, a mesh whose boundary is not verified
// or whose cut does not close is ErrUnsupported, and a canceled context returns
// its error. The boundary counts as not verified while a check left to
// [Document.Verify] is unrun, so call Verify first on such a body
// ([Mesh.BoundaryVerified]).
func (b *Body) SectionOutline(ctx context.Context, plane r3.Frame, tol units.Value) (SectionOutline, error) {
	if b == nil || b.n.Doc == nil || ctx == nil || !plane.IsValid() {
		return SectionOutline{}, fmt.Errorf(`%w: a section outline needs a body, context and valid plane`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return SectionOutline{}, err
	}
	if b.Kind() != BodySolid || !b.IsSolid() {
		return SectionOutline{}, fmt.Errorf(`%w: a section outline needs a sound solid`, ErrNotSolid)
	}
	b, err := b.chamferMesh(ctx)
	if err != nil {
		return SectionOutline{}, err
	}
	if b.boxCarved() {
		b = b.proven(ctx) // its mesh floor and slab bounds are read off the shape that is sliced
	}
	mesh, err := readerMesh(ctx, b, tol, VerifyBoundary)
	var floorErr *MeshBoundError
	if errors.As(err, &floorErr) {
		// A faceted body refuses a tolerance below its mesh bound, but the
		// section may touch only facets that carry less. Read the held
		// mesh at its floor and judge the tolerance against the slab below.
		if b.severalPipes() { // the floor and the slab bounds are those of the ordinary mesh
			if b, err = b.pipesOrdinary(ctx); err != nil {
				return SectionOutline{}, err
			}
		}
		mesh, err = readerMesh(ctx, b, floorErr.Floor(), VerifyBoundary)
		if err != nil {
			return SectionOutline{}, errors.Join(floorErr, err)
		}
	} else {
		floorErr = nil
	}
	if err != nil {
		return SectionOutline{}, err
	}
	surface, err := mesh.n.SurfaceBound(ctx)
	if err != nil {
		return SectionOutline{}, err
	}
	if !mesh.n.BoundaryOK || proofbound.IsNonFinite(surface) || surface < 0 {
		return SectionOutline{}, fmt.Errorf(`%w: a section outline needs a verified finite mesh boundary bound`, ErrUnsupported)
	}
	outlines, dist, err := meshslice.Slice(ctx, mesh.n.Vertices, mesh.n.Triangles, plane.Origin(), plane.N())
	if errors.Is(err, meshslice.ErrOpen) {
		return SectionOutline{}, fmt.Errorf(`%w: %s`, ErrUnsupported, err)
	}
	if err != nil {
		return SectionOutline{}, err
	}
	scale := max(meshslice.MaxAbs(outlines), mesh.vertexScale())
	o := plane.Origin()
	scale = max(scale, o.X, o.Y, o.Z, -o.X, -o.Y, -o.Z)
	bound := surface
	// A cavity record states no mesh. The local and late bounds read the facets' own record, which is the record of
	// the mesh Boolean that its meshes come from. meshReadCavity names the cavities read this way.
	record := b
	if meshReadCavity(b) {
		mesh, cavity, err := b.meshShape(ctx)
		if err != nil {
			return SectionOutline{}, err
		}
		if cavity {
			record = mesh
		}
	}
	local, ok := sectionLocalBound(ctx, record, mesh, surface, dist, scale, plane)
	if err := ctx.Err(); err != nil {
		return SectionOutline{}, err
	}
	if ok {
		bound = min(bound, local)
	}
	if floorErr != nil && (!ok || bound > tol.Base()) {
		late, err := record.lateBound(ctx, floorErr, mesh)
		if err != nil {
			return SectionOutline{}, err
		}
		if late < floorErr.Floor().Base() {
			held := mesh.n
			held.Bound = late // of the whole boundary, as the outline states
			if surface, err = held.SurfaceBound(ctx); err != nil {
				return SectionOutline{}, err
			}
			bound = min(bound, surface)
		} else if !ok {
			return SectionOutline{}, floorErr
		}
	}
	if floorErr != nil && bound > tol.Base() {
		return SectionOutline{}, decaderr.NewMeshBoundError(tol.Base(), bound)
	}
	out := SectionOutline{Plane: plane, OffSurface: units.Millimeters(sectionRoundingUp(bound, scale))}
	out.Loops = slices.Grow(out.Loops, len(outlines))
	for _, outline := range outlines {
		out.Loops = append(out.Loops, outline.Points)
	}
	return out, nil
}

// sectionLocalBound is the bound a faceted body's cut states from the facets the plane can reach and from the mesh's
// surface patches, and whether the body's payload states one for the mesh that was cut. It reads the payload's record, so a mesh restated at the floor,
// which carries none of its own, gets the same reading. The caller keeps the smaller of this and the mesh's own
// bound, which is no more than the payload's boundary bound on a mesh restated at it. Every patch counts with its own bound,
// wherever it lies. A held mesh restated under Refine's surface bounds, one whose patches are not all listed, and one
// with a patch that has no bound have no local reading (agent-docs/section-outline-design.md §6).
func sectionLocalBound(ctx context.Context, b *Body, mesh *Mesh, surface float64, dist []float64,
	scale float64, plane r3.Frame) (float64, bool) {
	fp, ok := ownNode(b).ReadPayload().(facetedrecord.Payload)
	if !ok || surface != mesh.n.Bound || topo.PartialSurface(mesh.n.Surface) || fp.SurfaceBounds() != nil ||
		!slices.Equal(mesh.n.Triangles, fp.Tris) || !slices.Equal(mesh.n.Vertices, fp.Verts) {
		return 0, false
	}
	patches, ok := topo.StatedPatches(ctx, mesh.n.Surface)
	if !ok {
		return 0, false
	}
	round := func(delta float64) float64 { return sectionRoundingUp(delta, scale) }
	var witness func(int, float64, float64) float64
	if w := fp.SectionWallRecord(); w != nil && len(w.Edits) == 4 && plane.N() == (r3.Vec{Z: 1}) {
		witness = wallSectionWitness(ctx, fp, w, plane.Origin().Z)
	}
	local, ok := facetedrecord.SlabFacetBound(dist, fp.Tris, fp.VertexBound, round, witness)
	for _, p := range patches {
		local = max(local, p.Bound)
	}
	return local, ok
}

// vertexScale is the largest absolute coordinate of the mesh's vertices. A mesh
// is immutable, so the first call reads them (meshslice.VertexMaxAbs) and the
// handle keeps the answer in scale. It is in root because it owns that field.
func (m *Mesh) vertexScale() float64 {
	m.scaleOnce.Do(func() { m.scale = meshslice.VertexMaxAbs(m.n.Vertices) })
	return m.scale
}

// sectionRoundingUp returns a float no less than bound plus eight units of
// float64 rounding at the coordinate scale, the allowance for the arithmetic of
// one cut point: a product, a difference and a sum of coordinates at that
// scale.
func sectionRoundingUp(bound, scale float64) float64 {
	const eps = 1.0 / (1 << 52)
	sum := new(big.Rat).Add(proofarith.FloatRat(bound), proofarith.FloatRat(8*eps*scale))
	return proofbound.RatFloatUp(sum)
}

// sectionPlaneTolerance is how far two outlines' planes may differ and still
// be one plane: millimetres in the origin, and the same number in each
// component of the unit axes.
const sectionPlaneTolerance = 1e-9

// SectionClearance is the least distance between the material two
// [SectionOutline] values enclose in their shared plane, read from their
// polylines (agent-docs/section-outline-design.md §5).
type SectionClearance struct {
	// Distance is the polyline clearance in millimetres, zero when Overlaps is
	// true or the outlines touch. Its Bound is the sum of both outlines'
	// OffSurface, the rounding of the arithmetic and the plane tolerance, so
	// the true clearance of the sections lies within Value +/- Bound only to
	// the extent OffSurface does (see Lower).
	Distance Measurement
	// A is the point of the first outline's loops, and B the point of the
	// second's, that attain Distance. Both are in world millimetres. Where
	// the outlines cross or one lies inside the other they are one point.
	A, B r3.Vec
	// Overlaps is true when a loop of one outline properly crosses a loop of
	// the other, or a loop of one lies strictly inside the other's material.
	// Outlines that merely touch or coincide read Distance zero with Overlaps
	// false.
	Overlaps bool
}

// Lower returns the smallest clearance the reading allows: Distance less its
// Bound, and not below zero. A caller may read a certified gap from the
// outlines only when Lower is positive. Lower is zero when Overlaps is true.
func (c SectionClearance) Lower() units.Value {
	if c.Overlaps {
		return units.Millimeters(0)
	}
	return units.Millimeters(math.Max(0, c.Distance.Value.Base()-c.Distance.Bound.Base()))
}

// Clearance returns the least distance between the material region this
// outline encloses and the one other encloses, both seen in the one plane
// (agent-docs/section-outline-design.md §5). Outer loops enclose material and
// holes remove it. When the regions overlap the clearance is zero and
// Overlaps is true; otherwise it is the least distance between any two
// segments of the two outlines, found with bounding-box trees so that two
// outlines of thousands of segments take milliseconds.
//
// The Bound of the reading is the sum of both outlines' OffSurface plus the
// rounding of the arithmetic. It bounds how far the loop points lie from the
// true surface. It does not bound how far the true sections' outlines lie
// from the loops where the plane meets the surface at a shallow angle
// (section-outline design §2), and a gap is certified only when Lower is
// positive.
//
// The two outlines' planes must be the same frame: origin, U and V agree
// within 1e-9 (millimetres in the origin, and in each component of the
// unit axes). Otherwise, an outline without a loop, a loop of fewer than three
// points or a point that is not finite, the result is ErrDegenerate. Finite
// points so far apart that the arithmetic overflows give ErrNotFinite.
func (s SectionOutline) Clearance(other SectionOutline) (SectionClearance, error) {
	if !s.Plane.IsValid() || !s.Plane.Equal(other.Plane, sectionPlaneTolerance) {
		return SectionClearance{}, fmt.Errorf(`%w: section outlines must lie in the same plane`, ErrDegenerate)
	}
	for _, check := range []error{outlineclear.Check(`the first outline`, s.Loops), outlineclear.Check(`the second outline`, other.Loops)} {
		if check != nil {
			return SectionClearance{}, fmt.Errorf(`%w: %s`, ErrDegenerate, check)
		}
	}
	offA, offB := s.OffSurface.Base(), other.OffSurface.Base()
	if !(offA >= 0) || !(offB >= 0) || math.IsInf(offA, 0) || math.IsInf(offB, 0) {
		return SectionClearance{}, fmt.Errorf(`%w: an outline's OffSurface must be finite and not negative`, ErrDegenerate)
	}
	scale := math.Max(proofbound.VecMaxAbs(s.Plane.Origin()), proofbound.VecMaxAbs(other.Plane.Origin()))
	for _, loops := range [2][][]r3.Vec{s.Loops, other.Loops} {
		for _, loop := range loops {
			for _, p := range loop {
				scale = math.Max(scale, proofbound.VecMaxAbs(p))
			}
		}
	}
	// ctx is not a parameter of a pure reading; the search is bounded by the
	// outlines' size and takes milliseconds at thousands of segments.
	res, err := outlineclear.Clearance(context.Background(), s.Plane.Origin(), s.Plane.U(), s.Plane.V(), s.Loops, other.Loops)
	if err != nil {
		return SectionClearance{}, err
	}
	bound := clearanceBound(offA, offB, scale)
	if math.IsInf(bound, 0) || math.IsNaN(bound) || math.IsInf(res.Distance, 0) || math.IsNaN(res.Distance) {
		return SectionClearance{}, fmt.Errorf(`%w: the clearance is not finite`, ErrNotFinite)
	}
	return SectionClearance{
		Distance: Measurement{Value: units.Millimeters(res.Distance), Exactness: Approximate, Bound: units.Millimeters(bound)},
		A:        res.A,
		B:        res.B,
		Overlaps: res.Overlap,
	}, nil
}

// clearanceBound returns a float no less than offA + offB, thirty-two units of
// float64 rounding at the coordinate scale (the projection of a point, a
// difference, a product and a square root), and the plane tolerance's effect
// on a point at that scale: sectionPlaneTolerance in the origin and in each
// axis component, which moves a point by at most 4 tolerances times the scale
// plus one.
func clearanceBound(offA, offB, scale float64) float64 {
	const eps = 1.0 / (1 << 52)
	sum := new(big.Rat).Add(proofarith.FloatRat(offA), proofarith.FloatRat(offB))
	sum.Add(sum, proofarith.FloatRat(32*eps*scale))
	sum.Add(sum, proofarith.FloatRat(sectionPlaneTolerance*(4*scale+1)))
	return proofbound.RatFloatUp(sum)
}

func wallSectionWitness(ctx context.Context, fp facetedrecord.Payload, w *facetedrecord.SectionWalls, z float64) func(int, float64, float64) float64 {
	cache := make(map[int][][2]r3.Vec)
	return func(i int, delta, reach float64) float64 {
		t, g := fp.Tris[i], fp.Src[i]
		if len(w.Faces[g]) == 0 || w.Reach >= delta || ctx.Err() != nil {
			return delta
		}
		line, ok := meshslice.HorizontalChord([3]r3.Vec{fp.Verts[t[0]], fp.Verts[t[1]], fp.Verts[t[2]]}, z)
		if !ok || !wallSectionClear(ctx, w, line, reach) {
			return delta
		}
		if _, seen := cache[g]; !seen {
			cache[g] = nil
			for _, f := range w.Faces[g] {
				if ctx.Err() != nil {
					return delta
				}
				if chord, crosses := meshslice.HorizontalChord(f, z); crosses {
					cache[g] = append(cache[g], chord)
				}
			}
		}
		for _, old := range cache[g] {
			if ctx.Err() != nil {
				break
			}
			if !meshbool.BoxesOverlap(facetedrecord.SectionWallBox(line, delta), facetedrecord.SectionWallBox(old, 0)) {
				continue
			}
			d := max(wallChordWitness(line[0], old), wallChordWitness(line[1], old))
			scale := max(meshslice.VertexMaxAbs(line[:]), meshslice.VertexMaxAbs(old[:]))
			delta = min(delta, proofbound.AbsSumUpper(w.Reach, d, sectionRoundingUp(0, scale)))
		}
		return delta
	}
}

func wallSectionClear(ctx context.Context, w *facetedrecord.SectionWalls, line [2]r3.Vec, reach float64) bool {
	box := facetedrecord.SectionWallBox(line, reach)
	if box[0].Z <= w.Above {
		return false
	}
	for _, tree := range w.Edits {
		if hit, err := tree.OverlapsContext(ctx, box); hit || err != nil {
			return false
		}
	}
	return true
}

// The float projection only picks a parameter in the closed chord.
func wallChordWitness(p r3.Vec, line [2]r3.Vec) float64 {
	v := line[1].Sub(line[0])
	t := 0.0
	if n := v.Dot(v); n > 0 {
		t = min(1, max(0, v.Dot(p.Sub(line[0]))/n))
	}
	u, _ := proofarith.DyOf(t) // A nonfinite projection lifts to zero, the first endpoint.
	a, b := proofarith.DyVec(line[0]), proofarith.DyVec(line[1])
	q := proofarith.DvAdd(a, proofarith.DvScale(proofarith.DvSub(b, a), u))
	return proofbound.DvLenUpper(proofarith.DvSub(proofarith.DyVec(p), q))
}
