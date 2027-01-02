// Package stepbrep reads the solids of a STEP model into a triangle mesh
// (agent-docs/format-io-design.md). It reads plane, cylinder, cone, sphere and
// torus faces with line or circle edges. A FACETED_BREP uses planar polygons.
// Sphere and torus faces are cut into grids at the chord the caller reads at.
package stepbrep

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/ctxpoll"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/polytri"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// faceOuterBound is the STEP entity name of a face's outer bound.
const faceOuterBound = "FACE_OUTER_BOUND"

// ErrMalformed marks a model whose entities do not form the B-rep they claim.
var ErrMalformed = errors.New("stepbrep: malformed B-rep")

// ErrTooLarge marks a model that triangulates to more than the limit.
var ErrTooLarge = errors.New("stepbrep: too many triangles")

// Mesh is the triangulated solids, millimetres, vertices welded by coordinate.
type Mesh struct {
	Vertices  []r3.Vec
	Triangles [][3]int
	// FaceOf is nil from Read, ReadAtTolerance, ReadWithLimits and ReadItems, and from ReadWithTopology holds, for
	// each triangle, the position in Topology.Faces of the face it was cut from.
	FaceOf []int
	// EdgeVertices is nil except from ReadWithTopology, where it holds, for each Topology.Edges entry, the Vertices
	// indices of the edge's points from its start vertex to its end vertex.
	EdgeVertices [][]int
}

type reader struct {
	m        *stepread.Model
	scale    float64
	limit    int
	chord    float64
	vertices []r3.Vec
	index    map[[3]float64]int
	tris     [][3]int
	// samples caches each EDGE_CURVE's points from its start to its end, so two
	// faces that share an edge place the same points on it.
	samples map[int]edgeSampling
	// facePoints counts the points the face being read has placed in its rings,
	// rows and grid (charge).
	facePoints int
	// facetWork is the remaining charge for compact polygon bounds.
	facetWork int
	// faceOf, when not nil, records for each triangle the walk position of the
	// face that placed it; faces counts the faces walked so far
	// (ReadWithTopology).
	faceOf []int
	faces  int
	// sense is the face-sense sum, one for every face to reuse its storage.
	sense proof.DyAcc
	// seams holds the EDGE_CURVEs left out of a sphere cap's rim (seamlessRing).
	// They bound nothing, so the mesh holds no chain of vertices along them.
	seams map[int]bool
	// angleUnit is planeAngleUnit's size in radians, zero until a cone is read.
	angleUnit float64
}

// room is the most points a face can place whose triangles still fit the
// remaining budget: a ring of n points gives at least n − 2 triangles.
func (r *reader) room() int {
	return r.limit - len(r.tris) + 2
}

// charge counts n more points placed by the face being read and refuses with
// ErrTooLarge, before they are allocated, when the face's points pass room. A
// face whose triangles fit never passes it, so the check only refuses a face
// that would fail the triangle limit later, after holding its points.
func (r *reader) charge(n int) error {
	if n > r.room()-r.facePoints {
		return fmt.Errorf("%w: a face places more points than %d triangles can hold", ErrTooLarge, r.limit)
	}
	r.facePoints += n
	return nil
}

// Read triangulates every solid of the model. limit is the most triangles it
// accepts.
func Read(ctx context.Context, m *stepread.Model, limit int) (Mesh, error) {
	return ReadAtTolerance(ctx, m, limit, DefaultChord)
}

// ReadAtTolerance triangulates the model with a circular-edge chord in mm.
func ReadAtTolerance(ctx context.Context, m *stepread.Model, limit int, chord float64) (Mesh, error) {
	return ReadWithLimits(ctx, m, limit, math.MaxInt64, chord)
}

// BytesPerTriangle is the memory the limit charges for each triangle: one
// vertex (24 bytes) and one index triple (24 bytes).
const BytesPerTriangle = 48

// BytesPerElement is the memory of one mesh vertex or index triple.
const BytesPerElement = 24

// ReadWithLimits triangulates like ReadAtTolerance and also refuses a mesh whose
// estimated size exceeds maxBytes, charging [BytesPerTriangle] per triangle. The
// byte limit becomes a triangle limit, and a circular edge's sample count is
// checked against it before the samples are allocated. It refuses an assembly
// ([AssemblyEntity]) and reads every solid and surface model, in ascending
// entity number, through [ReadItems].
func ReadWithLimits(ctx context.Context, m *stepread.Model, limit int, maxBytes int64, chord float64) (Mesh, error) {
	r, err := readModel(ctx, m, limit, maxBytes, chord, false)
	if err != nil {
		return Mesh{}, err
	}
	return Mesh{Vertices: r.vertices, Triangles: r.tris}, nil
}

// readModel is ReadWithLimits returning its reader, which records each triangle's face when record is set.
func readModel(ctx context.Context, m *stepread.Model, limit int, maxBytes int64, chord float64, record bool) (*reader, error) {
	// The argument checks come first: LengthScale would panic on a nil model.
	if _, err := triangleLimit(m, 1, limit, maxBytes, chord); err != nil {
		return nil, err
	}
	ids := sortedIDs(m) // one sort for the unit, assembly and item passes
	scale, err := lengthScale(m, ids)
	if err != nil {
		return nil, err
	}
	if name := assemblyEntity(m, ids); name != "" {
		return nil, fmt.Errorf("%w: the file places its shapes as an assembly (%s), and placements are not read, so the parts would sit at their own origins",
			decaderr.ErrUnsupported, name)
	}
	var items []int
	for _, id := range ids {
		if isItem(m.Entities[id].Name) {
			items = append(items, id)
		}
	}
	if len(items) == 0 {
		return nil, fmt.Errorf("%w: the model holds no solid or surface model", ErrMalformed)
	}
	return readItems(ctx, m, scale, items, limit, maxBytes, chord, record)
}

// isItem reports whether an entity name is one ReadItems reads.
func isItem(name string) bool {
	switch name {
	case "MANIFOLD_SOLID_BREP", entityFacetedBrep, "BREP_WITH_VOIDS", "SHELL_BASED_SURFACE_MODEL":
		return true
	}
	return false
}

// triangleLimit checks ReadWithLimits's arguments and a positive, finite
// scale, and returns the triangle limit the byte limit leaves.
func triangleLimit(m *stepread.Model, scale float64, limit int, maxBytes int64, chord float64) (int, error) {
	if m == nil || limit <= 0 || maxBytes <= 0 || math.IsNaN(chord) || math.IsInf(chord, 0) || chord <= 0 ||
		!(scale > 0) || math.IsInf(scale, 0) {
		return 0, fmt.Errorf("%w: invalid model, scale, limit or chord", decaderr.ErrDegenerate)
	}
	if byBytes := maxBytes / BytesPerTriangle; byBytes < int64(limit) {
		if byBytes == 0 {
			return 0, fmt.Errorf("%w: byte limit %d holds no triangle", ErrTooLarge, maxBytes)
		}
		limit = int(byBytes)
	}
	return limit, nil
}

// ReadItems triangulates exactly the listed entities, in the given order, at a
// length scale of scale millimetres per file unit. Each is a
// MANIFOLD_SOLID_BREP, FACETED_BREP, BREP_WITH_VOIDS or SHELL_BASED_SURFACE_MODEL,
// else ErrMalformed. Each call welds and samples afresh, and runs no assembly check.
// The arguments are checked as ReadWithLimits checks them.
func ReadItems(ctx context.Context, m *stepread.Model, scale float64, items []int, limit int, maxBytes int64, chord float64) (Mesh, error) {
	r, err := readItems(ctx, m, scale, items, limit, maxBytes, chord, false)
	if err != nil {
		return Mesh{}, err
	}
	return Mesh{Vertices: r.vertices, Triangles: r.tris}, nil
}

// readItems is ReadItems returning its reader, which records each triangle's face when record is set.
func readItems(ctx context.Context, m *stepread.Model, scale float64, items []int, limit int, maxBytes int64, chord float64,
	record bool) (*reader, error) {
	limit, err := triangleLimit(m, scale, limit, maxBytes, chord)
	if err != nil {
		return nil, err
	}
	r := &reader{m: m, scale: scale, limit: limit, chord: chord, facetWork: limit, index: map[[3]float64]int{}, samples: map[int]edgeSampling{}}
	if record {
		r.faceOf = []int{}
	}
	for _, id := range items {
		if err := r.item(ctx, id); err != nil {
			return nil, err
		}
	}
	return r, nil
}

// item reads the shells of one solid or surface model.
func (r *reader) item(ctx context.Context, id int) error {
	e, ok := r.m.Entities[id]
	if !ok {
		return fmt.Errorf("%w: item #%d is not defined", ErrMalformed, id)
	}
	switch e.Name {
	case "SHELL_BASED_SURFACE_MODEL":
		if len(e.Params) < 2 {
			return fmt.Errorf("%w: #%d has no shells", ErrMalformed, id)
		}
		shells, ok := e.Params[1].(stepread.List)
		if !ok || len(shells) == 0 {
			return fmt.Errorf("%w: #%d has no shells", ErrMalformed, id)
		}
		for _, shell := range shells {
			if err := r.shell(ctx, shell, false); err != nil {
				return err
			}
		}
		return nil
	case entityFacetedBrep:
		return walkFacetedShell(r.m, e, &r.facetWork, func(v stepread.Value, flipped bool) error {
			return r.visitFace(ctx, v, flipped)
		})
	case "MANIFOLD_SOLID_BREP":
		if len(e.Params) < 2 {
			return fmt.Errorf("%w: #%d has no shell", ErrMalformed, id)
		}
		return r.shell(ctx, e.Params[1], false)
	case "BREP_WITH_VOIDS":
		if len(e.Params) < 3 {
			return fmt.Errorf("%w: #%d has no shells", ErrMalformed, id)
		}
		if err := r.shell(ctx, e.Params[1], false); err != nil {
			return err
		}
		voids, _ := e.Params[2].(stepread.List)
		for _, v := range voids {
			if err := r.shell(ctx, v, false); err != nil {
				return err
			}
		}
		return nil
	default:
		return fmt.Errorf("%w: item #%d is a %s, not a solid or surface model", ErrMalformed, id, nameOf(e))
	}
}

// AssemblyEntity names the first entity that makes the file an assembly: a
// NEXT_ASSEMBLY_USAGE_OCCURRENCE, or a representation relationship with a
// transformation, a member of a complex instance as well as a simple one. It is
// empty when the file has none. The reader places no shape, so it refuses these
// rather than overlay parts that the file puts apart.
func AssemblyEntity(m *stepread.Model) string {
	return assemblyEntity(m, sortedIDs(m))
}

// assemblyEntity is AssemblyEntity over the model's ids in ascending order.
func assemblyEntity(m *stepread.Model, ids []int) string {
	for _, id := range ids {
		e := m.Entities[id]
		if isAssemblyName(e.Name) {
			return e.Name
		}
		for _, p := range e.Parts {
			if isAssemblyName(p.Name) {
				return p.Name
			}
		}
	}
	return ""
}

// isAssemblyName reports whether an entity or part name makes the file an assembly.
func isAssemblyName(name string) bool {
	switch name {
	case "NEXT_ASSEMBLY_USAGE_OCCURRENCE", "ITEM_DEFINED_TRANSFORMATION", "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION":
		return true
	}
	return false
}

func sortedIDs(m *stepread.Model) []int {
	ids := make([]int, 0, len(m.Entities))
	for id := range m.Entities {
		ids = append(ids, id)
	}
	slices.Sort(ids)
	return ids
}

// LengthScale is the length of the model's unit in millimetres. The unit is the
// length unit the model's GLOBAL_UNIT_ASSIGNED_CONTEXT lists; a model with no such
// context uses its conversion-based INCH or FOOT if it names one, else its SI
// length unit, and millimetres when it names none.
func LengthScale(m *stepread.Model) (float64, error) {
	return lengthScale(m, sortedIDs(m))
}

// lengthScale is LengthScale over the model's ids in ascending order.
func lengthScale(m *stepread.Model, ids []int) (float64, error) {
	var global []int
	for _, id := range ids {
		global = append(global, contextUnits(m.Entities[id])...)
	}
	candidates := global
	if len(candidates) == 0 {
		candidates = ids
	}
	scale, found, err := preferredScale(m, candidates)
	if err != nil || !found {
		return 1, err
	}
	return scale, nil
}

// ModelScale is a model's length unit in millimetres, as a float and exactly. ReadModelScale reads it once for a
// caller that walks several item sets of one model. The zero value is no scale, and ReadItemTopologyScaled refuses it.
type ModelScale struct {
	mm    float64
	exact *big.Rat
}

// ReadModelScale reads LengthScale of m, which MUST NOT be nil, and its exact value. A scale with no exact value is
// ErrMalformed.
func ReadModelScale(m *stepread.Model) (ModelScale, error) {
	mm, err := LengthScale(m)
	if err != nil {
		return ModelScale{}, err
	}
	exact, err := exactScale(mm)
	if err != nil {
		return ModelScale{}, err
	}
	return ModelScale{mm: mm, exact: exact}, nil
}

// Millimeters is the length of the model's unit in millimetres.
func (s ModelScale) Millimeters() float64 {
	return s.mm
}

// lengthScaleRat is LengthScale as an exact rational.
func lengthScaleRat(m *stepread.Model) (*big.Rat, error) {
	scale, err := LengthScale(m)
	if err != nil {
		return nil, err
	}
	return exactScale(scale)
}

// exactScale is the exact value of a scale LengthScale gives, with an inch exactly 127/5 mm and a foot exactly
// 1524/5 mm.
func exactScale(scale float64) (*big.Rat, error) {
	exact := map[float64]*big.Rat{
		1e-3: big.NewRat(1, 1000), 1: big.NewRat(1, 1), 10: big.NewRat(10, 1), 100: big.NewRat(100, 1),
		1000: big.NewRat(1000, 1), 1e4: big.NewRat(10000, 1), 1e5: big.NewRat(100000, 1), 1e6: big.NewRat(1000000, 1),
		25.4: big.NewRat(127, 5), 304.8: big.NewRat(1524, 5),
	}
	if r, ok := exact[scale]; ok {
		return r, nil
	}
	return nil, fmt.Errorf("%w: length scale %v has no exact value", ErrMalformed, scale)
}

// ContextLengthScales returns one length scale, in millimetres per unit, for
// each entity with a GLOBAL_UNIT_ASSIGNED_CONTEXT part, in ascending entity
// number. Each scale follows LengthScale's preference among the units that
// context lists: its first conversion-based length unit, else its first SI
// length unit. A context that lists no length unit wraps
// decaderr.ErrUnsupported; a unit entity that is not well-formed is
// ErrMalformed.
func ContextLengthScales(m *stepread.Model) ([]float64, error) {
	var out []float64
	for _, id := range sortedIDs(m) {
		e := m.Entities[id]
		if !slices.ContainsFunc(e.Parts, func(p stepread.Part) bool { return p.Name == "GLOBAL_UNIT_ASSIGNED_CONTEXT" }) {
			continue
		}
		scale, found, err := preferredScale(m, contextUnits(e))
		if err != nil {
			return nil, err
		}
		if !found {
			return nil, fmt.Errorf("%w: unit context #%d lists no length unit", decaderr.ErrUnsupported, id)
		}
		out = append(out, scale)
	}
	return out, nil
}

// contextUnits is the unit references a GLOBAL_UNIT_ASSIGNED_CONTEXT part of e
// lists.
func contextUnits(e stepread.Entity) []int {
	var out []int
	for _, p := range e.Parts {
		if p.Name != "GLOBAL_UNIT_ASSIGNED_CONTEXT" || len(p.Params) < 1 {
			continue
		}
		units, _ := p.Params[0].(stepread.List)
		for _, u := range units {
			if ref, ok := u.(stepread.Ref); ok {
				out = append(out, int(ref))
			}
		}
	}
	return out
}

// preferredScale is the scale of the first conversion-based length unit among
// ids, else of the first SI length unit, and whether there is one. An id that
// names no entity is skipped.
func preferredScale(m *stepread.Model, ids []int) (float64, bool, error) {
	var si, conversion *float64
	for _, id := range ids {
		e, ok := m.Entities[id]
		if !ok {
			continue
		}
		scale, kind, ok, err := lengthUnitScale(e)
		if err != nil {
			return 0, false, err
		}
		if !ok {
			continue
		}
		if kind == "conversion" && conversion == nil {
			conversion = &scale
		}
		if kind == "si" && si == nil {
			si = &scale
		}
	}
	switch {
	case conversion != nil:
		return *conversion, true, nil
	case si != nil:
		return *si, true, nil
	}
	return 0, false, nil
}

// lengthUnitScale reads a length unit instance: its millimetre scale, whether it
// is an "si" or a "conversion" unit, and whether it is a length unit at all.
func lengthUnitScale(e stepread.Entity) (scale float64, kind string, ok bool, err error) {
	prefixes := map[stepread.Enum]float64{
		"MICRO": 1e-3, "MILLI": 1, "CENTI": 10, "DECI": 100, "KILO": 1e6, "HECTO": 1e5, "DECA": 1e4,
	}
	isLength := e.Name == "LENGTH_UNIT"
	for _, p := range e.Parts {
		if p.Name == "LENGTH_UNIT" {
			isLength = true
		}
	}
	if !isLength {
		return 0, "", false, nil
	}
	for _, p := range e.Parts {
		switch p.Name {
		case "SI_UNIT":
			if len(p.Params) >= 2 {
				if prefix, isEnum := p.Params[0].(stepread.Enum); isEnum {
					s, known := prefixes[prefix]
					if !known {
						return 0, "", false, fmt.Errorf("%w: unknown length prefix %q", ErrMalformed, prefix)
					}
					return s, "si", true, nil
				}
				return 1000, "si", true, nil
			}
		case "CONVERSION_BASED_UNIT":
			if len(p.Params) >= 1 {
				if name, isString := p.Params[0].(stepread.String); isString {
					switch strings.ToUpper(string(name)) {
					case "INCH":
						return 25.4, "conversion", true, nil
					case "FOOT":
						return 304.8, "conversion", true, nil
					}
				}
			}
		}
	}
	return 0, "", false, nil
}

// shell reads the closed shell a reference names, or an oriented closed shell
// that names one.
func (r *reader) shell(ctx context.Context, v stepread.Value, flipped bool) error {
	id, ok := v.(stepread.Ref)
	if !ok {
		return fmt.Errorf("%w: a shell is not a reference", ErrMalformed)
	}
	e, ok := r.m.Entities[int(id)]
	if !ok {
		return fmt.Errorf("%w: shell #%d is not defined", ErrMalformed, id)
	}
	switch e.Name {
	case "ORIENTED_CLOSED_SHELL":
		if len(e.Params) < 4 {
			return fmt.Errorf("%w: #%d is not an oriented closed shell", ErrMalformed, id)
		}
		// The element is a closed shell, never another oriented one, so the
		// recursion below is one level deep.
		if ref, ok := e.Params[2].(stepread.Ref); ok && r.m.Entities[int(ref)].Name == "ORIENTED_CLOSED_SHELL" {
			return fmt.Errorf("%w: oriented closed shell #%d orients another oriented closed shell", ErrMalformed, id)
		}
		orientation, _ := e.Params[3].(stepread.Enum)
		return r.shell(ctx, e.Params[2], flipped != (orientation == "F"))
	case entityClosedShell, "OPEN_SHELL":
		if len(e.Params) < 2 {
			return fmt.Errorf("%w: #%d has no faces", ErrMalformed, id)
		}
		faces, _ := e.Params[1].(stepread.List)
		for _, f := range faces {
			if err := r.visitFace(ctx, f, flipped); err != nil {
				return err
			}
		}
		if e.Name == entityClosedShell {
			return r.checkSphereRimWalks(ctx, faces)
		}
		return nil
	default:
		return fmt.Errorf("%w: #%d is a %s, not a shell", ErrMalformed, id, e.Name)
	}
}

func (r *reader) visitFace(ctx context.Context, value stepread.Value, flipped bool) error {
	before := len(r.tris)
	if err := r.face(ctx, value, flipped); err != nil {
		return err
	}
	if r.faceOf != nil {
		for range len(r.tris) - before {
			r.faceOf = append(r.faceOf, r.faces)
		}
	}
	r.faces++
	return nil
}

func (r *reader) entity(v stepread.Value, name string) (stepread.Entity, error) {
	return definedEntity(r.m, v, name)
}

// point is a position in millimetres.
func (r *reader) point(v stepread.Value) (r3.Vec, error) {
	return r.pointAt(v, r.scale)
}

// pointAt is the CARTESIAN_POINT v with its coordinates multiplied by scale.
func (r *reader) pointAt(v stepread.Value, scale float64) (r3.Vec, error) {
	e, err := r.entity(v, "point")
	if err != nil {
		return r3.Vec{}, err
	}
	if e.Name != "CARTESIAN_POINT" || len(e.Params) < 2 {
		return r3.Vec{}, fmt.Errorf("%w: #%d is not a CARTESIAN_POINT", ErrMalformed, e.ID)
	}
	return r.coords(e.Params[1], e.ID, scale)
}

func (r *reader) coords(v stepread.Value, id int, scale float64) (r3.Vec, error) {
	list, ok := v.(stepread.List)
	if !ok || len(list) != 3 {
		return r3.Vec{}, fmt.Errorf("%w: #%d does not hold three coordinates", ErrMalformed, id)
	}
	var c [3]float64
	for i, x := range list {
		n, ok := x.(stepread.Number)
		if !ok || math.IsNaN(float64(n)) || math.IsInf(float64(n), 0) {
			return r3.Vec{}, fmt.Errorf("%w: #%d has a coordinate that is not a finite number", ErrMalformed, id)
		}
		c[i] = float64(n) * scale
	}
	return r3.Vec{X: c[0], Y: c[1], Z: c[2]}, nil
}

// planeNormal is the axis of the PLANE a face lies on, as a unit vector.
func (r *reader) planeNormal(v stepread.Value) (r3.Vec, error) {
	e, err := r.entity(v, "surface")
	if err != nil {
		return r3.Vec{}, err
	}
	if e.Name != "PLANE" {
		return r3.Vec{}, fmt.Errorf("%w: a face lies on a %s, which is not a surface the reader reads", decaderr.ErrUnsupported, nameOf(e))
	}
	if len(e.Params) < 2 {
		return r3.Vec{}, fmt.Errorf("%w: #%d has no placement", ErrMalformed, e.ID)
	}
	placement, err := r.entity(e.Params[1], "placement")
	if err != nil {
		return r3.Vec{}, err
	}
	if placement.Name != "AXIS2_PLACEMENT_3D" || len(placement.Params) < 3 {
		return r3.Vec{}, fmt.Errorf("%w: #%d is not an AXIS2_PLACEMENT_3D", ErrMalformed, placement.ID)
	}
	axis := r3.Vec{Z: 1}
	if _, none := placement.Params[2].(stepread.Null); !none {
		dir, err := r.entity(placement.Params[2], "direction")
		if err != nil {
			return r3.Vec{}, err
		}
		if dir.Name != entityDirection || len(dir.Params) < 2 {
			return r3.Vec{}, fmt.Errorf("%w: #%d is not a DIRECTION", ErrMalformed, dir.ID)
		}
		if axis, err = r.coords(dir.Params[1], dir.ID, 1); err != nil {
			return r3.Vec{}, err
		}
	}
	n, ok := axis.Normalize()
	if !ok {
		return r3.Vec{}, fmt.Errorf("%w: a plane has a zero axis", ErrMalformed)
	}
	return n, nil
}

func nameOf(e stepread.Entity) string {
	if e.Name != "" {
		return e.Name
	}
	return "complex entity"
}

// ring reads a bound's vertex positions in loop order.
func (r *reader) ring(boundValue stepread.Value) (ring []r3.Vec, outer bool, err error) {
	bound, err := r.entity(boundValue, "bound")
	if err != nil {
		return nil, false, err
	}
	if (bound.Name != faceOuterBound && bound.Name != "FACE_BOUND") || len(bound.Params) < 3 {
		return nil, false, fmt.Errorf("%w: #%d is not a face bound", ErrMalformed, bound.ID)
	}
	outer = bound.Name == faceOuterBound
	loop, err := r.entity(bound.Params[1], "loop")
	if err != nil {
		return nil, false, err
	}
	if (loop.Name == "EDGE_LOOP" || loop.Name == "POLY_LOOP") && len(loop.Params) < 2 {
		return nil, false, fmt.Errorf("%w: %s #%d lists nothing", ErrMalformed, loop.Name, loop.ID)
	}
	switch loop.Name {
	case "EDGE_LOOP":
		edges, _ := loop.Params[1].(stepread.List)
		if err := r.loopCloses(loop.ID, edges); err != nil {
			return nil, false, err
		}
		for _, ev := range edges {
			points, err := r.orientedEdgePoints(ev)
			if err != nil {
				return nil, false, err
			}
			ring = append(ring, points...)
		}
	case "POLY_LOOP":
		points, _ := loop.Params[1].(stepread.List)
		if err := r.charge(len(points)); err != nil {
			return nil, false, err
		}
		if len(points) > 0 {
			ring = make([]r3.Vec, 0, len(points))
		}
		for _, pv := range points {
			p, err := r.point(pv)
			if err != nil {
				return nil, false, err
			}
			ring = append(ring, p)
		}
	case "VERTEX_LOOP":
		return nil, false, fmt.Errorf("%w: #%d is a VERTEX_LOOP, which is read only as a whole sphere's bound", decaderr.ErrUnsupported, loop.ID)
	default:
		return nil, false, fmt.Errorf("%w: #%d is a %s, not a loop", ErrMalformed, loop.ID, loop.Name)
	}
	if orientation, _ := bound.Params[2].(stepread.Enum); orientation == "F" {
		for i, j := 0, len(ring)-1; i < j; i, j = i+1, j-1 {
			ring[i], ring[j] = ring[j], ring[i]
		}
	}
	return ring, outer, nil
}

// orientedEdgePoints returns the points of the oriented edge in the direction it
// is walked, from where it begins up to but not including where it ends: the
// next edge of the loop begins there. A line gives its start, and an arc its
// start and the samples between.
func (r *reader) orientedEdgePoints(v stepread.Value) ([]r3.Vec, error) {
	oe, err := r.entity(v, "oriented edge")
	if err != nil {
		return nil, err
	}
	if oe.Name != entityOrientedEdge || len(oe.Params) < 5 {
		return nil, fmt.Errorf("%w: #%d is not an ORIENTED_EDGE", ErrMalformed, oe.ID)
	}
	edge, err := r.entity(oe.Params[3], "edge")
	if err != nil {
		return nil, err
	}
	samples, err := r.edgeSamples(edge)
	if err != nil {
		return nil, err
	}
	if err := r.charge(len(samples) - 1); err != nil {
		return nil, err
	}
	out := append([]r3.Vec(nil), samples[:len(samples)-1]...)
	if orientation, _ := oe.Params[4].(stepread.Enum); orientation == "F" {
		out = append([]r3.Vec(nil), samples[1:]...)
		for i, j := 0, len(out)-1; i < j; i, j = i+1, j-1 {
			out[i], out[j] = out[j], out[i]
		}
	}
	return out, nil
}

// face triangulates one ADVANCED_FACE (or FACE_SURFACE) and adds it, flipped
// when the shell it belongs to is.
func (r *reader) face(ctx context.Context, v stepread.Value, flipped bool) error {
	r.facePoints = 0
	f, err := r.entity(v, "face")
	if err != nil {
		return err
	}
	if (f.Name != "ADVANCED_FACE" && f.Name != "FACE_SURFACE") || len(f.Params) < 4 {
		return fmt.Errorf("%w: #%d is not an ADVANCED_FACE", ErrMalformed, f.ID)
	}
	surface, err := r.entity(f.Params[2], "surface")
	if err != nil {
		return err
	}
	switch surface.Name {
	case entityCylindricalSurface, entityConicalSurface:
		err = r.cylinderFace(f, surface, flipped)
	case entitySphericalSurface:
		err = r.sphereFace(ctx, f, surface, flipped)
	case entityToroidalSurface:
		err = r.torusFace(f, surface, flipped)
	default:
		return r.planeFace(ctx, f, flipped)
	}
	if err != nil {
		return err
	}
	// A round face's own reader goes by its boundary's points and circles, so they are held to its surface.
	if err := r.boundsOnSurface(f, surface); err != nil {
		return fmt.Errorf("face #%d: %w", f.ID, err)
	}
	return nil
}

// planeFace triangulates the planar face f.
func (r *reader) planeFace(ctx context.Context, f stepread.Entity, flipped bool) error {
	normal, err := r.planeNormal(f.Params[2])
	if err != nil {
		return err
	}
	if sense, _ := f.Params[3].(stepread.Enum); sense == "F" {
		normal = normal.Scale(-1)
	}
	bounds, _ := f.Params[1].(stepread.List)
	if len(bounds) == 0 {
		return fmt.Errorf("%w: face #%d has no bound", ErrMalformed, f.ID)
	}
	var outerRing []r3.Vec
	var holeRings [][]r3.Vec
	for _, bv := range bounds {
		ring, outer, err := r.ring(bv)
		if err != nil {
			return err
		}
		if len(ring) < 3 {
			return fmt.Errorf("%w: a bound of face #%d has %d vertices", ErrMalformed, f.ID, len(ring))
		}
		if outer {
			if outerRing != nil {
				return fmt.Errorf("%w: face #%d has two outer bounds", ErrMalformed, f.ID)
			}
			outerRing = ring
		} else {
			holeRings = append(holeRings, ring)
		}
	}
	if outerRing == nil {
		// No bound is marked, so the outline is the one that encloses the others, which has the largest area (I3).
		i := 0
		if len(holeRings) > 1 {
			var err error
			if i, err = r.largestRing(ctx, holeRings, normal); err != nil {
				return err
			}
			if i < 0 {
				return fmt.Errorf("%w: face #%d: %s: no boundary encloses the others", ErrMalformed, f.ID, polytri.ErrDegenerate)
			}
		}
		outerRing = holeRings[i]
		holeRings = slices.Delete(holeRings, i, i+1)
	}
	if len(outerRing) == 3 && len(holeRings) == 0 {
		// The ring already gives the triangle. Projection and an absolute-coordinate
		// area sum can erase the orientation of a thin or translated facet.
		if !proofbound.AllFinite(outerRing) {
			return fmt.Errorf("%w: face #%d has a nonfinite boundary point", ErrMalformed, f.ID)
		}
		a, b, c := outerRing[0], outerRing[1], outerRing[2]
		origin := proof.DyVec(a)
		ab := proof.DvSub(proof.DyVec(b), origin)
		ac := proof.DvSub(proof.DyVec(c), origin)
		r.sense.Reset()
		r.sense.AddDot(proof.DvCross(ab, ac), proof.DyVec(normal))
		sense := r.sense.Sign()
		if sense == 0 {
			return fmt.Errorf("%w: face #%d: %s: the outer boundary has no counter-clockwise area",
				ErrMalformed, f.ID, polytri.ErrDegenerate)
		}
		if sense < 0 {
			a, c = c, a
		}
		return r.addPlanarTriangle(a, b, c, flipped)
	}
	positions, tris, err := TriangulatePlanar(ctx, outerRing, holeRings, normal)
	switch {
	case errors.Is(err, errZeroNormal):
		return fmt.Errorf("%w: a face has a zero normal", ErrMalformed)
	case errors.Is(err, polytri.ErrDegenerate):
		return fmt.Errorf("%w: face #%d: %s", ErrMalformed, f.ID, err)
	case err != nil:
		// Any other error is the caller's context's, and is returned as it is.
		return err
	}
	for _, t := range tris {
		if err := r.addPlanarTriangle(positions[t[0]], positions[t[1]], positions[t[2]], flipped); err != nil {
			return err
		}
	}
	return nil
}

var errZeroNormal = errors.New("a face has a zero normal")

// TriangulatePlanar splits one planar face into triangles the way the reader does: its outer ring and hole rings are
// projected across normal and ear-clipped in floating point. It returns the rings' points, outer first, and the triangles
// as indices into them, each counter-clockwise about normal as projected. It turns a ring around in place where its
// projected area asks for the other walk. The error is polytri.ErrDegenerate where the projection decides no
// triangulation, or the context's. STEP export asks it whether a face it is about to write reads back.
func TriangulatePlanar(ctx context.Context, outerRing []r3.Vec, holeRings [][]r3.Vec, normal r3.Vec) ([]r3.Vec, [][3]int, error) {
	u, ok := perpendicular(normal)
	if !ok {
		return nil, nil, errZeroNormal
	}
	vAxis := normal.Cross(u)
	var origin r3.Vec
	project := func(ring []r3.Vec, wantCounterClockwise bool) []polytri.Point {
		out := make([]polytri.Point, len(ring))
		for i, p := range ring {
			d := p.Sub(origin)
			out[i] = polytri.Point{d.Dot(u), d.Dot(vAxis)}
		}
		area := 0.0
		for i := range out {
			j := (i + 1) % len(out)
			area += out[i][0]*out[j][1] - out[j][0]*out[i][1]
		}
		if (area > 0) != wantCounterClockwise {
			for a, b := 0, len(ring)-1; a < b; a, b = a+1, b-1 {
				ring[a], ring[b] = ring[b], ring[a]
				out[a], out[b] = out[b], out[a]
			}
		}
		return out
	}
	triangulate := func() ([][3]int, error) {
		outer2 := project(outerRing, true)
		holes2 := make([][]polytri.Point, len(holeRings))
		for i := range holeRings {
			holes2[i] = project(holeRings[i], false)
		}
		_, tris, err := polytri.Triangulate(ctx, outer2, holes2)
		return tris, err
	}
	tris, err := triangulate()
	if errors.Is(err, polytri.ErrDegenerate) {
		// Far from the model's origin the rounding of a small face's areas can hide its direction. The face is asked
		// once more, projected from a point of its own, so that the rounding follows its size.
		origin = outerRing[0]
		tris, err = triangulate()
	}
	if err != nil {
		return nil, nil, err
	}
	positions := append([]r3.Vec(nil), outerRing...)
	for _, h := range holeRings {
		positions = append(positions, h...)
	}
	return positions, tris, nil
}

func (r *reader) addPlanarTriangle(p, q, s r3.Vec, flipped bool) error {
	if len(r.tris) >= r.limit {
		return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
	}
	a, b, c := r.weld(p), r.weld(q), r.weld(s)
	if flipped {
		b, c = c, b
	}
	r.tris = append(r.tris, [3]int{a, b, c})
	return nil
}

// rankPollStride is how many ring points largestRing reads between two looks at its context.
const rankPollStride = 1 << 12

// largestRing is the index of the ring whose area across normal is larger than every other's. Each area is summed once
// and exactly, so the order of the rings decides nothing. It is -1 where two share the largest area, and where a point
// is not finite. The only error is the context's.
func (r *reader) largestRing(ctx context.Context, rings [][]r3.Vec, normal r3.Vec) (int, error) {
	across := proof.DyVec(normal)
	poll := ctxpoll.New(ctx, rankPollStride)
	at, tied := -1, false
	var largest *big.Rat
	for i, ring := range rings {
		if err := poll.Add(len(ring)); err != nil {
			return -1, err
		}
		if !proofbound.AllFinite(ring) {
			return -1, nil
		}
		r.sense.Reset()
		origin := proof.DyVec(ring[0])
		for j := 1; j+1 < len(ring); j++ {
			r.sense.AddDot(proof.DvCross(proof.DvSub(proof.DyVec(ring[j]), origin),
				proof.DvSub(proof.DyVec(ring[j+1]), origin)), across)
		}
		area := r.sense.Rat()
		area.Abs(area) // twice the ring's area
		switch {
		case at < 0 || area.Cmp(largest) > 0:
			at, largest, tied = i, area, false
		case area.Cmp(largest) == 0:
			tied = true
		}
	}
	if tied {
		return -1, nil
	}
	return at, nil
}

func perpendicular(n r3.Vec) (r3.Vec, bool) {
	seed := r3.Vec{X: 1}
	if math.Abs(n.X) > 0.9 {
		seed = r3.Vec{Y: 1}
	}
	return n.Cross(seed).Normalize()
}

func (r *reader) weld(p r3.Vec) int {
	key := [3]float64{p.X + 0, p.Y + 0, p.Z + 0}
	if i, ok := r.index[key]; ok {
		return i
	}
	i := len(r.vertices)
	r.index[key] = i
	r.vertices = append(r.vertices, r3.Vec{X: key[0], Y: key[1], Z: key[2]})
	return i
}
