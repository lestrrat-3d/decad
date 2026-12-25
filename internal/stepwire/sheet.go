package stepwire

import (
	"context"
	"encoding/binary"
	"fmt"
	"io"
	"math"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/heldproof"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// sheetMagic is the frame of a sheet facet record with a face group per triangle (agent-docs/body-wire-design.md
// "Sheet facet record"); legacySheetMagic is the older record without groups, which Read still accepts.
const (
	sheetMagic       = "DCS4"
	legacySheetMagic = "DCS3"
	displayMeshMagic = "DCS5"
	unverifiedMagic  = "DCS6"
)

// sheetGroups numbers each triangle's source face from 0 by first appearance. A triangle without a source face is
// ErrUnsupported: the tessellation contract gives every facet one.
func sheetGroups(sources []*decad.Face, triangles int) ([]uint32, error) {
	if len(sources) != triangles {
		return nil, fmt.Errorf("stepwire: %w: %d source faces for %d facets", decad.ErrUnsupported, len(sources), triangles)
	}
	numbers := make(map[*decad.Face]uint32)
	groups := make([]uint32, len(sources))
	for i, f := range sources {
		if f == nil {
			return nil, fmt.Errorf("stepwire: %w: facet %d has no source face", decad.ErrUnsupported, i)
		}
		g, ok := numbers[f]
		if !ok {
			g = uint32(len(numbers))
			numbers[f] = g
		}
		groups[i] = g
	}
	return groups, nil
}

func writeSheet(ctx context.Context, w io.Writer, body *decad.Body, tolerance units.Value) error {
	mesh, err := body.Tessellate(ctx, tolerance, decad.WithVerification(decad.VerifyBoundary))
	if err != nil {
		return err
	}
	return writeFacets(ctx, w, mesh, sheetMagic)
}

// WriteDisplay writes a solid's verified mesh without a STEP conversion. A
// body with checks that Document.Verify has not run has no verified mesh yet.
func WriteDisplay(ctx context.Context, w io.Writer, body *decad.Body, chord units.Value, unverified bool) error {
	if ctx == nil || w == nil || body == nil {
		return fmt.Errorf("stepwire: %w: nil argument", decad.ErrDegenerate)
	}
	if _, err := chordMM(chord); err != nil {
		return err
	}
	if body.Kind() != decad.BodySolid && (!unverified || body.Kind() != decad.BodySheet) {
		return fmt.Errorf("stepwire: %w: display mesh requires a solid", decad.ErrNotSolid)
	}
	level := decad.VerifyAll
	if unverified {
		level = decad.VerifyNone
	}
	mesh, err := body.Tessellate(ctx, chord, decad.WithVerification(level))
	if err != nil {
		return err
	}
	if !unverified && !mesh.BoundaryVerified() {
		return fmt.Errorf("stepwire: %w: unverified display mesh", decad.ErrUnsupported)
	}
	magic := displayMeshMagic
	if unverified {
		magic = unverifiedMagic
	}
	return writeFacetsKind(ctx, w, mesh, magic, unverified && body.Kind() == decad.BodySheet)
}

func writeFacets(ctx context.Context, w io.Writer, mesh *decad.Mesh, magic string) error {
	return writeFacetsKind(ctx, w, mesh, magic, false)
}

func writeFacetsKind(ctx context.Context, w io.Writer, mesh *decad.Mesh, magic string, sheet bool) error {
	vertices, triangles := mesh.Vertices(), mesh.Triangles()
	nv, nt := uint64(len(vertices)), uint64(len(triangles))
	perTriangle := uint64(12)
	if magic == sheetMagic {
		perTriangle = 16
	}
	if nv == 0 || nt == 0 || nv > uint64(maxBytes-16)/24 || nt > maxTriangles ||
		nt > (uint64(maxBytes)-16-24*nv)/perTriangle || nv > uint64(math.MaxUint32)+1 {
		return fmt.Errorf("stepwire: %w: %s facet size", decad.ErrMeshTooLarge, magic)
	}
	var groups []uint32
	if magic == sheetMagic {
		var err error
		groups, err = sheetGroups(mesh.SourceFaces(), len(triangles))
		if err != nil {
			return err
		}
	}
	if err := heldproof.ReadSurface(ctx, mesh); err != nil {
		return err
	}
	bound, err := mesh.Bound().In(units.Millimeter)
	if err != nil || math.IsNaN(bound) || math.IsInf(bound, 0) || bound < 0 {
		return fmt.Errorf("stepwire: %w: %s facet bound", decad.ErrUnsupported, magic)
	}
	data := make([]byte, int(16+24*nv+perTriangle*nt))
	binary.LittleEndian.PutUint64(data, nv)
	binary.LittleEndian.PutUint64(data[8:], nt)
	pos := 16
	for i, v := range vertices {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		for _, value := range [...]float64{v.X, v.Y, v.Z} {
			if math.IsNaN(value) || math.IsInf(value, 0) {
				return fmt.Errorf("stepwire: %w: %s facet coordinate", decad.ErrNotFinite, magic)
			}
			binary.LittleEndian.PutUint64(data[pos:], math.Float64bits(value))
			pos += 8
		}
	}
	for i, tri := range triangles {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		for _, index := range tri {
			if index < 0 || uint64(index) >= nv || uint64(index) > math.MaxUint32 {
				return fmt.Errorf("stepwire: %w: %s facet index", decad.ErrUnsupported, magic)
			}
			binary.LittleEndian.PutUint32(data[pos:], uint32(index))
			pos += 4
		}
	}
	for i, g := range groups {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		binary.LittleEndian.PutUint32(data[pos:], g)
		pos += 4
	}
	return writeFrameKind(ctx, w, magic, data, bound, sheet)
}

// decodeFacets reads a facet record, with a face group per triangle for DCS4. Every count and the payload length
// are checked before any count-sized allocation, and the groups must
// count from 0 by first appearance. Any failure is ErrMalformedMesh.
func decodeFacets(ctx context.Context, data []byte, grouped bool) (stepbrep.Mesh, []int, error) {
	bad := func() (stepbrep.Mesh, []int, error) {
		return stepbrep.Mesh{}, nil, fmt.Errorf("stepwire: %w: facet data", decad.ErrMalformedMesh)
	}
	if len(data) < 16 {
		return bad()
	}
	perTriangle := uint64(12)
	if grouped {
		perTriangle = 16
	}
	nv, nt := binary.LittleEndian.Uint64(data), binary.LittleEndian.Uint64(data[8:])
	if nv == 0 || nt == 0 || nv > uint64(maxBytes-16)/24 || nt > maxTriangles ||
		nt > (uint64(maxBytes)-16-24*nv)/perTriangle || nv > uint64(math.MaxUint32)+1 ||
		16+24*nv+perTriangle*nt != uint64(len(data)) {
		return bad()
	}
	mesh := stepbrep.Mesh{Vertices: make([]r3.Vec, int(nv)), Triangles: make([][3]int, int(nt))}
	pos := 16
	for i := range mesh.Vertices {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return stepbrep.Mesh{}, nil, err
			}
		}
		var xyz [3]float64
		for j := range xyz {
			xyz[j] = math.Float64frombits(binary.LittleEndian.Uint64(data[pos:]))
			pos += 8
			if math.IsNaN(xyz[j]) || math.IsInf(xyz[j], 0) {
				return bad()
			}
		}
		mesh.Vertices[i] = r3.NewVec(xyz[0], xyz[1], xyz[2])
	}
	for i := range mesh.Triangles {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return stepbrep.Mesh{}, nil, err
			}
		}
		for j := range mesh.Triangles[i] {
			index := binary.LittleEndian.Uint32(data[pos:])
			pos += 4
			if uint64(index) >= nv {
				return bad()
			}
			mesh.Triangles[i][j] = int(index)
		}
		tri := mesh.Triangles[i]
		if tri[0] == tri[1] || tri[1] == tri[2] || tri[2] == tri[0] {
			return bad()
		}
	}
	if !grouped {
		return mesh, nil, nil
	}
	groups := make([]int, int(nt))
	next := uint64(0) // one past the largest group so far
	for i := range groups {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return stepbrep.Mesh{}, nil, err
			}
		}
		g := uint64(binary.LittleEndian.Uint32(data[pos:]))
		pos += 4
		if g > next {
			return bad()
		}
		if g == next {
			next++
		}
		groups[i] = int(g)
	}
	return mesh, groups, nil
}
