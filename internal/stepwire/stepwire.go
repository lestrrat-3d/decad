// Package stepwire implements bounded binary transport for read-only bodies.
package stepwire

import (
	"bytes"
	"compress/gzip"
	"context"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"slices"
	"time"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/export"
	"github.com/lestrrat-3d/decad/internal/facetgroup"
	"github.com/lestrrat-3d/decad/internal/heldproof"
	"github.com/lestrrat-3d/decad/internal/meshparse"
	"github.com/lestrrat-3d/decad/internal/payloadclass"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/step"
	"github.com/lestrrat-3d/units"
)

const analyticMagic = "DCS1"

const maxBytes = 64 << 20
const maxTriangles = 5_000_000

// Body retains received geometry until tessellation is requested. view is the received faces and edges, set at Read
// only for a record that carries face identity: entities backs it for STEP faces, and groups and facetGroup for facet
// groups. facets is a mesh held from Read: a facet record's, or the facet mesh of a labelled faceted STEP record. The body
// is immutable after Read.
type Body struct {
	model          *stepread.Model
	facets         *stepbrep.Mesh
	sourceBound    float64
	hasSourceBound bool
	sheet          bool
	displayMesh    bool
	unverified     bool
	entities       stepbrep.Topology
	groups         *facetgroup.Groups
	facetGroup     []int
	view           *Topology
	items          []int   // nil means the whole unplaced model
	scale          float64 // the model's unit in mm; a body with items MUST carry it
}

// Write emits one frame, preferring analytic STEP and marking faceted output.
func Write(ctx context.Context, w io.Writer, body *decad.Body, verificationTolerance units.Value) error {
	if ctx == nil || w == nil || body == nil {
		return fmt.Errorf("stepwire: %w: nil argument", decad.ErrDegenerate)
	}
	chord, err := chordMM(verificationTolerance)
	if err != nil {
		return err
	}
	if body.Kind() == decad.BodySheet {
		return writeSheet(ctx, w, body, verificationTolerance)
	}
	header := step.Header{Description: []string{"decad body"}, Name: "body.step", Timestamp: time.Unix(0, 0).UTC(), Authors: []string{"decad"}, Organizations: []string{"decad"}}
	// A body whose STEP form is faceted in any case is written as the wire's facets at once, not built twice.
	heldFacets := payloadclass.HoldsFacets(body) || payloadclass.WritesKeptFacets(body)
	var file step.Document
	if heldFacets {
		file, err = export.NewFacetedSTEPFile(ctx, body, verificationTolerance, header)
	} else {
		file, err = export.NewSTEPFile(ctx, body, verificationTolerance, header)
	}
	if err != nil {
		return err
	}
	product := ""
	for _, entity := range file.All() {
		if entity.Name() != "PRODUCT" || entity.Parameters().Len() < 3 {
			continue
		}
		description, ok := entity.Parameters().At(2).(step.String)
		if !ok || product != "" {
			return fmt.Errorf("stepwire: %w: invalid STEP product", decad.ErrUnsupported)
		}
		product = string(description)
	}
	faceted := product == "faceted decad solid"
	if product != "analytic decad solid" && !faceted {
		return fmt.Errorf("stepwire: %w: unsupported STEP product", decad.ErrUnsupported)
	}
	if faceted && !heldFacets {
		// The wire states one face per facet, so its bound describes the mesh the receiver reads.
		if file, err = export.NewFacetedSTEPFile(ctx, body, verificationTolerance, header); err != nil {
			return err
		}
	}
	data, err := receiveSTEP(ctx, file, chord)
	if err != nil && !faceted && errors.Is(err, decad.ErrUnsupported) {
		if err := ctx.Err(); err != nil {
			return err
		}
		file, err = export.NewFacetedSTEPFile(ctx, body, verificationTolerance, header)
		if err != nil {
			return err
		}
		faceted = true
		data, err = receiveSTEP(ctx, file, chord)
	}
	if err != nil {
		return err
	}
	magic := analyticMagic
	var sourceBound float64
	if faceted {
		mesh, err := body.Tessellate(ctx, verificationTolerance, decad.WithVerification(decad.VerifyBoundary))
		if err != nil {
			return err
		}
		if err := heldproof.ReadSurface(ctx, mesh); err != nil {
			return err
		}
		sourceBound, err = mesh.Bound().In(units.Millimeter)
		if err != nil || math.IsNaN(sourceBound) || math.IsInf(sourceBound, 0) || sourceBound < 0 {
			return fmt.Errorf("stepwire: %w: invalid source bound", decad.ErrUnsupported)
		}
		magic = "DCS2"
	}
	return writeFrame(ctx, w, magic, data, sourceBound)
}

// receiveSTEP checks the real receiver before a STEP frame is sent.
func receiveSTEP(ctx context.Context, file step.Document, chord float64) ([]byte, error) {
	data, err := file.Marshal()
	if err != nil {
		return nil, err
	}
	if len(data) > maxBytes {
		return nil, fmt.Errorf("stepwire: %w: STEP bytes", decad.ErrMeshTooLarge)
	}
	model, err := stepread.Parse(data)
	if err != nil {
		return nil, fmt.Errorf("stepwire: %w: %s", decad.ErrMalformedMesh, err)
	}
	if _, err := stepbrep.ReadAtTolerance(ctx, model, maxTriangles, chord); err != nil {
		return nil, err
	}
	return data, nil
}

func writeFrame(ctx context.Context, w io.Writer, magic string, data []byte, sourceBound float64) error {
	return writeFrameKind(ctx, w, magic, data, sourceBound, false)
}

func writeFrameKind(ctx context.Context, w io.Writer, magic string, data []byte, sourceBound float64, sheet bool) error {
	var compressed bytes.Buffer
	zw := gzip.NewWriter(&compressed)
	if _, err := zw.Write(data); err != nil {
		return err
	}
	if err := zw.Close(); err != nil {
		return err
	}
	if compressed.Len() > maxBytes {
		return fmt.Errorf("stepwire: %w: compressed bytes", decad.ErrMeshTooLarge)
	}
	headerBytes := 16
	if magic != analyticMagic {
		headerBytes = 24
	}
	frame := make([]byte, headerBytes+compressed.Len())
	copy(frame, magic)
	if sheet {
		binary.LittleEndian.PutUint32(frame[12:], 1)
	}
	if magic != analyticMagic {
		binary.LittleEndian.PutUint64(frame[16:], math.Float64bits(sourceBound))
	}
	binary.LittleEndian.PutUint32(frame[4:], uint32(compressed.Len()))
	binary.LittleEndian.PutUint32(frame[8:], uint32(len(data)))
	copy(frame[headerBytes:], compressed.Bytes())
	if err := ctx.Err(); err != nil {
		return err
	}
	n, err := w.Write(frame)
	if err != nil {
		return err
	}
	if n != len(frame) {
		return io.ErrShortWrite
	}
	return nil
}

// Read consumes one frame and retains its geometry.
func Read(ctx context.Context, r io.Reader) (*Body, error) {
	if ctx == nil || r == nil {
		return nil, fmt.Errorf("stepwire: %w: nil argument", decad.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	var header [16]byte
	if _, err := io.ReadFull(r, header[:]); err != nil {
		return nil, err
	}
	clen, ulen := binary.LittleEndian.Uint32(header[4:]), binary.LittleEndian.Uint32(header[8:])
	magic := string(header[:4])
	flags := binary.LittleEndian.Uint32(header[12:])
	if (magic != analyticMagic && magic != "DCS2" && magic != legacySheetMagic && magic != sheetMagic && magic != displayMeshMagic && magic != unverifiedMagic) ||
		clen == 0 || ulen == 0 || clen > maxBytes || ulen > maxBytes || (flags != 0 && (magic != unverifiedMagic || flags != 1)) {
		return nil, fmt.Errorf("stepwire: %w: frame header", decad.ErrMalformedMesh)
	}
	var sourceBound float64
	if magic != analyticMagic {
		var b [8]byte
		if _, err := io.ReadFull(r, b[:]); err != nil {
			return nil, err
		}
		sourceBound = math.Float64frombits(binary.LittleEndian.Uint64(b[:]))
		if math.IsNaN(sourceBound) || math.IsInf(sourceBound, 0) || sourceBound < 0 {
			return nil, fmt.Errorf("stepwire: %w: source bound", decad.ErrMalformedMesh)
		}
	}
	// Read in bounded chunks so a header cannot force an allocation larger than
	// the bytes the reader supplies.
	var held bytes.Buffer
	n, err := io.Copy(&held, io.LimitReader(r, int64(clen)))
	if err != nil {
		return nil, err
	}
	if n != int64(clen) {
		return nil, fmt.Errorf("stepwire: %w: truncated frame", decad.ErrMalformedMesh)
	}
	compressed := held.Bytes()
	input := bytes.NewReader(compressed)
	zr, err := gzip.NewReader(input)
	if err != nil {
		return nil, fmt.Errorf("stepwire: %w: gzip header", decad.ErrMalformedMesh)
	}
	zr.Multistream(false)
	data, err := io.ReadAll(io.LimitReader(zr, int64(ulen)+1))
	if err != nil {
		return nil, fmt.Errorf("stepwire: %w: gzip data", decad.ErrMalformedMesh)
	}
	if err := zr.Close(); err != nil || len(data) != int(ulen) || input.Len() != 0 {
		return nil, fmt.Errorf("stepwire: %w: gzip length", decad.ErrMalformedMesh)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if magic == sheetMagic || magic == legacySheetMagic || magic == displayMeshMagic || magic == unverifiedMagic {
		mesh, groups, err := decodeFacets(ctx, data, magic == sheetMagic)
		if err != nil {
			return nil, err
		}
		body := &Body{facets: &mesh, sheet: magic == sheetMagic || magic == legacySheetMagic || (magic == unverifiedMagic && flags == 1), displayMesh: magic == displayMeshMagic || magic == unverifiedMagic, unverified: magic == unverifiedMagic,
			sourceBound: sourceBound, hasSourceBound: true}
		if groups != nil {
			if err := body.holdFacetGroups(ctx, mesh, groups); err != nil {
				return nil, err
			}
		}
		return body, nil
	}
	model, err := stepread.Parse(data)
	if err != nil {
		return nil, fmt.Errorf("stepwire: %w: %s", decad.ErrMalformedMesh, err)
	}
	topology, err := readTopology(ctx, model)
	if err != nil {
		return nil, err
	}
	body := &Body{model: model, sourceBound: sourceBound, hasSourceBound: magic == "DCS2"}
	switch {
	case magic == analyticMagic:
		if body.view, err = entityTopology(model, topology); err != nil {
			return nil, err
		}
		body.entities = topology
	case topology.Labeled:
		if err := body.readFacetGroups(ctx, topology, max(sourceBound, facetChord)); err != nil {
			return nil, err
		}
	}
	return body, nil
}

// IsSheet reports whether the source was a sheet body.
func (b *Body) IsSheet() bool { return b != nil && b.sheet }

// IsDisplayMesh reports whether the frame holds a display mesh.
func (b *Body) IsDisplayMesh() bool { return b != nil && b.displayMesh }

// IsUnverified reports whether the sender skipped display mesh verification.
func (b *Body) IsUnverified() bool { return b != nil && b.unverified }

// SourceBoundaryBound returns the sender's claimed bound for faceted output.
func (b *Body) SourceBoundaryBound() (units.Value, bool) {
	if b == nil || !b.hasSourceBound {
		return units.Millimeters(0), false
	}
	return units.Millimeters(b.sourceBound), true
}

// Tessellate produces a mesh at the receiver's requested circular chord. The
// options lower the triangle and byte limits; a limit above the 5,000,000
// triangle ceiling is clamped to it. A mesh past a limit is
// [decad.ErrMeshTooLarge], refused before the sampling that would exceed it.
func (b *Body) Tessellate(ctx context.Context, tolerance units.Value, opts ...decad.MeshImportOption) (stepbrep.Mesh, error) {
	limits, chord, err := b.tessellationLimits(ctx, tolerance, opts)
	if err != nil {
		return stepbrep.Mesh{}, err
	}
	if b.facets != nil {
		return b.heldFacets(limits)
	}
	var mesh stepbrep.Mesh
	if b.items == nil {
		mesh, err = stepbrep.ReadWithLimits(ctx, b.model, limits.Triangles, limits.Bytes, chord)
	} else {
		mesh, err = stepbrep.ReadItems(ctx, b.model, b.scale, b.items, limits.Triangles, limits.Bytes, chord)
	}
	if err != nil {
		return stepbrep.Mesh{}, wireError(err)
	}
	if err := ctx.Err(); err != nil {
		return stepbrep.Mesh{}, err
	}
	return mesh, nil
}

// heldFacets returns a copy of the mesh held from Read within the limits. A facet record charges each vertex and
// triangle stepbrep.BytesPerElement; faceted STEP charges stepbrep.BytesPerTriangle each, as
// ReadWithLimits charges a read of the same record.
func (b *Body) heldFacets(limits meshparse.Limits) (stepbrep.Mesh, error) {
	nv, nt := int64(len(b.facets.Vertices)), int64(len(b.facets.Triangles))
	need := nt * stepbrep.BytesPerTriangle
	if b.model == nil {
		need = (nv + nt) * stepbrep.BytesPerElement
	}
	if nt > int64(limits.Triangles) || need > limits.Bytes {
		return stepbrep.Mesh{}, fmt.Errorf("stepwire: %w: held mesh", decad.ErrMeshTooLarge)
	}
	return stepbrep.Mesh{Vertices: slices.Clone(b.facets.Vertices), Triangles: slices.Clone(b.facets.Triangles)}, nil
}

func chordMM(v units.Value) (float64, error) {
	if v.Kind() != units.Length {
		return 0, decad.ErrUnitKind
	}
	value, err := v.In(units.Millimeter)
	if err != nil || math.IsNaN(value) || math.IsInf(value, 0) {
		return 0, decad.ErrNotFinite
	}
	if value <= 0 {
		return 0, decad.ErrDegenerate
	}
	return value, nil
}
