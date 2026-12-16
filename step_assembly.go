package decad

import (
	"context"
	"errors"
	"fmt"
	"image/color"
	"io"
	"math"

	"github.com/lestrrat-3d/decad/internal/stepasm"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// STEPAssembly is the product structure [ReadSTEPAssembly] reads.
type STEPAssembly struct {
	// Name is the root product's name; "" for a file with no assembly structure.
	Name string
	// Products are the distinct products, in order of first occurrence.
	Products []*STEPProduct
	// Occurrences are one per geometry-bearing NEXT_ASSEMBLY_USAGE_OCCURRENCE,
	// in ascending entity number.
	Occurrences []STEPOccurrence
}

// STEPProduct is one distinct part: its name, its mesh in its own coordinates
// and its colour.
type STEPProduct struct {
	Name string
	// Mesh is read as [ReadSTEP] reads a solid or surface model, at the call's
	// chord.
	Mesh *MeshBody
	// Color is nil when the file states no colour this reader reads; A is always
	// 255.
	Color *color.RGBA
}

// STEPOccurrence is one placed use of a product.
type STEPOccurrence struct {
	Name string
	// Product is shared by every occurrence of the same product definition.
	Product *STEPProduct
	// Placement maps Product.Mesh coordinates to assembly coordinates. It is
	// always valid and never a reflection.
	Placement r3.Transform
}

// ReadSTEPAssembly reads a STEP file's single-level AP214 product structure
// (agent-docs/format-io-design.md, STEP assembly import): the assembly's name,
// one product per distinct part definition with its mesh and colour, and one
// placed occurrence per usage of a geometry-bearing part. It reads every file
// export.STEPItems writes whose parts [ReadSTEP] reads alone. Each product's solids and surface models
// are read once, as [ReadSTEP] reads them, the split beside flat triangles included, however many
// occurrences it has. A
// file with no assembly structure gives one product with ReadSTEP's mesh and
// one occurrence at the identity.
//
// The reader refuses anything ambiguous and picks no default: nested or
// several top-level assemblies, mapped items, other usage kinds, a part with
// several shape representations, a solid in no part, a reversed or missing
// placement and representations in different length units are
// [ErrUnsupported]; a structure that is not what it claims is
// [ErrMalformedMesh]. A colour other than decad's one-colour style chain reads
// as nil.
//
// [WithMaxMeshTriangles] is one budget across all products, and
// [WithMaxMeshBytes] and [WithChordTolerance] apply as for ReadSTEP. Input past
// a limit is [ErrMeshTooLarge]. A product's B-rep error is ReadSTEP's, wrapped
// with the product's name. The read is all-or-nothing: an error returns no
// assembly.
//
// ctx and r MUST NOT be nil, each otherwise ErrDegenerate. A canceled context
// returns its error.
func ReadSTEPAssembly(ctx context.Context, r io.Reader, opts ...MeshImportOption) (*STEPAssembly, error) {
	if ctx == nil || r == nil {
		return nil, fmt.Errorf(`%w: reading a STEP assembly needs a context and a reader`, ErrDegenerate)
	}
	l, err := meshLimits(opts)
	if err != nil {
		return nil, err
	}
	model, err := readSTEPModel(ctx, r, l)
	if err != nil {
		return nil, err
	}
	chord := stepChord(l)
	if !hasUsage(model) {
		return readSTEPSingle(ctx, model, l.Triangles, chord)
	}
	s, err := stepasm.Read(model)
	if err != nil {
		return nil, stepReadError(err)
	}
	scale, err := stepbrep.LengthScale(model)
	if err != nil {
		return nil, stepReadError(err)
	}
	out := &STEPAssembly{Name: s.Name, Products: make([]*STEPProduct, len(s.Products))}
	used := 0
	for i, p := range s.Products {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		remaining := l.Triangles - used
		if remaining <= 0 {
			return nil, fmt.Errorf("%w: STEP product %q: the products before it spent the %d triangle limit", ErrMeshTooLarge, p.Name, l.Triangles)
		}
		mesh, err := stepbrep.ReadItems(ctx, model, scale, p.Items, remaining, math.MaxInt64, chord)
		if err != nil {
			// A canceled context is the caller's own, not the product's fault.
			if canceled(err) {
				return nil, err
			}
			return nil, fmt.Errorf("STEP product %q: %w", p.Name, stepReadError(err))
		}
		body, err := newReadMeshBody(ctx, mesh.Vertices, mesh.Triangles)
		if err != nil {
			return nil, err
		}
		used += len(mesh.Triangles)
		product := &STEPProduct{Name: p.Name, Mesh: body}
		if p.Color != nil {
			product.Color = &color.RGBA{R: p.Color[0], G: p.Color[1], B: p.Color[2], A: 255}
		}
		out.Products[i] = product
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	out.Occurrences = make([]STEPOccurrence, len(s.Occurrences))
	for i, o := range s.Occurrences {
		out.Occurrences[i] = STEPOccurrence{Name: o.Name, Product: out.Products[o.Product], Placement: o.Placement}
	}
	return out, nil
}

// hasUsage reports whether the model holds a NEXT_ASSEMBLY_USAGE_OCCURRENCE as
// a simple instance.
func hasUsage(m *stepread.Model) bool {
	for _, e := range m.Entities {
		if e.Name == "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
			return true
		}
	}
	return false
}

// canceled reports the only errors a context's Err may return.
func canceled(err error) bool {
	return errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded)
}

// readSTEPSingle reads a file with no assembly structure as one product, as
// ReadSTEP reads it (SA0). Placement entities without a usage, or a usage
// inside a complex instance, are ErrUnsupported.
func readSTEPSingle(ctx context.Context, model *stepread.Model, limit int, chord float64) (*STEPAssembly, error) {
	if name := stepbrep.AssemblyEntity(model); name != "" {
		return nil, fmt.Errorf("%w: the file places shapes with a %s but has no assembly usage this reader reads", ErrUnsupported, name)
	}
	name, err := soleProductName(model)
	if err != nil {
		return nil, stepReadError(err)
	}
	mesh, err := stepbrep.ReadAtTolerance(ctx, model, limit, chord)
	if err != nil {
		return nil, stepReadError(err)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	body, err := newReadMeshBody(ctx, mesh.Vertices, mesh.Triangles)
	if err != nil {
		return nil, err
	}
	product := &STEPProduct{Name: name, Mesh: body}
	return &STEPAssembly{
		Products:    []*STEPProduct{product},
		Occurrences: []STEPOccurrence{{Name: name, Product: product, Placement: r3.Identity()}},
	}, nil
}

// soleProductName is the decoded name of the model's only PRODUCT, or "" when
// it has none, several, or one whose name is not a string.
func soleProductName(m *stepread.Model) (string, error) {
	var name stepread.String
	count, named := 0, false
	for _, e := range m.Entities {
		if e.Name != "PRODUCT" {
			continue
		}
		count++
		if len(e.Params) >= 2 {
			name, named = e.Params[1].(stepread.String)
		}
	}
	if count != 1 || !named {
		return "", nil
	}
	return stepread.DecodeString(name)
}
