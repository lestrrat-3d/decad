package bodywire

import (
	"context"
	"image/color"
	"io"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/stepwire"
	"github.com/lestrrat-3d/r3"
)

// STEPAssembly is the product structure of a received STEP assembly.
type STEPAssembly struct {
	Name        string
	Products    []*STEPProduct
	Occurrences []STEPOccurrence
}

// STEPProduct is a distinct received part in its own coordinates.
type STEPProduct struct {
	Name  string
	Body  *Body
	Color *color.RGBA
}

// STEPOccurrence is one placed use of a product. Placement maps its body's
// coordinates to assembly coordinates. Occurrences share product handles.
type STEPOccurrence struct {
	Name      string
	Product   *STEPProduct
	Placement r3.Transform
}

// ReadSTEPAssembly reads a single-level STEP assembly into received bodies.
// Product ordering, names, colours and placements follow decad.ReadSTEPAssembly.
// A file without assembly structure is read as ReadSTEP and returned as one
// product at the identity. Each body has ReadSTEP's topology and errors, with
// product errors wrapped by name. The result is all-or-nothing.
//
// WithMaxMeshBytes bounds input; WithMaxMeshTriangles applies at tessellation.
// WithChordTolerance is ErrDegenerate: the chord is Tessellate's argument.
// ctx and r must not be nil.
func ReadSTEPAssembly(ctx context.Context, r io.Reader, opts ...decad.MeshImportOption) (*STEPAssembly, error) {
	a, err := stepwire.ReadSTEPAssembly(ctx, r, opts...)
	if err != nil {
		return nil, err
	}
	out := &STEPAssembly{Name: a.Name, Products: make([]*STEPProduct, len(a.Products))}
	products := make(map[*stepwire.Product]*STEPProduct, len(a.Products))
	for i, p := range a.Products {
		product := &STEPProduct{Name: p.Name, Body: newBody(p.Body)}
		if p.Color != nil {
			product.Color = &color.RGBA{R: p.Color[0], G: p.Color[1], B: p.Color[2], A: 255}
		}
		out.Products[i] = product
		products[p] = product
	}
	for _, occ := range a.Occurrences {
		out.Occurrences = append(out.Occurrences, STEPOccurrence{
			Name: occ.Name, Product: products[occ.Product], Placement: occ.Placement,
		})
	}
	return out, nil
}
