package stepwire

import (
	"bytes"
	"context"
	"errors"
	"fmt"
	"io"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/meshparse"
	"github.com/lestrrat-3d/decad/internal/stepasm"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

type Assembly struct {
	Name        string
	Products    []*Product
	Occurrences []Occurrence
}

type Product struct {
	Name  string
	Body  *Body
	Color *[3]uint8
}

type Occurrence struct {
	Name      string
	Product   *Product
	Placement r3.Transform
}

// ReadSTEPAssembly retains each product's geometry and topology in local coordinates.
//
//nolint:dupl // Kept beside formerReadSTEPAssembly for differential verification.
func ReadSTEPAssembly(ctx context.Context, r io.Reader, opts ...decad.MeshImportOption) (*Assembly, error) {
	if ctx == nil || r == nil {
		return nil, fmt.Errorf("stepwire: %w: nil argument", decad.ErrDegenerate)
	}
	limits, err := meshparse.OptionLimits(opts)
	if err != nil {
		return nil, err
	}
	if limits.Chord != 0 {
		return nil, fmt.Errorf("stepwire: %w: chord belongs to tessellation", decad.ErrDegenerate)
	}
	var held bytes.Buffer
	if _, err := io.Copy(&held, io.LimitReader(r, limits.Bytes+1)); err != nil {
		return nil, fmt.Errorf("stepwire: STEP read failed: %w", err)
	}
	if int64(held.Len()) > limits.Bytes {
		return nil, fmt.Errorf("stepwire: %w: more than %d bytes", decad.ErrMeshTooLarge, limits.Bytes)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	m, err := stepread.Parse(held.Bytes())
	if err != nil {
		return nil, wireError(err)
	}
	hasUsage := false
	for _, e := range m.Entities {
		if e.Name == "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
			hasUsage = true
			break
		}
	}
	if !hasUsage {
		// The body is ReadSTEP's for the held bytes, from the model already parsed. ReadSTEP's look at the options and
		// its byte limit stay, ahead of its Err call: the caller's first Err may have changed the options.
		again, err := stepLimits(opts)
		if err != nil {
			return nil, err
		}
		// ReadSTEP reads at most again.Bytes+1 bytes, and none when that sum overflows.
		read := max(min(int64(held.Len()), again.Bytes+1), 0)
		if read > again.Bytes {
			return nil, fmt.Errorf("stepwire: %w: more than %d bytes", decad.ErrMeshTooLarge, again.Bytes)
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		model := m
		if read != int64(held.Len()) {
			if model, err = stepread.Parse(held.Bytes()[:read]); err != nil {
				return nil, fmt.Errorf("stepwire: %w: %s", decad.ErrMalformedMesh, err)
			}
		}
		body, err := stepModelBody(ctx, model)
		if err != nil {
			return nil, err
		}
		name, err := singleProductName(model)
		if err != nil {
			return nil, wireError(err)
		}
		p := &Product{Name: name, Body: body}
		return &Assembly{Products: []*Product{p}, Occurrences: []Occurrence{{Name: name, Product: p, Placement: r3.Identity()}}}, nil
	}
	s, err := stepasm.Read(m)
	if err != nil {
		if errors.Is(err, stepasm.ErrMalformed) {
			return nil, fmt.Errorf("stepwire: %w: %s", decad.ErrMalformedMesh, err)
		}
		return nil, wireError(err)
	}
	out := &Assembly{Name: s.Name, Products: make([]*Product, len(s.Products))}
	var scale stepbrep.ModelScale
	for i, p := range s.Products {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		// The unit is the file's, so it is read once, where the first product's errors are reported.
		if i == 0 {
			if scale, err = stepbrep.ReadModelScale(m); err != nil {
				return nil, fmt.Errorf("STEP product %q: %w", p.Name, wireError(err))
			}
		}
		body, err := readProduct(ctx, m, p, scale)
		if err != nil {
			// A canceled context is the caller's own, not the product's fault.
			if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
				return nil, err
			}
			return nil, fmt.Errorf("STEP product %q: %w", p.Name, err)
		}
		out.Products[i] = &Product{Name: p.Name, Body: body, Color: p.Color}
	}
	for _, o := range s.Occurrences {
		out.Occurrences = append(out.Occurrences, Occurrence{Name: o.Name, Product: out.Products[o.Product], Placement: o.Placement})
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return out, nil
}

func readProduct(ctx context.Context, m *stepread.Model, p stepasm.Product, scale stepbrep.ModelScale) (*Body, error) {
	faceted := p.Description == "faceted decad solid" || p.Description == "faceted decad sheet"
	t, err := stepbrep.ReadItemTopologyScaled(m, scale, p.Items, maxTriangles, p.Description == "faceted decad solid")
	if err != nil {
		return nil, wireError(err)
	}
	sheet := true
	for _, id := range p.Items {
		if m.Entities[id].Name != "SHELL_BASED_SURFACE_MODEL" {
			sheet = false
		}
	}
	b := &Body{model: m, items: p.Items, scale: scale.Millimeters(), sheet: sheet}
	switch {
	case t.Labeled:
		if err := b.readFacetGroups(ctx, t, facetChord); err != nil {
			return nil, err
		}
	case !faceted:
		if b.view, err = entityTopology(m, t); err != nil {
			return nil, err
		}
		b.entities = t
	}
	return b, nil
}

func singleProductName(m *stepread.Model) (string, error) {
	var raw stepread.String
	count := 0
	for _, e := range m.Entities {
		if e.Name == "PRODUCT" {
			count++
			if len(e.Params) >= 2 {
				raw, _ = e.Params[1].(stepread.String)
			}
		}
	}
	if count != 1 {
		return "", nil
	}
	return stepread.DecodeString(raw)
}
