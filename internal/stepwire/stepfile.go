package stepwire

import (
	"bytes"
	"context"
	"fmt"
	"io"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/meshparse"
	"github.com/lestrrat-3d/decad/internal/stepread"
)

// ReadSTEP reads one STEP Part 21 file into a read-only body (agent-docs/body-wire-design.md "Received topology and
// readings"). It reads at most the WithMaxMeshBytes limit from r (ErrMeshTooLarge past it), parses the file
// (ErrMalformedMesh) and walks its faces and edges as Read walks a frame's: an assembly is ErrUnsupported. The body has
// no source bound. A labelled decad faceted solid's faces are its label groups, an unlabelled decad faceted product
// carries no face identity, and any other file's faces are its STEP faces. The
// triangle options apply at Tessellate; WithChordTolerance is ErrDegenerate, because Tessellate's tolerance is the
// chord.
func ReadSTEP(ctx context.Context, r io.Reader, opts ...decad.MeshImportOption) (*Body, error) {
	if ctx == nil || r == nil {
		return nil, fmt.Errorf("stepwire: %w: nil argument", decad.ErrDegenerate)
	}
	limits, err := stepLimits(opts)
	if err != nil {
		return nil, err
	}
	var held bytes.Buffer
	if _, err := io.Copy(&held, meshparse.ProbeReader(r, limits.Bytes)); err != nil {
		return nil, fmt.Errorf("stepwire: STEP read failed: %w", err)
	}
	if int64(held.Len()) > limits.Bytes {
		return nil, fmt.Errorf("stepwire: %w: more than %d bytes", decad.ErrMeshTooLarge, limits.Bytes)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	model, err := stepread.Parse(held.Bytes())
	if err != nil {
		return nil, fmt.Errorf("stepwire: %w: %s", decad.ErrMalformedMesh, err)
	}
	return stepModelBody(ctx, model)
}

// stepLimits resolves the options of a read that ends in one body.
func stepLimits(opts []decad.MeshImportOption) (meshparse.Limits, error) {
	limits, err := meshparse.OptionLimits(opts)
	if err != nil {
		return limits, err
	}
	if limits.Chord != 0 {
		return limits, fmt.Errorf("stepwire: %w: the chord is Tessellate's tolerance argument", decad.ErrDegenerate)
	}
	return limits, nil
}

// stepModelBody builds the body of a parsed file that holds no assembly.
func stepModelBody(ctx context.Context, model *stepread.Model) (*Body, error) {
	topology, err := readTopology(ctx, model)
	if err != nil {
		return nil, err
	}
	body := &Body{model: model, sheet: sheetModel(model)}
	switch {
	case topology.Labeled:
		if err := body.readFacetGroups(ctx, topology, facetChord); err != nil {
			return nil, err
		}
	case !facetedProduct(model):
		if body.view, err = entityTopology(model, topology); err != nil {
			return nil, err
		}
		body.entities = topology
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return body, nil
}

// sheetModel reports a model with surface models and no solids.
func sheetModel(m *stepread.Model) bool {
	surface := false
	for _, e := range m.Entities {
		switch e.Name {
		case "MANIFOLD_SOLID_BREP", "FACETED_BREP", "BREP_WITH_VOIDS":
			return false
		case "SHELL_BASED_SURFACE_MODEL":
			surface = true
		}
	}
	return surface
}

// facetedProduct reports a model whose one PRODUCT is described as a decad faceted solid or sheet: each of its STEP
// faces is one sender triangle, so its faces say nothing about the sender's.
func facetedProduct(m *stepread.Model) bool {
	description := ""
	products := 0
	for _, e := range m.Entities {
		if e.Name != "PRODUCT" {
			continue
		}
		products++
		if len(e.Params) >= 3 {
			if s, ok := e.Params[2].(stepread.String); ok {
				description = string(s)
			}
		}
	}
	return products == 1 && (description == "faceted decad solid" || description == "faceted decad sheet")
}
