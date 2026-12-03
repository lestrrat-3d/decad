package stepbrep

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/stepread"
)

const entityFacetedBrep = "FACETED_BREP"

// validateFacetedShell checks the narrower FACETED_BREP schema before either
// reader walks the shell. The plane, polygon and topology readers still own
// point validation, orientation, grouping and triangle charges.
func validateFacetedShell(m *stepread.Model, solid stepread.Entity, limit int) error {
	if len(solid.Params) != 2 {
		return fmt.Errorf("%w: FACETED_BREP #%d needs a closed shell", ErrMalformed, solid.ID)
	}
	shell := referencedEntity(m, solid.Params[1])
	if shell.Name != "CLOSED_SHELL" || len(shell.Params) != 2 {
		return fmt.Errorf("%w: FACETED_BREP #%d needs a closed shell", ErrMalformed, solid.ID)
	}
	faces, _ := shell.Params[1].(stepread.List)
	if len(faces) == 0 {
		return fmt.Errorf("%w: faceted shell #%d has no faces", ErrMalformed, shell.ID)
	}
	if len(faces) > limit {
		return fmt.Errorf("%w: faceted shell #%d has %d faces with %d remaining", ErrTooLarge, shell.ID, len(faces), limit)
	}
	for _, value := range faces {
		face := referencedEntity(m, value)
		if face.Name != "FACE_SURFACE" || len(face.Params) != 4 ||
			referencedEntity(m, face.Params[2]).Name != "PLANE" {
			return fmt.Errorf("%w: faceted shell #%d needs planar FACE_SURFACE faces", ErrMalformed, shell.ID)
		}
		bounds, _ := face.Params[1].(stepread.List)
		if len(bounds) == 0 {
			return fmt.Errorf("%w: faceted face #%d has no bounds", ErrMalformed, face.ID)
		}
		for _, value := range bounds {
			bound := referencedEntity(m, value)
			if (bound.Name != faceOuterBound && bound.Name != entityFaceBound) || len(bound.Params) != 3 {
				return fmt.Errorf("%w: faceted face #%d needs face bounds", ErrMalformed, face.ID)
			}
			loop := referencedEntity(m, bound.Params[1])
			if loop.Name != entityPolyLoop || len(loop.Params) != 2 {
				return fmt.Errorf("%w: faceted face #%d requires POLY_LOOP bounds", ErrMalformed, face.ID)
			}
			points, _ := loop.Params[1].(stepread.List)
			if len(points) < 3 {
				return fmt.Errorf("%w: POLY_LOOP #%d has %d points", ErrMalformed, loop.ID, len(points))
			}
		}
	}
	return nil
}

func referencedEntity(m *stepread.Model, value stepread.Value) stepread.Entity {
	ref, _ := value.(stepread.Ref)
	return m.Entities[int(ref)]
}
