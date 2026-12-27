package stepbrep

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/stepread"
)

const entityFacetedBrep = "FACETED_BREP"

// walkFacetedShell checks each face before visiting it. It charges polygon
// point uses to the shared allowance, including repeated references.
func walkFacetedShell(m *stepread.Model, solid stepread.Entity, remaining *int, visit func(stepread.Value, bool) error) error {
	if len(solid.Params) != 2 {
		return fmt.Errorf("%w: FACETED_BREP #%d needs a closed shell", ErrMalformed, solid.ID)
	}
	shell := referencedEntity(m, solid.Params[1])
	if shell.Name != entityClosedShell || len(shell.Params) != 2 {
		return fmt.Errorf("%w: FACETED_BREP #%d needs a closed shell", ErrMalformed, solid.ID)
	}
	faces, _ := shell.Params[1].(stepread.List)
	if len(faces) == 0 {
		return fmt.Errorf("%w: faceted shell #%d has no faces", ErrMalformed, shell.ID)
	}
	if len(faces) > *remaining {
		return fmt.Errorf("%w: faceted shell #%d has %d faces with %d remaining", ErrTooLarge, shell.ID, len(faces), *remaining)
	}
	for _, value := range faces {
		face := referencedEntity(m, value)
		if err := checkFacetedFace(m, face, remaining); err != nil {
			return err
		}
		if err := visit(value, false); err != nil {
			return err
		}
	}
	return nil
}

func checkFacetedFace(m *stepread.Model, face stepread.Entity, remaining *int) error {
	if face.Name != "FACE_SURFACE" || len(face.Params) != 4 ||
		referencedEntity(m, face.Params[2]).Name != "PLANE" {
		return fmt.Errorf("%w: a faceted shell needs planar FACE_SURFACE faces", ErrMalformed)
	}
	bounds, _ := face.Params[1].(stepread.List)
	if len(bounds) == 0 {
		return fmt.Errorf("%w: faceted face #%d has no bounds", ErrMalformed, face.ID)
	}
	if len(bounds) > *remaining {
		return fmt.Errorf("%w: too many bounds on faceted face #%d", ErrTooLarge, face.ID)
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
		// Three polygon points pay for one triangle. Larger loops also pay
		// for each additional point before either reader follows its reference.
		cost := len(points) - 2
		if cost > *remaining {
			return fmt.Errorf("%w: too many polygon points on faceted face #%d", ErrTooLarge, face.ID)
		}
		*remaining -= cost
	}
	return nil
}

func referencedEntity(m *stepread.Model, value stepread.Value) stepread.Entity {
	ref, ok := value.(stepread.Ref)
	if !ok {
		return stepread.Entity{}
	}
	return m.Entities[int(ref)]
}
