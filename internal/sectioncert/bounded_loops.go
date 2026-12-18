package sectioncert

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

// ReconstructBoundedLoops accepts only the two ordered rings of the
// certified inset. Reconstruction checks each ring against Sketch's
// actual profile, including which ring is the hole.
func ReconstructBoundedLoops(ctx context.Context, polygons [][]planePoint,
	frame r3.Frame, inset *prismrecord.InsetSection) (*sketch.Sketch, []*sketch.Profile, error) {
	if !inset.Matches(polygons) {
		return nil, nil, fmt.Errorf("%w: bounded Section has different rings", decaderr.ErrUnsupported)
	}
	regions := []meshslice.Region{{Outer: 0, Holes: []int{1}}}
	s, profiles, err := reconstructMeshSections(ctx, polygons, regions, frame, inset.LocalBound())
	if err != nil {
		return nil, nil, err
	}
	cert, ok := obliqueSectionKey.Load(s)
	if !ok {
		return nil, nil, fmt.Errorf("%w: missing inset Section certificate", decaderr.ErrUnsupported)
	}
	cert.Inset = inset
	return s, profiles, nil
}
