package sectioncert

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

func reconstructMeshSections(ctx context.Context, polygons [][]planePoint, regions []meshslice.Region,
	frame r3.Frame, delta float64) (*sketch.Sketch, []*sketch.Profile, error) {
	world := sketch.NewWorld()
	plane, err := world.CreatePlaneFromFrame(frame)
	if err != nil {
		return nil, nil, err
	}
	s, err := world.CreateSketch(plane)
	if err != nil {
		return nil, nil, err
	}
	var points []*sketch.Point
	var lines []sketch.Entity
	records := make([]loopRecord, len(polygons))
	for i, polygon := range polygons {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		start := len(points)
		for _, p := range polygon {
			points = append(points, s.CreateReferencePoint(p.U, p.V, obliqueSectionSource))
		}
		for j, p := range polygon {
			next := (j + 1) % len(polygon)
			line, err := s.CreateReferenceLine(points[start+j], points[start+next], obliqueSectionSource)
			if err != nil {
				return nil, nil, err
			}
			lines = append(lines, line)
			records[i].Segments = append(records[i].Segments,
				lineSeg{Start: p, End: polygon[next], TStart: 0, TEnd: 1})
		}
	}
	work := freeform.NewFreeformWork()
	for _, region := range regions {
		expected := profileRecord{Outer: records[region.Outer]}
		for _, hole := range region.Holes {
			expected.Holes = append(expected.Holes, records[hole])
		}
		if _, err := momentinput.ChargeReconstruction(expected, work); err != nil {
			return nil, nil, err
		}
	}
	profiles := s.Profiles()
	selected := make([]*sketch.Profile, len(regions))
	authenticated := make([]profileRecord, len(regions))
	for _, profile := range profiles {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		if !profile.Valid {
			continue
		}
		recorded, _, _, err := momentinput.RecordProfileWithArea(s, profile)
		if err != nil {
			continue
		}
		for i, region := range regions {
			if selected[i] == nil && meshProfileMatches(recorded, region, polygons) {
				selected[i], authenticated[i] = profile, recorded
				break
			}
		}
	}
	for _, profile := range selected {
		if profile == nil {
			return nil, nil, fmt.Errorf("%w: Sketch did not reconstruct a mesh section region", decaderr.ErrUnsupported)
		}
	}
	certificate := &obliqueSectionCertificate{
		owner: s, revision: s.Revision(), Frame: frame, profiles: authenticated,
		Delta: delta, points: points, entities: lines,
	}
	if !obliqueSectionKey.Attach(s, certificate) {
		return nil, nil, fmt.Errorf("%w: mesh Section certificate failed", decaderr.ErrUnsupported)
	}
	return s, selected, nil
}

func meshProfileMatches(profile profileRecord, region meshslice.Region, polygons [][]planePoint) bool {
	if !sectionSameLineRing(profileRecord{Outer: profile.Outer}, polygons[region.Outer]) ||
		len(profile.Holes) != len(region.Holes) {
		return false
	}
	used := make([]bool, len(region.Holes))
	for _, hole := range profile.Holes {
		found := false
		for i, index := range region.Holes {
			if !used[i] && sectionSameLineRing(profileRecord{Outer: hole}, polygons[index]) {
				used[i], found = true, true
				break
			}
		}
		if !found {
			return false
		}
	}
	return true
}
