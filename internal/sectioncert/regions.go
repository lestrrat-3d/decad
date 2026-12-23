package sectioncert

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sketchrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// ReconstructBoundedRegions rebuilds recorded regions of whole lines, arcs and
// circles as locked references of one Sketch on frame, and attaches the private
// certificate that states their boundaries lie within delta of the section they
// stand for. The profiles return in record order. A region that Sketch does not
// arrange as exactly its record, or one with any other segment, is
// ErrUnsupported.
func ReconstructBoundedRegions(ctx context.Context, regions []profileRecord, frame r3.Frame, delta float64) (
	*sketch.Sketch, []*sketch.Profile, error,
) {
	if len(regions) == 0 || !(delta >= 0) {
		return nil, nil, fmt.Errorf("%w: Section has no bounded region", decaderr.ErrUnsupported)
	}
	work := freeform.NewFreeformWork()
	for _, region := range regions {
		if _, err := momentinput.ChargeReconstruction(region, work); err != nil {
			return nil, nil, err
		}
	}
	world := sketch.NewWorld()
	plane, err := world.CreatePlaneFromFrame(frame)
	if err != nil {
		return nil, nil, err
	}
	s, err := world.CreateSketch(plane)
	if err != nil {
		return nil, nil, err
	}
	scene := referenceScene{s: s, interned: make(map[planePoint]*sketch.Point)}
	for _, region := range regions {
		for _, loop := range append([]loopRecord{region.Outer}, region.Holes...) {
			if err := ctx.Err(); err != nil {
				return nil, nil, err
			}
			for _, segment := range loop.Segments {
				if err := scene.add(segment); err != nil {
					return nil, nil, fmt.Errorf("%w: bounded Section reference geometry: %v", decaderr.ErrUnsupported, err)
				}
			}
		}
	}
	selected := make([]*sketch.Profile, len(regions))
	recorded := make([]profileRecord, len(regions))
	for _, profile := range s.Profiles() {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		if !profile.Valid {
			continue
		}
		// The scene belongs to this call and profile came from its current
		// arrangement, so no caller snapshot needs authentication.
		outer, holes, err := sketchrecord.RecordProfileLoops(profile)
		if err != nil {
			continue
		}
		record := profileRecord{Outer: outer, Holes: holes}
		for i, region := range regions {
			if selected[i] == nil && momentinput.RecordsEqual(region, record) {
				selected[i], recorded[i] = profile, record
				break
			}
		}
	}
	for _, profile := range selected {
		if profile == nil {
			return nil, nil, fmt.Errorf("%w: Sketch did not certify every bounded Section region", decaderr.ErrUnsupported)
		}
	}
	certificate := &obliqueSectionCertificate{
		owner: s, revision: s.Revision(), Frame: frame, profiles: recorded,
		Delta: delta, points: scene.points, entities: scene.entities,
	}
	if !obliqueSectionKey.Attach(s, certificate) {
		return nil, nil, fmt.Errorf("%w: bounded Section certificate failed", decaderr.ErrUnsupported)
	}
	return s, selected, nil
}

// referenceScene adds record segments to s as locked references. Segments that
// name one point share it, so the loops close.
type referenceScene struct {
	s        *sketch.Sketch
	interned map[planePoint]*sketch.Point
	points   []*sketch.Point
	entities []sketch.Entity
}

func (r *referenceScene) point(p planePoint) *sketch.Point {
	if point, ok := r.interned[p]; ok {
		return point
	}
	point := r.s.CreateReferencePoint(p.U, p.V, obliqueSectionSource)
	r.interned[p] = point
	r.points = append(r.points, point)
	return point
}

func (r *referenceScene) add(segment curveSegment) error {
	switch segment := segment.(type) {
	case lineSeg:
		line, err := r.s.CreateReferenceLine(r.point(segment.Start), r.point(segment.End), obliqueSectionSource)
		if err != nil {
			return err
		}
		r.entities = append(r.entities, line)
	case sectionrecord.ArcSeg:
		arc, err := r.s.CreateReferenceArc(r.point(segment.Center), r.point(segment.Start), r.point(segment.End), obliqueSectionSource)
		if err != nil {
			return err
		}
		r.entities = append(r.entities, arc)
	case sectionrecord.CircleSeg:
		radius, err := segment.Radius.In(units.Millimeter)
		if err != nil {
			return err
		}
		circle, err := r.s.CreateReferenceCircle(r.point(segment.Center), radius, obliqueSectionSource)
		if err != nil {
			return err
		}
		r.entities = append(r.entities, circle)
	default:
		return fmt.Errorf("segment %T is not a line, arc or circle", segment)
	}
	return nil
}
