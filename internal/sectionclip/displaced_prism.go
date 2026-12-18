package sectionclip

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// DisplacedPrismLoops is the recorded section of a prism whose section lies
// within pp.SectionDelta of the one it denotes, as polygons, the outer loop
// first and then the holes, for a plane parallel to its caps on its own axes.
// The section of such a plane is the record itself, so the caller states the
// displacement with it (sectioncert.ReconstructBoundedLoops). A plane that is
// not the prism's own, or a section with an arc or any curve, is refused: the
// bounded section is a polygon.
func DisplacedPrismLoops(ctx context.Context, pp prismPayload, plane r3.Frame) ([][]planePoint, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if !pp.SectionPlaneInside(plane) {
		return nil, fmt.Errorf(`%w: section of a prism whose section carries a proven displacement needs a plane on the prism's own axes within its caps`, decaderr.ErrUnsupported)
	}
	loops := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	polygons := make([][]planePoint, len(loops))
	for i, loop := range loops {
		if len(loop.Segments) == 0 {
			return nil, fmt.Errorf(`%w: section of a displaced prism needs non-empty closed loops`, decaderr.ErrUnsupported)
		}
		var first, previousEnd planePoint
		for j, segment := range loop.Segments {
			if j&63 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			line, ok := segment.(sectionrecord.LineSeg)
			if !ok {
				return nil, fmt.Errorf(`%w: section of a prism whose section carries a proven displacement needs straight sides`, decaderr.ErrUnsupported)
			}
			// The corner is the walk's own start only for a whole line. A part of a
			// line (a trimmed wall) starts somewhere the record does not state.
			var from, to planePoint
			switch {
			case line.TStart == 0 && line.TEnd == 1:
				from = line.Start
				to = line.End
			case line.TStart == 1 && line.TEnd == 0:
				from = line.End
				to = line.Start
			default:
				return nil, fmt.Errorf(`%w: section of a prism whose section carries a proven displacement needs whole straight sides`, decaderr.ErrUnsupported)
			}
			if j == 0 {
				first = from
			} else if previousEnd != from {
				return nil, fmt.Errorf(`%w: section of a displaced prism needs recorded line ends to meet exactly`, decaderr.ErrUnsupported)
			}
			polygons[i] = append(polygons[i], from)
			previousEnd = to
		}
		if previousEnd != first {
			return nil, fmt.Errorf(`%w: section of a displaced prism needs recorded line ends to close exactly`, decaderr.ErrUnsupported)
		}
	}
	return polygons, nil
}
