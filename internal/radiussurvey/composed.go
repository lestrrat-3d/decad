package radiussurvey

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/verifypublish"
	"github.com/lestrrat-3d/r3"
)

// Sweep reads a solid Sweep along lines and arcs from the prism or Revolve each of its runs is recorded as. The runs
// join tangentially, so no face lies between them. A path that misses the given one, and a run that a later Cut
// rebuilt, leave the survey undecided.
func Sweep(pl sweeprecord.Payload) verifypublish.ScalarSurvey {
	if pl.SurfaceResult || pl.Off != (sweeprecord.OffPath{}) {
		return verifypublish.ScalarSurvey{}
	}
	spans := pl.Spans
	if len(spans) == 0 {
		spans = []sweeprecord.SpanPayload{{Prism: pl.Prism, Revolve: pl.Revolve, Arc: pl.Arc}}
	}
	agg := survey2d.MinAggregate()
	for _, span := range spans {
		if span.Axial {
			return verifypublish.ScalarSurvey{}
		}
		var read verifypublish.ScalarSurvey
		if span.Arc {
			turned := span.Revolve
			delta, shift := turned.SectionDelta, turned.ArcShift
			if !turned.ShiftIsRadial() {
				delta, shift = turned.OutlineDelta(), 0
			}
			read = Placed(Revolve(turned.Profile, turned.Ax, delta, shift), turned.Frame, turned.Xform)
		} else {
			read = Placed(Prism(span.Prism.Profile, span.Prism.SectionDelta), span.Prism.Frame, span.Prism.Xform)
		}
		if !take(&agg, read) {
			return verifypublish.ScalarSurvey{}
		}
	}
	return Resolve(agg)
}

// Inset reads a straight prism with turned holes through its record: the prism's own concave walls, and the one curved
// wall of each hole's tool, seen from the material. A turned host, a boss, and a tool with another shape of wall
// leave the survey undecided.
func Inset(in revolveseat.Inset) verifypublish.ScalarSurvey {
	if in.Host != nil || len(in.Bosses) != 0 {
		return verifypublish.ScalarSurvey{}
	}
	agg := survey2d.MinAggregate()
	if !take(&agg, Placed(Prism(in.Prism.Profile, in.Prism.SectionDelta), in.Prism.Frame, in.Prism.Xform)) {
		return verifypublish.ScalarSurvey{}
	}
	for _, void := range in.Voids {
		radius, bound, ok := holeRadius(void.Tool)
		if void.Blurred || !ok {
			return verifypublish.ScalarSurvey{}
		}
		// The tool keeps its own placement, which need not be the prism's or an exact one.
		read := Placed(verifypublish.ScalarSurvey{Reading: &radius, Bound: bound, OK: true}, void.Tool.Frame, void.Tool.Xform)
		if !take(&agg, read) {
			return verifypublish.ScalarSurvey{}
		}
	}
	return Resolve(agg)
}

// Placed charges read, a radius of a section as recorded, what the map that places the record can stretch it. A record
// placed by no nearly rigid map is undecided.
func Placed(read verifypublish.ScalarSurvey, frame r3.Frame, xform r3.Transform) verifypublish.ScalarSurvey {
	return charged(read, proofbound.PlacementDefect(frame, xform))
}

// charged widens read by what a map of that placement defect can stretch its radius. A proven absence stays one.
func charged(read verifypublish.ScalarSurvey, defect float64) verifypublish.ScalarSurvey {
	if !read.OK || read.Reading == nil {
		return read
	}
	if math.IsInf(defect, 1) {
		return verifypublish.ScalarSurvey{}
	}
	if defect != 0 {
		upper := proofbound.AbsSumUpper(*read.Reading, read.Bound)
		read.Bound = proofbound.AbsSumUpper(read.Bound, proofbound.PlacedRadiusCharge(upper, defect))
	}
	return read
}

// take adds read to agg, and reports whether read was decided.
func take(agg *survey2d.ExtremeAggregate, read verifypublish.ScalarSurvey) bool {
	if read.OK && read.Reading != nil {
		agg.Take(*read.Reading, read.Bound)
	}
	return read.OK
}

// holeRadius is the radius of the one curved wall of a hole's tool: a cylinder about the axis, or a sphere centered on
// it. The tool's other walls must be discs square to the axis, so the curved wall is part of the hole's surface. Each
// wall is classified from the recorded coordinates themselves, never from rounded axis coordinates: two of those can
// read equal where the recorded points differ.
func holeRadius(tool revolveplan.Payload) (float64, float64, bool) {
	if tool.OutlineDelta() != 0 || tool.SectionDelta != 0 || tool.BlendDelta != 0 || tool.ArcShift != 0 ||
		len(tool.Profile.Holes) != 0 {
		return 0, 0, false
	}
	along, across, ok := tool.Ax.Recorded()
	if !ok {
		return 0, 0, false
	}
	level := across(sectionrecord.Point2{U: tool.Ax.AU, V: tool.Ax.AV})
	radius, bound, found := 0.0, 0.0, 0
	for _, segment := range tool.Profile.Outer.Segments {
		var center sectionrecord.Point2
		switch seg := segment.(type) {
		case sectionrecord.LineSeg:
			// The recorded line's own ends state its direction, whatever range of it the loop walks.
			from, to := across(seg.Start), across(seg.End)
			switch {
			case from == level && to == level, along(seg.Start) == along(seg.End):
			case from == to:
				d := proofarith.DySubScalar(dyOf(from), dyOf(level))
				r, exact := proofarith.DyAbs(d).Float64()
				if !exact {
					return 0, 0, false
				}
				radius, bound, found = r, 0, found+1
			default:
				return 0, 0, false
			}
			continue
		case sectionrecord.CircleSeg:
			center = seg.Center
		case sectionrecord.ArcSeg:
			center = seg.Center
		default:
			return 0, 0, false
		}
		walk, err := boundarywalk.WalkOf(segment, nil)
		if err != nil || across(center) != level {
			return 0, 0, false
		}
		radius, bound, found = walk.Radius, walk.RadiusBound, found+1
	}
	return radius, bound, found == 1 && radius > 0 && !math.IsInf(bound, 1)
}

// dyOf is the exact value of a finite recorded coordinate.
func dyOf(x float64) proofarith.Dyadic {
	d, _ := proofarith.DyOf(x)
	return d
}
