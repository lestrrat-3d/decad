package momentinput

import (
	"context"
	"fmt"
	"math"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sketchrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// ChargeReconstruction charges the whole-scene arrangements before sketch runs.
func ChargeReconstruction(profile Profile, work *freeform.FreeformWork) (uint64, error) {
	return chargeReconstruction(profile, work)
}

type momentEntityKey struct {
	kind   uint8
	first  Point2
	second Point2
	third  Point2
	radius float64
	// control identifies a free-form entity by its own defining data, which
	// no fixed number of Point2 fields can hold.
	control string
}

// analyticEntityKey is the interning key momentRecordScene builds an analytic
// segment's entity under, read off the segment's own defining data in constant
// time. Both that scene and reconstructionOf's chord count share it, so the
// charge cannot drift from the set of entities the arrangement actually holds.
//
// It reports false for every free-form kind. Those key on freeformEntityKey,
// which walks all the control points and allocates a string per segment — a pass
// the reconstruction charge must PRECEDE rather than run — so the chord count
// leaves them un-interned and counts each fragment for itself.
func analyticEntityKey(segment CurveSegment) (momentEntityKey, bool) {
	switch segment := segment.(type) {
	case LineSeg:
		return momentEntityKey{kind: 1, first: segment.Start, second: segment.End}, true
	case CircleSeg:
		radius, _ := segment.Radius.In(units.Millimeter)
		return momentEntityKey{kind: 2, first: segment.Center, radius: radius}, true
	case ArcSeg:
		return momentEntityKey{
			kind:   3,
			first:  segment.Center,
			second: segment.Start,
			third:  segment.End,
		}, true
	default:
		return momentEntityKey{}, false
	}
}

// freeformEntityKey renders a free-form segment's defining data as a key. It
// keys on the entity's OWN fields — control points, and a NURBS's degree, knots
// and weights — so two recorded segments dedupe exactly when they name the same
// entity.
func freeformEntityKey(kind uint8, points []Point2, extra ...float64) momentEntityKey {
	var b strings.Builder
	for _, point := range points {
		fmt.Fprintf(&b, "%v,%v;", point.U, point.V)
	}
	b.WriteByte('|')
	for _, value := range extra {
		fmt.Fprintf(&b, "%v;", value)
	}
	return momentEntityKey{kind: kind, control: b.String()}
}

// momentRecordScene builds the sketch entities the record names, deduplicating
// the ones several segments share. It reports whether every entity was created:
// an entity sketch declines to build is a record that does not reconstruct, so
// the answer above is a no-match rather than a failure to report.
func momentRecordScene(record Profile) (*sketch.Sketch, bool) {
	world := sketch.NewWorld()
	s, err := world.CreateSketch(world.XY())
	if err != nil {
		return nil, false
	}
	if ok, err := addMomentRecordEntities(record, s, nil); !ok || err != nil {
		return nil, false
	}
	return s, true
}

// ReconstructProfileOnFrame returns a Sketch profile only when Sketch's fresh
// arrangement and certified record match the source region. The returned
// Sketch is on frame and may enter a public feature through the usual seam.
func ReconstructProfileOnFrame(ctx context.Context, record Profile, frame r3.Frame) (*sketch.Sketch, *sketch.Profile, error) {
	return reconstructProfile(ctx, record, frame, false)
}

// RebuildsOnFrame is nil where Sketch arranges record's region from its own
// curves on frame. It returns no region: an arc across its circle's parameter
// zero whose end the record holds rounded matches the unrounded one (recordsMatch).
func RebuildsOnFrame(ctx context.Context, record Profile, frame r3.Frame) error {
	_, _, err := reconstructProfile(ctx, record, frame, true)
	return err
}

func reconstructProfile(ctx context.Context, record Profile, frame r3.Frame, rounded bool) (*sketch.Sketch, *sketch.Profile, error) {
	world := sketch.NewWorld()
	plane, err := world.CreatePlaneFromFrame(frame)
	if err != nil {
		return nil, nil, err
	}
	s, err := world.CreateSketch(plane)
	if err != nil {
		return nil, nil, err
	}
	ok, err := addMomentRecordEntities(record, s, ctx.Err)
	if err != nil {
		if canceled := ctx.Err(); canceled != nil {
			return nil, nil, canceled
		}
		return nil, nil, fmt.Errorf(`%w: section record cannot be reconstructed by Sketch: %v`, ErrUnsupported, err)
	}
	if !ok {
		return nil, nil, fmt.Errorf(`%w: section record cannot be reconstructed by Sketch`, ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return nil, nil, err
	}
	for _, profile := range s.Profiles() {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		if !profile.Valid {
			continue
		}
		// The scene belongs to this call and profile came directly from its
		// current arrangement, so no caller snapshot needs authentication.
		outer, holes, err := sketchrecord.RecordProfileLoops(profile)
		if err == nil && recordsMatch(record, Profile{Outer: outer, Holes: holes}, rounded) {
			return s, profile, nil
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, nil, err
	}
	return nil, nil, fmt.Errorf(`%w: Sketch did not certify the section record`, ErrUnsupported)
}

// ReconstructProfilesOnFrame is [ReconstructProfileOnFrame] for several disjoint regions on one Sketch: every
// record's entities are added to one scene, and the profiles returned are the Sketch arrangement's, one for each
// record in order, each certified equal to its record. A record Sketch does not arrange as exactly that region is
// ErrUnsupported; regions Sketch arranges that no record names, such as the empty space a hole encloses, are left out.
func ReconstructProfilesOnFrame(ctx context.Context, records []Profile, frame r3.Frame) (*sketch.Sketch, []*sketch.Profile, error) {
	world := sketch.NewWorld()
	plane, err := world.CreatePlaneFromFrame(frame)
	if err != nil {
		return nil, nil, err
	}
	s, err := world.CreateSketch(plane)
	if err != nil {
		return nil, nil, err
	}
	points := make(map[Point2]*sketch.Point)
	entities := make(map[momentEntityKey]struct{})
	for _, record := range records {
		ok, err := addMomentRecordEntitiesInto(record, s, ctx.Err, points, entities)
		if err != nil {
			if canceled := ctx.Err(); canceled != nil {
				return nil, nil, canceled
			}
			return nil, nil, fmt.Errorf(`%w: section record cannot be reconstructed by Sketch: %v`, ErrUnsupported, err)
		}
		if !ok {
			return nil, nil, fmt.Errorf(`%w: section record cannot be reconstructed by Sketch`, ErrUnsupported)
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, nil, err
	}
	// Sketch also arranges the empty space a hole encloses as a region of its own; those are not named by a
	// record and are left out. Every record must be arranged as exactly its region.
	out := make([]*sketch.Profile, len(records))
	for _, profile := range s.Profiles() {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		if !profile.Valid {
			continue
		}
		outer, holes, err := sketchrecord.RecordProfileLoops(profile)
		if err != nil {
			continue
		}
		for i, record := range records {
			if out[i] == nil && RecordsEqual(record, Profile{Outer: outer, Holes: holes}) {
				out[i] = profile
				break
			}
		}
	}
	for _, profile := range out {
		if profile == nil {
			return nil, nil, fmt.Errorf(`%w: Sketch did not certify every section region`, ErrUnsupported)
		}
	}
	return s, out, nil
}

func addMomentRecordEntities(record Profile, s *sketch.Sketch, poll func() error) (bool, error) {
	return addMomentRecordEntitiesInto(record, s, poll, make(map[Point2]*sketch.Point), make(map[momentEntityKey]struct{}))
}

// addMomentRecordEntitiesInto shares source entities across every region of a scene.
func addMomentRecordEntitiesInto(record Profile, s *sketch.Sketch, poll func() error,
	interned map[Point2]*sketch.Point, entities map[momentEntityKey]struct{},
) (bool, error) {
	point := func(value Point2) *sketch.Point {
		if existing, ok := interned[value]; ok {
			return existing
		}
		created := s.CreatePoint(value.U, value.V)
		interned[value] = created
		return created
	}
	points := func(values []Point2) []*sketch.Point {
		out := make([]*sketch.Point, len(values))
		for i, value := range values {
			out[i] = point(value)
		}
		return out
	}
	for _, loop := range append([]LoopRecord{record.Outer}, record.Holes...) {
		for _, segment := range loop.Segments {
			if poll != nil {
				if err := poll(); err != nil {
					return false, err
				}
			}
			switch segment := segment.(type) {
			case LineSeg:
				key, _ := analyticEntityKey(segment)
				if _, ok := entities[key]; !ok {
					s.CreateLine(point(segment.Start), point(segment.End))
					entities[key] = struct{}{}
				}
			case CircleSeg:
				key, _ := analyticEntityKey(segment)
				if _, ok := entities[key]; !ok {
					s.CreateCircle(point(segment.Center), key.radius)
					entities[key] = struct{}{}
				}
			case ArcSeg:
				key, _ := analyticEntityKey(segment)
				if _, ok := entities[key]; !ok {
					s.CreateArc(point(segment.Center), point(segment.Start), point(segment.End))
					entities[key] = struct{}{}
				}
			case SplineSeg:
				key := freeformEntityKey(4, segment.Control)
				if _, ok := entities[key]; !ok {
					if _, err := s.CreateSpline(points(segment.Control)...); err != nil {
						return false, err
					}
					entities[key] = struct{}{}
				}
			case ClosedSplineSeg:
				key := freeformEntityKey(5, segment.Control)
				if _, ok := entities[key]; !ok {
					if _, err := s.CreateClosedSpline(points(segment.Control)...); err != nil {
						return false, err
					}
					entities[key] = struct{}{}
				}
			case NURBSSeg:
				extra := append([]float64{float64(segment.Degree)}, segment.Knots...)
				extra = append(extra, segment.Weights...)
				key := freeformEntityKey(6, segment.Control, extra...)
				if _, ok := entities[key]; !ok {
					if _, err := s.CreateNURBS(segment.Degree, points(segment.Control), segment.Weights, segment.Knots); err != nil {
						return false, err
					}
					entities[key] = struct{}{}
				}
			case FitSplineSeg:
				key := freeformEntityKey(7, segment.Fit)
				if _, ok := entities[key]; !ok {
					if _, err := s.CreateFitSpline(points(segment.Fit)...); err != nil {
						return false, err
					}
					entities[key] = struct{}{}
				}
			default:
				return false, nil
			}
		}
	}
	return true, nil
}

// RecordsEqual reports whether two records state the same region: the same
// segments in the same walk, whichever segment each loop starts at and whatever
// order the holes come in.
//
// An arc across its circle's parameter zero is one segment in a record and two in
// a region sketch reports (sectionrecord.JoinCircleSeam). The two are equal only
// where the joined range holds the ends of both pieces exactly.
func RecordsEqual(a, b Profile) bool { return recordsMatch(a, b, false) }

// recordsMatch is RecordsEqual. With rounded, the end of such an arc that the
// joined range holds rounded matches every end that rounds to it. That answers
// whether sketch arranges the region, not which numbers its ends have.
func recordsMatch(a, b Profile, rounded bool) bool {
	if momentRecordsEqual(a, b) {
		return true
	}
	if !crossesSeam(a) && !crossesSeam(b) {
		return false
	}
	joinedA, exactA := joinSeams(a)
	joinedB, exactB := joinSeams(b)
	return (rounded || exactA && exactB) && momentRecordsEqual(joinedA, joinedB)
}

func momentRecordsEqual(a, b Profile) bool {
	if !momentLoopsEqual(a.Outer, b.Outer) || len(a.Holes) != len(b.Holes) {
		return false
	}
	matched := make([]bool, len(b.Holes))
	for _, holeA := range a.Holes {
		found := false
		for holeIndex, holeB := range b.Holes {
			if !matched[holeIndex] && momentLoopsEqual(holeA, holeB) {
				matched[holeIndex] = true
				found = true
				break
			}
		}
		if !found {
			return false
		}
	}
	return true
}

func momentLoopsEqual(a, b LoopRecord) bool {
	if len(a.Segments) != len(b.Segments) {
		return false
	}
	for offset := range b.Segments {
		equal := true
		for segmentIndex, segmentA := range a.Segments {
			if !momentSegmentsEqual(segmentA, b.Segments[(segmentIndex+offset)%len(b.Segments)]) {
				equal = false
				break
			}
		}
		if equal {
			return true
		}
	}
	return false
}

func momentSegmentsEqual(a, b CurveSegment) bool {
	switch a := a.(type) {
	case LineSeg:
		b, ok := b.(LineSeg)
		return ok && a == b
	case CircleSeg:
		b, ok := b.(CircleSeg)
		if !ok {
			return false
		}
		radiusA, _ := a.Radius.In(units.Millimeter)
		radiusB, _ := b.Radius.In(units.Millimeter)
		return a.Center == b.Center &&
			radiusA == radiusB &&
			a.CCW == b.CCW &&
			a.TStart == b.TStart &&
			a.TEnd == b.TEnd
	case ArcSeg:
		b, ok := b.(ArcSeg)
		return ok && a == b
	case SplineSeg:
		b, ok := b.(SplineSeg)
		return ok && slices.Equal(a.Control, b.Control) && a.TStart == b.TStart && a.TEnd == b.TEnd
	case ClosedSplineSeg:
		b, ok := b.(ClosedSplineSeg)
		return ok && slices.Equal(a.Control, b.Control) &&
			a.CCW == b.CCW && a.TStart == b.TStart && a.TEnd == b.TEnd
	case NURBSSeg:
		b, ok := b.(NURBSSeg)
		return ok && a.Degree == b.Degree &&
			slices.Equal(a.Control, b.Control) &&
			slices.Equal(a.Knots, b.Knots) &&
			slices.Equal(a.Weights, b.Weights) &&
			a.TStart == b.TStart && a.TEnd == b.TEnd
	case FitSplineSeg:
		b, ok := b.(FitSplineSeg)
		return ok && slices.Equal(a.Fit, b.Fit) && a.TStart == b.TStart && a.TEnd == b.TEnd
	default:
		return false
	}
}

// reconstructionOf reads that model off a checked record. Every segment counts,
// whatever its kind: the chord total is the arrangement's own element count, and
// the arrangement is global.
//
// An entity SEVERAL segments name counts once, because momentRecordScene interns
// the entities it builds and the arrangement therefore holds one set of chords
// per distinct entity. That is the ordinary shape of a recorded region — one
// crossing cuts a circle into two fragments, and both name the same circle — so
// counting per fragment squares a chord total the scene never holds and refuses
// records whose reconstruction costs milliseconds.
//
// Only the kinds momentRecordScene keys on a fixed-size struct are interned
// here. A free-form key renders every control point into a string
// (freeformEntityKey), which is a per-element pass and an allocation this charge
// exists to precede, so free-form segments stay counted per fragment. That is
// conservative in the safe direction: an over-count of the scene, never an
// under-count of it. The default limit stops counting after its chord ceiling;
// an authenticated loft can use the larger private counter ceiling.
func reconstructionOf(record Profile) freeform.FreeformReconstruction {
	return reconstructionOfLimit(record, freeform.ReconstructionWorkLimit)
}

func reconstructionOfLimit(record Profile, limit uint64) freeform.FreeformReconstruction {
	chordCeiling := freeform.ReconstructionChordCeiling
	if limit > freeform.ReconstructionWorkLimit {
		chordCeiling = freeform.LoftReconstructionChordCeiling
	}
	var chords uint64
	var seen map[momentEntityKey]struct{}
	for _, loop := range append([]LoopRecord{record.Outer}, record.Holes...) {
		for _, segment := range loop.Segments {
			if chords > chordCeiling {
				break
			}
			if key, keyed := analyticEntityKey(segment); keyed {
				if _, duplicate := seen[key]; duplicate {
					continue
				}
				if seen == nil {
					seen = make(map[momentEntityKey]struct{})
				}
				seen[key] = struct{}{}
			}
			chords = freeform.ReconstructionCostAdd(chords, reconstructionChords(segment))
		}
	}
	return freeform.FreeformReconstruction{Chords: chords, Arrangement: freeform.ReconstructionCostMul(chords, chords)}
}

// chargeReconstruction levies the record-level part of that charge — the
// scene arrangement the validation runs to list its candidate profiles, and the
// one its rescaled retry runs — and returns the per-arrangement charge the
// candidate loop then levies for itself.
func chargeReconstruction(record Profile, work *freeform.FreeformWork) (uint64, error) {
	demand := reconstructionOfLimit(record, work.ReconstructionBudget())
	if err := work.ReconstructionStep(freeform.ReconstructionCostMul(2, demand.Arrangement)); err != nil {
		return 0, err
	}
	return demand.Arrangement, nil
}

// reconstructionChords is how many polyline chords sketch will create for the
// entity one recorded segment names. It is sampleParams's own table, keyed on
// the kind: a line is its own single chord, a free-form curve is chorded per
// control point over a floor, and everything curved and analytic is chorded per
// turn.
func reconstructionChords(segment CurveSegment) uint64 {
	switch segment := segment.(type) {
	case LineSeg:
		return 1
	case ArcSeg:
		return arcChords(segment)
	case SplineSeg:
		// An open cubic B-spline is sampled per SPAN, so the count comes off the
		// control count less the degree — the one free-form kind whose sample
		// count is not simply its control count.
		return freeform.FreeformChords(len(segment.Control) - 3)
	case ClosedSplineSeg:
		return freeform.FreeformChords(len(segment.Control))
	case NURBSSeg:
		return freeform.FreeformChords(len(segment.Control))
	case FitSplineSeg:
		return freeform.FreeformChords(len(segment.Fit))
	default:
		// A circle, an ellipse, a conic and an elliptical arc all reach the same
		// per-turn branch. A whole turn is its own upper bound, and a partial
		// sweep is charged for a whole one rather than re-deriving a sweep the
		// record states as no field of its own.
		return freeform.AnalyticChordsPerTurn
	}
}

// arcChords is the per-turn count scaled by the arc's own sweep — an ArcSeg is
// swept counter-clockwise from Start to End about Center, which is the sweep
// sketch derives from the same three pinned points. A sweep that is not a
// positive angle inside one turn is charged a whole turn, which the sampler
// itself cannot exceed.
func arcChords(seg ArcSeg) uint64 {
	sweep := math.Atan2(seg.End.V-seg.Center.V, seg.End.U-seg.Center.U) -
		math.Atan2(seg.Start.V-seg.Center.V, seg.Start.U-seg.Center.U)
	if sweep <= 0 {
		sweep += 2 * math.Pi
	}
	if !(sweep > 0) || sweep > 2*math.Pi {
		return freeform.AnalyticChordsPerTurn
	}
	chords := uint64(math.Ceil(freeform.AnalyticChordsPerTurn * sweep / (2 * math.Pi)))
	if chords < 2 {
		return 2
	}
	return chords
}

func crossesSeam(p Profile) bool {
	return slices.ContainsFunc(append([]LoopRecord{p.Outer}, p.Holes...), func(loop LoopRecord) bool {
		return slices.ContainsFunc(loop.Segments, func(seg CurveSegment) bool {
			circle, ok := seg.(CircleSeg)
			return ok && circle.CrossesSeam()
		})
	})
}

// joinSeams is p with the arcs across parameter zero joined. exact is false where
// a joined range rounds.
func joinSeams(p Profile) (out Profile, exact bool) {
	exact = true
	join := func(loop LoopRecord) LoopRecord {
		joined, _, shift := sectionrecord.JoinLoopSeams(loop)
		exact = exact && !slices.ContainsFunc(shift, func(moved float64) bool { return moved != 0 })
		return joined
	}
	out.Outer = join(p.Outer)
	for _, hole := range p.Holes {
		out.Holes = append(out.Holes, join(hole))
	}
	return out, exact
}
