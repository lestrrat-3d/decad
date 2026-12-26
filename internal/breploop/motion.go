package breploop

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/loopmotion"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Displaced is what the carrier record of a displaced prism says about its
// brep face view, whose caps list the prism's loops in record order. Slack is
// Lemma H's bound between the view's outline and the one the prism denotes.
// Smooth[l][k] reports that junction k of loop l, at segment k's start, is
// tangent in the denoted outline itself. Recorded is the prism's carrier record
// with one entry for each wall of the blend outline, a joined run taking its
// first segment's, for breprecord.Payload.KeepCarriers.
//
// Inset is set instead of the other fields for a floor whose outline and fillet
// both come from one held thickness: each wall of the denoted body is the recorded
// one moved along its normal by at most Inset (agent-docs/modify-design.md §3.1f).
type Displaced struct {
	Inset    float64
	Slack    float64
	Smooth   [][]bool
	Recorded prismrecord.CarrierRecord
}

// DisplacedOf states pp on whole segments that share their corners
// (breprecord.WholeProfile). receiver keeps one segment per recorded one, to
// match a selection against; blend joins the arcs of one circle that follow each
// other, and Displaced describes blend. Every entry of the carrier record cr,
// and the section displacement, grows by the distance that moves a segment's
// end.
func DisplacedOf(pp prismrecord.Payload, cr prismrecord.CarrierRecord) (receiver, blend prismrecord.Payload, out *Displaced, err error) {
	whole, allow, err := breprecord.WholeProfile(pp.Profile)
	if err != nil {
		return prismrecord.Payload{}, prismrecord.Payload{}, nil, err
	}
	receiver = pp
	receiver.Profile, receiver.Carriers = whole, nil
	receiver.SectionDelta = proofbound.AbsSumUpper(pp.SectionDelta, allow)

	source, held := profileLoops(pp.Profile), profileLoops(whole)
	view := prismrecord.CarrierRecord{SectionDelta: receiver.SectionDelta}
	out = &Displaced{}
	joined := make([]sectionrecord.LoopRecord, len(held))
	firsts := make([]sectionrecord.LoopRecord, len(held))
	for l := range held {
		var segment, junction, recorded []float64
		var smooth []bool
		n := len(held[l].Segments)
		for _, run := range circleRuns(source[l], held[l], cr.Segment[l]) {
			first, last := run[0], run[1]
			before := (first + n - 1) % n
			firsts[l].Segments = append(firsts[l].Segments, source[l].Segments[first])
			recorded = append(recorded, cr.Segment[l][first])
			joined[l].Segments = append(joined[l].Segments, spanRun(held[l].Segments[first], held[l].Segments[last]))
			segment = append(segment, proofbound.AbsSumUpper(cr.Segment[l][first], allow))
			junction = append(junction, proofbound.AbsSumUpper(cr.Junction[l][last], allow))
			smooth = append(smooth, cr.Segment[l][before] == 0 && cr.Segment[l][first] == 0 && cr.Junction[l][before] == 0 &&
				capband.JoinIsG1(source[l].Segments[before], source[l].Segments[first]))
		}
		view.Segment = append(view.Segment, segment)
		view.Junction = append(view.Junction, junction)
		out.Recorded.Segment = append(out.Recorded.Segment, recorded)
		out.Smooth = append(out.Smooth, smooth)
	}
	view.Profile = momentinput.Profile{Outer: joined[0]}
	if len(joined) > 1 {
		view.Profile.Holes = joined[1:]
	}
	out.Recorded.Profile = momentinput.Profile{Outer: firsts[0]}
	if len(firsts) > 1 {
		out.Recorded.Profile.Holes = firsts[1:]
	}
	out.Slack = view.HMax()
	blend = receiver
	blend.Profile = view.Profile
	return receiver, blend, out, nil
}

// circleRuns splits a loop into runs of consecutive segments, each given by its
// first and last index. A run longer than one is the arcs of one recorded circle
// that meet at one point of it and carry no error, so the denoted outline has
// one arc there. A run may pass the loop's end. A loop that is one circle
// throughout stays as recorded.
func circleRuns(source, held sectionrecord.LoopRecord, entries []float64) [][2]int {
	n := len(source.Segments)
	continues := make([]bool, n) // segment k goes on along the circle of the one before
	breaks := 0
	for k := range n {
		before := (k + n - 1) % n
		a, okA := held.Segments[before].(sectionrecord.ArcSeg)
		b, okB := held.Segments[k].(sectionrecord.ArcSeg)
		continues[k] = okA && okB && before != k && a.TStart == b.TStart && entries[before] == 0 && entries[k] == 0 &&
			boundarywalk.SameCircleSeam(source.Segments[before], source.Segments[k])
		if !continues[k] {
			breaks++
		}
	}
	var runs [][2]int
	for k := range n {
		if continues[k] && breaks > 0 {
			continue
		}
		last := k
		for breaks > 0 && continues[(last+1)%n] {
			last = (last + 1) % n
		}
		runs = append(runs, [2]int{k, last})
	}
	return runs
}

// spanRun is the segment from first's start to last's end, both walked.
func spanRun(first, last sectionrecord.CurveSegment) sectionrecord.CurveSegment {
	a, okA := first.(sectionrecord.ArcSeg)
	b, okB := last.(sectionrecord.ArcSeg)
	if !okA || !okB {
		return first
	}
	if a.TStart == 0 {
		a.End = b.End
	} else {
		a.Start = b.Start
	}
	return a
}

func profileLoops(p momentinput.Profile) []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{p.Outer}, p.Holes...)
}

// faceDisplacement is what the record's own faces say about the touched loop sel,
// one of the count loops of its face. A face's Delta bounds how far every point of
// its loops lies from the point it denotes, so it is Lemma H's bound for all of
// them. A junction is tangent in the denoted outline where both its walls state no
// displacement and the recorded join is tangent. ok is false where a face beside
// the loop is touched itself, belongs to an earlier band, or is a planar one that
// stripClear does not clear.
func (r *State) faceDisplacement(sel Sel, count int) (*Displaced, bool) {
	f := r.Payload.Faces[sel.Face]
	segments := f.RegionLoop(sel.Loop).Segments
	if len(sel.Beside) != len(segments) {
		return nil, false
	}
	out := &Displaced{Slack: f.Delta, Smooth: make([][]bool, count)}
	exact := make([]bool, len(segments))
	for i, b := range sel.Beside {
		if b.Touched || b.Terminal != nil || b.Planar && !r.stripClear(sel, b) {
			return nil, false
		}
		wall := r.Payload.Faces[r.Topology.Uses[b.Use].Face]
		slack := wall.Delta
		if b.Planar {
			slack = proofbound.AbsSumUpper(slack, wall.Z0Delta)
		}
		out.Slack = max(out.Slack, slack)
		exact[i] = slack == 0
	}
	smooth := make([]bool, len(segments))
	for k := range segments {
		before := (k + len(segments) - 1) % len(segments)
		smooth[k] = exact[before] && exact[k] && capband.JoinIsG1(segments[before], segments[k])
	}
	out.Smooth[sel.Loop] = smooth
	return out, true
}

// displacementMargin is more than any two points of the record move toward each
// other between the recorded faces and the denoted ones: each moves by at most a
// face's section displacement and a level's, a side line split's among them.
func (r *State) displacementMargin() float64 {
	level := r.Payload.AxialDelta()
	for _, f := range r.Payload.Faces {
		for _, split := range slices.Concat(f.Side0, f.Side1) {
			level = max(level, split.ZDelta)
		}
	}
	return proofbound.ProductUpper(4, proofbound.AbsSumUpper(r.Payload.SectionDelta(), level))
}

// stripClear reports whether the strip that sel's band takes off the planar face
// beside it holds none of that face's other walls, in the denoted outline too. The
// strip runs from the shared edge along the touched face's normal by the band's
// reach. It is read as a box grown by displacementMargin, and each other wall as
// its box, a circular one as its whole circle's. The two walls that meet the shared
// edge run along that normal (LB3); RequireBandReach holds their length to the
// same margin.
func (r *State) stripClear(sel Sel, b Beside) bool {
	pu := r.Topology.Uses[b.Use]
	e := r.Topology.Embeds[pu.Face]
	eF := r.Topology.Embeds[sel.Face]
	n := eF.Axis[2]
	level := eF.Canon(0, 0, r.Payload.Faces[sel.Face].Z0)[n]
	across := 3 - n - e.Axis[2]
	margin := r.displacementMargin()
	reach := proofbound.AbsSumUpper(sel.Setback.AxialUpper(), margin)
	var strip [2][3]float64
	strip[0][n], strip[1][n] = widened(level, level, reach)
	strip[0][across], strip[1][across] = widened(min(pu.From[across], pu.To[across]), max(pu.From[across], pu.To[across]), margin)
	for li, walks := range r.Topology.Planar[pu.Face] {
		for si, w := range walks {
			if ui := r.LoopUse[[3]int{pu.Face, li, si}]; ui == b.Use || ui == b.Nb[0] || ui == b.Nb[1] {
				continue
			}
			var p, q [3]float64
			switch {
			case w.IsLine():
				p, q = e.Canon(w.StartU, w.StartV, 0), e.Canon(w.EndU, w.EndV, 0)
			case w.IsCircular():
				p, q = e.Canon(w.CU-w.Radius, w.CV-w.Radius, 0), e.Canon(w.CU+w.Radius, w.CV+w.Radius, 0)
			default:
				return false
			}
			meets := true
			for _, k := range [2]int{n, across} {
				lo, hi := widened(min(p[k], q[k]), max(p[k], q[k]), w.RadiusBound)
				meets = meets && lo <= strip[1][k] && hi >= strip[0][k]
			}
			if meets {
				return false
			}
		}
	}
	return true
}

// widened is the interval from lo to hi grown by at least by on each side.
func widened(lo, hi, by float64) (float64, float64) {
	return math.Nextafter(lo-by, math.Inf(-1)), math.Nextafter(hi+by, math.Inf(1))
}

// proveMotion runs loopmotion.Prove on one touched loop.
func (r *State) proveMotion(sel Sel) (loopmotion.Motion, error) {
	loops, err := offset2d.ProfileCornerLoopsBudget(r.Budget, *r.Payload.Faces[sel.Face].Region)
	if err != nil {
		return loopmotion.Motion{}, err
	}
	displaced := r.Displaced
	if r.OwnDisplacement {
		var ok bool
		if displaced, ok = r.faceDisplacement(sel, len(loops)); !ok {
			return loopmotion.Motion{}, r.Refuse("SL7", `a face beside the displaced loop has another wall where the blend ends`)
		}
	}
	if inset := displaced.Inset; inset > 0 {
		motion, ok := loopmotion.Parallel(loops[sel.Loop].Walks, inset, sel.Setback.Dc)
		if !ok {
			return loopmotion.Motion{}, r.Refuse("SL7", `the outline has a wall that is no line, arc or circle`)
		}
		return motion, nil
	}
	if len(loops) != len(displaced.Smooth) {
		return loopmotion.Motion{}, r.Refuse("SL7", `the displaced outline's loops do not match its face`)
	}
	in := loopmotion.Input{Loop: sel.Loop, Smooth: displaced.Smooth[sel.Loop],
		Slack: displaced.Slack, Reach: proofbound.AbsSumUpper(sel.Setback.Dc, sel.Setback.DcDelta),
		Height: sel.Setback.AxialUpper()}
	for _, loop := range loops {
		in.Loops = append(in.Loops, loop.Walks)
	}
	motion, why, err := loopmotion.Prove(r.Budget, in)
	if err != nil {
		return loopmotion.Motion{}, err
	}
	if why != "" {
		return loopmotion.Motion{}, r.Refuse("SL7", `the outline is known only to within a small distance and `+why)
	}
	return motion, nil
}
