package threadpart

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/screwshell"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/threadplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

const chordFactor = meshbool.ChordFactor

// site is the threaded wall in the part's own section coordinates. The thread is placed through the part's own map, so
// its rims round as the part's other corners do.
type site struct {
	mouth   float64 // how far the part's near end lies before the wall's: the depth of its recess, or zero
	req     Wall
	part    prismrecord.Payload // for a stack only its frame, its two ends and its placement
	stack   *stack              // or nil for a prism
	loops   []sectionrecord.LoopRecord
	loop    int                     // the threaded one
	circle  sectionrecord.CircleSeg // that loop
	stretch float64                 // how far the part's map is from a rigid one
	// The thread's own axes: along the wall, and a quarter turn on from angle zero in the thread's direction.
	axis, turn     r3.Vec
	sin, cos, hand float64 // angle zero in the section, and the sense the thread turns in it
	down           bool    // the wall's axis runs against the part's levels
	// boss is a rod that ends at a shoulder of a stack, a bolt's shank at its head (§3, "A rod that ends at a shoulder").
	// shoulder is that level, the part's own float, and far the role of the face there, which newPlate reads.
	boss     bool
	shoulder float64
	far      string
}

// plain is the record of part where that is an unblended prism with no displacement (§4, rule 1).
func plain(part *topo.Body) (prismrecord.Payload, bool) {
	pp, ok := part.Payload.(prismrecord.Payload)
	return pp, ok && !pp.SurfaceResult && !pp.InsetBlend && pp.BlendKind == "" && pp.SectionDelta == 0 && pp.Rounded == nil &&
		pp.Z0Delta == 0 && pp.Z1Delta == 0
}

// Plain reports whether part may take a direct thread as far as its own record tells.
func Plain(part *topo.Body) bool {
	_, ok := plain(part)
	return ok
}

// readSite accepts an unblended prism, or a plain stack, whose threaded wall is a whole circle of its section (§4, rules 1 and 2).
func readSite(work *proofbound.WorkBudget, part *topo.Body, req Wall) (*site, error) {
	pp, ok := plain(part)
	s := &site{req: req}
	if ok {
		if err := take(work, 1+len(pp.Profile.Holes)); err != nil {
			return nil, err
		}
		s.loops = append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	} else {
		var err error
		if s.stack, err = stepped(work, part); err != nil {
			return nil, err
		}
		pp = s.stack.OuterPrism()
		for _, c := range s.stack.columns {
			s.loops = append(s.loops, c.Loop)
		}
	}
	s.part = pp
	loop, side := s.loopOf(req.Face)
	outer := loop == 0
	if side && s.stack != nil {
		outer = s.stack.columns[loop].LoopIndex == 0
	}
	if !side || loop >= len(s.loops) || outer != req.External || len(s.loops[loop].Segments) != 1 {
		return nil, declined("the threaded wall is not a whole loop of the section")
	}
	circle, ok := s.loops[loop].Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return nil, declined("the threaded wall is not a whole loop of the section")
	}
	s.loop, s.circle = loop, circle
	if s.stack != nil && (req.Blind != nil || req.Head != nil) {
		return nil, declined("the threaded wall ends at a shoulder")
	}
	if req.Head != nil {
		s.mouth = req.Head.Depth
	}
	l, err := massmoment.PrismRotation(pp.Frame, pp.Xform)
	if err != nil {
		return nil, err
	}
	charge, err := massmoment.MapChargeOf(l)
	if err != nil {
		return nil, err
	}
	if s.stretch = charge.Stretch; !(s.stretch <= 1e-10) {
		return nil, declined("the part's frame is far from orthonormal")
	}
	ex, ey := pp.Xform.ApplyDir(pp.Frame.U()), pp.Xform.ApplyDir(pp.Frame.V())
	s.axis = req.Frame.V()
	s.turn = s.axis.Cross(req.Frame.U())
	if req.Left {
		s.turn = s.turn.Scale(-1)
	}
	s.sin, s.cos = math.Sincos(math.Atan2(req.Frame.U().Dot(ey), req.Frame.U().Dot(ex)))
	s.hand = math.Copysign(1, s.turn.Dot(ey)*s.cos-s.turn.Dot(ex)*s.sin)
	s.down = s.axis.Dot(pp.Xform.ApplyDir(pp.Frame.N())) < 0
	if !s.through() && !s.readShoulder() {
		return nil, declined("the threaded wall ends at a shoulder")
	}
	return s, nil
}

// across is the section point x along angle zero and y a quarter turn on from it.
func (s *site) across(x, y float64) sectionrecord.Point2 {
	y *= s.hand
	return sectionrecord.Point2{U: s.circle.Center.U + (x*s.cos - y*s.sin), V: s.circle.Center.V + (x*s.sin + y*s.cos)}
}

// span is how long the part is along the wall: the wall's own length, or the prism's for a blind or a counterbored hole.
func (s *site) span() float64 {
	if s.req.Blind != nil || s.req.Head != nil || s.boss {
		return s.part.Z1 - s.part.Z0
	}
	return s.req.Length
}

// level is the part's level at the height z of the wall. Both ends are the part's own floats.
func (s *site) level(z float64) float64 {
	far := s.req.Length
	if s.req.Blind != nil {
		far = s.span()
	}
	switch {
	case s.boss && z == far:
		return s.shoulder
	case s.down && z == far:
		return s.part.Z0
	case s.down:
		return s.part.Z1 - (z + s.mouth)
	case z == far:
		return s.part.Z1
	}
	return s.part.Z0 + (z + s.mouth)
}

// input is the groove as screwshell reads it.
func (s *site) input() (screwshell.Input, error) {
	req, pp := s.req, s.part
	in := screwshell.Input{R: req.Radius, P: req.Pitch, L: req.Length, Turns: req.Plan.Turns, Stopped: req.Stopped,
		Left: req.Left, External: req.External,
		N: int(threadplan.StationsPerTurn(req.Plan, req.Pitch, coilshell.StationsPerTurn)),
		Q: screwshell.Groove(req.Plan.Profile, req.Radius, req.External),
		At: func(x, y, z float64) r3.Vec {
			p := s.across(x, y)
			return pp.Point(p.U, p.V, s.level(z))
		}}
	c := s.circle.Center
	for _, v := range [3]r3.Vec{pp.Frame.Origin(), pp.Xform.Translation(), {X: c.U, Y: c.V, Z: max(math.Abs(pp.Z0), math.Abs(pp.Z1))}} {
		in.Size += taxi(v)
	}
	long, wide := s.span(), req.Radius+req.Pitch+req.Length
	length := pp.Z1 - pp.Z0 // what long states
	if s.boss {
		long, length = req.Length, math.Abs(s.level(req.Length)-s.level(0))
	}
	if h := req.Head; h != nil {
		in.Size += h.Radius + h.Depth
		long, wide = h.Depth+req.Length, wide+h.Radius+h.Depth
	}
	// What the request states against what the part records: the radius, the length, where angle zero lies, the axis's
	// direction, and its place at the near end.
	level := pp.Xform.ApplyDir(pp.Frame.N())
	if s.down {
		level = level.Scale(-1)
	}
	in.Slip = (math.Abs(req.Radius-s.circle.Radius.Base()) + math.Abs(long-length) +
		(4*s.stretch+0x1p-48)*wide + taxi(s.axis.Sub(level))*wide +
		taxi(req.Frame.Origin().Sub(pp.Point(c.U, c.V, s.level(0))))) * (1 + 0x1p-40)
	if why := in.Admit(); why != "" {
		return in, declined(why)
	}
	return in, nil
}

func taxi(v r3.Vec) float64 { return math.Abs(v.X) + math.Abs(v.Y) + math.Abs(v.Z) }

// clearWalls requires every other wall of the part to stand clear of the groove's root (§4, rule 4). A threaded one stands at
// the plate's ring around its own groove, whose radius rings lists by loop.
func (s *threaded) clearWalls(work *proofbound.WorkBudget, rings map[int]float64) error {
	root, reach := s.in.Q[1][0], 2*s.gap+1.1*s.chord
	// Beside a rod that ends at a shoulder every other loop lies past the shoulder, and must stand outside the ring, which
	// stands outside the rod.
	outside := !s.req.External || s.boss
	if s.boss {
		root = s.ringRadius()
	}
	if s.req.Head != nil {
		root = s.req.Head.Radius
	}
	c := s.circle.Center
	for i, l := range s.loops {
		if err := work.SpendWork(uint64(1 + len(l.Segments))); err != nil {
			return err
		}
		if i == s.loop {
			continue
		}
		for _, seg := range l.Segments {
			var near, far float64
			switch seg := seg.(type) {
			case sectionrecord.LineSeg:
				a, b := sectionrecord.Point2{U: seg.Start.U - c.U, V: seg.Start.V - c.V}, sectionrecord.Point2{U: seg.End.U - c.U, V: seg.End.V - c.V}
				du, dv := b.U-a.U, b.V-a.V
				t := max(0, min(1, -(a.U*du+a.V*dv)/(du*du+dv*dv)))
				near = math.Hypot(a.U+t*du, a.V+t*dv)
				far = max(math.Hypot(a.U, a.V), math.Hypot(b.U, b.V))
			case sectionrecord.CircleSeg:
				d, r := math.Hypot(seg.Center.U-c.U, seg.Center.V-c.V), seg.Radius.Base()
				if ring, ok := rings[i]; ok {
					r = ring
				}
				near, far = math.Abs(d-r), d+r
			default:
				return declined("a neighbouring wall is neither flat nor round")
			}
			// A figure that is not a number fails both ways.
			if !outside && !(far <= root-reach) || outside && !(near >= root+reach) {
				return declined("a wall lies within reach of the groove")
			}
		}
	}
	return nil
}

// coilExtent is at least the diagonal of the box around the groove's coil.
func (s *site) coilExtent() float64 {
	reach, low, high := 0.0, math.Inf(1), math.Inf(-1)
	for _, c := range s.req.Plan.Profile {
		reach, low, high = max(reach, c[0]), min(low, c[1]), max(high, c[1])
	}
	return 4*reach + 2*(high-low+s.req.Pitch*(s.req.Plan.Turns+1))
}

// ring is the circle of the given radius as straight sides between the stations at. It turns counterclockwise where the
// threaded loop is the section's outer one.
func (s *site) ring(work *proofbound.WorkBudget, at []float64, radius float64) (sectionrecord.LoopRecord, error) {
	if err := take(work, 3*len(at)); err != nil { // the points, their other order and the sides
		return sectionrecord.LoopRecord{}, err
	}
	p := make([]sectionrecord.Point2, len(at))
	for k, a := range at {
		sin, cos := math.Sincos(2 * math.Pi * a)
		p[k] = s.across(radius*cos, radius*sin)
	}
	if (s.hand > 0) != s.req.External { // the stations rise with the angle, so the sense across maps them in is the ring's
		slices.Reverse(p)
	}
	l := sectionrecord.LoopRecord{Segments: make([]sectionrecord.CurveSegment, len(p))}
	for i := range p {
		l.Segments[i] = sectionrecord.LineSeg{Start: p[i], End: p[(i+1)%len(p)], TEnd: 1}
	}
	return l, nil
}
