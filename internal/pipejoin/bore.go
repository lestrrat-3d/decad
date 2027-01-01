package pipejoin

import (
	"context"
	"errors"
	"math"
	"math/big"
	"reflect"
	"slices"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Drill is a bore along the pipe, held between the two faces that it opens.
type Drill struct {
	Pipe  sweeprecord.Payload
	Names map[string]Names
}

// Bore cuts tool, a bent bar along target's own path, out of target, a bent bar or one joined to prisms. ok is false where
// the result is not proven to be such a record; another route must then answer.
func Bore(ctx context.Context, env topo.Env, target, tool *topo.Body) (*topo.Body, bool, error) {
	in, sweep := tool.Payload.(sweeprecord.Payload)
	if !sweep || !target.Solid || !tool.Solid {
		return nil, false, nil
	}
	p, ok := recordOf(target)
	if !ok || p.Bore != nil || p.Wall != 0 || len(p.More) != 0 || !roundBar(in) || in.Transform() != p.Transform() {
		return nil, false, nil
	}
	names, ok := namesOf(tool)
	if !ok || !p.drill(ctx, in, names) {
		return nil, false, ctx.Err()
	}
	body, err := Build(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// drill adds the bore to the record. It proves that both sweeps follow one path and that the bore's circle lies strictly
// inside the pipe's. The bore then lies strictly inside the pipe between the pipe's ends, and in a prism inside the disc
// that the pipe covers there. Each end of the bore reaches the outermost face, and what sticks out of it meets nothing.
func (p *Payload) drill(ctx context.Context, bore sweeprecord.Payload, names map[string]Names) bool {
	last := len(p.Pipe.Spans) - 1
	if len(bore.Spans)-1 != last {
		return false
	}
	bore.Spans = slices.Clone(bore.Spans)
	for i := range bore.Spans {
		if i != 0 && i != last {
			if !sameSpan(p.Pipe.Spans[i], bore.Spans[i]) {
				return false
			}
			continue
		}
		end := 0
		if i == last {
			end = 1
		}
		held, out, ok := p.opening(ctx, bore.Spans[i], end)
		if !ok {
			return false
		}
		bore.Spans[i].Prism = held
		if out.Z0 < out.Z1 && !p.clearOf(ctx, out, end) {
			return false
		}
	}
	p.Bore = &Drill{Pipe: bore, Names: names}
	return true
}

// sameSpan reports that two spans between the end runs sweep their sections along one stretch of path. The records hold the
// same floats, so they denote the same motion.
func sameSpan(a, b sweeprecord.SpanPayload) bool {
	if a.Arc != b.Arc || a.Axial || b.Axial || a.ReverseArcCaps != b.ReverseArcCaps {
		return false
	}
	if a.Arc {
		x, y := a.Revolve, b.Revolve
		return x.Frame == y.Frame && x.Ax.AU == y.Ax.AU && x.Ax.AV == y.Ax.AV && x.Ax.AUBound == y.Ax.AUBound &&
			x.Ax.AVBound == y.Ax.AVBound && x.Ax.DU == y.Ax.DU && x.Ax.DV == y.Ax.DV && x.Ax.DUBound == y.Ax.DUBound &&
			x.Ax.DVBound == y.Ax.DVBound && x.Phi0 == y.Phi0 && x.Phi1 == y.Phi1 && x.Full == y.Full &&
			x.SectionDelta == 0 && y.SectionDelta == 0 && reflect.DeepEqual(x.Den, y.Den)
	}
	x, y := a.Prism, b.Prism
	return x.Frame == y.Frame && x.Z0 == y.Z0 && x.Z1 == y.Z1 && x.Z0Delta == y.Z0Delta && x.Z1Delta == y.Z1Delta &&
		x.SectionDelta == 0 && y.SectionDelta == 0 && reflect.DeepEqual(x.Z0Denoted, y.Z0Denoted) && reflect.DeepEqual(x.Z1Denoted, y.Z1Denoted)
}

// opening reads an end run of the bore against the pipe's. held is the run up to the outermost face, which is the far cap
// of the prism that the pipe stands on there, or the pipe's own end. out is the rest, and empty where the bore ends on that
// face. ok is false where the runs are not proven to be on one line with the bore strictly inside, or the bore ends short.
func (p *Payload) opening(ctx context.Context, span sweeprecord.SpanPayload, end int) (held, out prismrecord.Payload, ok bool) {
	pipe := p.Pipe.Spans[0]
	if end == 1 {
		pipe = p.Pipe.Spans[len(p.Pipe.Spans)-1]
	}
	if pipe.Arc || pipe.Axial || span.Arc || span.Axial || !revolveseat.ExactPrism(pipe.Prism) || !revolveseat.ExactPrism(span.Prism) {
		return held, out, false
	}
	run, own := span.Prism, pipe.Prism.PlacementOperand()
	relative, stated, err := prismplacement.ComposeExact(own, run.PlacementOperand())
	if err != nil || !stated || !relative.Identity && relative.Map.Basis().EZ.Z < 0 {
		return held, out, false
	}
	loop, low, high, exact, err := classbgeom.ReexpressAxialBoreTool(ctx, run.Profile.Outer, relative, own, run.PlacementOperand())
	if err != nil || !exact || len(loop.Segments) != 1 || !within(loop.Segments[0], pipe.Prism.Profile.Outer.Segments[0]) ||
		loop.Segments[0] != run.Profile.Outer.Segments[0] { // the arcs hold both sections in one frame
		return held, out, false
	}
	// beyond is how far the bore's end lies outside the outermost face.
	joint, free, pipeJoint, pipeFree := high, low, pipe.Prism.Z1, pipe.Prism.Z0
	if end == 1 {
		joint, free, pipeJoint, pipeFree = low, high, pipe.Prism.Z0, pipe.Prism.Z1
	}
	beyond := new(big.Rat).Sub(proofarith.FloatRat(pipeFree), proofarith.FloatRat(free))
	if end == 1 {
		beyond.Neg(beyond)
	}
	if at := p.Feet[end].Prism; at >= 0 {
		beyond.Sub(beyond, proofarith.FloatRat(p.Prisms[at].Z1))
		beyond.Add(beyond, proofarith.FloatRat(p.Prisms[at].Z0))
	}
	if joint != pipeJoint || beyond.Sign() < 0 {
		return held, out, false
	}
	held, out = run, run
	if end == 0 {
		held.Z0, ok = shifted(run.Z0, beyond)
		held.Z0Denoted, out.Z1, out.Z1Denoted = prismplacement.LevelDenotation{}, held.Z0, prismplacement.LevelDenotation{}
	} else {
		held.Z1, ok = shifted(run.Z1, beyond.Neg(beyond))
		held.Z1Denoted, out.Z0, out.Z0Denoted = prismplacement.LevelDenotation{}, held.Z1, prismplacement.LevelDenotation{}
	}
	return held, out, ok && held.Z0 < held.Z1
}

// Chord is the chord tolerance to mesh the parts with where chord is asked for: at most half the wall between the bore and
// the outside of the bar, so that the chords of one keep clear of the other's. The wall is a rounded reading that proves
// nothing. It can round to nothing where the circles are proven apart, and then the chord stays as it is.
func (p Payload) Chord(chord float64) float64 {
	if p.Bore == nil {
		return chord
	}
	bar, bar1 := p.Pipe.Prism.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	bore, bore1 := p.Bore.Pipe.Prism.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !bar1 || !bore1 {
		return chord
	}
	wall := bar.Radius.Base() - bore.Radius.Base() - math.Hypot(bar.Center.U-bore.Center.U, bar.Center.V-bore.Center.V)
	if half := wall / 2; half > 0 {
		return min(chord, half)
	}
	return chord
}

// within proves the disc of one circle strictly inside that of another in the same plane.
func within(in, around sectionrecord.CurveSegment) bool {
	a, circle := in.(sectionrecord.CircleSeg)
	b, other := around.(sectionrecord.CircleSeg)
	if !circle || !other || a.Radius.Unit() != b.Radius.Unit() {
		return false
	}
	squared, ok := proofarith.DySquaredDistance3(a.Center.U, a.Center.V, 0, b.Center.U, b.Center.V, 0)
	ra, rb := proofarith.FloatRat(a.Radius.Mag()), proofarith.FloatRat(b.Radius.Mag())
	if !ok || ra == nil || rb == nil {
		return false
	}
	room := new(big.Rat).Sub(rb, ra)
	return room.Sign() > 0 && squared.Rat().Cmp(room.Mul(room, room)) < 0
}

// clearOf proves out, what sticks out of the outermost face at an end, strictly apart from every part of the body but the
// pipe's run and the prism at that end, which lie on the other side of that face.
func (p *Payload) clearOf(ctx context.Context, out prismrecord.Payload, end int) bool {
	for i, span := range p.Pipe.Spans {
		if i != end*(len(p.Pipe.Spans)-1) && (span.Axial || !apart(ctx, out, extentOf(ctx, span))) {
			return false
		}
	}
	for i, prism := range p.Prisms {
		if i != p.Feet[end].Prism && !apart(ctx, out, func(along r3.Vec) (float64, float64, float64, error) {
			return prism.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork(), nil)
		}) {
			return false
		}
	}
	return true
}
