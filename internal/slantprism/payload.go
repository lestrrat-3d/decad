// Package slantprism builds and places a straight extrude that ends on a plane tilted from its sweep
// (agent-docs/orthogonal-design.md B22): the walls of a prism, its flat cap on the start plane, and a slanted cap.
package slantprism

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Payload is the record of the body.
//
// Prism holds the section, its frame and the placement. Its levels are those of the smallest straight prism on the start
// plane, that of the flat cap, that holds the body: they serve readers that need a height, and no reader may take Prism for the body.
// So the payload neither embeds it nor offers it as a witness.
//
// End is the slanted cap, in Prism's section coordinates, its level counted from the sketch plane. Start is the level of
// the flat cap, the zero Start for the sketch plane. Below reports that the slanted cap lies below the flat one: it is
// then the start cap, as a prism's lower cap is.
type Payload struct {
	Prism prismrecord.Payload
	End   slantend.End
	Start extent.Start
	Below bool
}

// Base is the exact level the flat cap denotes.
func (p Payload) Base() *big.Rat {
	if p.Start.Exact == nil {
		return new(big.Rat)
	}
	return p.Start.Exact
}

// MaxSlope and its inverse bound the slope of the end against the sketch plane, as Part T bounds a tilted cut.
const MaxSlope = 50

// TakesSlope reports whether end's slope lies within 1/MaxSlope to MaxSlope.
func TakesSlope(end slantend.End) bool {
	slope, limit := end.SlopeSquared(), new(big.Rat).SetInt64(MaxSlope*MaxSlope)
	return slope.Cmp(limit) <= 0 && new(big.Rat).Mul(slope, limit).Cmp(big.NewRat(1, 1)) >= 0
}

// New records the body over profile on frame from start up to end. It refuses a section with a segment that is no line, arc or
// circle, a slope outside 1/MaxSlope to MaxSlope, and an end that does not lie strictly on one side of the start plane over
// the whole section.
func New(profile momentinput.Profile, frame r3.Frame, start extent.Start, end slantend.End) (Payload, error) {
	if !TakesSlope(end) {
		return Payload{}, fmt.Errorf(`%w: the stop face's slope against the sketch plane lies outside 1/%d to %d`, decaderr.ErrUnsupported, MaxSlope, MaxSlope)
	}
	for _, loop := range profile.Holes {
		if _, ok := end.Greatest(loop.Segments); !ok {
			return Payload{}, errSegments()
		}
	}
	// The holes lie inside the outline, so the outline has the least and the greatest level.
	low, ok := end.Least(profile.Outer.Segments)
	if !ok {
		return Payload{}, errSegments()
	}
	high, ok := end.Greatest(profile.Outer.Segments)
	if !ok {
		return Payload{}, errSegments()
	}
	delta := proofarith.FloatRat(end.Delta)
	if delta == nil {
		return Payload{}, fmt.Errorf(`%w: the level of the stop face has no finite bound`, decaderr.ErrUnsupported)
	}
	out := Payload{End: end, Start: start, Prism: prismrecord.Payload{Profile: profile, Frame: frame, Xform: r3.Identity()}}
	base := out.Base()
	switch {
	case new(big.Rat).Sub(new(big.Rat).Sub(low.Lo, delta), base).Sign() > 0:
		out.Prism.Z0, out.Prism.Z0Delta = start.Z, start.Delta
		out.Prism.Z1 = proofbound.RatFloatUp(new(big.Rat).Add(high.Hi, delta))
	case new(big.Rat).Sub(new(big.Rat).Add(high.Hi, delta), base).Sign() < 0:
		out.Below = true
		out.Prism.Z0 = -proofbound.RatFloatUp(new(big.Rat).Sub(delta, low.Lo))
		out.Prism.Z1, out.Prism.Z1Delta = start.Z, start.Delta
	default:
		return Payload{}, fmt.Errorf(`%w: the stop face's plane meets the sketch plane inside the profile, or touches it there`, decaderr.ErrUnsupported)
	}
	if proofbound.IsNonFinite(out.Height()) {
		return Payload{}, fmt.Errorf(`%w: the stop face lies out of range`, decaderr.ErrUnsupported)
	}
	return out, nil
}

func errSegments() error {
	return fmt.Errorf(`%w: a sweep up to a slanted face takes a profile of lines, arcs and circles`, decaderr.ErrUnsupported)
}

// Height bounds the length of the sweep over the whole section from above.
func (p Payload) Height() float64 {
	far := p.Prism.Z1
	if p.Below {
		far = p.Prism.Z0
	}
	d := proofarith.FloatRat(far)
	d.Sub(d, p.Base())
	return proofbound.RatFloatUp(d.Abs(d))
}

// Up is the length of the sweep over a section point: the end's level above the flat cap's, or its negative for a body
// below that cap.
func (p Payload) Up() slantend.End {
	up := p.End.Less(p.Base())
	if p.Below {
		return up.Neg()
	}
	return up
}

// Loops lists the section's loops, the outline first.
func (p Payload) Loops() []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{p.Prism.Profile.Outer}, p.Prism.Profile.Holes...)
}

// Transform is the accumulated rigid placement.
func (p Payload) Transform() r3.Transform { return p.Prism.Xform }

// SurveyClass names the payload class a staged survey diagnostic reports.
func (Payload) SurveyClass() string { return "slantPrismPayload" }

// Placed builds the same record under the composed motion.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Prism.Xform = composed
	return Build(ctx, env, p, freeform.NewFreeformWork())
}
