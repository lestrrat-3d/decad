package breploop

import (
	"github.com/lestrrat-3d/decad/internal/breprecord"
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
// Loops is the prism's own record, and Exact[l][k] whether junction k of loop l,
// at segment k's start, and both segments beside it carry no error.
type Displaced struct {
	Slack float64
	Loops []sectionrecord.LoopRecord
	Exact [][]bool
}

// DisplacedOf states pp on whole segments that share their corners
// (breprecord.WholeProfile) and restates its carrier record cr there: every
// entry, and pp's section displacement, grows by the distance that moves a
// segment's end.
func DisplacedOf(pp prismrecord.Payload, cr prismrecord.CarrierRecord) (prismrecord.Payload, *Displaced, error) {
	joined, allow, err := breprecord.WholeProfile(pp.Profile)
	if err != nil {
		return prismrecord.Payload{}, nil, err
	}
	out := &Displaced{Loops: profileLoops(pp.Profile), Exact: make([][]bool, len(cr.Segment))}
	view := cr.Clone()
	view.Profile = joined
	for l := range cr.Segment {
		n := len(cr.Segment[l])
		out.Exact[l] = make([]bool, n)
		for k := range n {
			prev := (k + n - 1) % n
			out.Exact[l][k] = cr.Segment[l][prev] == 0 && cr.Segment[l][k] == 0 && cr.Junction[l][prev] == 0
			view.Segment[l][k] = proofbound.AbsSumUpper(view.Segment[l][k], allow)
			view.Junction[l][k] = proofbound.AbsSumUpper(view.Junction[l][k], allow)
		}
	}
	out.Slack = view.HMax()
	pp.Profile, pp.Carriers = joined, nil
	pp.SectionDelta = proofbound.AbsSumUpper(pp.SectionDelta, allow)
	return pp, out, nil
}

func profileLoops(p momentinput.Profile) []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{p.Outer}, p.Holes...)
}

// proveMotion runs loopmotion.Prove on one touched loop.
func (r *State) proveMotion(sel Sel) (loopmotion.Motion, error) {
	loops, err := offset2d.ProfileCornerLoopsBudget(r.Budget, *r.Payload.Faces[sel.Face].Region)
	if err != nil {
		return loopmotion.Motion{}, err
	}
	if len(loops) != len(r.Displaced.Loops) {
		return loopmotion.Motion{}, r.Refuse("SL7", `the displaced outline's loops do not match its face`)
	}
	in := loopmotion.Input{Loop: sel.Loop, Source: r.Displaced.Loops[sel.Loop], Exact: r.Displaced.Exact[sel.Loop],
		Slack: r.Displaced.Slack, Reach: proofbound.AbsSumUpper(sel.Setback.Dc, sel.Setback.DcDelta),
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
