// Package runchamfer is the exact chamfer of whole runs of a prism's cap loops
// (agent-docs/modify-design.md Part R §8.3.5): its record, the gates that admit
// it, its body and its mesh. The section at amount t below the face the bevel
// leaves on the walls is the prism's with each selected wall moved in by t, the
// family of internal/cornerfamily.
package runchamfer

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/cornerfamily"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Payload is the record of a prism with whole runs of one cap's edges
// chamfered at an equal setback.
type Payload struct {
	// Prism is the receiver: exact levels and an exact section.
	Prism prismrecord.Payload
	// Moving names, per loop and merged wall, the walls whose cap edge is
	// chamfered.
	Moving [][]bool
	// D is the setback in millimetres, across the cap and down the walls.
	D float64
	// Start is true where the chamfered cap is the one at Z0.
	Start bool
	// Span is how many producer identities the chamfer takes, the last of them
	// the body's.
	Span int

	// The origins the faces carry: the receiver's for walls, by loop and wall,
	// and caps, and bevel's for the chamfer's own faces. bevel is zero until
	// the first build.
	walls            [][][]provenance.Ref
	capStart, capEnd []provenance.Ref
	bevel            provenance.Producer
	// read keeps the section's integrals, which admission proves and every
	// build and mesh reads. They follow from the fields above but for the
	// placement, so a placed copy keeps them. It is never written once set.
	read *readings
}

// Transform is the accumulated rigid placement.
func (p Payload) Transform() r3.Transform { return p.Prism.Xform }

// Placed rebuilds the same record under the composed motion.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Prism.Xform = composed
	return Build(ctx, env, p)
}

// SurveyClass names the payload class a staged survey diagnostic reports.
func (Payload) SurveyClass() string { return "runChamferPayload" }

// levels are the chamfered cap's level, the level the bevel leaves the walls at
// and the other cap's level, each exact, with the direction from the chamfered
// cap into the body.
type levels struct {
	cap, wall, far *big.Rat
	dir            int64
}

func (p Payload) levels() levels {
	at := func(v float64) *big.Rat { return new(big.Rat).SetFloat64(v) }
	l := levels{cap: at(p.Prism.Z0), far: at(p.Prism.Z1), dir: 1}
	if !p.Start {
		l = levels{cap: at(p.Prism.Z1), far: at(p.Prism.Z0), dir: -1}
	}
	l.wall = new(big.Rat).Add(l.cap, new(big.Rat).Mul(big.NewRat(l.dir, 1), at(p.D)))
	return l
}

// loopWalks reads the merged walls of every loop of a section, the outer first.
func loopWalks(budget *proofbound.WorkBudget, records []sectionrecord.LoopRecord) ([][]survey2d.SideWalk, error) {
	work := freeform.NewFreeformWork()
	out := make([][]survey2d.SideWalk, len(records))
	for li, loop := range records {
		raw := make([]survey2d.SideWalk, len(loop.Segments))
		for i, seg := range loop.Segments {
			if err := survey2d.WallBudgetStep(budget); err != nil {
				return nil, err
			}
			w, err := boundarywalk.WalkOf(seg, work)
			if err != nil {
				return nil, err
			}
			if err := boundarywalk.RequireAnalyticWalk(w, "a chamfer of part of a cap loop"); err != nil {
				return nil, err
			}
			raw[i] = survey2d.SideWalk{SegmentWalk: w, Segs: []int{i}}
		}
		merged, err := boundarywalk.CoalesceWalksBudget(raw, budget)
		if err != nil {
			return nil, err
		}
		if len(merged) == 0 || (len(merged) == 1 && !merged[0].Closed) {
			return nil, fmt.Errorf(`%w: a loop of one open wall`, decaderr.ErrUnsupported)
		}
		out[li] = merged
	}
	return out, nil
}

func (p Payload) records() []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{p.Prism.Profile.Outer}, p.Prism.Profile.Holes...)
}

// family resolves the walls and corners of the record.
func (p Payload) family(budget *proofbound.WorkBudget) (*cornerfamily.Family, error) {
	records := p.records()
	walks, err := loopWalks(budget, records)
	if err != nil {
		return nil, err
	}
	if len(walks) != len(p.Moving) {
		return nil, fmt.Errorf(`%w: the chamfer record and its section disagree`, decaderr.ErrDegenerate)
	}
	for li := range walks {
		if len(walks[li]) != len(p.Moving[li]) {
			return nil, fmt.Errorf(`%w: the chamfer record and its section disagree`, decaderr.ErrDegenerate)
		}
	}
	return cornerfamily.New(records, walks, p.Moving)
}
