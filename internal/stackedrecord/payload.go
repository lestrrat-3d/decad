package stackedrecord

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Payload is the evaluator's own record of a stacked prism: the slabs and
// the interface patches between them, the section's frame and accumulated
// placement, and the section displacement every slab carries. Build
// evaluates it over topology nodes, and it implements topo.Payload
// (agent-docs/prism-boolean-design.md Part S §1, agent-docs/evaluator-design.md §8).
type Payload struct {
	Slabs        []Slab
	Interfaces   []Interface
	Frame        r3.Frame
	Xform        r3.Transform
	SectionDelta float64
	// Rounded is prismrecord.Payload.Rounded for the whole stack.
	Rounded *prismrecord.Rounding
	// RepeatInsetLocal is the two-band shell's displacement before lift.
	// Build derives SectionDelta from it under the current placement.
	RepeatInsetLocal float64
	// ClosedShell marks the record of a closed shell (ShellClosed,
	// agent-docs/prism-boolean-design.md Part S §2.4). Its wall slab lines each hole
	// of the section with a band whose OUTER loop is the cavity's hole, so
	// that band's outer column bounds the cavity, not the body's exterior.
	// Build then leaves every outer column that starts and ends at an
	// interface out of the exterior anchors (§3). A record derived from this
	// one by copying it keeps the mark; a component that reaches an end cap
	// stays an outer shell whatever the mark says.
	ClosedShell bool
	// Upstream is the operand roles an analytic Boolean attributed to this
	// result's faces (topo.UpstreamRoles). Build stores the payload without
	// it, so a record derived from this one by copying it carries none; only
	// the Boolean's own attach and Placed set it on a body.
	Upstream topo.UpstreamRoles
	// MeshChord, when nonzero, is the coarsest chord in millimetres a reading of
	// the body meshes it at. A Union that joins a clear prism to a stack with a
	// cavity records the chord its mesh Boolean would hold, so no reading is
	// looser than the mesh's (prism-boolean-design Part G "Closed cavity").
	MeshChord float64
	// reads is what a build of this record integrated, for a copy of it to read
	// back. It is found by the section's bits, so a record derived from this one
	// never reads another section's figures.
	reads *sectionReads
}

// Transform is the accumulated rigid placement.
func (sp Payload) Transform() r3.Transform { return sp.Xform }

// OpposedSectionExact reports whether the payload's section displacement is
// zero or no interface carries opposed holes.
func (sp Payload) OpposedSectionExact() bool {
	return sp.SectionDelta == 0 || !HasOpposed(sp.Interfaces)
}

// Placed re-evaluates the same record under the composed motion through
// Build with the payload's own plan.
func (sp Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	sp.Xform = composed
	up := sp.Upstream
	body, err := Build(ctx, env, sp, OwnPlan{})
	if err != nil || len(up) == 0 {
		return body, err
	}
	built, ok := body.Payload.(Payload)
	if !ok {
		return nil, fmt.Errorf("%w: the stacked prism build did not retain its payload", decaderr.ErrUnsupported)
	}
	built.Upstream = up
	body.Payload = built
	up.Apply(body)
	return body, nil
}

// AxialDelta is the largest displacement any slab's end carries.
func (sp Payload) AxialDelta() float64 {
	var delta float64
	for _, slab := range sp.Slabs {
		delta = max(delta, slab.Z0Delta, slab.Z1Delta)
	}
	return delta
}

// OuterPrism is the outer-only prism over the whole stack's interval.
func (sp Payload) OuterPrism() prismrecord.Payload {
	first, last := sp.Slabs[0], sp.Slabs[len(sp.Slabs)-1]
	return prismrecord.Payload{
		Profile: momentinput.Profile{Outer: first.Regions[0].Outer},
		Frame:   sp.Frame, Xform: sp.Xform, SectionDelta: sp.SectionDelta, Rounded: sp.Rounded,
		Z0: first.Z0, Z0Delta: first.Z0Delta, Z0Denoted: first.Z0Denoted,
		Z1: last.Z1, Z1Delta: last.Z1Delta, Z1Denoted: last.Z1Denoted,
	}
}

// OuterRuns is one outer-only prism per maximal run of consecutive slabs that
// carry one outer loop record, over that run's own interval. A cut-built stack
// is one run, the outer-only prism on the full interval. A union-built stack
// has one run per distinct outer, and every run's prism is material of the
// body, since a union-built slab region is hole-free (§2.2's union reading).
// The union of the runs' prisms is the body's outer envelope, which is what
// Bounds, ExtentAlong, the centroid's geometric cap and the tolerance gate's
// witnesses read.
func (sp Payload) OuterRuns() []prismrecord.Payload {
	base := sp.OuterPrism()
	planned := OuterRuns(sp.Slabs)
	runs := make([]prismrecord.Payload, len(planned))
	for i, slab := range planned {
		run := base
		run.Profile = slab.Regions[0]
		// Each run keys its levels, and what they denote, on its own slabs.
		run.Z0, run.Z0Delta, run.Z0Denoted = slab.Z0, slab.Z0Delta, slab.Z0Denoted
		run.Z1, run.Z1Delta, run.Z1Denoted = slab.Z1, slab.Z1Delta, slab.Z1Denoted
		runs[i] = run
	}
	return runs
}

// ExtentIncludesAxialDelta reports that each outer run projects its cap errors.
func (Payload) ExtentIncludesAxialDelta() {}

// RequiresDualSweepAxis applies the prism stop rule to every outer run.
func (sp Payload) RequiresDualSweepAxis() bool { return sp.SectionDelta != 0 }

// ExtentAlong is the union of every outer run's extent along g, with the
// largest run bound.
func (sp Payload) ExtentAlong(g r3.Vec) (float64, float64, float64, error) {
	runs := sp.OuterRuns()
	var lo, hi, bound float64
	for i, run := range runs {
		rlo, rhi, rbound, err := run.ExtentAlong(g)
		if err != nil {
			return 0, 0, 0, err
		}
		if i == 0 {
			lo, hi, bound = rlo, rhi, rbound
			continue
		}
		lo, hi, bound = min(lo, rlo), max(hi, rhi), max(bound, rbound)
	}
	return lo, hi, bound, nil
}

// IsGroup reports whether the payload is a prism group
// (agent-docs/mirror-pattern-design.md §6.3): one slab holding two or more regions.
func (sp Payload) IsGroup() bool {
	return len(sp.Slabs) == 1 && len(sp.Slabs[0].Regions) >= 2
}

// Record is the payload's slab and interface record.
func (sp Payload) Record() Record {
	return Record{Slabs: sp.Slabs, Interfaces: sp.Interfaces}
}

// VecL1 is a proven upper bound of v's L1 norm.
func VecL1(v r3.Vec) float64 {
	return proofbound.AbsSumUpper(v.X, v.Y, v.Z)
}

// SurveyClass names the payload class a staged survey diagnostic reports
// (internal/verifypublish): the root type name this payload had before it moved.
func (Payload) SurveyClass() string { return "stackedPrismPayload" }
