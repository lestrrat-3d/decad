package prismrecord

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Payload implements topo.Payload: Transform reads the accumulated placement
// and Placed rebuilds the record under a composed one through Build
// (agent-docs/evaluator-design.md §8).

// AxialDelta is the larger of the two ends' displacements: the figure a reading
// that cannot attribute its error to one particular end takes.
func (pp Payload) AxialDelta() float64 { return math.Max(pp.Z0Delta, pp.Z1Delta) }

// Transform is the accumulated rigid placement.
func (pp Payload) Transform() r3.Transform { return pp.Xform }

// ProvesSimple implements topo.SimpleProver. A payload with SurfaceResult true
// and SectionDelta zero is proven by construction: `sketch` already decided
// the recorded segments form the stated simple closed planar region; Build
// already refuses a non-positive height; a simple planar curve crossed with a
// positive interval does not self-intersect; and Xform is rigid, so it
// preserves that. A nonzero SectionDelta denotes a set the record is only
// WITHIN that displacement of, so simplicity does not transfer and the answer
// is undecided.
func (pp Payload) ProvesSimple(context.Context) bool {
	return pp.SurfaceResult && pp.SectionDelta == 0
}

// Placed re-evaluates the same record under the composed motion. It is a
// re-evaluation path: no moments preflight has run on this record within the
// call, so the build opens the record's one counter itself.
//
// The motion is the ONLY thing it changes. Everything the payload carries about
// the section — the record, its displacement, the blend roles and the walk
// resolution — travels unchanged, which is what lets the build read the walks
// back instead of bracketing every free-form arc a second time. That counter is
// still charged what the resolution cost, so a record near its ceiling refuses
// here exactly as it did on the way in (agent-docs/spline-design.md §5.2).
//
// Placed knows no source body, so the new one carries no carrier record.
func (pp Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	return pp.PlacedFrom(ctx, env, composed, nil)
}

// PlacedFrom is Placed for a move or copy of source, whose payload pp is. The new
// body takes a copy of each carrier record source owns: a record speaks of the
// section in the plane's own coordinates, which no motion changes. A record of
// another body is left off, as every reader of it would refuse it on source.
func (pp Payload) PlacedFrom(ctx context.Context, env topo.Env, composed r3.Transform,
	source *topo.Body) (*topo.Body, error) {
	pp.Xform = composed
	up := pp.Upstream
	carriers, blend := pp.recordsOf(source)
	body, err := Build(ctx, env, pp, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	bindRecords(body, carriers, blend)
	if len(up) == 0 {
		return body, nil
	}
	built, ok := body.Payload.(Payload)
	if !ok {
		return nil, fmt.Errorf("%w: the prism build did not retain its payload", decaderr.ErrUnsupported)
	}
	built.Upstream = up
	body.Payload = built
	up.Apply(body)
	return body, nil
}
