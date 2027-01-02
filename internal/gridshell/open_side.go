package gridshell

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// openSide shells a solid with one flat side removed as its closed shell with that side opened
// (agent-docs/modify-design.md Part G §3.1i), where no stack's own routes shell it. The first stack whose closed
// shell opens decides.
func openSide(ctx context.Context, env topo.Env, stacks []stack, payload facetedrecord.Payload, removed []bool,
	call brepmodify.ShellCall) (*topo.Body, bool, error) {
	if call.TDelta != 0 {
		return nil, false, nil
	}
	opening, ok := removedSide(stacks, payload, removed, call.Tmm)
	if !ok {
		return nil, false, nil
	}
	closed := call
	closed.NoOpenings, closed.Removed = true, nil
	for _, s := range stacks {
		body, ok, err := s.openShell(ctx, env, opening, closed)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, false, ctxErr
		}
		if err == nil && ok {
			return body, true, nil
		}
	}
	return nil, false, nil
}

// openShell builds the stack's closed shell and opens its side. An error or ok=false is a miss.
func (s stack) openShell(ctx context.Context, env topo.Env, opening breprecord.FlatSide,
	call brepmodify.ShellCall) (*topo.Body, bool, error) {
	record, ok, err := s.record(ctx)
	if err != nil || !ok {
		return nil, false, err
	}
	solid, err := prismboolean.AnalyticBody(ctx, env, record)
	if err != nil {
		return nil, false, err
	}
	shell, err := brepmodify.Shell(ctx, env, solid, call)
	if err != nil {
		return nil, false, err
	}
	bp, ok := shell.Payload.(breprecord.Payload)
	if sp, stacked := shell.Payload.(stackedrecord.Payload); stacked {
		// The closed shell was built, so its faces are read as they are, the cavity's too; the opening joins them.
		bp, err = breprecord.OfBuiltStacked(sp)
		if err != nil {
			return nil, false, err
		}
		ok = true
	}
	if !ok {
		return nil, false, nil
	}
	opened, ok, err := breprecord.OpenSide(ctx, bp, opening)
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := breprecord.Build(ctx, env, opened)
	if err != nil {
		return nil, false, err
	}
	boolupstream.CarryOffsetRounding(body, solid)
	return body, true, nil
}

// removedSide reads the removed triangles as one whole side of the solid across one axis: every triangle on their
// plane is removed, and the solid's sections from that plane to more than 2t inside it are rectangles apart, with no
// hole. The open cavity then meets the side in each rectangle less t all round.
func removedSide(stacks []stack, payload facetedrecord.Payload, removed []bool, t float64) (breprecord.FlatSide, bool) {
	var o breprecord.FlatSide
	first := slices.Index(removed, true)
	if first < 0 {
		return o, false
	}
	tri := payload.Tris[first]
	o.Axis = squareAxis(payload.Verts[tri[0]], payload.Verts[tri[1]], payload.Verts[tri[2]])
	if o.Axis < 0 {
		return o, false
	}
	o.Level, o.T = coordinate(payload.Verts[tri[0]], o.Axis), t
	for i, tri := range payload.Tris {
		on := true
		for _, v := range tri {
			on = on && coordinate(payload.Verts[v], o.Axis) == o.Level
		}
		if on != removed[i] {
			return o, false
		}
	}
	for _, s := range stacks {
		// A stack read against its axis states its levels negated.
		sign := 1.0
		if s.down {
			sign = -1
		}
		if s.axis != o.Axis || s.levels[0] != sign*o.Level {
			continue
		}
		if slices.ContainsFunc(s.layers[0], func(l layerLoop) bool { return l.hole || len(s.loops[l.loop]) != 4 }) {
			return o, false
		}
		depth := proofarith.FloatRat(s.levels[1])
		depth.Sub(depth, proofarith.FloatRat(s.levels[0]))
		twice := proofarith.FloatRat(t)
		o.Inward = sign
		return o, depth.Cmp(twice.Add(twice, twice)) > 0
	}
	return o, false
}
