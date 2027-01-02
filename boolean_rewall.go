package decad

import (
	"context"
	"errors"
	"maps"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// rewallShare is the share of the refusing pair's gate the rebuilt operand is chorded at. A held facet's bound is its
// chord sagitta plus rounding, so the request stays a little under the gate.
const rewallShare = 0.99

// noCoarseningKey marks a build that takes no coarser rung after a work ceiling (booleanBodyWith).
type noCoarseningKey struct{}

// rewallRefused answers a Boolean whose result carries a chain-depth refusal on a faceted operand's held walls, the
// refusal Verify would report (agent-docs/faceted-vertex-bounds-design.md §5). It builds that operand again from the
// two bodies it came from, chorded no coarser than this pair's gate, and runs the Boolean on it. The second result
// replaces out only when it builds without coarsening, states no warning, no larger mesh bound than out, and every
// check it added passes; otherwise out stands. The rebuilt operand is private: it takes the operand's producer
// identity, so its faces keep their roles, and no document record changes. The only error is ctx's.
func rewallRefused(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body, cfg booleanConfig,
	out *Body) (*Body, error) {
	// Only a faceted result can carry the refusal, and only its own payload says so without building a geometry that
	// was put off.
	if _, ok := ownNode(out).ReadPayload().(facetedrecord.Payload); !ok {
		return out, nil
	}
	held, ok := refusedWall(a, b, out)
	if !ok || cfg != (booleanConfig{}) || !rewallable(a) || !rewallable(b) || !rewallable(out) {
		return out, nil
	}
	operands := [2]*Body{a, b}
	old := operands[held.Operand]
	if onMeshes(ctx) && !standsForExact(old) {
		return out, nil
	}
	kind, sources, ok := historyProducers{d: d}.BooleanProducer(bodyNode(old))
	if !ok || len(sources) != 2 {
		return out, nil
	}
	in := [2]*Body{operandHandle(sources[0]), operandHandle(sources[1])}
	if err := readBored(ctx, &in[0], &in[1]); err != nil {
		return out, err
	}
	for i, o := range in {
		if o.cut == nil || !o.cut.exact || o.spare == nil {
			continue
		}
		// The recipe of old read the ordinary mesh of a source with exact faces (keepMesh), and so does its rebuild.
		mesh, err := o.shapeOf(ctx, o.spare)
		if err != nil {
			return out, err
		}
		in[i] = mesh
	}
	if in[0].spare != nil || in[1].spare != nil {
		return out, nil
	}
	trial, keep := topo.WithTrialChecks(context.WithValue(ctx, noCoarseningKey{}, true))
	trial = booleandispatch.WithTurnedHeld(trial, [2]*topo.Body{}) // the operand is a mesh, and so is its rebuild
	twin, ok := rebuiltOperand(booleaneval.WithChordCeiling(trial, held.Gate*rewallShare), kind, in, old)
	if err := ctx.Err(); err != nil || !ok {
		return out, err
	}
	operands[held.Operand] = twin
	finer, built := builtBoolean(trial, op, operands, d.producerAt(ctx), cfg)
	if err := ctx.Err(); err != nil || !built || !rewallable(finer) || !noCoarser(finer, out) {
		return out, err
	}
	topo.InheritHeldChecks(trial, bodyNode(finer), []*topo.Body{bodyNode(operands[0]), bodyNode(operands[1])})
	passed := addedChecksPass(ctx, finer, a, b)
	if err := ctx.Err(); err != nil || !passed {
		return out, err
	}
	keep()
	return finer, nil
}

// builtBoolean is the Boolean's result, and false where it refuses. A refused rebuild is no error of the operation's.
func builtBoolean(ctx context.Context, op meshbool.OperationKind, in [2]*Body, ref producerID,
	cfg booleanConfig) (*Body, bool) {
	body, err := booleanBodyWith(ctx, op, in[0], in[1], ref, cfg)
	return body, err == nil
}

// rebuiltOperand is old built again from in under old's producer identity. It answers only a faceted body that states
// no warning and whose faces carry the same roles as old's.
func rebuiltOperand(ctx context.Context, kind meshbool.OperationKind, in [2]*Body, old *Body) (*Body, bool) {
	// old may be the mesh that stands for a bore past its tool's ends or for exact faces, whose exact routes are then left
	// out.
	cfg := booleanConfig{ordinary: revolvebore.Overrun(ownNode(old.public())) || standsForExact(old)}
	twin, built := builtBoolean(ctx, kind, in, old.n.Origin.Producer, cfg)
	if !built || !rewallable(twin) || !noCoarser(twin, old) ||
		!maps.Equal(faceRoles(bodyNode(twin)), faceRoles(bodyNode(old))) {
		return nil, false
	}
	topo.InheritHeldChecks(ctx, bodyNode(twin), []*topo.Body{bodyNode(in[0]), bodyNode(in[1])})
	return twin, true
}

// rewallable reports a body that is one plain result: no recipe beside it, no handle standing for another and no
// warning. The mesh of a turned body is one too: it is the result its pair has without the record (buildUnturned).
func rewallable(b *Body) bool {
	// The mesh that stands for a bore past its tool's ends (readBored) rebuilds as a plain result does, and so does the
	// ordinary mesh of a body of exact faces.
	return b != nil && b.spare == nil &&
		(b.public() == b || b.cutOf.turned() || revolvebore.Overrun(ownNode(b.public())) || standsForExact(b)) &&
		len(b.n.OperationWarnings) == 0
}

// standsForExact reports that b is the ordinary mesh of a body of exact faces, the result its pair has without them
// (deferredBars). It is in root to read the private recipe of that body.
func standsForExact(b *Body) bool {
	of := b.public()
	return of != b && of.cut != nil && of.cut.exact && b == of.builtMesh()
}

func isFaceted(b *Body) bool {
	_, ok := bodyNode(b).ReadPayload().(facetedrecord.Payload)
	return ok
}

// noCoarser reports that b and old are both faceted and b's held mesh states no larger bound than old's.
func noCoarser(b, old *Body) bool {
	p, ok := bodyNode(b).ReadPayload().(facetedrecord.Payload)
	q, was := bodyNode(old).ReadPayload().(facetedrecord.Payload)
	return ok && was && p.MeshBound <= q.MeshBound
}

// inheritedChecks is the set of held checks the two operands carry.
func inheritedChecks(a, b *Body) map[*topo.HeldCheck]struct{} {
	inherited := map[*topo.HeldCheck]struct{}{}
	for _, operand := range [2]*Body{a, b} {
		for _, c := range bodyNode(operand).UnrunChecks() {
			inherited[c] = struct{}{}
		}
	}
	return inherited
}

// addedChecksPass runs every check out added. A replacement is taken only when Verify would find nothing new to refuse,
// and each check keeps its answer, so Verify does not run it again.
func addedChecksPass(ctx context.Context, out, a, b *Body) bool {
	inherited := inheritedChecks(a, b)
	for _, c := range bodyNode(out).UnrunChecks() {
		if _, ok := inherited[c]; ok {
			continue
		}
		if c.Run(ctx) != nil {
			return false
		}
	}
	return true
}

// refusedWall is the chain-depth refusal out added, when every refusal it added is one and they name one faceted
// operand. It reads the operands' checks only where out states a refusal, so a result with none costs one pass over its
// own checks.
func refusedWall(a, b, out *Body) (*meshbool.CoarseHeldContactError, bool) {
	var refused []*topo.HeldCheck
	for _, c := range bodyNode(out).UnrunChecks() {
		if c.Refusal() != nil {
			refused = append(refused, c)
		}
	}
	if len(refused) == 0 {
		return nil, false
	}
	inherited := inheritedChecks(a, b)
	var found *meshbool.CoarseHeldContactError
	for _, c := range refused {
		if _, ok := inherited[c]; ok {
			continue
		}
		var held *meshbool.CoarseHeldContactError
		if !errors.As(c.Refusal(), &held) || found != nil && held.Operand != found.Operand {
			return nil, false
		}
		if found == nil || held.Gate < found.Gate {
			found = held
		}
	}
	if found == nil || found.Operand < 0 || found.Operand > 1 || !isFaceted([2]*Body{a, b}[found.Operand]) {
		return nil, false
	}
	return found, true
}

// faceRoles is the set of roles b's faces carry.
func faceRoles(b *topo.Body) map[provenance.Ref]struct{} {
	roles := map[provenance.Ref]struct{}{}
	for _, l := range b.ReadLumps() {
		for _, s := range l.Shells {
			for _, f := range s.Faces {
				for _, ref := range f.Origins {
					roles[ref] = struct{}{}
				}
			}
		}
	}
	return roles
}
