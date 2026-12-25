package unionmany

import (
	"cmp"
	"context"
	"errors"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// PrismChain joins prism and exact straight-source Loft inputs through the
// ordinary two-body Union dispatcher, in halves where every pair allows it and
// left to right otherwise. Before the first pair that needs a mesh, it tries to
// build the whole set as one stack (prismboolean.StackedUnionMany). At least one
// of the first two inputs must be a prism. Every intermediate is transient; the caller commits the final result
// and reserves the returned producer span.
// regroupThree permits the three-source retry in prism-boolean design §4.7.
// A miss returns matched=false; a pair refusal or cancellation returns an error.
// ctx must carry the document's evaluator tolerances. env.Doc, env.Alloc,
// surface and every operand must not be nil; operands must contain at least
// three bodies belonging to env.Doc, and hooks must supply ordinary dispatch.
func PrismChain(ctx context.Context, env topo.Env, operands []*topo.Body, regroupThree bool,
	hooks booleandispatch.Hooks, surface func(error) bool) (*topo.Body, provenance.Producer, bool, error) {
	node, span, matched, err := prismChain(ctx, env, operands, regroupThree, hooks, surface)
	if err != nil || !matched {
		return nil, 0, matched, err
	}
	return node, span, true, prismboolean.RememberSources(ctx, meshbool.OpUnion, node, operands)
}

// prismChain is PrismChain before the result's sources. Its intermediate
// results remember none, since a pair of joined bodies builds from every source
// again and the chain would do that once a pair.
func prismChain(ctx context.Context, env topo.Env, operands []*topo.Body, regroupThree bool,
	hooks booleandispatch.Hooks, surface func(error) bool) (*topo.Body, provenance.Producer, bool, error) {
	firstPrism := false
	for i, operand := range operands {
		if _, ok := operand.Payload.(prismrecord.Payload); ok {
			if i < 2 {
				firstPrism = true
			}
			continue
		}
		loft, ok := operand.Payload.(loftrecord.Payload)
		if !ok {
			return nil, 0, false, nil
		}
		if _, ok, err := loftrecord.ExactAxialPrism(ctx, loft); err != nil {
			return nil, 0, true, err
		} else if !ok {
			return nil, 0, false, nil
		}
	}
	if !firstPrism {
		return nil, 0, false, nil
	}
	span := provenance.Producer(len(operands) - 1)
	parts := make([]part, len(operands))
	for i, operand := range operands {
		parts[i] = part{body: operand, operand: i}
	}
	if node, ok, err := unionPastCap(ctx, env, operands); err != nil || ok {
		return node, span, true, err
	}
	h := halves{hooks: hooks, surface: surface, exact: true}
	if node, ok, err := h.join(ctx, env, parts); err != nil {
		return nil, 0, true, err
	} else if ok {
		return node, span, true, nil
	}
	exact, meshed := true, false
	result := operands[0]
	var warnings opdiagnostic.UnionSummaries
	for i, operand := range operands[1:] {
		if err := ctx.Err(); err != nil {
			return nil, 0, true, err
		}
		pairEnv := env
		pairEnv.Ref += provenance.Producer(i)
		if exact {
			node, ok, err := booleandispatch.Analytic(ctx, meshbool.OpUnion, pairEnv, result, operand, hooks)
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, 0, true, ctxErr
			}
			if err == nil && ok && !faceted(node) && len(node.OperationWarnings) == 0 {
				node.UnionSources = nil
				result = node
				continue
			}
			// This pair needs a mesh, warns or refuses. The whole set in one
			// stack needs none, so it goes first; Body below states this pair's
			// answer when the stack does not cover the set.
			exact = false
			stackEnv := env
			stackEnv.Ref += span - 1
			if node, ok, err := prismboolean.StackedUnionMany(ctx, stackEnv, operands); err != nil {
				return nil, 0, true, err
			} else if ok {
				return node, span, true, nil
			}
		}
		var err error
		result, err = booleandispatch.Body(ctx, meshbool.OpUnion, pairEnv, result, operand, hooks)
		if err != nil {
			var held *meshbool.CoarseHeldContactError
			if regroupThree && len(operands) == 3 && i == 1 && errors.As(err, &held) && held.Operand == 0 {
				// The original source sets associate without reusing the coarse rim.
				// Both alternate pairs retain every ordinary proof and refusal gate.
				nodes := [3]*topo.Body{operands[0], operands[1], operands[2]}
				node, span, ok, retryErr := booleandispatch.RegroupUnionThree(ctx, nodes, env, hooks, surface)
				if retryErr != nil {
					return nil, 0, true, retryErr
				}
				if ok {
					return node, span, true, nil
				}
			}
			return nil, 0, true, err
		}
		result.UnionSources = nil
		warnings.AddPair(result.OperationWarnings, i+1)
		if meshed || !faceted(result) {
			continue
		}
		// The result stays a mesh from here on, so the rest may join in halves.
		meshed = true
		restEnv := env
		restEnv.Ref += provenance.Producer(i + 1)
		h := halves{hooks: hooks, surface: surface}
		rest := append([]part{{body: result, operand: -1}}, parts[i+2:]...)
		sortAlong(rest)
		node, ok, err := h.join(ctx, restEnv, rest)
		if err != nil {
			return nil, 0, true, err
		}
		if ok {
			for _, w := range h.warned {
				warnings.AddJoin(w.records, w.first, w.second)
			}
			result = node
			break
		}
	}
	result.OperationWarnings = warnings.Records()
	return result, span, true, nil
}

// unionPastCap joins the whole set as one stack ahead of its pairs where the
// sections at one height pass a pair scene's cap together
// (prismboolean.StackedUnionPastCap): the chain would join pairs up to the cap
// and then end in a refusal or a mesh. The segments of all operands together,
// which cost no scene, rule out every smaller set first. The result takes the
// chain's last producer identity.
func unionPastCap(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	profiles := make([]momentinput.Profile, len(operands))
	for i, operand := range operands {
		p, ok := operand.Payload.(prismrecord.Payload)
		if !ok {
			return nil, false, nil
		}
		profiles[i] = p.Profile
	}
	if _, within, err := prismcells.RegionsWithinWorkCap(proofbound.NewWorkBudget(ctx), profiles...); err != nil || within {
		return nil, false, err
	}
	env.Ref += provenance.Producer(len(operands) - 2)
	return prismboolean.StackedUnionPastCap(ctx, env, operands)
}

// minHalved is the fewest bodies halves.join takes. Three bodies in halves are
// the left-to-right chain itself.
const minHalved = 4

// part is one body of a halved join: input number operand of the Union, or a transient
// result, whose operand is -1.
type part struct {
	body    *topo.Body
	operand int
}

// pairWarnings is what one accepted pair warned about, with the operands of its
// two parts.
type pairWarnings struct {
	records       []opdiagnostic.Record
	first, second int
}

// halves joins a run of bodies by joining its first half, its second half and
// then the two results, so a body takes part in about log2(n) joins and not in
// up to n of them (agent-docs/prism-boolean-design.md §4.8).
type halves struct {
	hooks   booleandispatch.Hooks
	surface func(error) bool
	// exact takes only the routes before the mesh pipeline, so a pair that needs
	// a mesh is a miss before any mesh is built.
	exact  bool
	warned []pairWarnings
}

// sortAlong orders parts by their box centers along the axis those centers spread
// over most, so neighbours join first and few pairs join bodies that do not
// meet. It only picks the order of the joins.
func sortAlong(parts []part) {
	center := func(p part) r3.Vec {
		box := topo.HeldBox(p.body)
		return box.Min.Add(box.Max).Scale(0.5)
	}
	lo := center(parts[0])
	hi := lo
	for _, p := range parts[1:] {
		c := center(p)
		lo = r3.Vec{X: min(lo.X, c.X), Y: min(lo.Y, c.Y), Z: min(lo.Z, c.Z)}
		hi = r3.Vec{X: max(hi.X, c.X), Y: max(hi.Y, c.Y), Z: max(hi.Z, c.Z)}
	}
	spread := hi.Sub(lo)
	along := func(v r3.Vec) float64 { return v.X }
	if spread.Y > spread.X && spread.Y >= spread.Z {
		along = func(v r3.Vec) float64 { return v.Y }
	} else if spread.Z > spread.X {
		along = func(v r3.Vec) float64 { return v.Z }
	}
	slices.SortStableFunc(parts, func(a, b part) int {
		return cmp.Compare(along(center(a)), along(center(b)))
	})
}

// join returns the union of parts, or ok=false when a pair refuses or breaks
// h.exact. The caller then joins the bodies left to right, which decides the
// answer and the refusal. An error is one that surface reports or the context's
// own. The pairs take the producer identities env.Ref to
// env.Ref+len(parts)-2, and the final result takes the last one.
func (h *halves) join(ctx context.Context, env topo.Env, parts []part) (*topo.Body, bool, error) {
	if len(parts) < minHalved {
		return nil, false, nil
	}
	out, ok, err := h.run(ctx, env, parts)
	return out.body, ok, err
}

func (h *halves) run(ctx context.Context, env topo.Env, parts []part) (part, bool, error) {
	if len(parts) == 1 {
		return parts[0], true, nil
	}
	half := (len(parts) + 1) / 2
	left, ok, err := h.run(ctx, env, parts[:half])
	if err != nil || !ok {
		return part{}, false, err
	}
	rightEnv := env
	rightEnv.Ref += provenance.Producer(half - 1)
	right, ok, err := h.run(ctx, rightEnv, parts[half:])
	if err != nil || !ok {
		return part{}, false, err
	}
	if err := ctx.Err(); err != nil {
		return part{}, false, err
	}
	env.Ref += provenance.Producer(len(parts) - 2)
	var node *topo.Body
	if h.exact {
		node, ok, err = booleandispatch.Analytic(ctx, meshbool.OpUnion, env, left.body, right.body, h.hooks)
	} else {
		node, err = booleandispatch.Body(ctx, meshbool.OpUnion, env, left.body, right.body, h.hooks)
	}
	if ctxErr := ctx.Err(); ctxErr != nil {
		return part{}, false, ctxErr
	}
	if err != nil {
		if h.surface(err) {
			return part{}, false, err
		}
		return part{}, false, nil
	}
	if !ok || (h.exact && (faceted(node) || len(node.OperationWarnings) > 0)) {
		return part{}, false, nil
	}
	node.UnionSources = nil
	if len(node.OperationWarnings) > 0 {
		h.warned = append(h.warned, pairWarnings{records: node.OperationWarnings, first: left.operand, second: right.operand})
	}
	return part{body: node, operand: -1}, true, nil
}

// faceted reports whether b holds a mesh Boolean's result.
func faceted(b *topo.Body) bool {
	_, ok := b.Payload.(facetedrecord.Payload)
	return ok
}
