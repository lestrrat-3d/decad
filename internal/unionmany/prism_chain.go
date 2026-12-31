package unionmany

import (
	"cmp"
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// PrismChain joins prism and exact straight-source Loft inputs through the
// ordinary two-body Union dispatcher, in halves where every pair allows it and
// left to right otherwise. Before the first pair that needs a mesh, it tries to
// build the whole set as one stack (prismboolean.StackedUnionMany), then to join
// it exactly in an order where each body meets one before it. At least one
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
	parts[0].leading = 1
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
	// A join of a holed result reads the prisms it was built from, which the
	// pairs here do not keep. They are carried aside and lent to the pair that
	// misses without them. Only a pair's result is ever lent to: an operand is
	// the caller's published body and is never written.
	holed := slices.ContainsFunc(operands, holedPrism)
	var sources any
	for i, operand := range operands[1:] {
		if err := ctx.Err(); err != nil {
			return nil, 0, true, err
		}
		pairEnv := env
		pairEnv.Ref += provenance.Producer(i)
		if exact {
			var node *topo.Body
			var ok bool
			var err error
			if i < len(h.leading) {
				// The halves attempt made this very call: the same two bodies under
				// the same producer identity.
				node, ok = h.leading[i].body, true
				node.UnionSources = h.leading[i].sources
			} else {
				node, ok, err = booleandispatch.Analytic(ctx, meshbool.OpUnion, pairEnv, result, operand, hooks)
			}
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, 0, true, ctxErr
			}
			if exactPair(node, ok, err) {
				if holed {
					// sources is set only once result is a pair's own result,
					// so no operand is written. Without it, Analytic already
					// gave node the sources of this pair.
					if sources != nil {
						result.UnionSources = sources
						err = prismboolean.RememberSources(ctx, meshbool.OpUnion, node, []*topo.Body{result, operand})
						result.UnionSources = nil
						if err != nil {
							return nil, 0, true, err
						}
					}
					sources = node.UnionSources
				}
				node.UnionSources = nil
				result = node
				continue
			}
			if sources != nil {
				result.UnionSources = sources
				node, ok, err = booleandispatch.Analytic(ctx, meshbool.OpUnion, pairEnv, result, operand, hooks)
				result.UnionSources = nil
				if ctxErr := ctx.Err(); ctxErr != nil {
					return nil, 0, true, ctxErr
				}
				if exactPair(node, ok, err) {
					sources = node.UnionSources
					node.UnionSources = nil
					result = node
					continue
				}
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
			if node, ok, err := joinMeeting(ctx, env, operands, hooks, surface); err != nil {
				return nil, 0, true, err
			} else if ok {
				return node, span, true, nil
			}
		}
		var err error
		before := result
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
		// The pairs so far fixed the names the result's faces have, so the set can
		// be built at once from here.
		finalEnv := env
		finalEnv.Ref += span - 1
		if !hooks.Ordinary {
			if node, ok, err := joinDisplaced(ctx, finalEnv, restEnv, operands, []*topo.Body{before, operand}, rest); err != nil {
				return nil, 0, true, err
			} else if ok {
				if hooks.Partial != nil {
					*hooks.Partial = true
				}
				return node, span, true, nil
			}
		}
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

// joinMeeting joins the groups meetingGroups gives, each left to right, so a
// pair that lies apart does not turn the chain into a mesh before the body
// between them is in, and keeps two or more groups as one record of solids that
// are apart (agent-docs/prism-boolean-design.md §4.7). ok is true only where
// every pair is exact, warns nothing and keeps no mesh beside its record, and
// the groups are proven apart. It returns ok=false without a join where there is
// one group in the given order, or groups among displaced round prisms, which
// joinDisplaced may build in one stack. A record of groups sets hooks.Partial,
// so the caller keeps the recipe of the ordinary result beside it: with
// hooks.Ordinary, or no flag to set, there are no groups. The pairs take the chain's producer
// identities and a record of groups takes the last one. An error is one that
// surface reports or the context's own.
func joinMeeting(ctx context.Context, env topo.Env, operands []*topo.Body,
	hooks booleandispatch.Hooks, surface func(error) bool) (*topo.Body, bool, error) {
	groups, moved, err := meetingGroups(ctx, operands)
	if err != nil {
		return nil, false, err
	}
	apart := len(groups) > 1
	if !apart && !moved || apart && (hooks.Ordinary || hooks.Partial == nil || anyDisplaced(operands)) {
		return nil, false, nil
	}
	keep := hooks.Partial
	// A trial pair whose result depends on a mesh kept beside it is a miss, so
	// the trial writes to its own flags and an abandoned one leaves the
	// caller's as they were.
	var partial, finer, blendOnMesh, blendFirst, mitreOnMesh bool
	for _, flag := range []struct {
		hook  **bool
		local *bool
	}{
		{&hooks.Partial, &partial}, {&hooks.FinerMesh, &finer},
		{&hooks.BlendOnMesh, &blendOnMesh}, {&hooks.BlendFirst, &blendFirst}, {&hooks.MitreOnMesh, &mitreOnMesh},
	} {
		// A route reads a nil flag as leave to skip it, so nil stays nil.
		if *flag.hook != nil {
			*flag.hook = flag.local
		}
	}
	joined := make([]*topo.Body, len(groups))
	pair := provenance.Producer(0)
	for g, group := range groups {
		result := group[0]
		for _, operand := range group[1:] {
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
			pairEnv := env
			pairEnv.Ref += pair
			pair++
			node, ok, err := booleandispatch.Analytic(ctx, meshbool.OpUnion, pairEnv, result, operand, hooks)
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, false, ctxErr
			}
			if err != nil && surface(err) {
				return nil, false, err
			}
			if !exactPair(node, ok, err) || partial || blendOnMesh || mitreOnMesh {
				return nil, false, nil
			}
			node.UnionSources = nil
			result = node
		}
		joined[g] = result
	}
	if !apart {
		return joined[0], true, nil
	}
	env.Ref += provenance.Producer(len(operands) - 2)
	node, ok, err := apartrecord.UnionAll(ctx, env, joined)
	if ok {
		*keep = true
	}
	return node, ok, err
}

// maxMeetingBodies is the most bodies meetingGroups groups. It holds the search
// to at most maxMeetingBodies³/6 box comparisons.
const maxMeetingBodies = 64

// meetingGroups splits operands into the groups whose held boxes are linked by
// meeting. A group starts with the first body left and each further step takes
// the first body left whose box meets that of one in the group. moved reports
// that some step passed over a body, which in a single group is an order other
// than the given one. There are no groups past maxMeetingBodies. It only picks
// the joins. An error is the context's own, which is polled at every step.
func meetingGroups(ctx context.Context, operands []*topo.Body) ([][]*topo.Body, bool, error) {
	if len(operands) > maxMeetingBodies {
		return nil, false, nil
	}
	boxes := make([]topo.Box, len(operands))
	for i, b := range operands {
		held := topo.HeldBox(b)
		boxes[i] = topo.Box{Lo: held.Min, Hi: held.Max}
	}
	rest := make([]int, len(operands))
	for i := range rest {
		rest[i] = i
	}
	var groups [][]*topo.Body
	var joined []int // the operands of the last group
	moved := false
	for len(rest) > 0 {
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		next := slices.IndexFunc(rest, func(k int) bool {
			return slices.ContainsFunc(joined, func(j int) bool { return boxes[j].Meets(boxes[k]) })
		})
		if next < 0 {
			next, joined = 0, joined[:0]
			groups = append(groups, nil)
		}
		moved = moved || next > 0
		k := rest[next]
		joined = append(joined, k)
		groups[len(groups)-1] = append(groups[len(groups)-1], operands[k])
		rest = slices.Delete(rest, next, next+1)
	}
	return groups, moved, nil
}

// exactPair reports whether an analytic pair answered without a mesh or a
// warning.
func exactPair(node *topo.Body, ok bool, err error) bool {
	return err == nil && ok && !faceted(node) && len(node.OperationWarnings) == 0
}

// holedPrism reports whether b is a prism with a hole in its section.
func holedPrism(b *topo.Body) bool {
	p, ok := b.Payload.(prismrecord.Payload)
	return ok && len(p.Profile.Holes) > 0
}

// unionPastCap joins the whole set as one stack ahead of its pairs where the
// sections that meet at one level pass a pair scene's cap together
// (prismboolean.StackedUnionPastCap): the chain would join pairs up to the cap
// and then end in a refusal or a mesh. The result takes the chain's last
// producer identity.
func unionPastCap(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	if may, err := mayPassCap(ctx, operands); err != nil || !may {
		return nil, false, err
	}
	env.Ref += provenance.Producer(len(operands) - 2)
	return prismboolean.StackedUnionPastCap(ctx, env, operands)
}

// mayPassCap is false for a set unionPastCap would only turn down after work. The
// pairs' scenes hold the held sections, so a set whose held sections stay within
// the cap together needs no other build. Past it, a body that remembers the prisms
// it was joined from (topo.Body.UnionSources) leaves the answer to
// prismboolean.StackedUnionPastCap, which reads those and not the held section.
// Every other body is read there as the one section it holds, so it must be a
// prism without holes or displacement on a plane parallel to the others, and the sections that
// meet at some level must pass the cap. Equal sections count again each time and
// levels are compared in floats with a margin, so true decides nothing.
//
// Each section is counted once, up to the cap, with ctx polled between them. Sets
// of up to 64 bodies allocate nothing.
func mayPassCap(ctx context.Context, operands []*topo.Body) (bool, error) {
	const limit = prismcells.MaxArrangementSegments
	type span struct {
		lo, hi   float64 // along the first operand's normal
		segments int
	}
	var held [64]span
	spans := held[:0]
	total, remembered := 0, false
	for _, operand := range operands {
		if err := ctx.Err(); err != nil {
			return false, err
		}
		p, ok := operand.Payload.(prismrecord.Payload)
		if !ok {
			return false, nil
		}
		joined := operand.UnionSources != nil
		remembered = remembered || joined
		if !joined && (p.SectionDelta != 0 || len(p.Profile.Holes) > 0 || len(p.Profile.Outer.Segments) > stackedunion.MaxManySegments) {
			return false, nil
		}
		n, ok := prismcells.ProfileSegments(&p.Profile, limit)
		if !ok {
			if !joined {
				return false, nil
			}
			n = limit + 1
		}
		total += n
		spans = append(spans, span{segments: n})
	}
	if total <= limit || remembered {
		return total > limit, nil
	}
	var first prismrecord.Payload
	margin := 0.0
	for i, operand := range operands {
		p, _ := operand.Payload.(prismrecord.Payload)
		if i == 0 {
			first = p
		}
		if p.Xform != first.Xform || math.Abs(p.Frame.N().Dot(first.Frame.N())) < 1-1e-9 {
			return false, nil
		}
		a := first.Frame.ToLocal(p.Frame.ToWorld(r3.Vec{Z: p.Z0})).Z
		b := first.Frame.ToLocal(p.Frame.ToWorld(r3.Vec{Z: p.Z1})).Z
		origin := p.Frame.Origin()
		size := 1 + math.Abs(a) + math.Abs(b) + math.Abs(origin.X) + math.Abs(origin.Y) + math.Abs(origin.Z)
		margin = max(margin, 1e-9*size+2*(math.Abs(p.Z0Delta)+math.Abs(p.Z1Delta)))
		spans[i].lo, spans[i].hi = min(a, b), max(a, b)
	}
	// The most sections meet where one of them begins.
	for _, at := range spans {
		meet := 0
		for _, s := range spans {
			if s.lo-margin <= at.lo && at.lo <= s.hi+margin {
				meet += s.segments
			}
		}
		if meet > limit {
			return true, nil
		}
	}
	return false, nil
}

// minHalved is the fewest bodies halves.join takes. Three bodies in halves are
// the left-to-right chain itself.
const minHalved = 4

// part is one body of a halved join: input number operand of the Union, or a transient
// result, whose operand is -1.
type part struct {
	body    *topo.Body
	operand int
	// leading is k where body joins the first k operands in their order, one at
	// a time, and zero otherwise.
	leading int
}

// leadingPair is an exact result of halves that the left-to-right chain makes
// too, with the sources Analytic gave it.
type leadingPair struct {
	body    *topo.Body
	sources any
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
	// leading holds, for an exact attempt, the results of the chain's first
	// pairs that join built on its way: leading[i] joins operands 0 to i+1.
	leading []leadingPair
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
	out := part{body: node, operand: -1}
	if h.exact && left.leading > 0 && right.operand == left.leading {
		out.leading = left.leading + 1
		h.leading = append(h.leading, leadingPair{body: node, sources: node.UnionSources})
	}
	node.UnionSources = nil
	if len(node.OperationWarnings) > 0 {
		h.warned = append(h.warned, pairWarnings{records: node.OperationWarnings, first: left.operand, second: right.operand})
	}
	return out, true, nil
}

// faceted reports whether b holds a mesh Boolean's result.
func faceted(b *topo.Body) bool {
	_, ok := b.Payload.(facetedrecord.Payload)
	return ok
}
