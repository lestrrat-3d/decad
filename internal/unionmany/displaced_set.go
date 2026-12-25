package unionmany

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// joinDisplaced builds operands, round prisms a pattern turned among them, in one
// stack in place of the joins left to do (agent-docs/prism-boolean-design.md
// Part G §3 "Names of displaced round prisms"). joined are the last exact body of
// the left-to-right joins and the operand whose join needed a mesh. rest is that
// mesh and the bodies still to join, sorted for halves, whose joins take the
// identities from restEnv.Ref on. env carries the result's identity.
//
// A face keeps every name those joins would give it. A name comes from a body in
// joined, from a body of rest, or from a group of them that halves would join
// before the mesh. ok=false with a nil error leaves the set to the pairs.
func joinDisplaced(ctx context.Context, env, restEnv topo.Env, operands, joined []*topo.Body, rest []part) (*topo.Body, bool, error) {
	if len(rest) < 2 || !nameableDisplaced(operands) {
		return nil, false, nil
	}
	var groups []meshFreeGroup
	if len(rest) >= minHalved {
		if groups = meshFreeGroups(nil, rest, restEnv.Ref); !joinsWithinCap(groups) {
			groups = nil
		}
	}
	// A group whose names no single join gives leaves the set to the pairs, so ask
	// before the build.
	for _, g := range groups {
		if !prismboolean.JoinsAsCircles(g.bodies) {
			return nil, false, nil
		}
	}
	node, ok, err := prismboolean.StackedUnionDisplaced(ctx, env, operands)
	if err != nil || !ok {
		return nil, false, err
	}
	sources := joined
	for _, p := range rest {
		if p.operand >= 0 {
			sources = append(sources, p.body)
		}
	}
	for _, g := range groups {
		groupEnv := restEnv
		groupEnv.Ref = g.ref
		body, ok, err := prismboolean.GroupByLastJoin(ctx, groupEnv, g.bodies)
		if err != nil || !ok {
			return nil, false, err
		}
		sources = append(sources, body)
	}
	if ok, err := boolupstream.AttachWhole(ctx, node, sources); err != nil || !ok {
		return nil, false, err
	}
	return node, true, nil
}

// nameableDisplaced reports whether operands are prisms, one of them displaced,
// whose outlines hold lines and whole circles alone. boolupstream.AttachWhole names
// no wall over an arc, so a build of a set with one would be thrown away.
func nameableDisplaced(operands []*topo.Body) bool {
	displaced := false
	for _, operand := range operands {
		p, ok := operand.Payload.(prismrecord.Payload)
		if !ok {
			return false
		}
		for _, segment := range p.Profile.Outer.Segments {
			switch segment.(type) {
			case momentinput.LineSeg, momentinput.CircleSeg:
			default:
				return false
			}
		}
		displaced = displaced || p.SectionDelta > 0
	}
	return displaced
}

// meshFreeGroup is two or more bodies halves.run joins to one before it joins them
// to the mesh. ref is the identity of the join that finishes it.
type meshFreeGroup struct {
	bodies []*topo.Body
	ref    provenance.Producer
}

// meshFreeGroups appends to groups the largest ones among parts, by the halving
// and the identities of halves.run.
func meshFreeGroups(groups []meshFreeGroup, parts []part, ref provenance.Producer) []meshFreeGroup {
	if len(parts) < 2 {
		return groups
	}
	if slices.ContainsFunc(parts, func(p part) bool { return p.operand < 0 }) {
		half := (len(parts) + 1) / 2
		groups = meshFreeGroups(groups, parts[:half], ref)
		return meshFreeGroups(groups, parts[half:], ref+provenance.Producer(half-1))
	}
	g := meshFreeGroup{ref: ref + provenance.Producer(len(parts)-2)}
	for _, p := range parts {
		g.bodies = append(g.bodies, p.body)
	}
	return append(groups, g)
}

// joinsWithinCap is false where the last join of a group passes a pair scene's cap
// (prismcells.MaxArrangementSegments). halves gives up there, so no group names a
// face.
func joinsWithinCap(groups []meshFreeGroup) bool {
	for _, g := range groups {
		total := 0
		for _, body := range g.bodies {
			p, ok := body.Payload.(prismrecord.Payload)
			if !ok {
				return false
			}
			n, ok := prismcells.ProfileSegments(&p.Profile, prismcells.MaxArrangementSegments)
			if total += n; !ok || total > prismcells.MaxArrangementSegments {
				return false
			}
		}
	}
	return true
}
