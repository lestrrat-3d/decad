package revolveinset

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Base is the prism of p on its own, without the turned holes and bosses and with none of the names of p.
func (p Payload) Base(ctx context.Context, env topo.Env) (*topo.Body, error) {
	return prismrecord.Build(ctx, env, p.Prism, freeform.NewFreeformWork())
}

// Blended is the body of p after a fillet or chamfer of edges, which are upright edges of base, and next is base after the
// same. ok is false where the result is not proven to be such a record, as where the blend reaches a hole or a boss.
func (p Payload) Blended(ctx context.Context, env topo.Env, base *topo.Body, edges []*topo.Edge, next *topo.Body) (*topo.Body, bool, error) {
	to, ok := next.Payload.(prismrecord.Payload)
	// A blend is no straight tool, so Inset.On has nothing to prove a part in a side wall clear of.
	if !ok || slices.ContainsFunc(p.Parts(), func(v revolveseat.Part) bool { return v.Host != nil }) {
		return nil, false, nil
	}
	names, ok := p.blendNames(env.Ref, base, edges, to)
	if !ok {
		return nil, false, nil
	}
	// to.Rounded needs no allowance here: the recorded outline is the section to denotes, and that table widens normals alone
	// (prismrecord.Rounding).
	in, ok := p.On(named(to), sectionrecord.LoopRecord{}) // read for a side boss alone
	return Payload{Inset: in, Names: names, made: p.made}.built(ctx, env, ok, nil)
}

// named is pp without what gives its walls names, for a record that names them itself.
func named(pp prismrecord.Payload) prismrecord.Payload {
	pp.Carriers = nil // its owner is the body pp comes from
	pp.BlendSegs, pp.BlendKind = nil, ""
	return pp
}

// blendNames names the faces of to, the prism of p with a blend in place of each of edges. A wall that is cut back keeps
// its names, and a blend is named by the place of its edge in edges, as on a mesh. The rewrite of a loop starts at its
// first wall and puts each blend after the wall that leads to it. It joins walls that share a surface, and such a loop has
// no answer here.
func (p Payload) blendNames(ref provenance.Producer, base *topo.Body, edges []*topo.Edge, to prismrecord.Payload) (map[string]Names, bool) {
	old, now := loopsOf(p.Prism.Profile), loopsOf(to.Profile)
	if !classbgeom.NaturalRecord(old) || len(now) != len(old) || len(to.BlendSegs) != len(old) {
		return nil, false
	}
	walls := topobuild.FacesByRole(base)
	out := map[string]Names{caps[0]: p.Names[caps[0]], caps[1]: p.Names[caps[1]]}
	for l, loop := range now {
		n, next := len(old[l].Segments), 0
		if len(loop.Segments)-len(to.BlendSegs[l]) != n {
			return nil, false
		}
		for s := range loop.Segments {
			role := fmt.Sprintf("side(%d,%d)", l, s)
			if _, made := to.BlendSegs[l][s]; !made {
				out[role] = p.Names[fmt.Sprintf("side(%d,%d)", l, next)]
				next++
				continue
			}
			a, b := walls[fmt.Sprintf("side(%d,%d)", l, (next+n-1)%n)], walls[fmt.Sprintf("side(%d,%d)", l, next%n)]
			between := func(e *topo.Edge) bool { return slices.Contains(e.Faces, a) && slices.Contains(e.Faces, b) }
			at := slices.IndexFunc(edges, between)
			if at < 0 || slices.ContainsFunc(edges[at+1:], between) {
				return nil, false // two walls that meet in both edges do not tell them apart
			}
			out[role] = Names{Origins: []provenance.Ref{{Producer: ref, Role: fmt.Sprintf("%s(%d)", to.BlendKind, at)}}}
		}
	}
	return out, true
}
