package brepmodify

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/saddlecanal"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

func (s exteriorSources) publishExterior(ctx context.Context, env topo.Env, shell saddlecanal.ExteriorShell,
	proof exteriorMeshProof,
) (*topo.Body, error) {
	groups := s.exteriorGroups(env)
	src, beta, meshBound, err := s.exteriorVertexBounds(ctx, shell, proof)
	if err != nil {
		return nil, err
	}
	x := intervaljet.Point(shell.WindowHi.X).Sub(intervaljet.Point(shell.WindowLo.X)).Hi
	y := intervaljet.Point(shell.WindowHi.Y).Sub(intervaljet.Point(shell.WindowLo.Y)).Hi
	capArea := proofbound.ProductUpper(proofbound.ProductUpper(x, y), 2)
	heldArea, err := proofbound.PerturbedAreaUpperContext(ctx, shell.Vertices, shell.Triangles, 0)
	if err != nil {
		return nil, err
	}
	// Each retained true patch lies on one of the two operands, apart from
	// the added area of the two base caps. The sum of the two area upper
	// bounds encloses the local area error even if a later Cut splits a patch.
	slack := proofbound.AbsSumUpper(heldArea, exteriorArea(s.base.node), exteriorArea(s.arm.node),
		proof.pipeArea, capArea)
	if proofbound.IsNonFinite(slack) || proofbound.IsNonFinite(meshBound) {
		return nil, exteriorProofRefusal("the assembled shell has no finite proof")
	}
	out, err := facetedrecord.Build(ctx, env, facetedrecord.Payload{
		Verts: shell.Vertices, Tris: shell.Triangles, Src: src, Groups: groups,
		VertexBound: beta, MeshBound: meshBound, VolSymDiff: proof.volume, AreaSlack: slack,
		DPair: facetedrecord.SourceDiameterUpper(shell.Vertices, meshBound), ContactAudited: true, Xform: r3.Identity(),
	})
	if err != nil {
		return nil, err
	}
	// The crossing audit is left to Document.Verify.
	verts, tris := shell.Vertices, shell.Triangles
	out.HeldChecks = append(out.HeldChecks, topo.NewHeldCheck(func(ctx context.Context) error {
		const maxFacets, maxScans = 65_536, 256_000_000
		return loftmesh.LoftCrossingAuditBounded(proofbound.NewWorkBudget(ctx), verts, tris, maxFacets, maxScans)
	}))
	return out, nil
}

func (s exteriorSources) exteriorGroups(env topo.Env) []facetedrecord.Group {
	groups := make([]facetedrecord.Group, 0, len(s.base.faces)+len(s.arm.faces)+1)
	for _, op := range [2]exteriorOperand{s.base, s.arm} {
		for i, f := range op.faces {
			g, _ := facetedrecord.SourceTag(f, false)
			g.Origins = slices.Clone(f.Origins)
			g.Source = facetedrecord.FaceSource(op.node.Origin.Producer, op.side, i, f)
			groups = append(groups, g)
		}
	}
	groups = append(groups, facetedrecord.Group{
		Origins: []provenance.Ref{{Producer: env.Ref, Role: "fillet(0)"}},
		Source:  facetedrecord.BlendSource(env.Ref, 0),
	})
	return groups
}

func (s exteriorSources) exteriorVertexBounds(ctx context.Context, shell saddlecanal.ExteriorShell,
	p exteriorMeshProof,
) ([]int, []float64, float64, error) {
	beta := make([]float64, len(shell.Vertices))
	src := make([]int, len(shell.Triangles))
	worst := 0.0
	spec := p.spec
	blend := len(s.base.faces) + len(s.arm.faces)
	for i, t := range shell.Triangles {
		if err := ctx.Err(); err != nil {
			return nil, nil, 0, err
		}
		label := shell.Labels[i]
		src[i] = label
		bound, anchor := 0.0, t[0]
		switch {
		case label < 0:
			src[i], bound = blend, p.pipe
			for _, id := range t {
				if shell.Vertices[id].Y < shell.Vertices[anchor].Y {
					anchor = id
				}
				b := bound
				if shell.Vertices[id].Y == spec.Caps.Front {
					b = p.section
				}
				beta[id] = max(beta[id], b)
			}
			if shell.Vertices[anchor].Y == spec.Caps.Front {
				return nil, nil, 0, exteriorProofRefusal("a pipe facet lies in the arm cap plane")
			}
		case label == spec.BaseCap[0] || label == spec.BaseCap[1]:
			level := spec.Caps.Bottom
			if label == spec.BaseCap[1] {
				level = spec.Caps.Top
			}
			for _, id := range t {
				if shell.Vertices[id].Z != level {
					return nil, nil, 0, exteriorProofRefusal("a base cap facet left its source plane")
				}
				if shell.Vertices[id].Y > shell.Vertices[anchor].Y {
					anchor = id
				}
			}
			bound = p.base.Bound
			// Outside the replacement rectangle, the old and new XY cap
			// domains agree. Beyond its displacement the original cap proof
			// applies, so only a corner toward the window needs the new bound.
			back := intervaljet.Point(shell.WindowLo.Y).Sub(intervaljet.Point(p.baseCap)).Lo
			if shell.Vertices[anchor].Y >= back {
				bound = max(bound, p.baseCap)
			}
			for _, id := range t {
				b := p.base.Bound
				if shell.Vertices[id].Y >= back {
					b = bound
				}
				beta[id] = max(beta[id], b)
			}
		case label == spec.ArmCap[0] || label == spec.ArmCap[1]:
			level := spec.Caps.Front
			bound = p.section
			if label == spec.ArmCap[1] {
				level, bound = spec.Back, p.armWall
			}
			for _, id := range t {
				if shell.Vertices[id].Y != level {
					return nil, nil, 0, exteriorProofRefusal("an arm cap facet left its source plane")
				}
			}
		case shell.LocalWall[i]:
			bound = p.baseWall
		case label < len(s.base.faces):
			var ok bool
			bound, ok = p.base.FaceBound[s.base.faces[label]]
			if !ok {
				return nil, nil, 0, exteriorProofRefusal("an unchanged wall has no tessellation bound")
			}
		default:
			bound = p.armWall
		}
		if label >= 0 && label != spec.BaseCap[0] && label != spec.BaseCap[1] {
			for _, id := range t {
				beta[id] = max(beta[id], bound)
			}
		}
		worst = max(worst, bound)
	}
	return src, beta, worst, nil
}

func exteriorArea(b *topo.Body) float64 {
	return proofbound.AbsSumUpper(b.Area.Value.Base(), b.Area.Bound.Base())
}
