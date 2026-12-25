package threadpart

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/screwshell"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// coilRoles names the coil's face for each wall of a shell, by screwshell's numbers, with none for the land. The coil
// numbers its sides counterclockwise in the profile plane, whichever way the plan lists its corners.
func coilRoles(profile [4][2]float64, external bool) [5]string {
	side := [3]int{0, 1, 2}
	if external {
		side = [3]int{3, 0, 1}
	}
	turned := 0.0
	for i, p := range profile {
		q := profile[(i+1)%4]
		turned += p[0]*q[1] - q[0]*p[1]
	}
	var out [5]string
	for w, k := range side {
		if turned < 0 {
			k = (4 - k) % 4
		}
		out[w] = fmt.Sprintf("side(0,%d)", k)
	}
	out[screwshell.GrooveEnd] = provenance.RoleCapEnd
	return out
}

// groups lists the faces of the threaded part: the part's own first, then the groove's. src names each facet's.
func (s *site) groups(ctx context.Context, m *mesh, sh *screwshell.Shell) (groups []facetedrecord.Group, wall [5]int, src []int, err error) {
	faces := topobuild.Faces(s.req.Part)
	if groups, err = booleaneval.TargetGroups(ctx, s.req.Part, faces); err != nil {
		return nil, wall, nil, err
	}
	byRole := make(map[string]int, len(faces))
	for i, f := range faces {
		if len(f.Origins) == 0 {
			return nil, wall, nil, declined("a face of the part has no origin")
		}
		byRole[f.Origins[0].Role] = i
		if f == s.req.Face {
			wall[screwshell.Land] = i
		}
	}
	for w, role := range coilRoles(s.req.Plan.Profile, s.req.External) {
		if role == "" || w == screwshell.GrooveEnd && !s.req.Stopped {
			continue
		}
		wall[w] = len(groups)
		origins := []provenance.Ref{{Producer: s.req.Tool, Role: role}}
		if w != screwshell.GrooveEnd {
			groups = append(groups, facetedrecord.Group{Origins: origins})
			continue
		}
		// The groove's flat end is a plane, as the coil's own end is.
		f := &topo.Face{Origins: origins, HasAxialDelta: true, Body: s.req.Part}
		for i, t := range sh.Tris {
			if sh.Wall[i] != w {
				continue
			}
			if f.Surface == nil {
				if f.Surface, err = topobuild.PlaneFromTriangle(m.verts, t); err != nil {
					return nil, wall, nil, err
				}
			}
			f.AxialDelta = max(f.AxialDelta, m.beta[t[0]], m.beta[t[1]], m.beta[t[2]])
		}
		if f.Surface == nil {
			return nil, wall, nil, declined("the groove has no flat end")
		}
		end, err := booleaneval.TargetGroups(ctx, s.req.Part, []*topo.Face{f})
		if err != nil {
			return nil, wall, nil, err
		}
		groups = append(groups, end...)
	}
	src = make([]int, len(m.tris))
	for i, role := range m.role {
		if i < m.walls {
			src[i] = wall[sh.Wall[i]]
			continue
		}
		g, ok := byRole[role]
		if !ok {
			return nil, wall, nil, declined("a face of the plate is none of the part's")
		}
		src[i] = g
	}
	return groups, wall, src, nil
}

// body records the mesh with its bounds, and also returns the mesh's own bound. Every sum here rounds up. reach is the
// floor under the cut's surface bound: exports read this mesh and no other, so it must admit every tolerance the cut
// would (§4, rule 8).
func (s *site) body(ctx context.Context, hooks Hooks, m *mesh, sh *screwshell.Shell, p *plate, diameter, reach float64) (*topo.Body, float64, error) {
	bound := facetproof.FacetBoundMax(m.tris, m.beta)
	if !(bound <= reach*(1-1e-6)) {
		return nil, 0, declined("the cut's mesh may be finer")
	}
	groups, wall, src, err := s.groups(ctx, m, sh)
	if err != nil {
		return nil, 0, err
	}
	// The placement stretches every area by at most the map's defect. The shell's corners also move by Round.
	placed := proofbound.ProductUpper(proofbound.AbsSumUpper(1e-12, 4*s.stretch), proofbound.PerturbedAreaUpper(m.verts, m.tris, 0))
	area := proofbound.AbsSumUpper(append(sh.WallArea[:], sh.CapArea[0], sh.CapArea[1], p.mesh.AreaSlack, placed)...)
	volume := proofbound.AbsSumUpper(sh.Vol, p.mesh.VolSymDiff,
		proofbound.SweptVolumeAllow(sh.Round, proofbound.PerturbedAreaUpper(m.verts, m.tris, sh.Round)))
	if proofbound.IsNonFinite(area) || proofbound.IsNonFinite(volume) {
		return nil, 0, declined("the threaded part has no finite bound")
	}
	fp := facetedrecord.Payload{Verts: m.verts, VertexBound: m.beta, Tris: m.tris, Src: src, Groups: groups, MeshBound: bound,
		VolSymDiff: volume, AreaSlack: area, DPair: diameter, Xform: r3.Identity(), BooleanSimilaritySource: true,
		HeldChecks: []*topo.HeldCheck{heldCheck(m)}}
	audit, err := facetproof.AuditFacetedMesh(ctx, m.verts, m.tris)
	if err != nil {
		return nil, 0, err
	}
	v, vb, exact, err := booleaneval.VolumeReading(ctx, audit, volume)
	if err != nil {
		return nil, 0, err
	}
	out, err := facetedrecord.BuildWithProof(ctx, hooks.Env(s.req.Tool+1), fp, audit, measurement.CubicMillimeters(v, vb), exact)
	if err != nil {
		return nil, 0, err
	}
	s.faceAreas(out, wall, sh, area, p.mesh.AreaSlack, placed)
	return out, bound, nil
}

// heldCheck compares every facet with every other. The build leaves it to Verify.
func heldCheck(m *mesh) *topo.HeldCheck {
	return topo.NewHeldCheck(func(ctx context.Context) error {
		h := meshbool.HeldRounding{Verts: slices.Clone(m.verts), Tris: m.tris, Exact: make([]proof.Xpt, len(m.verts)),
			Moved: make([]bool, len(m.verts)), Movable: make([]bool, len(m.verts))}
		for i, v := range m.verts {
			h.Exact[i], h.Moved[i] = proof.XptOf(v), i < m.shell // the plate's own pairs are a plain prism's
		}
		return meshbool.CheckHeldRounding(ctx, h, m.beta, meshbool.DroppedFacets{})
	})
}

// faceAreas charges each face for its own allowance in place of the whole body's, area. The threaded wall's faces carry
// their walls' shares, an end face its rim's and the plate's, and any other face the plate's.
func (s *site) faceAreas(out *topo.Body, wall [5]int, sh *screwshell.Shell, area, plate, placed float64) {
	near, far := s.ends()
	own := map[string]float64{}
	key := func(origins []provenance.Ref) string { return fmt.Sprint(origins) }
	for i, f := range topobuild.Faces(s.req.Part) {
		if i != wall[screwshell.Land] {
			own[key(f.Origins)] = plate
		}
		switch f.Origins[0].Role {
		case near:
			own[key(f.Origins)] = proofbound.AbsSumUpper(plate, sh.CapArea[0])
		case far:
			own[key(f.Origins)] = proofbound.AbsSumUpper(plate, sh.CapArea[1])
		}
	}
	own[key(s.req.Face.Origins)] = sh.WallArea[screwshell.Land]
	for w, role := range coilRoles(s.req.Plan.Profile, s.req.External) {
		if role != "" {
			own[key([]provenance.Ref{{Producer: s.req.Tool, Role: role}})] = sh.WallArea[w]
		}
	}
	for _, f := range topobuild.Faces(out) {
		if x, ok := own[key(f.Origins)]; ok {
			f.AreaBound = proofbound.AbsSumUpper(up(f.AreaBound, area), x, placed)
		}
	}
}
