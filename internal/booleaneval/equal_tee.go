package booleaneval

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolshift"
	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/equalbars"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// teeApplies reports whether a tee may be read from the operands of this call.
func teeApplies(ctx context.Context, a, b *topo.Body, meshes OperandMesher) bool {
	if !leavesGates(ctx, nil, nil) || boolshift.EarlierMoveOf(ctx).Distance > 0 || a.Unproven() || b.Unproven() {
		return false
	}
	_, circular := meshes.(*circleWallMesher)
	return !circular && !movesOperand(meshes)
}

// noteTee keeps the record of a tee on the result of a union that made or extended one, and changes nothing else of the
// result. A later cut meshes from it (agent-docs/equal-bars-design.md §6).
func noteTee(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher, ev *Evaluation) error {
	// A union that moved an operand to decide a touch still denotes the unmoved solid, which its bounds cover.
	if op != meshbool.OpUnion || !teeApplies(ctx, a, b, meshes) {
		return nil
	}
	for _, tee := range teeCandidates(op, a, b) {
		if !tee.record.Admits() {
			continue
		}
		refs, buried, ok := teeRefs([2]*topo.Body{a, b}, tee)
		if ok {
			tee.record.Faces, tee.record.Buried = refs, buried
			tee.record.Bind(ev.Payload.Verts, len(ev.Payload.Tris))
			ev.Payload.Tee = tee.record
		}
		break
	}
	return ctx.Err()
}

// equalTee evaluates a cut that bores a tee of one radius from a mesh of its own. It reports false for every other pair,
// which takes the ordinary steps.
func equalTee(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher) (Evaluation, bool, error) {
	if op != meshbool.OpCut || !teeApplies(ctx, a, b, meshes) {
		return Evaluation{}, false, nil
	}
	for _, tee := range teeCandidates(op, a, b) {
		if !tee.record.Admits() {
			continue
		}
		refs, buried, ok := teeRefs([2]*topo.Body{a, b}, tee)
		if !ok {
			continue
		}
		mesh, ok := equalbars.NewTee(ctx, tee.record)
		if !ok {
			return Evaluation{}, false, ctx.Err()
		}
		tee.record.Faces, tee.record.Buried = refs, buried
		return publishTee(ctx, [2]*topo.Body{a, b}, tee, mesh)
	}
	return Evaluation{}, false, ctx.Err()
}

// teeCandidate is a record the pair may make, with the face of the tee that each face of each operand becomes.
type teeCandidate struct {
	record *equalbars.Tee
	roles  [2]func(*topo.Face) (equalbars.TeeFace, bool)
}

// teeOf is the record a body still carries.
func teeOf(b *topo.Body) (*equalbars.Tee, bool) {
	p, ok := b.Payload.(facetedrecord.Payload)
	if !ok || p.Xform != r3.Identity() || !p.Tee.Describes(p.Verts, len(p.Tris)) {
		return nil, false
	}
	return p.Tee, true
}

// barPrism is the record of a plain round bar that no placement has moved.
func barPrism(b *topo.Body) (prismrecord.Payload, bool) {
	p, ok := b.Payload.(prismrecord.Payload)
	if !ok || p.Xform != r3.Identity() || len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 {
		return prismrecord.Payload{}, false
	}
	return p, true
}

// heldRoles reads the faces of the tee t by the origin each carried when it was built.
func heldRoles(t *equalbars.Tee) func(*topo.Face) (equalbars.TeeFace, bool) {
	byRef := make(map[provenance.Ref]equalbars.TeeFace, len(t.Faces))
	for face, ref := range t.Faces {
		byRef[ref] = face
	}
	return func(f *topo.Face) (equalbars.TeeFace, bool) {
		if len(f.Origins) == 0 {
			return equalbars.TeeFace{}, false
		}
		face, ok := byRef[f.Origins[0]]
		return face, ok
	}
}

// barRoles names the faces of the bar p as the faces of a tee: wall for its wall, and low and high for its ends. An end
// whose kind is absent lies inside the body and holds no facet.
func barRoles(p prismrecord.Payload, wall, low, high equalbars.TeeFace, keepLow, keepHigh bool) func(*topo.Face) (equalbars.TeeFace, bool) {
	return func(f *topo.Face) (equalbars.TeeFace, bool) {
		switch partOf(p, f) {
		case equalbars.Wall:
			return wall, true
		case equalbars.Low:
			return low, keepLow
		}
		return high, keepHigh
	}
}

// branchRoles names the faces of p, the branch at index of a tee on trunk.
func branchRoles(trunk, p prismrecord.Payload, index int) (func(*topo.Face) (equalbars.TeeFace, bool), bool) {
	far, ok := equalbars.FarEnd(trunk, p)
	end := equalbars.TeeFace{Kind: equalbars.BranchEnd, Branch: index}
	return barRoles(p, equalbars.TeeFace{Kind: equalbars.BranchWall, Branch: index}, end, end,
		far == equalbars.Low, far == equalbars.High), ok
}

// teeCandidates lists the records that op on a and b may make.
func teeCandidates(op meshbool.OperationKind, a, b *topo.Body) []teeCandidate {
	var out []teeCandidate
	add := func(record equalbars.Tee, x, y func(*topo.Face) (equalbars.TeeFace, bool), swapped bool) {
		roles := [2]func(*topo.Face) (equalbars.TeeFace, bool){x, y}
		if swapped {
			roles = [2]func(*topo.Face) (equalbars.TeeFace, bool){y, x}
		}
		out = append(out, teeCandidate{record: &record, roles: roles})
	}
	if op == meshbool.OpCut {
		held, ok := teeOf(a)
		tool, ok2 := barPrism(b)
		if !ok || !ok2 {
			return nil
		}
		// A bore's tool leaves only its wall on the body.
		bore := func(face equalbars.TeeFace) func(*topo.Face) (equalbars.TeeFace, bool) {
			return barRoles(tool, face, equalbars.TeeFace{}, equalbars.TeeFace{}, false, false)
		}
		if held.TrunkBore == nil {
			next := equalbars.Tee{Trunk: held.Trunk, TrunkBore: &tool, Branches: held.Branches, Faces: held.Faces}
			add(next, heldRoles(held), bore(equalbars.TeeFace{Kind: equalbars.TrunkBoreWall}), false)
			return out
		}
		for i, branch := range held.Branches {
			if branch.Bore != nil {
				continue
			}
			next := equalbars.Tee{Trunk: held.Trunk, TrunkBore: held.TrunkBore, Branches: slices.Clone(held.Branches), Faces: held.Faces}
			next.Branches[i].Bore = &tool
			add(next, heldRoles(held), bore(equalbars.TeeFace{Kind: equalbars.BranchBoreWall, Branch: i}), false)
		}
		return out
	}
	for _, swapped := range []bool{false, true} {
		x, y := a, b
		if swapped {
			x, y = b, a
		}
		branch, ok := barPrism(y)
		if !ok {
			continue
		}
		if held, ok := teeOf(x); ok {
			if held.TrunkBore != nil {
				continue
			}
			roles, ok := branchRoles(held.Trunk, branch, len(held.Branches))
			if !ok {
				continue
			}
			next := equalbars.Tee{Trunk: held.Trunk, Branches: append(slices.Clone(held.Branches), equalbars.TeeBranch{Bar: branch}),
				Faces: held.Faces}
			add(next, heldRoles(held), roles, swapped)
			continue
		}
		trunk, ok := barPrism(x)
		if !ok {
			continue
		}
		roles, ok := branchRoles(trunk, branch, 0)
		if !ok {
			continue
		}
		next := equalbars.Tee{Trunk: trunk, Branches: []equalbars.TeeBranch{{Bar: branch}}}
		add(next, barRoles(trunk, equalbars.TeeFace{Kind: equalbars.TrunkWall}, equalbars.TeeFace{Kind: equalbars.TrunkLow},
			equalbars.TeeFace{Kind: equalbars.TrunkHigh}, true, true), roles, swapped)
	}
	return out
}

// teeRefs names each face of the tee by the origin of the operand face it comes from, and lists the origins of the start
// caps, which the tee buries. It reports false unless every face of an earlier tee is one or the other, and no two
// faces of different origin are one face of the tee.
func teeRefs(owners [2]*topo.Body, tee teeCandidate) (map[equalbars.TeeFace]provenance.Ref, []provenance.Ref, bool) {
	refs := map[equalbars.TeeFace]provenance.Ref{}
	var buried []provenance.Ref
	for i, owner := range owners {
		held, isTee := teeOf(owner)
		if isTee {
			buried = append(buried, held.Buried...)
		}
		for _, f := range topobuild.Faces(owner) {
			if len(f.Origins) == 0 {
				return nil, nil, false
			}
			face, ok := tee.roles[i](f)
			switch {
			case ok:
				if held, twice := refs[face]; twice && held != f.Origins[0] {
					return nil, nil, false
				}
				refs[face] = f.Origins[0]
			case isTee:
				if !slices.Contains(held.Buried, f.Origins[0]) {
					return nil, nil, false
				}
			default:
				buried = append(buried, f.Origins[0])
			}
		}
	}
	return refs, buried, true
}

// publishTee builds the payload of a bored tee's mesh with a source group for each face of the operands. The second
// operand is the bore's tool.
func publishTee(ctx context.Context, owners [2]*topo.Body, tee teeCandidate, mesh equalbars.Mesh) (Evaluation, bool, error) {
	_, dPair, err := booloperand.PairChord(ctx, owners[0], owners[1])
	if err != nil {
		return Evaluation{}, false, err
	}
	payload := facetedrecord.Payload{Verts: mesh.Verts, VertexBound: mesh.Bound, Tris: mesh.Tris, Src: make([]int, len(mesh.Tris)),
		MeshBound: facetproof.FacetBoundMax(mesh.Tris, mesh.Bound), DPair: dPair, Xform: r3.Identity(), BooleanSimilaritySource: true,
		VolSymDiff: mesh.Volume, AreaSlack: mesh.Area, HeldChecks: []*topo.HeldCheck{equalBarsCheck(mesh)}}
	group := map[equalbars.TeeFace]int{}
	targets := 0
	for i, owner := range owners {
		walls, err := displacedface.Walls(proofbound.NewWorkBudget(ctx), owner)
		if err != nil {
			return Evaluation{}, false, err
		}
		for k, f := range topobuild.Faces(owner) {
			if face, ok := tee.roles[i](f); ok {
				group[face] = len(payload.Groups)
			}
			payload.Groups = append(payload.Groups, sourceGroup(owner, i, k, f, i == 1, placedDepartures{}, walls, planeRimCarried(owner)))
		}
		if i == 0 {
			targets = len(payload.Groups)
		}
	}
	for t, face := range mesh.Tee {
		g, ok := group[face]
		if !ok {
			return Evaluation{}, false, nil
		}
		payload.Src[t] = g
	}
	audit, err := facetproof.AuditFacetedMesh(ctx, payload.Verts, payload.Tris)
	if err != nil {
		return Evaluation{}, false, err
	}
	volume, bound, exact, err := VolumeReading(ctx, audit, payload.VolSymDiff)
	if err != nil {
		return Evaluation{}, false, err
	}
	tee.record.Direct = true
	tee.record.Bind(payload.Verts, len(payload.Tris))
	payload.Tee = tee.record
	return Evaluation{Payload: payload, Volume: volume, VolumeBound: bound, VolumeRat: exact, Audit: audit, OperandAGroups: targets}, true, nil
}
