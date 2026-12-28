package threadpart

import (
	"context"
	"fmt"
	"math"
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
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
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

// named is the origins that f, face i of the part, has in the threaded part.
func (r Request) named(i int, f *topo.Face) []provenance.Ref {
	if r.Names != nil {
		return r.Names[i]
	}
	return f.Origins
}

// groups lists the faces of the threaded part: the part's own first, then each groove's. src names each facet's, and
// lands the part's faces that are threaded.
func (m *mesh) groups(ctx context.Context, work *proofbound.WorkBudget, req Request, walls []*threaded) (groups []facetedrecord.Group, lands map[int]*threaded, src []int, err error) {
	faces, err := topobuild.FacesWithin(work, req.Part)
	if err != nil {
		return nil, nil, nil, err
	}
	// Two indexes and the groups, with those of the grooves. A group's tag reads every edge of its face.
	if err := take(work, 3*len(faces)+5*len(walls)); err != nil {
		return nil, nil, nil, err
	}
	for _, f := range faces {
		if err := work.SpendWork(1 + topobuild.UsesOf(f)); err != nil {
			return nil, nil, nil, err
		}
	}
	if groups, err = booleaneval.TargetGroups(ctx, req.Part, faces); err != nil {
		return nil, nil, nil, err
	}
	byRole, at := make(map[string]int, len(faces)), make(map[*topo.Face]int, len(faces))
	for i, f := range faces {
		if len(f.Origins) == 0 {
			return nil, nil, nil, declined("a face of the part has no origin")
		}
		byRole[f.Origins[0].Role], at[f] = i, i
		groups[i].Origins = req.named(i, f)
	}
	lands = map[int]*threaded{}
	if err := take(work, len(m.tris)); err != nil {
		return nil, nil, nil, err
	}
	src = make([]int, len(m.tris))
	for k, w := range walls {
		var wall [5]int
		land, ok := at[w.req.Face]
		if !ok {
			return nil, nil, nil, declined("the threaded wall is none of the part's faces")
		}
		wall[screwshell.Land] = land
		lands[wall[screwshell.Land]] = w
		for x, role := range coilRoles(w.req.Plan.Profile, w.req.External) {
			if role == "" || x == screwshell.GrooveEnd && !w.req.Stopped {
				continue
			}
			wall[x] = len(groups)
			origins := []provenance.Ref{{Producer: w.req.Tool, Role: role}}
			if x != screwshell.GrooveEnd {
				groups = append(groups, facetedrecord.Group{Origins: origins})
				continue
			}
			f, err := w.end(work, req.Part)
			if err != nil {
				return nil, nil, nil, err
			}
			f.Origins = origins
			end, err := booleaneval.TargetGroups(ctx, req.Part, []*topo.Face{f})
			if err != nil {
				return nil, nil, nil, err
			}
			groups = append(groups, end...)
		}
		if err := work.SpendWork(uint64(len(w.shell.Wall))); err != nil {
			return nil, nil, nil, err
		}
		for i, x := range w.shell.Wall {
			src[m.facet[k]+i] = wall[x]
		}
	}
	for _, x := range m.own {
		w := walls[x.wall]
		of, f := req.Part, (*topo.Face)(nil)
		var name []provenance.Ref
		switch h := w.req.Head; {
		case x.round:
			of, f, name = h.Part, h.Face, h.Wall
		case h != nil:
			f, err = w.floor(m, req.Part, 0, m.tris[x.first:x.end])
			name = h.Floor
		default:
			f, err = w.floor(m, req.Part, w.req.Length, m.tris[x.first:x.end])
			name = w.req.Blind
		}
		if err != nil {
			return nil, nil, nil, err
		}
		group, err := booleaneval.TargetGroups(ctx, of, []*topo.Face{f})
		if err != nil {
			return nil, nil, nil, err
		}
		group[0].Origins = name
		for i := x.first; i < x.end; i++ {
			src[i] = len(groups)
		}
		groups = append(groups, group...)
	}
	for i := m.facets; i < len(m.tris); i++ {
		if m.role[i] == ownRole {
			continue
		}
		g, ok := byRole[m.role[i]]
		if !ok {
			return nil, nil, nil, declined("a face of the plate is none of the part's")
		}
		src[i] = g
	}
	return groups, lands, src, nil
}

// end is the flat end of a stopped groove, on the plane through the axis at the angle the plan states. Its tag comes from
// that angle, because the held corners turn a plane through them by far more than its own rounding.
func (s *threaded) end(work *proofbound.WorkBudget, part *topo.Body) (*topo.Face, error) {
	sh := s.shell
	if err := work.SpendWork(uint64(2 * len(sh.Wall))); err != nil { // the search for the first facet, and the last loop
		return nil, err
	}
	first := slices.Index(sh.Wall, screwshell.GrooveEnd)
	if first < 0 {
		return nil, declined("the groove has no flat end")
	}
	turns := s.req.Plan.Turns - math.Floor(s.req.Plan.Turns)
	sin, cos := math.Sincos(2 * math.Pi * turns)
	along := s.turn.Scale(cos).Sub(s.req.Frame.U().Scale(sin)) // the way the groove runs there
	t := sh.Tris[first]
	out := along
	if sh.Verts[t[1]].Sub(sh.Verts[t[0]]).Cross(sh.Verts[t[2]].Sub(sh.Verts[t[0]])).Dot(along) < 0 {
		out = along.Scale(-1)
	}
	o := s.req.Frame.Origin()
	frame, err := r3.NewFrame(o, s.axis, out.Cross(s.axis))
	if err != nil {
		return nil, declined("the groove's flat end has no plane")
	}
	n := frame.N()
	held := n.Scale(math.Copysign(1, n.Dot(along)))
	tilt, st := surfacenormal.TurnedAllow(s.axis, s.req.Frame.U(), turns, s.req.Left, held)
	if st != surfacenormal.Proven {
		return nil, declined("the groove's flat end has no plane")
	}
	// The part's own axis and angle zero may stand off the selected face's.
	tilt = proofbound.AbsSumUpper(tilt, 4*s.stretch, 0x1p-48)
	// Each point of the flat end lies within its facet's bound of the facet.
	off := 0.0
	for i, t := range sh.Tris {
		if sh.Wall[i] != screwshell.GrooveEnd {
			continue
		}
		for _, v := range t {
			p := sh.Verts[v]
			off = max(off, proofbound.AbsSumUpper(sh.Beta[v], p.Sub(o).Dot(n), 0x1p-49*(taxi(p)+taxi(o))))
		}
	}
	return &topo.Face{Surface: surfacegeom.Plane{Frame: frame}, RetainedTag: true, HasAxialDelta: true, AxialDelta: off,
		NormalRecord: topo.RefNormalRecord(endTilt(tilt)), Body: part}, nil
}

// floor is a floor in the hole of a wall of part, held as tris: a blind one's or a recess's. Its tag is the plane square to
// the wall's axis at the height z, read from the wall's frame and not from the held corners. It states how far the tag's
// normal may be from the true one, and how far the true floor may lie from the tag.
func (s *threaded) floor(m *mesh, part *topo.Body, z float64, tris [][3]int) (*topo.Face, error) {
	o, u := s.req.Frame.Origin().Add(s.axis.Scale(z)), s.req.Frame.U()
	frame, err := r3.NewFrame(o, u, u.Cross(s.axis)) // its normal runs back to the mouth
	if err != nil {
		return nil, declined("the floor has no plane")
	}
	n := frame.N()
	level := s.part.Xform.ApplyDir(s.part.Frame.N())
	if !s.down {
		level = level.Scale(-1)
	}
	tilt, st := surfacenormal.PlaneAllow(frame, n)
	if st != surfacenormal.Proven {
		tilt = 2
	}
	// The true floor is a level of the part, whose own normal may stand off the tag's.
	tilt = min(2, proofbound.AbsSumUpper(tilt, taxi(n.Sub(level)), 4*s.stretch, 0x1p-48))
	off := 0.0
	for _, t := range tris {
		for _, v := range t {
			p := m.verts[v]
			off = max(off, proofbound.AbsSumUpper(m.beta[v], p.Sub(o).Dot(n), 0x1p-49*(taxi(p)+taxi(o))))
		}
	}
	return &topo.Face{Surface: surfacegeom.Plane{Frame: frame}, RetainedTag: true, HasAxialDelta: true, AxialDelta: off,
		NormalRecord: topo.RefNormalRecord(endTilt(tilt)), Body: part}, nil
}

// endTilt is the topo.NormalRecord of a groove's flat end: how far its plane's normal may be from the true one.
type endTilt float64

// Charge is the tilt.
func (t endTilt) Charge() topo.NormalCharge { return topo.NormalCharge{Turn: float64(t)} }

// body records the mesh with its bounds, and also returns the mesh's own bound. Every sum here rounds up. reach is the
// floor under the cut's surface bound: exports read this mesh and no other, so it must admit every tolerance the cut
// would (§4, rule 8).
func (m *mesh) body(ctx context.Context, work *proofbound.WorkBudget, hooks Hooks, req Request, walls []*threaded, p *plate, diameter, reach float64) (*topo.Body, float64, error) {
	// The passes below that keep no count on work: the bound, the audit with its lists, the volume,
	// the body's record, and the caller's reading of the mesh from it.
	if err := take(work, 32*len(m.tris)); err != nil {
		return nil, 0, err
	}
	bound := facetproof.FacetBoundMax(m.tris, m.beta)
	if !(bound <= reach*(1-1e-6)) {
		return nil, 0, declined("the cut's mesh may be finer")
	}
	groups, lands, src, err := m.groups(ctx, work, req, walls)
	if err != nil {
		return nil, 0, err
	}
	// The placement stretches every area by at most the map's defect. The shells' corners also move by their Round.
	held, err := proofbound.PerturbedAreaUpperWithBudget(work, m.verts, m.tris, 0)
	if err != nil {
		return nil, 0, err
	}
	placed := proofbound.ProductUpper(proofbound.AbsSumUpper(1e-12, 4*p.stretch), held)
	round := 0.0
	area, volume := proofbound.AbsSumUpper(p.mesh.AreaSlack, placed), p.mesh.VolSymDiff
	for _, w := range walls {
		if err := work.Step(); err != nil {
			return nil, 0, err
		}
		round = max(round, w.shell.Round)
		area = proofbound.AbsSumUpper(append(w.shell.WallArea[:], w.shell.CapArea[0], w.shell.CapArea[1], w.band.Wall, w.band.Cap, w.band.Cap, area)...)
		volume = proofbound.AbsSumUpper(volume, w.shell.Vol, w.band.Vol)
	}
	moved, err := proofbound.PerturbedAreaUpperWithBudget(work, m.verts, m.tris, round)
	if err != nil {
		return nil, 0, err
	}
	volume = proofbound.AbsSumUpper(volume, proofbound.SweptVolumeAllow(round, moved))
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
	out, err := facetedrecord.BuildWithProof(ctx, hooks.Env(req.Result), fp, audit, measurement.CubicMillimeters(v, vb), exact)
	if err != nil {
		return nil, 0, err
	}
	if err := faceAreas(work, out, req, walls, lands, area, p.mesh.AreaSlack, placed); err != nil {
		return nil, 0, err
	}
	return out, bound, nil
}

// heldCheck compares every facet with every other. The build leaves it to Verify.
func heldCheck(m *mesh) *topo.HeldCheck {
	return topo.NewHeldCheck(func(ctx context.Context) error {
		if err := ctx.Err(); err != nil {
			return err
		}
		poll := proofbound.NewWorkBudget(ctx)
		h := meshbool.HeldRounding{Verts: slices.Clone(m.verts), Tris: m.tris, Exact: make([]proof.Xpt, len(m.verts)),
			Moved: make([]bool, len(m.verts)), Movable: make([]bool, len(m.verts))}
		for i, v := range m.verts {
			if err := poll.Step(); err != nil {
				return err
			}
			h.Exact[i], h.Moved[i] = proof.XptOf(v), i < m.shells // the plate's own pairs are a plain prism's
		}
		return meshbool.CheckHeldRounding(ctx, h, m.beta, meshbool.DroppedFacets{})
	})
}

// faceShares are the area allowances of the threaded part's faces, by their origins.
type faceShares map[provenance.Ref][]faceShare

type faceShare struct {
	origins []provenance.Ref
	bound   float64
}

// find is the share of the face with origins, or nil. The search is charged for every origin it may compare.
func (fs faceShares) find(work *proofbound.WorkBudget, origins []provenance.Ref) (*faceShare, error) {
	if len(origins) == 0 {
		return nil, nil //nolint:nilnil // no share
	}
	same := fs[origins[0]]
	if err := work.SpendWork(uint64((1 + len(same)) * (1 + len(origins)))); err != nil {
		return nil, err
	}
	for i := range same {
		if topobuild.SameOrigins(same[i].origins, origins) {
			return &same[i], nil
		}
	}
	return nil, nil //nolint:nilnil // no share
}

// set states the share of the face with origins, which are not empty, in place of an earlier one.
func (fs faceShares) set(work *proofbound.WorkBudget, origins []provenance.Ref, bound float64) error {
	x, err := fs.find(work, origins)
	if x != nil {
		x.bound = bound
		return nil
	}
	if err == nil {
		err = work.Reserve(1)
	}
	if err != nil {
		return err
	}
	fs[origins[0]] = append(fs[origins[0]], faceShare{origins: origins, bound: bound})
	return nil
}

// faceAreas charges each face for its own allowance in place of the whole body's, area. A threaded wall's faces carry
// their walls' shares, an end face its rims' and the plate's, and any other face the plate's.
func faceAreas(work *proofbound.WorkBudget, out *topo.Body, req Request, walls []*threaded, lands map[int]*threaded, area, plate, placed float64) error {
	ends := map[string]float64{provenance.RoleCapStart: plate, provenance.RoleCapEnd: plate}
	own := faceShares{}
	for _, w := range walls {
		near, far := w.wallEnds()
		if _, ok := ends[far]; !ok { // a shoulder's face
			ends[far] = plate
		}
		if h := w.req.Head; h != nil { // the near rim bounds the recess's floor, and its ring that floor and the near end
			if err := own.set(work, h.Floor, proofbound.AbsSumUpper(w.shell.CapArea[0], w.band.Cap)); err != nil {
				return err
			}
			if err := own.set(work, h.Wall, w.band.Wall); err != nil {
				return err
			}
			ends[near] = proofbound.AbsSumUpper(ends[near], w.band.Cap)
		} else {
			ends[near] = proofbound.AbsSumUpper(ends[near], w.shell.CapArea[0])
		}
		if w.req.Blind != nil { // the far rim bounds the floor, and the far end has no rim
			if err := own.set(work, w.req.Blind, w.shell.CapArea[1]); err != nil {
				return err
			}
		} else {
			ends[far] = proofbound.AbsSumUpper(ends[far], w.shell.CapArea[1])
		}
		for x, role := range coilRoles(w.req.Plan.Profile, w.req.External) {
			if role != "" {
				if err := own.set(work, []provenance.Ref{{Producer: w.req.Tool, Role: role}}, w.shell.WallArea[x]); err != nil {
					return err
				}
			}
		}
	}
	faces, err := topobuild.FacesWithin(work, req.Part)
	if err != nil {
		return err
	}
	for i, f := range faces {
		bound, end := ends[f.Origins[0].Role]
		if w := lands[i]; w != nil {
			bound = w.shell.WallArea[screwshell.Land]
		} else if !end {
			bound = plate
		}
		if err := own.set(work, req.named(i, f), bound); err != nil {
			return err
		}
	}
	if faces, err = topobuild.FacesWithin(work, out); err != nil {
		return err
	}
	for _, f := range faces {
		x, err := own.find(work, f.Origins)
		if err != nil {
			return err
		}
		if x != nil {
			f.AreaBound = proofbound.AbsSumUpper(up(f.AreaBound, area), x.bound, placed)
		}
	}
	return nil
}
