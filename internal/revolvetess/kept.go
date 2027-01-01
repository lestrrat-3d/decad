package revolvetess

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/keptmesh"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvecontactmemo"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file gives a moved revolve the mesh its source holds (agent-docs/tessellation-design.md §1.1, internal/keptmesh).

// faceRun names the face of the triangles up to end that no run before it names.
type faceRun struct {
	role string
	end  int
}

// keptRevolve is what one revolve mesh leaves for the same record under another placement. It names faces by role and holds
// no body. Everything but the answers in facets is immutable.
type keptRevolve struct {
	record    revolvePayload
	verify    Level
	counts    revolveplan.Counts
	samples   [][]revolvemesh.RevMeridian
	unplaced  []r3.Vec
	triangles [][3]int
	faces     []faceRun
	walls     map[string]revFaceExtent
	facets    *keptmesh.Room
	// deltaC and deltaR are the two coordinate stages of the source's mesh, volume a lower bound on the volume that mesh
	// encloses, and area its area with every vertex moved by both stages, 0 where the level asked for none.
	deltaC, deltaR, volume, area float64
	cellSlack                    float64
	shares                       []topo.SlackRun // of cellSlack, by facet
	cellVolume                   float64
	chords                       []errorCell
	// direct says that a direct read alone admits the mesh: past the per-mesh facet ceiling, or by the unordered pair search.
	direct bool
}

// Parts implements compositemesh.Piece.
func (k *keptRevolve) Parts() ([]r3.Vec, *keptmesh.Room) { return k.unplaced, k.facets }

func (p *revolvePlan) hasFreeform() bool {
	return slices.ContainsFunc(p.Freeform, func(loop []*freeform.FreeformChain) bool {
		return slices.ContainsFunc(loop, func(c *freeform.FreeformChain) bool { return c != nil })
	})
}

// checkFacets proves that every facet keeps a positive area at coord and leaves the contact check to the caller's reader
// (topo.SettleMeshChecks). It tries both at room first. The facets at coord decide where room is too much to ask.
func checkFacets(ctx context.Context, p *revolvePlan, verts []r3.Vec, tris [][3]int, samples [][]revolvemesh.RevMeridian,
	coord, room float64) (*keptmesh.Room, error) {
	delta := math.Max(room, coord)
	if p.verify < VerifyBoundary {
		err := revolvemesh.CheckRevolveFacetAreas(proofbound.NewWorkBudget(ctx), verts, tris, delta)
		if err != nil && delta > coord && ctx.Err() == nil {
			delta = coord
			err = revolvemesh.CheckRevolveFacetAreas(proofbound.NewWorkBudget(ctx), verts, tris, delta)
		}
		return &keptmesh.Room{Area: delta}, err
	}
	// PrepareRevolveFacetAudit makes the same positive-area proof.
	// The contact audit can only refuse the mesh, so a modeling operation
	// leaves it to Document.Verify (topo.SettleMeshChecks). Its work ceiling
	// stays here, because that refusal is what chords an operand coarser.
	verts, tris = slices.Clone(verts), slices.Clone(tris)
	pairs := p.work.pairs
	bothRefused, unordered := false, false
	// A direct read does not count the pairs of a mesh the section alone proves apart. It takes the room
	// displacement where the proof holds there, and else coord.
	proven := false
	if topo.DirectRead(ctx) {
		g, err := p.turnGaps(ctx, samples)
		if err != nil {
			return nil, err
		}
		if proven = g.apart(samples, p.Angular, delta); !proven && p.rp.Full && delta > coord && g.apart(samples, p.Angular, coord) {
			proven, delta = true, coord
		}
		if proven && p.verify >= VerifyBoundary {
			p.uncounted = true
			topo.MarkDirectAdmission(ctx)
		}
	}
	prepare := func() (revolvemesh.RevolveFacetAudit, error) {
		facets, err := revolvemesh.PrepareRevolveFacetAudit(proofbound.NewWorkBudget(ctx), verts, tris, delta)
		if unordered {
			facets = facets.Unordered()
		}
		if err == nil && !proven {
			if delta > coord && !unordered {
				bothRefused, err = pairs.CheckRoom(ctx, facets, coord)
			} else {
				err = pairs.Check(ctx, facets)
			}
		}
		return facets, err
	}
	facets, err := prepare()
	// Where the work ceiling refuses at room and, by the same count, at coord, coord is not asked again.
	if err != nil && delta > coord && !bothRefused && ctx.Err() == nil {
		delta, pairs = coord, p.work.pairs
		facets, err = prepare()
	}
	// A direct read of a partial turn that the searches above refuse at the work ceiling asks the unordered one, which
	// charges less. Meshes they admit never reach it, and it admits the mesh for direct reads alone.
	if !p.rp.Full && topo.DirectRead(ctx) && revolvemesh.IsPairWorkLimit(err) && ctx.Err() == nil {
		unordered = true
		delta, pairs = math.Max(room, coord), p.work.pairs
		facets, err = prepare()
		if revolvemesh.IsPairWorkLimit(err) && delta > coord && ctx.Err() == nil {
			delta, pairs = coord, p.work.pairs
			facets, err = prepare()
		}
		if err == nil {
			p.direct = true
			topo.MarkDirectAdmission(ctx)
		}
	}
	p.work.pairs = pairs // a refusal's work counts too (revolveWork)
	if err != nil {
		return nil, err
	}
	out := &keptmesh.Room{Area: delta}
	apart, held := facetsApart(ctx, p, samples), delta
	out.HoldApart(coord, func(ctx context.Context, delta float64) error {
		facets := facets
		if delta != held {
			var err error
			if facets, err = revolvemesh.PrepareRevolveFacetAudit(proofbound.NewWorkBudget(ctx), verts, tris, delta); err != nil {
				return err
			}
			if unordered {
				facets = facets.Unordered()
			}
		}
		return apart(ctx, facets, delta)
	})
	return out, topo.SettleMeshChecks(ctx, []*topo.HeldCheck{out.Check})
}

// turnGaps measures the section of p's mesh once. samples are the meridian samples of the attempt at p's counts.
func (p *revolvePlan) turnGaps(ctx context.Context, samples [][]revolvemesh.RevMeridian) (*turnGaps, error) {
	if p.turn != nil {
		return p.turn, nil
	}
	g, err := measureTurn(ctx, p.rp, samples, p.Angular)
	if err != nil {
		return nil, err
	}
	p.turn = &g
	return p.turn, nil
}

// limitReaders states on m, the finished mesh, which readers a cache may hand it to.
func (p *revolvePlan) limitReaders(m *topo.Mesh, coord float64) {
	switch {
	case p.direct:
		m.DirectOnly = true
	case p.uncounted:
		verts, tris := m.Vertices, m.Triangles // neither is written after this call
		m.Admit = func(ctx context.Context) (bool, error) {
			return pairsAdmitted(ctx, revolvemesh.PairWork{}, verts, tris, coord)
		}
	}
}

// pairsAdmitted reports whether the ceiling on the work of the contact audit admits the mesh at coord, its own displacement. A
// fresh mesh that passes there is admitted, whatever the ceiling says to its room. pairs is not charged.
func pairsAdmitted(ctx context.Context, pairs revolvemesh.PairWork, verts []r3.Vec, tris [][3]int, coord float64) (bool, error) {
	err := pairs.Check(ctx, revolvemesh.FacetBoxes(verts, tris, coord))
	return err == nil, ctx.Err()
}

// spanAdmitted is the Room.Admits of a revolve that is a span of a sweep. It reads the displacement a fresh mesh of the span
// has at the placement, not the one of the whole sweep.
func spanAdmitted(unplaced []r3.Vec, tris [][3]int, coordMax, deltaC float64) func(context.Context, r3.Transform, float64) (bool, error) {
	return func(ctx context.Context, to r3.Transform, _ float64) (bool, error) {
		verts := make([]r3.Vec, len(unplaced))
		for i, v := range unplaced {
			verts[i] = to.Apply(v)
		}
		round := keptmesh.Round(proofbound.AbsSumUpper(coordMax, deltaC), proofbound.VecMaxAbs(to.Translation()))
		round = math.Min(round, revolvemesh.PlacedRound(to, unplaced, verts))
		return pairsAdmitted(ctx, revolvemesh.PairWork{}, verts, tris, proofbound.AbsSumUpper(deltaC, round))
	}
}

// facetsApart returns the proof that a mesh of p's record has no contact between facets but at the corners and edges they share.
func facetsApart(ctx context.Context, p *revolvePlan, samples [][]revolvemesh.RevMeridian) func(context.Context, revolvemesh.RevolveFacetAudit, float64) error {
	rp, chord, angular, memo := p.rp, p.chord, p.Angular, revolvecontactmemo.ForDocument(ctx, p.body.Doc)
	gaps := p.turn // nil outside a direct read, and never written after this call
	return func(ctx context.Context, facets revolvemesh.RevolveFacetAudit, delta float64) error {
		if gaps != nil {
			if gaps.apart(samples, angular, delta) {
				return nil
			}
		} else if apart, err := turnApart(ctx, rp, samples, angular, delta); apart || err != nil {
			return err
		}
		if !rp.SurfaceResult {
			// The mesh is closed (tessellation.RequireClosedMesh).
			if apart, err := facets.SurroundsPoint(proofbound.NewWorkBudget(ctx)); apart || err != nil {
				return err
			}
		}
		_, err := facets.AuditWithMemo(ctx, memo, chord, 0)
		return err
	}
}

// facetAreas reads the two sums over a mesh's facets that publishRevolveProof states.
type facetAreas interface {
	// moved bounds how far the total area moves when every vertex moves by up to delta.
	moved(delta float64) float64
	// area bounds the total area with every vertex moved by up to delta.
	area(budget *proofbound.WorkBudget, delta float64) (float64, error)
}

// heldFacets reads both off the mesh.
type heldFacets struct{ m *topo.Mesh }

func (h heldFacets) moved(delta float64) float64 {
	return revolvemesh.CoordinateAreaAllow(h.m.Vertices, h.m.Triangles, delta)
}

func (h heldFacets) area(budget *proofbound.WorkBudget, delta float64) (float64, error) {
	return proofbound.PerturbedAreaUpperWithBudget(budget, h.m.Vertices, h.m.Triangles, delta)
}

// shiftedFacets reads both off the source's area.
type shiftedFacets struct {
	held, shift float64
	edges       keptmesh.Edges
}

func (s shiftedFacets) moved(delta float64) float64 { return s.edges.AreaMoved(delta) }

func (s shiftedFacets) area(_ *proofbound.WorkBudget, delta float64) (float64, error) {
	return proofbound.AbsSumUpper(s.held, s.moved(proofbound.AbsSumUpper(s.shift, delta))), nil
}

// sameSweep reports whether b is a's record under some placement. A placement keeps the profile's own segments.
func sameSweep(a, b *revolvePayload) bool {
	x, y := a.Profile.Outer.Segments, b.Profile.Outer.Segments
	return len(x) == len(y) && len(x) > 0 && &x[0] == &y[0] && a.Frame == b.Frame && a.Ax == b.Ax &&
		a.Phi0 == b.Phi0 && a.Phi1 == b.Phi1 && a.Full == b.Full && a.SurfaceResult == b.SurfaceResult &&
		a.SectionDelta == b.SectionDelta && a.SectionWhole == b.SectionWhole &&
		a.BlendDelta == b.BlendDelta && a.ArcShift == b.ArcShift
}

// place builds the mesh of p's body from the parts k holds. False with a nil error means that the body has to be meshed
// anew: its plan chose other counts or another level, or a proof does not carry over.
func (k *keptRevolve) place(ctx context.Context, p *revolvePlan) (*topo.Mesh, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if k.direct && !topo.DirectRead(ctx) {
		return nil, false, nil
	}
	if !sameSweep(&k.record, &p.rp) || k.verify != p.verify || k.counts.Angular != p.Angular || !slices.EqualFunc(k.counts.Meridian, p.Meridian, slices.Equal[[]int]) {
		return nil, false, nil
	}
	move, ok := keptmesh.MoveOf(k.record.Xform, p.rp.Xform, k.deltaR, proofbound.AbsSumUpper(p.coordMax, k.deltaC))
	deltaR, shift := move.Round, move.Shift
	coord := proofbound.AbsSumUpper(k.deltaC, deltaR)
	need := proofbound.AbsSumUpper(shift, coord)
	if !ok || !(need <= keptmesh.ShiftMax) || k.deltaC > p.deltaCPrior || deltaR > p.deltaRPrior {
		return nil, false, nil
	}
	sheet := p.rp.SurfaceResult
	edges := keptmesh.EdgesOf(k.unplaced, k.triangles)
	if (!sheet || p.rp.Full) && !(k.volume > edges.Swept(shift, move.Size)) {
		return nil, false, nil
	}

	mesh := &topo.Mesh{Kept: k, Vertices: make([]r3.Vec, len(k.unplaced)),
		Triangles: slices.Clone(k.triangles), Source: make([]*topo.Face, 0, len(k.triangles))}
	for i, v := range k.unplaced {
		mesh.Vertices[i] = p.rp.Xform.Apply(v)
	}
	if !proofbound.AllFinite(mesh.Vertices) {
		return nil, false, nil
	}
	deltaR = math.Min(deltaR, revolvemesh.PlacedRound(p.rp.Xform, k.unplaced, mesh.Vertices))
	coord = proofbound.AbsSumUpper(k.deltaC, deltaR)
	mesh.CoordBound = coord
	if p.rp.Reflected() != k.record.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	cells := make(map[*topo.Face]revFaceExtent, len(k.walls))
	for _, run := range k.faces {
		face, err := p.faceOf(run.role)
		if err != nil {
			return nil, false, err
		}
		if extent, ok := k.walls[run.role]; ok {
			cells[face] = extent
		}
		for len(mesh.Source) < run.end {
			mesh.Source = append(mesh.Source, face)
		}
	}
	p.turn, p.uncounted = nil, false // measured at this attempt's counts, which k's samples are at
	if ok, err := k.carryFacets(ctx, p, mesh, coord, need); !ok || err != nil {
		return nil, false, err
	}
	if k.direct {
		p.direct = true
		topo.MarkDirectAdmission(ctx)
	}

	budget := proofbound.NewWorkBudget(ctx)
	area, freeform, err := publishRevolveProof(budget, mesh, cells, p, k.deltaC, deltaR, k.cellSlack, k.shares, k.cellVolume,
		shiftedFacets{held: k.area, edges: edges, shift: shift})
	if err != nil {
		if ctx.Err() != nil {
			return nil, false, ctx.Err()
		}
		return nil, false, nil
	}
	if mesh.SymDiffOK {
		// A closure that reads the plan must not keep the body's faces.
		plan, verts := *p, mesh.Vertices
		plan.body, plan.faceOf = nil, nil
		mesh.Located = topo.NewLateLocatedError(mesh.Vertices, mesh.Triangles, mesh.VolSymDiff, func() []topo.ErrorCell { //nolint:contextcheck // The cells are read after this call and its context have ended.
			cells, err := errorCells(proofbound.NewWorkBudget(context.Background()), verts, &plan, k.chords, coord)
			if err != nil {
				return nil
			}
			return append([]topo.ErrorCell{}, cells...)
		}, unlocated(p, area, freeform, k.deltaC, deltaR))
	}
	p.limitReaders(mesh, coord)
	return mesh, true, nil
}

// carryFacets settles the two facet checks for the placed mesh. It is false where they refuse it.
func (k *keptRevolve) carryFacets(ctx context.Context, p *revolvePlan, m *topo.Mesh, coord, need float64) (bool, error) {
	if need > k.facets.Area {
		// The move is too far for the source's checks, so the mesh takes its own.
		if p.verify >= VerifyBoundary && !topo.AssumesChecks(ctx) {
			return false, nil
		}
		pairs := p.work.pairs
		_, err := checkFacets(ctx, p, m.Vertices, m.Triangles, k.samples, coord, coord)
		p.work.pairs = pairs // the body may still be meshed anew
		return err == nil, ctx.Err()
	}
	if p.verify < VerifyBoundary {
		return true, nil
	}
	proven := false
	if topo.DirectRead(ctx) {
		g, err := p.turnGaps(ctx, k.samples)
		if err != nil {
			return false, err
		}
		proven = g.apart(k.samples, p.Angular, coord)
	}
	if proven {
		p.uncounted = true
		topo.MarkDirectAdmission(ctx)
	} else if ok, err := pairsAdmitted(ctx, p.work.pairs, m.Vertices, m.Triangles, coord); !ok || err != nil {
		return false, err
	}
	verts, tris, source, apart := slices.Clone(m.Vertices), slices.Clone(m.Triangles), k.facets, facetsApart(ctx, p, k.samples)
	check := topo.NewHeldCheck(func(ctx context.Context) error {
		if apart, err := source.Apart(ctx, need); apart || err != nil {
			return err
		}
		facets, err := revolvemesh.PrepareRevolveFacetAudit(proofbound.NewWorkBudget(ctx), verts, tris, coord)
		if err != nil {
			return err
		}
		return apart(ctx, facets, coord)
	})
	if !topo.AssumesChecks(ctx) {
		// It runs before the mesh's record holds it: a refusal makes the body mesh anew.
		if err := check.Run(ctx); err != nil {
			return false, ctx.Err()
		}
	}
	return true, topo.SettleMeshChecks(ctx, []*topo.HeldCheck{check})
}
