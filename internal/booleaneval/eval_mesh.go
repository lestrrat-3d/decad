package booleaneval

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// sourceGroup reads the result group a mesh Boolean copies from face f of operand. carryRim lets the group take f's
// PlaneRim: a kept facet descends from a facet of f, so the group's true patch is part of f's and keeps the claim
// (agent-docs/faceted-source-retention-design.md §3.6). The caller passes it only on an attempt whose operand
// meshes are the operands' own, unmoved and unplaced (planeRimCarried).
func sourceGroup(owner *topo.Body, operand, ordinal int, f *topo.Face, flip bool,
	placed placedDepartures, walls map[*topo.Face]struct{}, carryRim bool) facetedrecord.Group {
	group, _ := facetedrecord.SourceTag(f, flip)
	if carryRim {
		group.PlaneRim = f.PlaneRim
	}
	group.MeshSlab = f.MeshPlaneSlab()
	built := group.NormalBound == 0
	group = placed.charge(group, f, ordinal)
	group = chordedLoftPlane(group, owner, f)
	group = displacedWall(group, f, walls)
	group.TruePlane = facetedrecord.SourceTruePlane(group, f)
	group.AreaPlane = facetedrecord.SourceAreaPlane(group, f, built)
	group.AreaWall = facetedrecord.SourceAreaWall(group, f)
	switch {
	case f.TrueWall() != nil:
		group.TrueWall = f.TrueWall()
	case group.TrueWall == nil:
		group.TrueWall = exactWall(group)
	}
	// A mesh result face descends from f, so it carries every role f is
	// selected by: its own as Origins, which recognizers match faces by,
	// and those an analytic Boolean attributed to it as Upstream.
	group.Origins = slices.Clone(f.Origins)
	group.Upstream = slices.Clone(f.Upstream)
	// Identity only: no reader derives a plane or a bound from Source.
	group.Source = facetedrecord.FaceSource(owner.Origin.Producer, operand, ordinal, f)
	group.Planar = f.Surface.Kind() == surfacegeom.KindPlane || f.HeldPlanar
	return group
}

// TargetGroups reads the result groups a Cut copies from faces of its target, in their order. The caller holds
// the target unmoved, and each result face stands for part of its source face.
func TargetGroups(ctx context.Context, target *topo.Body, faces []*topo.Face) ([]facetedrecord.Group, error) {
	walls, err := displacedface.Walls(proofbound.NewWorkBudget(ctx), target)
	if err != nil {
		return nil, err
	}
	groups := make([]facetedrecord.Group, len(faces))
	for i, f := range faces {
		groups[i] = sourceGroup(target, 0, i, f, false, placedDepartures{}, walls, planeRimCarried(target))
	}
	return groups, nil
}

func configureChainGate(bm *meshbool.BoolMesh, pairLimit, allowance float64) {
	bm.PairChordLimit = pairLimit
	bm.ChainAllowance = allowance
	bm.Gate = max(pairLimit, allowance)
}

// chordReach is the ChordReach of a faceted operand, and zero for any other.
func chordReach(b *topo.Body) float64 {
	p, _ := b.Payload.(facetedrecord.Payload)
	return p.ChordReach
}

func summarizeChainAllowance(a *meshbool.BoolMesh, operandA int, b *meshbool.BoolMesh, operandB int) *ChainAllowanceSummary {
	var chosen *ChainAllowanceSummary
	for _, candidate := range []struct {
		mesh    *meshbool.BoolMesh
		operand int
	}{{a, operandA}, {b, operandB}} {
		m := candidate.mesh
		if !m.ChainAllowanceUsed {
			continue
		}
		summary := &ChainAllowanceSummary{Operand: candidate.operand,
			TouchedBound: m.ChainTouchedBound, PairChordLimit: m.PairChordLimit, ChainAllowance: m.ChainAllowance}
		if chosen == nil || summary.TouchedBound > chosen.TouchedBound {
			chosen = summary
		}
	}
	return chosen
}

// PrepBoolMesh lifts a tessellation into the exact domain and attaches its
// per-vertex and per-facet bounds. A non-finite vertex has no exact form, so
// it is rejected outright.
//
// A COLLAPSED operand facet — one whose exact normal is zero, which a rigid
// placement's own rounding can produce on an already-faceted body — is refused
// (decaderr.ErrUnsupported). A collapsed facet has no plane and no interior, so every
// contact predicate in this file is blind to it: a point or tangent contact the
// other operand makes THERE would be classified by nothing at all, and the
// facet would ride silently through the boolean with its component's verdict.
// The contact is exactly what this pipeline must not miss, so the operand is
// refused rather than partly examined. Loud beats silently wrong.
func PrepBoolMesh(ctx context.Context, m *topo.Mesh, src []int) (*meshbool.BoolMesh, error) {
	return prepBoolMesh(ctx, m, src, !retainedPlaneSlabDisabled(ctx))
}

// prepBoolMesh is PrepBoolMesh with the retained-surface reading as a
// parameter: a moved operand's facets lie on no retained plane or cylinder.
func prepBoolMesh(ctx context.Context, m *topo.Mesh, src []int, retained bool) (*meshbool.BoolMesh, error) {
	bm, err := preparedMesh(ctx, m, src)
	if err != nil {
		return nil, err
	}
	// Per-vertex bounds and their facet maxima (agent-docs/faceted-vertex-bounds-
	// design.md §2, §4.5): the mesh's own record, or §2.1's reading derived
	// from its face bounds.
	beta, err := topobuild.VertexBounds(m)
	if err != nil {
		return nil, err
	}
	// A mesh whose planar facets carry a bound apart from their face's trim
	// chording (topo.Mesh.Planar) lowers each corner off a curved trim and each
	// facet clear of every chord to it, and hands the gate the rest for
	// contacts that stay clear.
	rec := m.Planar()
	var chords *faceChords
	if rec != nil {
		chords = newFaceChords(ctx, rec)
		if !m.HoldsFlatRecord() {
			if beta, err = planarVertexBounds(m, bm.Boxes, chords); err != nil {
				return nil, err
			}
		}
	}
	bm.SetVertexBounds(beta)
	setSplitFaces(bm, m)
	if rec != nil {
		if err := setPlanarBounds(bm, m, chords); err != nil {
			return nil, err
		}
	}
	if retained {
		bm.SetChargedSlabBounds(retainedPlaneOf(m))
		bm.SetCylinderSlabBounds(retainedCylinderOf(m))
	}
	return bm, nil
}

// setSplitFaces gives the facets of each true face that m holds as several faces (topo.FaceTruth.Split) one number.
func setSplitFaces(bm *meshbool.BoolMesh, m *topo.Mesh) {
	first := map[*topo.SplitFace]int{}
	for t, f := range m.Source {
		if f == nil || f.Split() == nil {
			continue
		}
		if bm.TrueFace == nil {
			bm.TrueFace = map[int]int{}
		}
		src := bm.Src[t]
		if _, ok := first[f.Split()]; !ok {
			first[f.Split()] = src
		}
		bm.TrueFace[src] = first[f.Split()]
	}
}

// booleanProofBounds composes the independent, non-negative volume and area
// proof terms that survive the mesh boolean into its faceted result.
func booleanProofBounds(symA, symB, roundVol, slackA, slackB, dropArea float64) (
	volSymDiff, areaSlack float64,
) {
	// With two exact operands the sweep already bounds the entire difference.
	if symA == 0 && symB == 0 && roundVol >= 0 {
		return roundVol, proofbound.AbsSumUpper(slackA, slackB, dropArea)
	}
	return proofbound.AbsSumUpper(symA, symB, roundVol),
		proofbound.AbsSumUpper(slackA, slackB, dropArea)
}

// operandChord is the chord request for operand b of a pair whose tolerance,
// already scaled by chordScale, is pairTol (meshbool.OperandChord).
func operandChord(ctx context.Context, b *topo.Body, pairTol, dPair, chordScale float64) float64 {
	_, restating := booloperand.HeldFloor(b)
	return meshbool.OperandChord(pairTol, dPair*chordScale, booloperand.ChordShare(ctx, b).Floor*chordScale, restating)
}

// spansTarget selects through-cut chording when a tool extends past both
// sides of the target box along an axis. This only chooses a mesh request.
func spansTarget(target, tool *topo.Body) bool {
	a, b := target.Bounds, tool.Bounds
	return (b.Min.X < a.Min.X && a.Max.X < b.Max.X) ||
		(b.Min.Y < a.Min.Y && a.Max.Y < b.Max.Y) ||
		(b.Min.Z < a.Min.Z && a.Max.Z < b.Max.Z)
}

// chordDiameter is the diameter a pair's freshly chorded operands are
// requested by: the overlap's when ctx allows it (WithOverlapChord) and
// a smaller diameter applies, else the pair's own.
func chordDiameter(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, dPair float64) float64 {
	if !overlapAllowed(ctx) {
		return dPair
	}
	if d, choice := overlapDiameter(ctx, op, a, b, dPair); choice != PairDiameter {
		return d
	}
	return dPair
}

// CutChords are the chord tolerances a Cut of target by tool asks of its two
// operands.
func CutChords(ctx context.Context, target, tool *topo.Body) (float64, float64, error) {
	pair, diameter, err := booloperand.PairChord(ctx, target, tool)
	if err != nil {
		return 0, 0, err
	}
	diameter = chordDiameter(WithOverlapChord(ctx), meshbool.OpCut, target, tool, diameter)
	a, err := evaluationOperandChord(ctx, target, pair, diameter, 1, spansTarget(target, tool), nil)
	if err != nil {
		return 0, 0, err
	}
	b, err := evaluationOperandChord(ctx, tool, pair, diameter, 1, false, nil)
	return a, b, err
}

// OperandChordOf is the chord the mesh Boolean of a and b under op asks of a, or of b where ofB is set.
func OperandChordOf(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, ofB bool) (float64, error) {
	pair, diameter, err := booloperand.PairChord(ctx, a, b)
	if err != nil {
		return 0, err
	}
	diameter = chordDiameter(ctx, op, a, b, diameter)
	if ofB {
		return evaluationOperandChord(ctx, b, pair, diameter, 1, false, nil)
	}
	return evaluationOperandChord(ctx, a, pair, diameter, 1, op == meshbool.OpCut && spansTarget(a, b), nil)
}

// CutChordChoice selects the diameter for freshly tessellated Cut operands.
type CutChordChoice int

const (
	PairDiameter CutChordChoice = iota
	OverlapDiameter
	TargetDiameter
)

// PreferredCutChord chooses a finer request when only a small region overlaps
// or a cylindrical tool extends outside the target.
func PreferredCutChord(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) CutChordChoice {
	_, dPair, err := booloperand.PairChord(ctx, a, b)
	if err != nil {
		return PairDiameter
	}
	_, choice := overlapDiameter(ctx, op, a, b, dPair)
	return choice
}

func overlapDiameter(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, dPair float64) (float64, CutChordChoice) {
	if op != meshbool.OpCut || !hasCurvedFace(b) {
		return 0, PairDiameter
	}
	target := booloperand.ChordShare(ctx, a)
	d, ok := meshbool.OverlapDiameter(target, booloperand.ChordShare(ctx, b))
	if !ok {
		return 0, PairDiameter
	}
	within, column := clipOverlap(a, b)
	ended, clipped := within.diameter()
	through, crossed := column.diameter()
	if clipped && ended < d {
		d = ended
	}
	// A tool that ends inside the target, as a blind bore does, reads what the same tool lengthened until it passes
	// through reads, the pair's diameter included, so the two chord the target alike. The overlap rule still serves
	// a tool that is short across its own axis.
	if crossed && (!clipped || through > ended) {
		if long, ok := lengthenedTool(b, column); ok {
			if box, ok := meshbool.OverlapDiameter(target, long); ok {
				d = max(d, min(through, box))
			}
			if _, pair, ok := meshbool.PairChordFrom(target, long); ok {
				dPair = pair
			}
		}
	}
	if d*meshbool.OverlapChordRatio <= dPair {
		return d, OverlapDiameter
	}
	// An extended cutter can enlarge the pair box even though its new bore wall
	// lies inside the target. Preserve that wall at the target's own chord.
	p, ok := b.Payload.(prismrecord.Payload)
	if !ok || p.SurfaceResult || len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 {
		return 0, PairDiameter
	}
	c, ok := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || !c.CCW || c.TStart != 0 || c.TEnd != 1 {
		return 0, PairDiameter
	}
	d = target.Hi.Sub(target.Lo).Len()
	// A held target chords nothing anew. A fresh one is meshed finer too, so its size may not be far below the pair's,
	// and not so near it that the finer mesh gains little.
	if _, held := a.Payload.(facetedrecord.Payload); !held && !(d*meshbool.TargetChordGain <= dPair && dPair <= d*meshbool.TargetChordRatio) {
		return 0, PairDiameter
	}
	if d > 0 && d < dPair {
		return d, TargetDiameter
	}
	return 0, PairDiameter
}

type overlapChordKey struct{}

// WithOverlapChord marks ctx so a Cut with a smaller preferred diameter chords its
// fresh operands by the overlap. Only the caller that retries the Cut at the
// pair's own chord on any refusal sets it (booleandispatch.BodyScaled).
func WithOverlapChord(ctx context.Context) context.Context {
	return context.WithValue(ctx, overlapChordKey{}, true)
}

// WithoutOverlapChord clears WithOverlapChord for the Booleans ctx reaches.
func WithoutOverlapChord(ctx context.Context) context.Context {
	return context.WithValue(ctx, overlapChordKey{}, false)
}

func overlapAllowed(ctx context.Context) bool {
	v, _ := ctx.Value(overlapChordKey{}).(bool)
	return v
}

// hasCurvedFace reports whether some face of b is not a plane.
func hasCurvedFace(b *topo.Body) bool {
	for _, l := range b.Lumps {
		for _, sh := range l.Shells {
			for _, f := range sh.Faces {
				if _, ok := f.Surface.(surfacegeom.Plane); !ok {
					return true
				}
			}
		}
	}
	return false
}

// planarVertexBounds is topobuild.VertexBounds for a mesh with a planar record
// (agent-docs/faceted-vertex-bounds-design.md §2.1): a corner on a curved face
// keeps the largest face bound there. A planar facet needs its face's bound
// only where the region between a chord and its arc can reach it, and a corner
// it has on a curved face already carries that, so its other corners take the record's.
// Each facet read charges the chords' budget one step.
func planarVertexBounds(m *topo.Mesh, boxes [][2]r3.Vec, chords *faceChords) ([]float64, error) {
	rec := chords.rec
	curved := make([]bool, len(m.Vertices))
	for t, tri := range m.Triangles {
		if err := chords.budget.Step(); err != nil {
			return nil, err
		}
		if math.IsInf(rec.Own[t], 1) {
			curved[tri[0]], curved[tri[1]], curved[tri[2]] = true, true, true
		}
	}
	beta := make([]float64, len(m.Vertices))
	for t, tri := range m.Triangles {
		if err := chords.budget.Step(); err != nil {
			return nil, err
		}
		f := m.Source[t]
		full := m.FaceBound[f]
		own := min(rec.Own[t], full)
		onArc := curved[tri[0]] || curved[tri[1]] || curved[tri[2]]
		if !onArc {
			apart, err := chords.isClear(m, t, boxes[t])
			if err != nil {
				return nil, err
			}
			if !apart {
				own = full
			}
		}
		for _, v := range tri {
			if curved[v] {
				beta[v] = max(beta[v], full)
			} else {
				beta[v] = max(beta[v], own)
			}
		}
	}
	return beta, nil
}

// faceChords indexes the chords of each planar face the first time a facet of it asks.
type faceChords struct {
	rec     *topo.PlanarRecord
	budget  *proofbound.WorkBudget
	indexes map[*topo.Face]*meshbool.ChordIndex
}

func newFaceChords(ctx context.Context, rec *topo.PlanarRecord) *faceChords {
	return &faceChords{rec: rec, budget: proofbound.NewWorkBudget(ctx), indexes: map[*topo.Face]*meshbool.ChordIndex{}}
}

// isClear is meshbool.FacetChordClear for facet t of m, whose box is box.
func (c *faceChords) isClear(m *topo.Mesh, t int, box [2]r3.Vec) (bool, error) {
	f := m.Source[t]
	x, ok := c.indexes[f]
	if !ok {
		var err error
		if x, err = meshbool.NewChordIndex(c.budget, c.rec.Chords[f], c.rec.Reach[f]); err != nil {
			return false, err
		}
		c.indexes[f] = x
	}
	return x.Clear(c.budget, m.Vertices, m.Triangles[t], box)
}

// setPlanarBounds attaches the chords' record to bm and lowers every facet that is
// clear of its face's chords to its planar bound. A facet a chord's region can reach
// keeps its full bound, slab included: the true face can stop short of a rim
// on it, so its plane alone does not bound that rim. Each facet charges the chords'
// budget one step, and a last poll follows them.
func setPlanarBounds(bm *meshbool.BoolMesh, m *topo.Mesh, chords *faceChords) error {
	n, rec := len(m.Triangles), chords.rec
	bm.PlanarOwn, bm.HeldRecord = rec.Own, m.HoldsFlatRecord()
	bm.PlanarChords = make([][][2]r3.Vec, n)
	bm.PlanarReach, bm.PlanarFull = make([]float64, n), make([]float64, n)
	for t := range n {
		if err := chords.budget.Step(); err != nil {
			return err
		}
		f := m.Source[t]
		bm.PlanarChords[t] = rec.Chords[f]
		bm.PlanarReach[t] = rec.Reach[f]
		bm.PlanarFull[t] = m.FaceBound[f]
		if bm.HeldRecord {
			bm.PlanarFull[t] = bm.FacetBound[t]
		}
		if !(rec.Own[t] < bm.FacetBound[t]) {
			continue
		}
		apart, err := chords.isClear(m, t, bm.Boxes[t])
		if err != nil {
			return err
		}
		if apart {
			bm.FacetBound[t] = rec.Own[t]
			if !bm.HeldRecord {
				bm.SlabBound[t] = min(bm.SlabBound[t], rec.Own[t])
			}
		}
	}
	return chords.budget.Err()
}
