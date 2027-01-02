package revolveplan

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

// PrepareCommonAxis reduces two common-axis full-Revolve meridians through
// their recorded profiles. A gate miss returns admitted=false and no error.
// An empty Cut or Intersect returns admitted=true, empty=true for root's
// existing public BooleanError mapping. A prepared payload is not built here.
func PrepareCommonAxis(ctx context.Context, op meshbool.OperationKind,
	a, b *topo.Body) (Payload, bool, bool, error) {
	ra, aok := a.Payload.(Payload)
	rb, bok := b.Payload.(Payload)
	if !aok || !bok {
		return Payload{}, false, false, nil
	}
	return ReduceCommonAxis(ctx, op, ra, rb, func(origin prismcells.Origin) ([]provenance.Ref, bool, error) {
		if origin.IsB {
			return SourceFace(b, rb, origin)
		}
		return SourceFace(a, ra, origin)
	})
}

// ReduceCommonAxis is PrepareCommonAxis over two records. source names the faces a segment of either record comes
// from, and reports false to leave the pair to another route. A pair whose coincident edges have no single partner is tried
// once more with the pieces of each record's axis joined, since one axis line of an operand can lie on two of the other.
// The first try keeps the pieces, because the numbers in the names of the result's faces count them.
func ReduceCommonAxis(ctx context.Context, op meshbool.OperationKind, ra, rb Payload,
	source func(prismcells.Origin) ([]provenance.Ref, bool, error)) (Payload, bool, bool, error) {
	return reducePair(ctx, op, ra, rb, source, false)
}

// ReduceRing is ReduceCommonAxis where one record stands for a ring prism about the axis
// (agent-docs/coplanar-contact-design.md §29.5, "A ring about the axis"). It also restates a loop that keeps a cut
// charge where a line meets a circle at an exact point (prismcells.ExactLineCircleLoop).
func ReduceRing(ctx context.Context, op meshbool.OperationKind, ra, rb Payload,
	source func(prismcells.Origin) ([]provenance.Ref, bool, error)) (Payload, bool, bool, error) {
	return reducePair(ctx, op, ra, rb, source, true)
}

func reducePair(ctx context.Context, op meshbool.OperationKind, ra, rb Payload,
	source func(prismcells.Origin) ([]provenance.Ref, bool, error), ring bool) (Payload, bool, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	unpaired := false
	result, ok, empty, err := reduceCommonAxis(ctx, budget, op, ra, rb, source, false, ring, &unpaired)
	if err != nil || ok || !unpaired {
		return result, ok, empty, err
	}
	wholeA, ownerA, joinedA, err := joinAxisPieces(budget, ra)
	if err != nil {
		return Payload{}, false, false, err
	}
	wholeB, ownerB, joinedB, err := joinAxisPieces(budget, rb)
	if err != nil || !joinedA && !joinedB {
		return Payload{}, false, false, err
	}
	return reduceCommonAxis(ctx, budget, op, wholeA, wholeB, func(origin prismcells.Origin) ([]provenance.Ref, bool, error) {
		owner := ownerA
		if origin.IsB {
			owner = ownerB
		}
		if origin.Hole != -1 || origin.Segment < 0 || origin.Segment >= len(owner) {
			return nil, false, nil
		}
		origin.Segment = owner[origin.Segment]
		return source(origin)
	}, false, ring, new(bool))
}

// ClipSameSweep is ReduceCommonAxis for two records that sweep their meridians over one and the same span, partial
// or full: b is a with another meridian in the same plane about the same axis (agent-docs/coplanar-contact-design.md §29.10).
// The meridians alone decide the result, and it keeps a's span and end angles.
func ClipSameSweep(ctx context.Context, op meshbool.OperationKind, a, b Payload,
	source func(prismcells.Origin) ([]provenance.Ref, bool, error)) (Payload, bool, bool, error) {
	return reduceCommonAxis(ctx, proofbound.NewWorkBudget(ctx), op, a, b, source, true, false, new(bool))
}

// reduceCommonAxis is one try of ReduceCommonAxis. It sets unpaired where it misses because the coincident edges of the
// two meridians do not pair.
func reduceCommonAxis(ctx context.Context, budget *proofbound.WorkBudget, op meshbool.OperationKind, ra, rb Payload,
	source func(prismcells.Origin) ([]provenance.Ref, bool, error), sameSweep, ring bool,
	unpaired *bool) (Payload, bool, bool, error) {
	cells, ok, err := arrangeCommonAxis(ctx, budget, op, ra, rb, sameSweep, unpaired)
	if err != nil || !ok {
		return Payload{}, false, false, err
	}
	if len(cells.selected) == 0 {
		if op == meshbool.OpIntersect || op == meshbool.OpCut {
			return Payload{}, true, true, nil
		}
		return Payload{}, false, false, nil
	}
	result, ok, err := cells.record(ctx, budget, cells.selected, source, ring)
	if err != nil || !ok {
		return Payload{}, false, false, err
	}
	return result, true, false, nil
}

// ReducePieces is ReduceCommonAxis where the selected cells fall into two or more groups that share no edge: one record
// for each group, in the order of the groups' first cells. ok is false for one group, or where any group has no record.
// The caller proves the pieces apart.
func ReducePieces(ctx context.Context, op meshbool.OperationKind, ra, rb Payload,
	source func(prismcells.Origin) ([]provenance.Ref, bool, error)) ([]Payload, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	cells, ok, err := arrangeCommonAxis(ctx, budget, op, ra, rb, false, new(bool))
	if err != nil || !ok {
		return nil, false, err
	}
	groups, err := prismcells.EdgeGroups(budget, cells.selected)
	if err != nil || len(groups) < 2 {
		return nil, false, err
	}
	pieces := make([]Payload, len(groups))
	for i, group := range groups {
		pieces[i], ok, err = cells.record(ctx, budget, group, source, false)
		if err != nil || !ok {
			return nil, false, err
		}
	}
	return pieces, true, nil
}

// commonAxisCells is the arrangement of two meridians in one plane, with the cells an operation keeps.
type commonAxisCells struct {
	ra, rb   Payload
	mirrored bool
	// shift is the result's ArcShift: how far the walls that either operand holds off their own, and the cuts on them, lie
	// from where they belong.
	shift float64
	// sameWalls is MovedWalls' own: the shift opens no face the result's walls do not stand for.
	sameWalls bool
	// offLines is MovedWalls' slid: material can reach shift past the result's lines, and the result marks them.
	offLines bool
	// blend is the result's BlendDelta: the operands' own, and how far that moves the cuts on their walls.
	blend      float64
	ownerA     []int
	ownerB     []int
	scene      *sketch.Sketch
	tags       map[sketch.Entity]prismcells.Origin
	coincident prismcells.CoincidentReading
	sceneDelta prismcells.SceneDelta
	reexpress  *prismcells.Reexpression
	selected   []*sketch.Profile
}

// arrangeCommonAxis arranges the two meridians and selects op's cells. ok is false for a miss. An operation that keeps
// no cell is ok with none selected.
func arrangeCommonAxis(ctx context.Context, budget *proofbound.WorkBudget, op meshbool.OperationKind, ra, rb Payload,
	sameSweep bool, unpaired *bool) (commonAxisCells, bool, error) {
	mirrored := !sameSweep && !CommonAxisPair(ra, rb)
	var mirror r3.Transform
	if mirrored {
		m, ok := axisMirror(ra, rb)
		if !ok {
			return commonAxisCells{}, false, nil
		}
		mirror = m
	}
	for _, p := range []momentinput.Profile{ra.Profile, rb.Profile} {
		if len(p.Holes) != 0 || len(p.Outer.Segments) == 0 {
			return commonAxisCells{}, false, nil
		}
		for _, seg := range p.Outer.Segments {
			if err := budget.Step(); err != nil {
				return commonAxisCells{}, false, err
			}
			switch seg.(type) {
			case sectionrecord.LineSeg, sectionrecord.ArcSeg, sectionrecord.CircleSeg:
			default:
				return commonAxisCells{}, false, nil
			}
		}
	}
	if _, within, err := prismcells.RegionsWithinWorkCap(budget, ra.Profile, rb.Profile); err != nil {
		return commonAxisCells{}, false, err
	} else if !within {
		return commonAxisCells{}, false, nil
	}
	// meridianB is b's meridian in a's plane.
	meridianB := rb.Profile
	mirrorShift := 0.0
	if mirrored {
		restated, shift, ok, err := mirrorMeridian(budget, rb, mirror)
		if err != nil || !ok {
			return commonAxisCells{}, false, err
		}
		meridianB, mirrorShift = restated, shift
	}
	meridianA, ownerA, err := cutAtTangentCorners(budget, ra.Profile, meridianB)
	if err != nil {
		return commonAxisCells{}, false, err
	}
	meridianB, ownerB, err := cutAtTangentCorners(budget, meridianB, ra.Profile)
	if err != nil {
		return commonAxisCells{}, false, err
	}
	// Both meridians are stated in a's plane here, so the map between them is the identity.
	reexpress, err := prismcells.NewReexpression(ra.Meridian().PlacementOperand(), ra.Meridian().PlacementOperand())
	if err != nil {
		return commonAxisCells{}, false, err
	}
	if !reexpress.Identity {
		return commonAxisCells{}, false, nil
	}
	s, tags, sceneDelta, err := prismcells.BuildScene(budget, meridianA, meridianB, reexpress)
	if prismcells.IsWorkLimit(err) {
		return commonAxisCells{}, false, nil
	}
	if err != nil {
		return commonAxisCells{}, false, err
	}
	// Provenance by segment index requires a distinct scene entity for each
	// source segment. The scene may deduplicate segments within an operand.
	if !prismcells.TaggedSegments(tags, len(ownerA), len(ownerB)) {
		return commonAxisCells{}, false, nil
	}
	profiles, err := prismcells.CellProfiles(ctx, budget, s)
	if err != nil {
		return commonAxisCells{}, false, err
	}
	if len(profiles) == 0 {
		return commonAxisCells{}, false, nil
	}
	coincident, ok, err := prismcells.CoincidentEdges(budget, tags, profiles)
	*unpaired = err == nil && !ok
	if err != nil || !ok {
		return commonAxisCells{}, false, err
	}
	if exact, err := coincident.ExactCarriers(budget); err != nil || !exact {
		return commonAxisCells{}, false, err
	}
	matterA, matterB, resolved, err := prismcells.Classify(budget, tags, profiles)
	if err != nil || !resolved {
		return commonAxisCells{}, false, err
	}
	selected, err := prismcells.Select(budget, profiles, matterA, matterB, commonAxisKeep(op))
	if err != nil {
		return commonAxisCells{}, false, err
	}
	// The cells were read from the held walls. An arc that is off its own, reversed here or carried in from an earlier
	// Boolean, must keep that reading, an empty one included, and its cuts travel farther than the arc does.
	shiftA := shiftedWalls(meridianA.Outer, ra.Ax, ra, 0)
	shiftB := shiftedWalls(meridianB.Outer, ra.Ax, rb, mirrorShift)
	shift, sameWalls, offLines, ok, err := sceneDelta.MovedWalls(budget, tags, profiles, selected, meridianA.Outer, meridianB.Outer, shiftA, shiftB)
	if err != nil || !ok {
		return commonAxisCells{}, false, err
	}
	// A junction blend's rounding moves the walls too, and no gate reads it, so its charge is stated on its own: each
	// operand's, and the longer way it moves a cut. Two walls can meet under both errors and under neither alone, so the
	// cuts are proven again with each wall moved by the sum of its own. Where they have no bound, the pair misses.
	blend := max(ra.BlendDelta, rb.BlendDelta)
	if blend != 0 {
		roundedA := roundedWalls(meridianA.Outer, ra.Ax, ra, func(i int) int { return ownerA[i] })
		roundedB := roundedWalls(meridianB.Outer, ra.Ax, rb, func(i int) int {
			if mirrored { // the restated walk runs backwards
				return len(rb.Profile.Outer.Segments) - 1 - ownerB[i]
			}
			return ownerB[i]
		})
		addShifts(roundedA, shiftA)
		addShifts(roundedB, shiftB)
		moved, _, _, bounded, err := sceneDelta.MovedWalls(budget, tags, profiles, selected, meridianA.Outer, meridianB.Outer,
			roundedA, roundedB)
		if err != nil || !bounded {
			return commonAxisCells{}, false, err
		}
		blend = max(blend, moved)
	}
	cells := commonAxisCells{
		ra: ra, rb: rb, mirrored: mirrored, shift: shift, blend: blend, ownerA: ownerA, ownerB: ownerB, scene: s, tags: tags,
		coincident: coincident, sceneDelta: sceneDelta, reexpress: reexpress, selected: selected,
		sameWalls: sameWalls, offLines: offLines,
	}
	if len(selected) == 0 {
		return cells, true, nil
	}
	if ok, err := sceneDelta.ChargeCrossings(budget, tags, profiles, 0, 0, reexpress.Delta); err != nil || !ok {
		return commonAxisCells{}, false, err
	}
	if ok, err := sceneDelta.SharedSpansBounded(budget, selected); err != nil || !ok {
		return commonAxisCells{}, false, err
	}
	return cells, true, nil
}

// record reads the revolve payload of one selection of cells. ok is false where the cells have no record.
func (c commonAxisCells) record(ctx context.Context, budget *proofbound.WorkBudget, selected []*sketch.Profile,
	source func(prismcells.Origin) ([]provenance.Ref, bool, error), ring bool) (Payload, bool, error) {
	ra, rb, s, coincident, sceneDelta, reexpress := c.ra, c.rb, c.scene, c.coincident, c.sceneDelta, c.reexpress
	// A cut between two lines that Sketch certifies at an exact binary64
	// point (a groove's wall meeting the shaft's rim) is restated as whole
	// lines between exact points; only a cut it cannot state that way keeps
	// the rounded parameter's charge.
	profile, cutDelta, chain, resolved, err := prismcells.MergeWithChainExactLineCuts(budget, s, selected)
	if err != nil || !resolved {
		return Payload{}, false, err
	}
	// A cut end that meets a corner one of the two records states (a groove's wall that ends on the rim, a rod whose end
	// lies on the other's axis) is that corner where exact arithmetic proves it.
	var pieces [][]int
	if cutDelta != 0 && reexpress.Delta == 0 && sceneDelta.Crossing == 0 {
		exact, from, ok, err := prismcells.ExactLineLoop(budget, s, c.tags, coincident, chain, profile.Outer.Segments)
		if err != nil {
			return Payload{}, false, err
		}
		if ok {
			profile.Outer.Segments, cutDelta, pieces = exact, 0, from
		}
	}
	if ring && cutDelta != 0 && reexpress.Delta == 0 && sceneDelta.Crossing == 0 {
		exact, ok, err := prismcells.ExactLineCircleLoop(budget, c.tags, chain, profile.Outer.Segments)
		if err != nil {
			return Payload{}, false, err
		}
		if ok {
			profile.Outer.Segments, cutDelta = exact, 0
		}
	}
	if err := prismcells.AuditMergeSection(budget, ra.Meridian(), profile); err != nil {
		return Payload{}, false, err
	}
	// The source faces are read by each operand's own segment numbers.
	tags := make(map[sketch.Entity]prismcells.Origin, len(c.tags))
	for entity, origin := range c.tags {
		if !origin.IsB {
			origin.Segment = c.ownerA[origin.Segment]
		} else if origin.Segment = c.ownerB[origin.Segment]; c.mirrored {
			// The restated walk runs backwards; the source faces keep b's own order.
			origin.Segment = len(rb.Profile.Outer.Segments) - 1 - origin.Segment
		}
		tags[entity] = origin
	}
	sources, ok, err := revolveBooleanSources(ctx, source, tags, coincident, chain)
	if err != nil || !ok {
		return Payload{}, false, err
	}
	from := make([]prismcells.Origin, len(chain))
	for i, edge := range chain {
		from[i] = tags[edge.Entity]
	}
	if pieces != nil {
		if sources, err = joinSources(budget, sources, pieces); err != nil {
			return Payload{}, false, err
		}
		joined := make([]prismcells.Origin, len(pieces))
		for i, piece := range pieces {
			joined[i] = from[piece[0]]
		}
		from = joined
	}
	if profile.Outer, sources, err = joinCutArcs(budget, profile.Outer, sources, from); err != nil {
		return Payload{}, false, err
	}
	line := revolveaxis.Line2{
		AU: ra.Ax.AU, AV: ra.Ax.AV, AUBound: ra.Ax.AUBound, AVBound: ra.Ax.AVBound,
		DU: ra.Ax.DU, DV: ra.Ax.DV, DUBound: ra.Ax.DUBound, DVBound: ra.Ax.DVBound,
	}
	ax, side, err := ResolveAxisSide(ctx, profile, line, freeform.NewFreeformWork())
	if err != nil || side != 1 {
		return Payload{}, false, err
	}
	result := ra
	result.Profile = profile
	result.Ax = ax
	result.SectionDelta = sceneDelta.Merged(0, 0, reexpress.Delta, cutDelta)
	result.SectionWhole = false
	result.ArcShift = c.shift
	result.BlendDelta = c.blend
	// The first operand's unmoved walls say nothing about the result's, whose cuts the other operand's rounding moves.
	result.BlendHeld, result.ExactWalls, result.ConnectorWalls = nil, nil, nil
	result.ShiftedLines = ra.ShiftedLines || rb.ShiftedLines
	result.SliverLines = ra.SliverLines || rb.SliverLines || c.offLines
	// The result's walls are the operands' own carriers, so its centres and lines are as good as both operands'.
	result.RadialShift = c.shift != 0 && c.sameWalls && ra.ShiftIsRadial() && rb.ShiftIsRadial()
	// Rebuilt input walks, re-expression and displaced crossings move points the trim charges leave at zero, so
	// only their absence attests the cut rounding as the whole displacement.
	inA, inB := sceneDelta.Incoming(0, 0, reexpress.Delta)
	result.SectionCutsOnly = max(inA, inB, sceneDelta.Crossing) == 0
	if result.Carriers, err = exactOperandCarriers(chain, result, sceneDelta); err != nil {
		return Payload{}, false, err
	}
	result.RadialProof = ax.RadialProof
	result.SourceSideOrigins = [][][]provenance.Ref{sources}
	result.BlendSegs = nil
	result.BlendKind = ""
	return result, true, nil
}

// shiftedWalls is how far each wall of loop, the meridian of rp stated about ax, lies from the wall it denotes:
// rp.ArcShift, and reversed on top of it for a loop just walked backwards, on an arc, and rp.ArcShift on a line off the
// axis where rp.ShiftedLines or rp.SliverLines is set. Every other wall holds its own carrier.
func shiftedWalls(loop sectionrecord.LoopRecord, ax revolveaxis.Frame, rp Payload, reversed float64) []prismcells.WallShift {
	shifts := make([]prismcells.WallShift, len(loop.Segments))
	for i, seg := range loop.Segments {
		switch s := seg.(type) {
		case sectionrecord.ArcSeg:
			shifts[i].By = rp.withShift(reversed)
		case sectionrecord.LineSeg:
			shifts[i].Axis = onAxisLine(ax, s.Start) && onAxisLine(ax, s.End)
			if (rp.ShiftedLines || rp.SliverLines) && !shifts[i].Axis {
				shifts[i].By = rp.ArcShift
			}
		}
	}
	return shifts
}

// roundedWalls is how far each wall of loop, a meridian of rp stated about ax, lies from the one a junction blend was
// asked to state: rp.BlendDelta on every wall off the axis that rp does not list as exact. own maps a segment of loop to
// the one of rp it is part of.
func roundedWalls(loop sectionrecord.LoopRecord, ax revolveaxis.Frame, rp Payload, own func(int) int) []prismcells.WallShift {
	shifts := make([]prismcells.WallShift, len(loop.Segments))
	for i, seg := range loop.Segments {
		if s, ok := seg.(sectionrecord.LineSeg); ok && onAxisLine(ax, s.Start) && onAxisLine(ax, s.End) {
			shifts[i].Axis = true
			continue
		}
		if rp.BlendDelta == 0 {
			continue
		}
		held := rp.Profile.Outer.Segments[own(i)]
		switch held.(type) {
		case sectionrecord.LineSeg, sectionrecord.ArcSeg:
			if slices.Contains(rp.ExactWalls, held) {
				continue
			}
			shifts[i].Blend = slices.Contains(rp.ConnectorWalls, held)
		}
		shifts[i].By = rp.BlendDelta
	}
	return shifts
}

// addShifts moves each wall of to by what shifts, the same loop's ArcShift readings, moves it. The sum is rounded up.
func addShifts(to, shifts []prismcells.WallShift) {
	for i := range to {
		switch by := shifts[i].By; {
		case by == 0:
		case to[i].By == 0:
			to[i].By = by
		default:
			to[i].By = proofbound.AbsSumUpper(to[i].By, by)
		}
	}
}

func commonAxisKeep(op meshbool.OperationKind) func(bool, bool) bool {
	switch op {
	case meshbool.OpUnion:
		return func(a, b bool) bool { return a || b }
	case meshbool.OpCut:
		return func(a, b bool) bool { return a && !b }
	default:
		return func(a, b bool) bool { return a && b }
	}
}

// joinSources gives each joined segment the sources of all the chain edges it stands for, each once, in walk order. A
// segment of one edge keeps that edge's list.
func joinSources(budget *proofbound.WorkBudget, sources [][]provenance.Ref, pieces [][]int) ([][]provenance.Ref, error) {
	out := make([][]provenance.Ref, len(pieces))
	for i, edges := range pieces {
		if len(edges) == 1 {
			out[i] = sources[edges[0]]
			continue
		}
		refs, err := unionSources(budget, sources, edges...)
		if err != nil {
			return nil, err
		}
		out[i] = refs
	}
	return out, nil
}

// unionSources lists every name of the given edges once, in the order they come.
func unionSources(budget *proofbound.WorkBudget, sources [][]provenance.Ref, edges ...int) ([]provenance.Ref, error) {
	var out []provenance.Ref
	seen := map[provenance.Ref]bool{}
	for _, k := range edges {
		for _, ref := range sources[k] {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			if !seen[ref] {
				seen[ref] = true
				out = append(out, ref)
			}
		}
	}
	return out, nil
}

func revolveBooleanSources(ctx context.Context, source func(prismcells.Origin) ([]provenance.Ref, bool, error),
	tags map[sketch.Entity]prismcells.Origin, coincident prismcells.CoincidentReading,
	chain []sketch.BoundaryEdge) ([][]provenance.Ref, bool, error) {
	sources := make([][]provenance.Ref, len(chain))
	for i, edge := range chain {
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		origin, ok := tags[edge.Entity]
		if !ok {
			return nil, false, nil
		}
		origins := []prismcells.Origin{origin}
		if shared, ok := coincident.Lookup(edge.Entity, edge.TStart, edge.TEnd); ok {
			partner, ok := tags[shared.Partner]
			if !ok || partner.IsB == origin.IsB {
				return nil, false, nil
			}
			origins = append(origins, partner)
		}
		for _, sourceOrigin := range origins {
			refs, ok, err := source(sourceOrigin)
			if err != nil || !ok {
				return nil, false, err
			}
			sources[i] = append(sources[i], refs...)
		}
	}
	return sources, true, nil
}

// SourceFace names the faces of body, built from source, that the segment origin names comes from: none for a segment on
// the axis. A body without faces is a reading of one that is no Revolve, and its record holds the names.
func SourceFace(body *topo.Body, source Payload, origin prismcells.Origin) ([]provenance.Ref, bool, error) {
	if origin.Region != 0 || origin.Hole != -1 {
		return nil, false, nil
	}
	if origin.Segment < 0 || origin.Segment >= len(source.Profile.Outer.Segments) {
		return nil, false, nil
	}
	seg := source.Profile.Outer.Segments[origin.Segment]
	walk, err := boundarywalk.WalkOf(seg, nil)
	if err != nil {
		return nil, false, err
	}
	if source.Ax.IsAxis(source.Ax.Walk(walk)) {
		return nil, true, nil
	}
	if len(body.Lumps) == 0 {
		if len(source.SourceSideOrigins) != 1 || origin.Segment >= len(source.SourceSideOrigins[0]) {
			return nil, false, nil
		}
		return slices.Clone(source.SourceSideOrigins[0][origin.Segment]), true, nil
	}
	ref := provenance.Ref{Producer: body.Origin.Producer, Role: fmt.Sprintf("side(%d,%d)", 0, origin.Segment)}
	for _, face := range topobuild.Faces(body) {
		if slices.Contains(face.Origins, ref) {
			return slices.Clone(face.Origins), true, nil
		}
	}
	return nil, false, nil
}
