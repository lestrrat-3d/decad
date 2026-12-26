package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breploop"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// RecordJoins decides whether two edges of a prism or brep run smoothly into each other from the outline that records
// them (agent-docs/modify-design.md Part R §5, test 6). A placed body's points and normals are rounded, and so is the
// normal of a slanted wall; the outline is not. The record is read at the first question.
type RecordJoins struct {
	ctx   context.Context
	body  *topo.Body
	read  bool
	state *breploop.State
}

// NewRecordJoins prepares the questions about b.
func NewRecordJoins(ctx context.Context, b *topo.Body) *RecordJoins {
	return &RecordJoins{ctx: ctx, body: b}
}

// Smooth reports whether e and c are neighbours on one outline of a planar face and meet there at an exact tangent join
// (capband.JoinIsG1), with a wall square to that face beside each. The walls then share the outline's normal at the join up
// to its sign; the caller has excluded opposite normals. It reports false where the record does not say so.
func (j *RecordJoins) Smooth(e, c *topo.Edge) bool {
	if !lineOrArc(e) || !lineOrArc(c) {
		return false
	}
	if !j.read {
		j.read, j.state = true, j.open()
	}
	if j.state == nil {
		return false
	}
	sel := breploop.Bind(j.state, breploop.SelectionInput{Edges: []*topo.Edge{e, c}})
	if err := sel.MatchEdges(); err != nil {
		return false
	}
	uses := j.state.Topology.Uses
	for _, ui := range j.squareUses(sel.Uses(0)) {
		for _, uj := range j.squareUses(sel.Uses(1)) {
			a, b := uses[ui], uses[uj]
			// Two walks that meet at both ends do not say which join is asked about.
			n := len(j.state.Topology.Planar[a.Face][a.Loop])
			if a.Face != b.Face || a.Loop != b.Loop || n < 3 {
				continue
			}
			if (a.Seg+1)%n == b.Seg && capband.JoinIsG1(a.Record, b.Record) ||
				(b.Seg+1)%n == a.Seg && capband.JoinIsG1(b.Record, a.Record) {
				return true
			}
		}
	}
	return false
}

// squareUses returns the uses among an edge's pair that lie on a planar face's outline and whose partner's face stands
// square to that face: a wall whose rim the edge is, or another planar face, which lies across another axis.
func (j *RecordJoins) squareUses(pair []int) []int {
	if len(pair) != 2 {
		return nil
	}
	var out []int
	uses := j.state.Topology.Uses
	for i, ui := range pair {
		partner := uses[pair[1-i]].Part
		if uses[ui].Part == brepgeom.LoopSeg && j.state.Payload.Faces[uses[ui].Face].Planar() &&
			(partner == brepgeom.LoopSeg || brepgeom.IsRim(partner)) {
			out = append(out, ui)
		}
	}
	return out
}

// open reads the body's record, or returns nil where it has none whose outlines are exact.
func (j *RecordJoins) open() *breploop.State {
	var bp breprecord.Payload
	switch p := j.body.ReadPayload().(type) {
	case prismrecord.Payload:
		var err error
		if bp, _, err = breprecord.OfPrismWithRoles(p); err != nil {
			return nil
		}
	case breprecord.Payload:
		bp = p
	default:
		return nil
	}
	if breprecord.RequireExactSection(bp, "reads") != nil {
		return nil
	}
	state, err := breploop.New(j.ctx, bp, "reads", breprecord.BandChamfer, nil)
	if err != nil {
		return nil
	}
	return state
}

func lineOrArc(e *topo.Edge) bool {
	switch e.Curve.(type) {
	case surfacegeom.Line3, surfacegeom.Arc3:
		return true
	}
	return false
}
