package prismrecord

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/units"
)

// RimLoop builds one loop's rim at level z: a vertex at every
// junction of the coalesced walks (one seam vertex for a lone closed walk) and
// one rim edge per walk, in walk order, exactly the bottom rim
// BuildLoopSidesAs builds for a prism's wall at the same level. Each vertex
// carries its junction bound, the level's own displacement and its frame lift
// rounding; each edge the walk's own length and convexity. Coedge i is wall i's.
func RimLoop(ctx context.Context, alloc topo.Alloc, pl Payload, li int, loop sectionrecord.LoopRecord, z, zDelta float64, work *freeform.FreeformWork) ([]topo.CoEdge, error) {
	if len(loop.Segments) == 0 {
		return nil, fmt.Errorf(`%w: a recorded loop holds no segments`, decaderr.ErrDegenerate)
	}
	raw := make([]survey2d.SideWalk, len(loop.Segments))
	for i, seg := range loop.Segments {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		seg, err := sectionrecord.NormalizeSegment(seg)
		if err != nil {
			return nil, err
		}
		w, err := boundarywalk.WalkOf(seg, work)
		if err != nil {
			return nil, err
		}
		raw[i] = survey2d.SideWalk{SegmentWalk: w, Segs: []int{i}}
	}
	walks, err := boundarywalk.CoalesceWalksContext(ctx, raw)
	if err != nil {
		return nil, err
	}
	n := len(walks)
	level := pl
	level.Z0, level.Z1 = z, z
	rimVertex := func(u, v, extra float64) *topo.Vertex {
		held, lift := pl.LiftedVertex(u, v, z)
		return topobuild.NewVertex(alloc, topo.Vertex{Position: held, Bound: units.Millimeters(proofbound.AbsSumUpper(zDelta, lift, extra))})
	}
	singleClosed := n == 1 && walks[0].Closed
	verts := make([]*topo.Vertex, n)
	for i, w := range walks {
		prev := walks[(i+n-1)%n]
		u, v, extra := boundarywalk.JunctionVertexAt(loop.Segments, prev, w)
		verts[i] = rimVertex(u, v, extra)
	}
	co := make([]topo.CoEdge, n)
	for i, w := range walks {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		start, end := verts[i], verts[(i+1)%n]
		if singleClosed {
			end = start
		}
		convex, undecided, err := boundarywalk.RimConvexity(ctx, w, li != 0, work)
		if err != nil {
			return nil, err
		}
		edge, _, _, _, err := BuildWallGeometry(alloc, level, w, convex, singleClosed, start, end, start, end) //nolint:contextcheck // The ordinary wall builder has no replay context or budget.
		if err != nil {
			return nil, err
		}
		edge.ConvexityUndecided = undecided
		co[i] = topo.CoEdge{Edge: edge, Forward: true}
	}
	return co, nil
}
