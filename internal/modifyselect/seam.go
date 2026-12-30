package modifyselect

import (
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// DropSeamEdges is edges without the lateral edges at a circle's seam: where the
// section records one circle as two arcs that meet at its parameter zero
// (sectionrecord.JoinCircleSeam), the two walls are one cylinder and the edge
// between them is no corner to fillet or chamfer (agent-docs/modify-design.md
// §5 S4). A selection of seam edges alone is returned whole, so it keeps the
// refusal of a smooth join.
func DropSeamEdges(budget *proofbound.WorkBudget, pp prismrecord.Payload, edges []*topo.Edge) ([]*topo.Edge, error) {
	records := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	if !hasCircleSeam(records) {
		return edges, nil
	}
	loops, err := offset2d.ProfileCornerLoopsBudget(budget, pp.Profile)
	if err != nil {
		return nil, err
	}
	kept := make([]*topo.Edge, 0, len(edges))
	for _, edge := range edges {
		li, ci, found, err := MatchCorner(budget, pp, loops, edge)
		if err != nil {
			return nil, err
		}
		if found {
			walks := loops[li].Walks
			arrive, leave := walks[(ci+len(walks)-1)%len(walks)].Segs, walks[ci].Segs
			segs := records[li].Segments
			if _, _, seam := sectionrecord.JoinCircleSeam(segs[arrive[len(arrive)-1]], segs[leave[0]]); seam {
				continue
			}
		}
		kept = append(kept, edge)
	}
	if len(kept) == 0 {
		return edges, nil
	}
	return kept, nil
}

func hasCircleSeam(loops []sectionrecord.LoopRecord) bool {
	for _, loop := range loops {
		segs := loop.Segments
		for j := range segs {
			if _, _, seam := sectionrecord.JoinCircleSeam(segs[j], segs[(j+1)%len(segs)]); seam {
				return true
			}
		}
	}
	return false
}
