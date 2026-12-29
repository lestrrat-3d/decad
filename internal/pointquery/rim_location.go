package pointquery

import (
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// rimReading is a bored shaft with one blended end rim: the shaft less the rim's wedge and less each bore
// (agent-docs/point-containment-design.md §13). It measures no distance, so a distance query keeps its other routes.
type rimReading struct{ solid insetReading }

func (r *rimReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	return r.solid.locate(budget, p)
}

// rimOf is the rim description made for n, or nil.
func rimOf(n *topo.Body) *facetedrecord.RimShaft {
	if payload, ok := n.Payload.(facetedrecord.Payload); ok && payload.PointQueryRim != nil && payload.PointQueryRim.Owner == n {
		return payload.PointQueryRim
	}
	return nil
}

func readRim(budget *proofbound.WorkBudget, rim facetedrecord.RimShaft) (reading, error) {
	shaft := rim.Shaft
	from, err := readPrism(budget, shaft)
	if _, none := from.(unread); err != nil || none {
		return unread{}, err
	}
	w := breprecord.CapWedge{Frame: shaft.Frame, Region: shaft.Profile, Level: shaft.Z0, LevelDelta: shaft.Z0Delta,
		Denoted: shaft.Z0Denoted, Into: 1, Dc: rim.Setback, Ds: rim.Setback, Round: rim.Round}
	if rim.Top {
		w.Level, w.LevelDelta, w.Denoted, w.Into = shaft.Z1, shaft.Z1Delta, shaft.Z1Denoted, -1
	}
	wedge, ok, err := readWedge(budget, w, shaft.Xform)
	if err != nil || !ok {
		return unread{}, err
	}
	out := &rimReading{solid: insetReading{base: &blendReading{from: from, wedges: []wedgeReading{wedge}}}}
	for _, tool := range rim.Tools {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		bore, err := readPrism(budget, tool)
		if _, none := bore.(unread); err != nil || none {
			return unread{}, err
		}
		out.solid.holes = append(out.solid.holes, bore)
	}
	return out, nil
}
