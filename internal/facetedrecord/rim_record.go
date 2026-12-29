package facetedrecord

import (
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// RimShaft describes, for point queries alone, the solid a blend of one end rim of a bored round shaft denotes: the
// shaft less each bore's tool and less the wedge the blend took at that rim
// (agent-docs/point-containment-design.md §13).
type RimShaft struct {
	// Owner is the body the description was made for. Another body that holds a copy of the payload reads nothing.
	Owner *topo.Body
	Shaft prismrecord.Payload
	Tools []prismrecord.Payload
	// Top says the rim is at the shaft's Z1.
	Top bool
	// Setback is the chamfer's distance, or the fillet's radius where Round is set.
	Setback float64
	Round   bool
}
