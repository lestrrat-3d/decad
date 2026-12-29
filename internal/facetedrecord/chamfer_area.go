package facetedrecord

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// ChamferAreaRecord is what internal/chamferarea keeps of a Cut that took a
// cone ring off a prism, so the next such Cut reads its area from the same
// records (agent-docs/evaluator-design.md §9 "Area of a chamfered prism").
type ChamferAreaRecord struct {
	// Owner is the body the record was read for. A record on any other body says nothing.
	Owner *topo.Body
	// Prism is the uncut target.
	Prism prismrecord.Payload
	// Area encloses the surface area of Owner's true solid.
	Area proofbound.RatInterval
	// Depth bounds how far the cut at the prism's Z0 and at its Z1 face reaches
	// into it; nil where that face is uncut.
	Depth [2]*big.Rat
}
