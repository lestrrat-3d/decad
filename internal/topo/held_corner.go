package topo

import (
	"slices"

	"github.com/lestrrat-3d/r3"
)

// HeldCorner is one operand's corner on the result of a Boolean: the operand's
// vertex was at Was, and the result holds the same corner at Now.
type HeldCorner struct{ Was, Now r3.Vec }

// EndsAtHeldCorner reports whether e, an edge of b, ends at the vertex that holds
// the corner an operand had at p.
func (b *Body) EndsAtHeldCorner(e *Edge, p r3.Vec) bool {
	return slices.ContainsFunc(b.HeldCorners, func(c HeldCorner) bool {
		return c.Was == p && (e.Start != nil && e.Start.Position == c.Now || e.End != nil && e.End.Position == c.Now)
	})
}
