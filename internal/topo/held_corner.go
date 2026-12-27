package topo

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
)

// HeldCorner is one operand's corner on the result of a Boolean: the operand's
// vertex was at Was, and the result holds the same corner at Now. On a moved
// body Was is the image of the operand's vertex, and Now is the body's own vertex.
type HeldCorner struct{ Was, Now r3.Vec }

// EndsAtHeldCorner reports whether e, an edge of b, ends at the vertex that holds
// the corner an operand had at p.
func (b *Body) EndsAtHeldCorner(e *Edge, p r3.Vec) bool {
	return slices.ContainsFunc(b.HeldCorners, func(c HeldCorner) bool {
		return c.Was == p && (e.Start != nil && e.Start.Position == c.Now || e.End != nil && e.End.Position == c.Now)
	})
}

// CornerImage is a HeldCorner under the motions of a body that is moved, while its
// vertices in the new place are not known.
type CornerImage struct {
	corner HeldCorner
	// size sums the terms that the motions and the placement of the body worked with. moved is false while there was no motion.
	size  float64
	moved bool
}

// CornerImages are the corners of a body placed by held, before any motion.
func CornerImages(corners []HeldCorner, held r3.Transform) []CornerImage {
	var out []CornerImage
	for _, c := range corners {
		out = append(out, CornerImage{corner: c, size: sizeOf(held.Translation()) + sizeOf(c.Now)})
	}
	return out
}

// MoveCorners is images after motion.
func MoveCorners(images []CornerImage, motion r3.Transform) []CornerImage {
	if motion == r3.Identity() {
		return images
	}
	var out []CornerImage
	for _, c := range images {
		to := HeldCorner{Was: motion.Apply(c.corner.Was), Now: motion.Apply(c.corner.Now)}
		out = append(out, CornerImage{corner: to, size: c.size + sizeOf(motion.Translation()) + sizeOf(to.Now), moved: true})
	}
	return out
}

// SettleCorners gives each image the one vertex of the moved body that it names. A placement rounds the body's record and
// not the vertex it moves from, so the vertex and the image are two readings of one point. Each takes a few dozen
// operations a motion on terms no larger than size, so they differ by less than 2⁻⁴⁶ of it. An image with two vertices that
// near, or none, is dropped.
func SettleCorners(images []CornerImage, vertices []*Vertex) []HeldCorner {
	var out []HeldCorner
	for _, c := range images {
		reach := 0.0
		if c.moved {
			reach = 0x1p-46 * c.size
		}
		n := 0
		var at r3.Vec
		for _, v := range vertices {
			d := v.Position.Sub(c.corner.Now)
			if max(math.Abs(d.X), math.Abs(d.Y), math.Abs(d.Z)) <= reach {
				at = v.Position
				n++
			}
		}
		if n == 1 {
			out = append(out, HeldCorner{Was: c.corner.Was, Now: at})
		}
	}
	return out
}

func sizeOf(v r3.Vec) float64 { return math.Abs(v.X) + math.Abs(v.Y) + math.Abs(v.Z) }
