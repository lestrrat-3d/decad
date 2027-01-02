package meshthick

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// Pairs says which rays of Min measure a wall (agent-docs/mesh-wall-survey-design.md W1a).
type Pairs struct {
	// Normal is the body's own outward normal at the contact at, a point of triangle tri, and a proven bound in radians
	// on the angle between it and the answer. ok is false where no normal is certain.
	Normal func(tri int, at r3.Vec) (normal r3.Vec, doubt float64, ok bool)
	// Allowance is the draft allowance in radians: a ray counts only when the two surfaces it meets are proven within
	// this angle of facing each other.
	Allowance float64
	// Bound is the mesh's displacement bound in millimetres. A ball's contact within twice it of touching counts, since
	// the true surface may touch there.
	Bound float64
	// Tool is the thickness in millimetres a wall is asked about. Only a shorter ray can prove a wall thinner, so only
	// it is checked for a ball; zero checks every ray.
	Tool float64
}

// facing reports whether the surfaces at a, on triangle i, and at b, on triangle j, are proven to face each other within
// the allowance.
func (p Pairs) facing(i int, a r3.Vec, j int, b r3.Vec) bool {
	n, e, ok := p.Normal(i, a)
	if !ok {
		return false
	}
	m, f, ok := p.Normal(j, b)
	if !ok {
		return false
	}
	back := m.Scale(-1)
	sum := math.Atan2(n.Cross(back).Len(), n.Dot(back)) + e + f
	if sum != 0 {
		sum = math.Nextafter(sum+0x1p-48, math.Inf(1)) // past what the angle and the sum round off
	}
	return sum <= p.Allowance
}
