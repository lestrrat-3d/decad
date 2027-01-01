// Package toolsite reads an end face of a straight prism in the prism's own coordinates, so a round tool raised on the
// face can be built in those coordinates and placed as the prism is (agent-docs/boss-design.md §2.1).
package toolsite

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// parallelTol is the largest length of a cross product of two unit vectors that names the same line.
const parallelTol = 1e-9

// reach is the largest magnitude, in millimetres, of a record coordinate, a placement offset or a tool's centre that
// Pillar takes. Within it one float operation rounds by less than 1e-9 mm, so a centre mapped through the inverse
// placement and read against the prism's origin states the requested point as closely as a world reading does. Past it
// two large coordinates can cancel and lose the centre.
const reach = 1e6

// Site is an end face in record coordinates. The face lies Level along the prism's normal from Frame's plane. Frame
// holds the prism's own origin and the face's axes, Outward is the face's outward unit normal, and Xform places record
// coordinates in the world.
type Site struct {
	Frame   r3.Frame
	Outward r3.Vec
	Level   float64
	Xform   r3.Transform
}

// Cap returns the site of the end face of body's prism whose outward normal in the world is outward. ok is false, and
// the caller reads the face in the world, where body is no straight prism, where the face is no end of it, and where the
// world reading is already the prism's own: a prism in place on a coordinate plane.
func Cap(body *topo.Body, outward r3.Vec) (Site, bool) {
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || p.Xform == r3.Identity() && axis(p.Frame.U()) && axis(p.Frame.V()) {
		return Site{}, false
	}
	back, err := p.Xform.Inverse()
	if err != nil {
		return Site{}, false
	}
	want, n := back.ApplyDir(outward), p.Frame.N()
	if n.Cross(want).Len() > parallelTol {
		return Site{}, false
	}
	start := n.Dot(want) < 0
	level := p.Z1
	if start {
		level = p.Z0
	}
	own := p
	own.Xform = r3.Identity()
	frame, err := own.CapFrame(level, start)
	if err != nil {
		return Site{}, false
	}
	origin, err := r3.NewFrame(p.Frame.Origin(), frame.U(), frame.V())
	if err != nil {
		return Site{}, false
	}
	site := Site{Frame: origin, Outward: n, Level: level, Xform: p.Xform}
	if start {
		site.Outward = n.Scale(-1)
	}
	// Level is measured along Frame's normal, which the start cap's axes turn against the prism's.
	if origin.N().Dot(n) < 0 {
		site.Level = -level
	}
	return site, true
}

// Pillar returns a round tool's centre in Frame's coordinates and the level its sweep starts from, for the world centre
// at. The sweep starts embed behind the face and runs height + embed out of it. ok is false, and the caller reads the
// face in the world, where a coordinate is past reach or where the start level or the sweep's length is no float: a
// rounded one of either is taken as stated and moves the tool's end with no bound on it.
func (s Site) Pillar(at r3.Vec, embed, height float64) (float64, float64, float64, bool) {
	back, err := s.Xform.Inverse()
	if err != nil {
		return 0, 0, 0, false
	}
	local := s.Frame.ToLocal(back.Apply(at))
	if !within(at) || !within(s.Xform.Translation()) || !within(s.Frame.Origin()) ||
		!within(r3.Vec{X: local.X, Y: local.Y, Z: s.Level}) {
		return 0, 0, 0, false
	}
	// Outward is Frame's normal or its opposite.
	behind := embed
	if s.Outward.Dot(s.Frame.N()) < 0 {
		behind = -embed
	}
	start := s.Level - behind
	if !exactSum(s.Level, -behind, start) || !exactSum(height, embed, height+embed) {
		return 0, 0, 0, false
	}
	return local.X, local.Y, start, true
}

func within(v r3.Vec) bool {
	return math.Abs(v.X) <= reach && math.Abs(v.Y) <= reach && math.Abs(v.Z) <= reach
}

// exactSum reports whether sum is a + b with no rounding.
func exactSum(a, b, sum float64) bool {
	x, y, z := new(big.Rat).SetFloat64(a), new(big.Rat).SetFloat64(b), new(big.Rat).SetFloat64(sum)
	return x != nil && y != nil && z != nil && x.Add(x, y).Cmp(z) == 0
}

// axis reports whether v lies exactly along a coordinate axis.
func axis(v r3.Vec) bool {
	return v.X == 0 && v.Y == 0 || v.Y == 0 && v.Z == 0 || v.Z == 0 && v.X == 0
}
