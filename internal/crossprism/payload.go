// Package crossprism is the common part of two extrusions whose sweeps are at right angles (agent-docs/
// cross-extrusion-design.md): its record, the gates that admit it, its body, its readings and its mesh.
//
// The record is read in three coordinates: u along the first sweep, v along the second and w across both. The first
// extrusion bounds (v, w), the second (u, w), so the body's slice at any w is a rectangle.
package crossprism

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/motionbound"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

type iv = intervaljet.Interval

func pt(x float64) iv { return intervaljet.Point(x) }

// The four sides of a slice: the two ends of v, then the two ends of u.
const (
	lowV = iota
	highV
	lowU
	highU
	sides
)

// Wall is one side of the body over a slab. A flat wall stands at At. A round one stands at At + Sign·√(Radius² − (w −
// Mid)²), a quarter of its circle at most.
type Wall struct {
	Flat    bool
	At, Mid float64
	Radius  float64
	Sign    float64
	// Error bounds how far At is from the value it stands for.
	Error float64
	// Carrier tells the source surfaces apart. Two round walls with one Carrier are parts of one cylinder.
	Carrier int
	// Faces names the operand faces the wall lies on, as places in Payload.Names.
	Faces []int
	// Pole is -1 or 1 where the wall runs level at the slab's lower or upper end, and 0 elsewhere.
	Pole int
}

// bulges reports that the material lies inside the wall's circle.
func (w Wall) bulges(side int) bool { return (w.Sign > 0) == (side == highV || side == highU) }

// Coordinate is a held coordinate with its error.
type Coordinate struct{ Value, Error float64 }

// Level is a value of w at which a wall starts, ends or passes a quarter of its circle. V and U hold, in rising order,
// where the walls below and above it stand there. Below and Above name each side's entry, or hold -1 past the body's end.
type Level struct {
	W            Coordinate
	V, U         []Coordinate
	Below, Above [sides]int
	// FlatV and FlatU name, for each gap between neighbours in V and in U, the operand faces level with W there.
	FlatV, FlatU [][]int
}

// Payload is the record of the common part.
type Payload struct {
	// Frame and Xform place the first extrusion. u runs along its sweep, v along its axis V and w along the other one.
	Frame r3.Frame
	Xform r3.Transform
	V     int
	// Slabs holds the walls between each level and the next.
	Levels []Level
	Slabs  [][sides]Wall
	// Names are the origins of the operand faces.
	Names [][]provenance.Ref
	// Delta bounds how far any held point of the outlines is from the operands' own. Moved is its part that no level's W
	// holds: how far the walls left after the clipping are displaced. The integrals enclose the levels themselves.
	Delta, Moved float64
}

// Transform is the accumulated rigid placement.
func (p Payload) Transform() r3.Transform { return p.Xform }

// Placed rebuilds the same record under the composed motion.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Xform = composed
	return Build(ctx, env, p)
}

// SurveyClass names the payload class a staged survey diagnostic reports.
func (Payload) SurveyClass() string { return "crossExtrusionPayload" }

func (p Payload) lift() prismrecord.Payload {
	return prismrecord.Payload{Frame: p.Frame, Xform: p.Xform}
}

// local puts a value for each of u, v and w in the order of the frame's axes.
func local[T any](p Payload, u, v, w T) (x, y, z T) {
	if p.V == 0 {
		return v, w, u
	}
	return w, v, u
}

func (p Payload) dir(u, v, w float64) r3.Vec {
	x, y, z := local(p, u, v, w)
	return p.lift().Dir(x, y, z)
}

// MoverRecordRadius bounds every point of the body from its record.
func (p Payload) MoverRecordRadius() float64 {
	reach := p.reach()
	return motionbound.LinearRecordRadius(p.Frame, reach, reach)
}

// reach bounds every held coordinate.
func (p Payload) reach() float64 {
	most := 0.0
	for _, l := range p.Levels {
		most = max(most, l.W.Value, -l.W.Value)
		for _, c := range [][]Coordinate{l.V, l.U} {
			most = max(most, c[len(c)-1].Value, -c[0].Value)
		}
	}
	for _, s := range p.Slabs {
		for _, w := range s {
			most = max(most, w.At+w.Radius, w.Radius-w.At)
		}
	}
	return intervaljet.Up(most)
}
