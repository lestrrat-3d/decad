package slantprism

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/r3"
)

// Lifter places points of the two caps, for the build and for the mesh, so both hold a corner alike.
type Lifter struct {
	p Payload
	// Steep is an upper bound on the end's slope.
	Steep float64
	// reach is an upper bound on how far the placement stretches a length.
	reach float64
}

// Lifter reads what every lift of p shares.
func (p Payload) Lifter() Lifter {
	_, steep := p.End.Slope()
	return Lifter{p: p, Steep: steep, reach: p.Prism.LiftFactor()}
}

// End places the slanted cap's point over (u, v), a section point that lies within off of the one it stands for, with the
// bound of the held point.
func (l Lifter) End(u, v, off float64) (r3.Vec, float64, error) {
	level, bound, ok := l.p.End.At(u, v)
	if !ok {
		return r3.Vec{}, 0, fmt.Errorf(`%w: a point of the slanted cap lies out of range`, decaderr.ErrUnsupported)
	}
	return l.place(u, v, level, proofbound.AbsSumUpper(bound, off, proofbound.ProductUpper(l.Steep, off)))
}

// Flat is End for the cap on the start plane.
func (l Lifter) Flat(u, v, off float64) (r3.Vec, float64, error) {
	return l.place(u, v, l.p.Start.Z, proofbound.AbsSumUpper(off, l.p.Start.Delta))
}

func (l Lifter) place(u, v, level, local float64) (r3.Vec, float64, error) {
	held, round := l.p.Prism.LiftedVertex(u, v, level)
	total := proofbound.AbsSumUpper(proofbound.ProductUpper(l.reach, local), round)
	if proofbound.IsNonFinite(total) {
		return r3.Vec{}, 0, fmt.Errorf(`%w: a cap's point has no finite bound`, decaderr.ErrUnsupported)
	}
	return held, total, nil
}

// witnessSteps is how many parts of a full turn Witnesses divides a circular walk into, at least one per walk.
const witnessSteps = 8

// Witnesses lists points of the body, each held within allow of one: the ends of the section's walks and stations along
// its arcs, on both caps.
func (p Payload) Witnesses() (points []r3.Vec, allow float64, ok bool) {
	lifter := p.Lifter()
	add := func(u, v, off float64) bool {
		for _, lift := range [2]func(u, v, off float64) (r3.Vec, float64, error){lifter.Flat, lifter.End} {
			at, bound, err := lift(u, v, off)
			if err != nil {
				return false
			}
			points, allow = append(points, at), max(allow, bound)
		}
		return true
	}
	for _, seg := range p.Prism.Profile.Outer.Segments {
		if line, isLine := seg.(sectionrecord.LineSeg); isLine {
			from, _ := slantend.LineEnds(line)
			if from[0] == nil || from[1] == nil {
				return nil, 0, false
			}
			u, uOff, uOK := slantend.Middle(proofbound.PointInterval(from[0]))
			v, vOff, vOK := slantend.Middle(proofbound.PointInterval(from[1]))
			if !uOK || !vOK || !add(u, v, proofbound.AbsSumUpper(uOff, vOff)) {
				return nil, 0, false
			}
			continue
		}
		c, isCircular := slantend.CircularOf(seg)
		if !isCircular {
			return nil, 0, false
		}
		steps := max(1, int(math.Ceil(witnessSteps*math.Abs(c.Sweep*(c.T1-c.T0))/(2*math.Pi))))
		for i := range steps {
			x, y, onArc := c.End(c.T0 + (c.T1-c.T0)*float64(i)/float64(steps))
			if !onArc {
				return nil, 0, false
			}
			u, uOff, uOK := slantend.Middle(x)
			v, vOff, vOK := slantend.Middle(y)
			if !uOK || !vOK || !add(u, v, proofbound.AbsSumUpper(uOff, vOff)) {
				return nil, 0, false
			}
		}
	}
	return points, allow, true
}
