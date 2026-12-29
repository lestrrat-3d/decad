package prismcells

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/sketch"
)

// wallUlps is how many ulps of a span's largest coordinate two stored walls may stand apart and still be one wall that
// rounding split.
const wallUlps = 8

// wallsApart falsifies Sketch's answer that two line walls of a Union are one. Each operand's line runs as its CCW outer
// loop walks it, material on the left, so walls that oppose and each lie wholly to the other's right have a strip between
// them that neither operand fills. Sketch merges such walls when the strip is thinner than its tolerance. The strip is
// real where it is also wider than the operands' displacements and wallUlps. It only rejects: a false answer proves
// nothing.
func (d SceneDelta) wallsApart(budget *proofbound.WorkBudget) (bool, error) {
	var scratch carrierScratch
	for _, span := range d.shared.Spans {
		if err := budget.Step(); err != nil {
			return false, err
		}
		named, ok := span.Named.(*sketch.Line)
		if !ok {
			continue
		}
		losing, ok := span.Losing.(*sketch.Line)
		if !ok {
			continue
		}
		if opposed, ok := linesOpposed(named, losing); !ok || !opposed {
			continue
		}
		a, b := wallSegment(named), wallSegment(losing)
		scale := 0.0
		for _, p := range []sectionrecord.Point2{a.Start, a.End, b.Start, b.End} {
			scale = max(scale, math.Abs(p.U), math.Abs(p.V))
		}
		allow := proofbound.AbsSumUpper(d.carried, wallUlps*(math.Nextafter(scale, math.Inf(1))-scale))
		if liesBeyond(a, b, named, allow, &scratch) && liesBeyond(b, a, losing, 0, &scratch) {
			return true, nil
		}
	}
	return false, nil
}

func wallSegment(line *sketch.Line) sectionrecord.LineSeg {
	g := line.Geometry()
	return sectionrecord.LineSeg{
		Start: sectionrecord.Point2{U: g.Start.X, V: g.Start.Y},
		End:   sectionrecord.Point2{U: g.End.X, V: g.End.Y},
	}
}

// liesBeyond reports whether both ends of other lie strictly to the right of wall, farther from the line than allow.
func liesBeyond(wall, other sectionrecord.LineSeg, line *sketch.Line, allow float64, scratch *carrierScratch) bool {
	carrier := newLineCarrier(wall)
	for _, p := range []sectionrecord.Point2{other.Start, other.End} {
		if carrier.crossSign(p, scratch) >= 0 || pointLineDistanceUpper([2]float64{p.U, p.V}, line) <= allow {
			return false
		}
	}
	return true
}
