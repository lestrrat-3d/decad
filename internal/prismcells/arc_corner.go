package prismcells

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/sketch"
)

// cornerArc is an arc that ends at a corner: out is the vector from the corner to its centre, and r2 that one's square.
type cornerArc struct {
	out [2]*big.Rat
	r2  *big.Rat
}

// arcAtCorner reads an arc whose circle may pass near the corner p. near is false where the arc itself stays clear of p:
// p is on its circle and outside its sweep, and both its ends are farther than reach. ok is false where the arc neither
// stays clear nor has exactly one end at p with the other one farther than reach. An arc whose ends are not equally far
// from its centre is never ok: Sketch reads its radius at the start, so the end is off the circle.
func arcAtCorner(arc *sketch.Arc, at [2]float64, p []*big.Rat, reach *big.Rat) (c cornerArc, near, ok bool) {
	g := arc.Geometry()
	v, ok := floatRats(g.Center.X, g.Center.Y, g.Start.X, g.Start.Y, g.End.X, g.End.Y)
	if !ok {
		return cornerArc{}, false, false
	}
	far := new(big.Rat).Mul(reach, reach)
	centre, start, end := v[:2], v[2:4], v[4:]
	atStart, atEnd := g.Start.X == at[0] && g.Start.Y == at[1], g.End.X == at[0] && g.End.Y == at[1]
	r2, radius2 := squaredGap(p, centre), squaredGap(start, centre)
	if squaredGap(end, centre).Cmp(radius2) != 0 {
		return cornerArc{}, false, false
	}
	if !atStart && !atEnd {
		off := func(q []*big.Rat) [2]*big.Rat {
			return [2]*big.Rat{new(big.Rat).Sub(q[0], centre[0]), new(big.Rat).Sub(q[1], centre[1])}
		}
		apart := radius2.Cmp(r2) == 0 && squaredGap(p, start).Cmp(far) > 0 && squaredGap(p, end).Cmp(far) > 0 &&
			!WithinSweep(off(start), off(end), off(p))
		return cornerArc{}, false, apart
	}
	other := end
	if atEnd {
		other = start
	}
	if atStart && atEnd || squaredGap(p, other).Cmp(far) <= 0 {
		return cornerArc{}, false, false
	}
	return cornerArc{out: [2]*big.Rat{new(big.Rat).Sub(centre[0], p[0]), new(big.Rat).Sub(centre[1], p[1])}, r2: r2}, true, true
}

// arcsMeetAtCorner reports whether arcs, which all end at p, meet each other and every line near p only at p, as far as
// Sketch's joining distance goes. A line through p meets the circle again as far away as twice its distance from the
// centre's foot, so it must be exactly tangent, or lean so far from the tangent that this point is farther than reach.
// Sketch can cut an arc at one of its chords, which leaves the tangent at p by at most 0.0123 (sampleParams, 256 to a
// turn), and a line must lean by more than 1/50. Two arcs must have one centre, or tangents that lean as far.
func arcsMeetAtCorner(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, arcs []cornerArc,
	at [2]float64, p []*big.Rat, reach *big.Rat, reachUp float64) (bool, error) {
	if _, err := budget.StepN(uint64(len(tags)) * uint64(len(arcs))); err != nil {
		return false, err
	}
	far := new(big.Rat).Mul(reach, reach)
	for i, a := range arcs {
		// The circle must be large against the joining distance.
		if a.r2.Cmp(new(big.Rat).Mul(far, big.NewRat(10000, 1))) <= 0 {
			return false, nil
		}
		for _, b := range arcs[:i] {
			if a.out[0].Cmp(b.out[0]) == 0 && a.out[1].Cmp(b.out[1]) == 0 {
				continue
			}
			// The chord between the two circles' common points is square to the line of the centres.
			if !leans(crossOf(a.out, b.out), a.r2, b.r2) {
				return false, nil
			}
		}
		for ent := range tags {
			line, ok := ent.(*sketch.Line)
			if !ok {
				continue
			}
			g := line.Geometry()
			if boxClearOf(g, at, reachUp) {
				continue
			}
			v, ok := floatRats(g.Start.X, g.Start.Y, g.End.X, g.End.Y)
			if !ok {
				return false, nil
			}
			along := [2]*big.Rat{new(big.Rat).Sub(v[2], v[0]), new(big.Rat).Sub(v[3], v[1])}
			toP := [2]*big.Rat{new(big.Rat).Sub(p[0], v[0]), new(big.Rat).Sub(p[1], v[1])}
			if crossOf(along, toP).Sign() != 0 {
				continue // clearOfCorner has found it farther than reach
			}
			if dot := dotOf(a.out, along); dot.Sign() != 0 && !leans(dot, a.r2, dotOf(along, along)) {
				return false, nil
			}
		}
	}
	return true, nil
}

// leans reports whether product, |a|·|b|·sin of the angle between two directions at a corner, is over a fiftieth of
// |a|·|b|, whose squares are a2 and b2.
func leans(product, a2, b2 *big.Rat) bool {
	return new(big.Rat).Mul(new(big.Rat).Mul(product, product), big.NewRat(2500, 1)).Cmp(new(big.Rat).Mul(a2, b2)) > 0
}

func dotOf(a, b [2]*big.Rat) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(a[0], b[0]), new(big.Rat).Mul(a[1], b[1]))
}

func crossOf(a, b [2]*big.Rat) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(a[0], b[1]), new(big.Rat).Mul(a[1], b[0]))
}

// WithinSweep reports whether the direction p lies strictly inside the sweep that runs counter-clockwise from the
// direction start to the direction end. All three are read from the arc's centre, and only their directions count.
func WithinSweep(start, end, p [2]*big.Rat) bool {
	switch crossOf(start, end).Sign() {
	case 1:
		return crossOf(start, p).Sign() > 0 && crossOf(p, end).Sign() > 0
	case -1:
		return crossOf(end, p).Sign() < 0 || crossOf(p, start).Sign() < 0
	}
	// Half a turn, or two equal ends, which bound no arc.
	return dotOf(start, end).Sign() < 0 && crossOf(start, p).Sign() > 0
}

// TangentCorner is the end of line that lies strictly inside arc, exactly on its circle, with line tangent there.
func TangentCorner(arc sectionrecord.ArcSeg, line sectionrecord.LineSeg) (sectionrecord.Point2, bool) {
	from := func(p sectionrecord.Point2) ([2]*big.Rat, bool) {
		v, ok := floatRats(p.U, p.V, arc.Center.U, arc.Center.V)
		if !ok {
			return [2]*big.Rat{}, false
		}
		return [2]*big.Rat{v[0].Sub(v[0], v[2]), v[1].Sub(v[1], v[3])}, true
	}
	start, okS := from(arc.Start)
	end, okE := from(arc.End)
	a, okA := from(line.Start)
	b, okB := from(line.End)
	if !okS || !okE || !okA || !okB {
		return sectionrecord.Point2{}, false
	}
	r2 := dotOf(start, start)
	if r2.Sign() == 0 || dotOf(end, end).Cmp(r2) != 0 {
		return sectionrecord.Point2{}, false
	}
	for _, c := range []struct {
		at        sectionrecord.Point2
		here, far [2]*big.Rat
	}{{line.Start, a, b}, {line.End, b, a}} {
		// The line is square to the radius where (far - here)·here = 0, and here·here = r² there.
		if dotOf(c.here, c.here).Cmp(r2) == 0 && dotOf(c.far, c.here).Cmp(r2) == 0 && dotOf(c.far, c.far).Cmp(r2) != 0 &&
			WithinSweep(start, end, c.here) {
			return c.at, true
		}
	}
	return sectionrecord.Point2{}, false
}
