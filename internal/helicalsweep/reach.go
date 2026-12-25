package helicalsweep

import (
	"math"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

const (
	reachSteps  = 96 // samples a turn before any cut
	reachCut    = 8  // parts a kept cell is cut into
	reachLevels = 4  // how often the kept cells are cut
	reachCells  = 64 // more kept cells than this are not cut again
	// reachUnits is the number of finest cells in a turn. Every sample lies a whole number of them from an end.
	reachUnits = reachSteps * reachCut * reachCut * reachCut * reachCut
)

type interval = meshbool.FloatInterval

// turnAngle is the sine and cosine of one angle.
type turnAngle struct{ sin, cos interval }

func (p turnAngle) plus(q turnAngle) turnAngle {
	return turnAngle{sin: p.sin.Mul(q.cos).Add(p.cos.Mul(q.sin)), cos: p.cos.Mul(q.cos).Sub(p.sin.Mul(q.sin))}
}

func (p turnAngle) minus(q turnAngle) turnAngle {
	return turnAngle{sin: p.sin.Mul(q.cos).Sub(p.cos.Mul(q.sin)), cos: p.cos.Mul(q.cos).Add(p.sin.Mul(q.sin))}
}

func turnAngleOf(turns *big.Rat) turnAngle {
	s, c := coil.TurnSinCos(turns)
	return turnAngle{sin: outward(s), cos: outward(c)}
}

// reachAngles holds the first samples' angles, then for each level those of one cut.
var reachAngles = sync.OnceValue(func() [][]turnAngle {
	parts, units := int64(reachSteps), int64(reachSteps)
	var out [][]turnAngle
	for range reachLevels + 1 {
		row := make([]turnAngle, parts+1)
		for j := range row {
			row[j] = turnAngleOf(big.NewRat(int64(j), units))
		}
		out = append(out, row)
		parts, units = reachCut, units*reachCut
	}
	return out
})

// reachFrame is the placed wire in outward float intervals: how far it lies along each world axis, and points on it
// (agent-docs/sweep-design.md §18.3).
type reachFrame struct {
	origin, normal, radial, side [3]interval
	radius, rise, lead, speed    interval
	wire, turns                  interval
	legs                         [2]float64 // before the start, after the end
	ends                         [2]turnAngle
}

func newReachFrame(rec helicalpath.Record, wire b.RatInterval, place placementMap) reachFrame {
	side := rec.Side
	if rec.LeftHand {
		side = b.IvVec3Mul(side, helicalpath.Const(-1, 1))
	}
	row := func(v b.IvVec3) [3]interval { return [3]interval{outward(v[0]), outward(v[1]), outward(v[2])} }
	return reachFrame{
		origin: row(place.point(rec.Origin)), normal: row(place.vector(rec.Normal)),
		radial: row(place.vector(rec.Radial)), side: row(place.vector(side)),
		radius: outward(rec.Radius), rise: outward(rec.Rise), lead: outward(rec.Lead), speed: outward(rec.Speed),
		wire: outward(wire), turns: outwardRat(rec.TotalTurns), legs: [2]float64{rec.Before, rec.After},
		ends: [2]turnAngle{turnAngleOf(new(big.Rat)), turnAngleOf(rec.TotalTurns)},
	}
}

// sample is one place of the helix: units of 1/reachUnits turn inward from an end.
type sample struct {
	end, units int
	angle      turnAngle
}

// from is the sample further inward by an angle.
func (s sample) from(units int, by turnAngle) sample {
	if s.end == 0 {
		return sample{end: 0, units: s.units + units, angle: s.angle.plus(by)}
	}
	return sample{end: 1, units: s.units + units, angle: s.angle.minus(by)}
}

func (f *reachFrame) end(i int) sample { return sample{end: i, angle: f.ends[i]} }

func (f *reachFrame) inward(s sample) interval {
	return meshbool.FivPoint(float64(s.units)).Div(meshbool.FivPoint(reachUnits))
}

// inside reports whether s is proved to lie on the helix.
func (f *reachFrame) inside(s sample) bool { return s.units == 0 || f.inward(s).Hi <= f.turns.Lo }

func (f *reachFrame) turnAt(s sample) interval {
	if s.end == 0 {
		return f.inward(s)
	}
	return f.turns.Sub(f.inward(s))
}

// outwardAt and alongAt are world coordinate i of the unit vectors from the axis to s and along the turn there.
func (f *reachFrame) outwardAt(s sample, i int) interval {
	return s.angle.cos.Mul(f.radial[i]).Add(s.angle.sin.Mul(f.side[i]))
}

func (f *reachFrame) alongAt(s sample, i int) interval {
	return s.angle.cos.Mul(f.side[i]).Sub(s.angle.sin.Mul(f.radial[i]))
}

// disk encloses how far the wire's disk at s reaches along world axis i, or against it for sign -1. The straight leg of
// the given length past an end moves the disk along the tangent.
func (f *reachFrame) disk(s sample, i int, sign, leg float64) interval {
	p, q, n := f.outwardAt(s, i), f.alongAt(s, i), f.normal[i]
	at := f.origin[i].Add(f.radius.Mul(p)).Add(f.rise.Mul(f.turnAt(s)).Mul(n))
	if leg != 0 {
		tangent := f.radius.Mul(q).Add(f.lead.Mul(n)).Div(f.speed)
		at = at.Add(tangent.Mul(meshbool.FivPoint(leg)))
	}
	// The axis less its part along the tangent is p outward and (lead·q - radius·n)/speed across.
	across := f.lead.Mul(q).Sub(f.radius.Mul(n)).Div(f.speed)
	return at.Mul(meshbool.FivPoint(sign)).Add(f.wire.Mul(rootOfSquares(p, across)))
}

// rootOfSquares encloses √(x²+y²).
func rootOfSquares(x, y interval) interval {
	sum := x.Mul(x).Add(y.Mul(y))
	if sum.Abstains() {
		return sum
	}
	return interval{Lo: max(0, meshbool.FivNextDown(math.Sqrt(max(0, sum.Lo)))), Hi: meshbool.FivNextUp(math.Sqrt(sum.Hi))}
}

// cell is the stretch between two neighboring samples.
type cell struct{ from, to sample }

// along encloses the wire's reach along world axis i, or against it for sign -1: no point lies past the upper end, and one
// lies at or past the lower end. A turn that advances the reach leaves the largest one in the turn at that end.
//
// Between samples h apart the reach exceeds the larger of theirs by at most drop = ρ(R+a)h²/8. The wire is one screw
// motion of its first disk, so a wall point moves along the axis with a second derivative of at most ρ(R+a), where ρ is
// the axis's part across the helix axis, and its first derivative is zero where the reach is largest.
func (f *reachFrame) along(i int, sign float64) interval {
	best := f.disk(f.end(0), i, sign, 0)
	raise := func(x interval) { best = interval{Lo: max(best.Lo, x.Lo), Hi: max(best.Hi, x.Hi)} }
	raise(f.disk(f.end(0), i, sign, -f.legs[0]))
	raise(f.disk(f.end(1), i, sign, 0))
	raise(f.disk(f.end(1), i, sign, f.legs[1]))

	angles := reachAngles()
	advance := f.normal[i].Mul(meshbool.FivPoint(sign))
	var cells []cell
	split := func(from sample, level, units int) {
		row := angles[level]
		last := from
		for j := 1; j < len(row); j++ {
			if !(f.inward(last).Lo < f.turns.Hi) {
				return
			}
			next := from.from(j*units, row[j])
			cells = append(cells, cell{last, next})
			last = next
		}
	}
	units := reachUnits / reachSteps
	if !(advance.Lo >= 0) {
		split(f.end(0), 0, units)
	}
	if !(advance.Hi <= 0) || len(cells) == 0 {
		split(f.end(1), 0, units)
	}
	step := outward(b.TwoPiIv).Div(meshbool.FivPoint(reachSteps))
	bend := rootOfSquares(f.radial[i], f.side[i]).Mul(f.radius.Add(f.wire)).Div(meshbool.FivPoint(8))
	for level := 1; ; level++ {
		drop := bend.Mul(step).Mul(step)
		tops := make([]float64, len(cells))
		for k, c := range cells {
			tops[k] = math.Inf(-1)
			samples := [3]sample{c.from, c.to}
			held := samples[:2]
			if !f.inside(c.to) {
				// The cell holds the far end of the helix, which is then its last place on the helix.
				held = samples[:1]
				if f.inward(c.to).Lo <= f.turns.Hi {
					held = samples[:2]
				}
				held = append(held, f.end(1-c.to.end))
			}
			for _, s := range held {
				reach := f.disk(s, i, sign, 0)
				tops[k] = max(tops[k], reach.Add(drop).Hi)
				if f.inside(s) {
					best.Lo = max(best.Lo, reach.Lo)
				}
			}
		}
		kept, top := cells[:0], best.Hi
		for k, c := range cells {
			if !(tops[k] < best.Lo) {
				kept, top = append(kept, c), max(top, tops[k])
			}
		}
		if level > reachLevels || len(kept) > reachCells || len(kept) == 0 {
			best.Hi = top
			return best
		}
		units /= reachCut
		step = step.Div(meshbool.FivPoint(reachCut))
		cells = nil
		for _, c := range kept {
			split(c.from, level, units)
		}
	}
}

// box is the smallest float box proved to hold the wire, and how far its sides may lie outside the true box.
func (f *reachFrame) box() (r3.Vec, r3.Vec, float64, bool) {
	var lo, hi [3]float64
	bound := 0.0
	for i := range 3 {
		up, down := f.along(i, 1), f.along(i, -1)
		if up.Abstains() || down.Abstains() || b.IsNonFinite(up.Hi) || b.IsNonFinite(down.Hi) {
			return r3.Vec{}, r3.Vec{}, 0, false
		}
		lo[i], hi[i] = -down.Hi, up.Hi
		bound = max(bound, b.AbsSumUpper(up.Hi-up.Lo), b.AbsSumUpper(down.Hi-down.Lo))
	}
	bound = meshbool.FivNextUp(bound)
	return r3.NewVec(lo[0], lo[1], lo[2]), r3.NewVec(hi[0], hi[1], hi[2]), bound, !b.IsNonFinite(bound)
}

// witnesses returns points of the wire and the largest distance of one from its place: 16 on the outside of the first turn
// and of the last, and the two cap centers.
func (f *reachFrame) witnesses() ([]r3.Vec, float64) {
	var points []r3.Vec
	worst := 0.0
	add := func(s sample, off interval, leg float64) {
		var at, gap [3]float64
		for i := range 3 {
			x := f.origin[i].Add(off.Mul(f.outwardAt(s, i))).Add(f.rise.Mul(f.turnAt(s)).Mul(f.normal[i]))
			if leg != 0 {
				tangent := f.radius.Mul(f.alongAt(s, i)).Add(f.lead.Mul(f.normal[i])).Div(f.speed)
				x = x.Add(tangent.Mul(meshbool.FivPoint(leg)))
			}
			at[i] = x.Lo + (x.Hi-x.Lo)/2
			gap[i] = meshbool.FivNextUp(max(x.Hi-at[i], at[i]-x.Lo))
		}
		points = append(points, r3.NewVec(at[0], at[1], at[2]))
		worst = max(worst, b.AbsSumUpper(gap[:]...))
	}
	const every = reachSteps / 16
	row := reachAngles()[0]
	for i, leg := range [2]float64{-f.legs[0], f.legs[1]} {
		end := f.end(i)
		add(end, f.radius, leg)
		for j := 0; j < reachSteps; j += every {
			if s := end.from(j*(reachUnits/reachSteps), row[j]); f.inside(s) {
				add(s, f.radius.Add(f.wire), 0)
			}
		}
	}
	return points, worst
}
