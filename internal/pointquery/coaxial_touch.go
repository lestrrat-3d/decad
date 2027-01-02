package pointquery

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// This file bounds a shaft in a bore whose axes agree only within rounding (agent-docs/verification-design.md §1.1,
// "Coaxial bores"). The bore is the prism over a circular hole, of radius r between levels z0 and z1 of its own lift.
// The shaft is read through its placements and Booleans down to the prisms it was made of. Everything is measured in
// the bore's coordinates, exactly: every prism that reaches between the bore's levels stays within r + e of the bore's
// axis, and one point of the shaft between those levels lies g from the bore wall.
//
// A point inside both bodies then lies between r and r + e from the axis, so it is within e of the bore wall (the hole
// is outside the bore's body) and within e of a point outside the shaft. The witness lies g from the wall and within
// e + g of a point outside the shaft. So e + 2g bounds both the depth and the distance between the boundaries.

// coaxialMaxDepth bounds the walk from a body to the prisms it was made of.
const coaxialMaxDepth = 64

// affine is the map p → m·p + t.
type affine struct {
	m [3][3]*big.Rat
	t ratVec
}

// after is the map that applies first and then a.
func (a affine) after(first affine) affine {
	var out affine
	for i := range 3 {
		for j := range 3 {
			out.m[i][j] = dot(a.m[i], ratVec{first.m[0][j], first.m[1][j], first.m[2][j]})
		}
		out.t[i] = new(big.Rat).Add(dot(a.m[i], first.t), a.t[i])
	}
	return out
}

func (a affine) apply(p ratVec) ratVec {
	var out ratVec
	for i := range out {
		out[i] = new(big.Rat).Add(dot(a.m[i], p), a.t[i])
	}
	return out
}

func identityAffine() affine {
	var out affine
	for i := range 3 {
		for j := range 3 {
			out.m[i][j] = new(big.Rat)
		}
		out.m[i][i] = big.NewRat(1, 1)
		out.t[i] = new(big.Rat)
	}
	return out
}

// exactPrism is a prism read for this proof: its lift from (x, y, level) to the world and its levels in order. ok is
// false where the record does not hold its solid exactly.
type exactPrism struct {
	lift   affine
	z      [2]*big.Rat
	record prismrecord.Payload
}

func readExactPrism(body *topo.Body) (exactPrism, bool) {
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 || p.SurfaceResult || p.Rounded != nil ||
		prismrecord.HasInset(p) || body.PrivateShift != nil || !boolchain.WarningsMoveNoGeometry(body) {
		return exactPrism{}, false
	}
	matrix, err := massmoment.PrismRotation(p.Frame, p.Xform)
	if err != nil {
		return exactPrism{}, false
	}
	basis, err := massmoment.PlacementRotation(p.Xform)
	if err != nil {
		return exactPrism{}, false
	}
	origin, shift := exactVec(p.Frame.Origin()), exactVec(p.Xform.Translation())
	z0, z1 := ratOfFloat(min(p.Z0, p.Z1)), ratOfFloat(max(p.Z0, p.Z1))
	if !finiteRatVec(origin) || !finiteRatVec(shift) || z0 == nil || z1 == nil {
		return exactPrism{}, false
	}
	placed := affine{m: basis, t: shift}
	return exactPrism{lift: affine{m: matrix, t: placed.apply(origin)}, z: [2]*big.Rat{z0, z1}, record: p}, true
}

func ratOfFloat(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }

func ratPoint(p sectionrecord.Point2) (planePoint, bool) {
	u, v := ratOfFloat(p.U), ratOfFloat(p.V)
	return planePoint{u: u, v: v}, u != nil && v != nil
}

// sectionElement is one part of a loop: the ends of a straight piece (radius nil), or a circle that holds the piece.
type sectionElement struct {
	at     []planePoint
	radius *big.Rat
	whole  bool // the circle is the whole loop
}

// loopElements lists the parts of a loop of straight pieces and circle arcs. Every point of the loop lies on a listed
// segment or circle.
func loopElements(loop sectionrecord.LoopRecord) ([]sectionElement, bool) {
	out := make([]sectionElement, 0, len(loop.Segments))
	for _, segment := range loop.Segments {
		switch s := segment.(type) {
		case sectionrecord.LineSeg:
			start, sok := ratPoint(s.Start)
			end, eok := ratPoint(s.End)
			if !sok || !eok {
				return nil, false
			}
			var ends []planePoint
			for _, t := range []float64{s.TStart, s.TEnd} {
				if !(t >= 0 && t <= 1) {
					return nil, false
				}
				at := ratOfFloat(t)
				along := func(from, to *big.Rat) *big.Rat {
					return new(big.Rat).Add(from, proofbound.RatMul(at, new(big.Rat).Sub(to, from)))
				}
				ends = append(ends, planePoint{u: along(start.u, end.u), v: along(start.v, end.v)})
			}
			out = append(out, sectionElement{at: ends})
		case sectionrecord.CircleSeg:
			centre, ok := ratPoint(s.Center)
			r, err := s.Radius.In(units.Millimeter)
			if !ok || err != nil || !(r > 0) || math.IsInf(r, 0) {
				return nil, false
			}
			whole := len(loop.Segments) == 1 && (s.CCW && s.TStart == 0 && s.TEnd == 1 || !s.CCW && s.TStart == 1 && s.TEnd == 0)
			out = append(out, sectionElement{at: []planePoint{centre}, radius: ratOfFloat(r), whole: whole})
		case sectionrecord.ArcSeg:
			centre, cok := ratPoint(s.Center)
			start, sok := ratPoint(s.Start)
			if !cok || !sok {
				return nil, false
			}
			du, dv := new(big.Rat).Sub(start.u, centre.u), new(big.Rat).Sub(start.v, centre.v)
			r := proofbound.RatSqrtUp(new(big.Rat).Add(proofbound.RatMul(du, du), proofbound.RatMul(dv, dv)))
			if !(r > 0) || math.IsInf(r, 0) {
				return nil, false
			}
			// The arc is the pinned circle's. Its end may sit a rounding error off that circle, so the radius that
			// bounds it takes the end's too.
			end, eok := ratPoint(s.End)
			if !eok {
				return nil, false
			}
			eu, ev := new(big.Rat).Sub(end.u, centre.u), new(big.Rat).Sub(end.v, centre.v)
			r = max(r, proofbound.RatSqrtUp(new(big.Rat).Add(proofbound.RatMul(eu, eu), proofbound.RatMul(ev, ev))))
			out = append(out, sectionElement{at: []planePoint{centre}, radius: ratOfFloat(r)})
		default:
			return nil, false
		}
	}
	return out, len(out) > 0
}

// normUp is no less than the length of (a, b).
func normUp(a, b *big.Rat) float64 {
	return proofbound.RatSqrtUp(new(big.Rat).Add(proofbound.RatMul(a, a), proofbound.RatMul(b, b)))
}

// stretchUp is no less than the operator norm of the matrix with the given columns, by Gershgorin's rows of its Gram
// matrix.
func stretchUp(columns []ratVec) float64 {
	worst := new(big.Rat)
	for _, a := range columns {
		row := new(big.Rat)
		for _, b := range columns {
			row.Add(row, new(big.Rat).Abs(dot(a, b)))
		}
		if row.Cmp(worst) > 0 {
			worst = row
		}
	}
	return proofbound.RatSqrtUp(worst)
}

// boreHole is the circular hole of the bore's body that a shaft is measured against.
type boreHole struct {
	prism  exactPrism
	local  partMap // the inverse of the prism's lift
	centre planePoint
	radius *big.Rat
}

// coaxialShaft reads one shaft against one bore.
type coaxialShaft struct {
	budget  *proofbound.WorkBudget
	history History
	bore    boreHole
	excess  *big.Rat // e above, over the prisms read so far
	gap     *big.Rat // g above at the best witness, nil with none
}

// toBore carries the shaft's local points, through lift, into the bore's coordinates.
func (c *coaxialShaft) toBore(lift affine, p ratVec) ratVec {
	return c.bore.local.exact(&queryPoint{known: lift.apply(p)})
}

// column is one column of the linear part of lift followed by the bore's inverse.
func (c *coaxialShaft) column(lift affine, axis int) ratVec {
	var zero ratVec
	for i := range zero {
		zero[i] = new(big.Rat)
	}
	zero[axis] = big.NewRat(1, 1)
	return subtract(c.toBore(lift, zero), c.toBore(lift, ratVec{new(big.Rat), new(big.Rat), new(big.Rat)}))
}

// reach folds the prism at lift into excess: nothing where it misses the bore's levels, and otherwise how far past the
// bore's radius it can lie.
func (c *coaxialShaft) reach(prism exactPrism, lift affine) (bool, error) {
	elements, ok := loopElements(prism.record.Profile.Outer)
	if !ok {
		return false, nil
	}
	u, v := c.column(lift, 0), c.column(lift, 1)
	stretch := ratOfFloat(stretchUp([]ratVec{{u[0], u[1], new(big.Rat)}, {v[0], v[1], new(big.Rat)}}))
	rise := ratOfFloat(normUp(u[2], v[2]))
	var lo, hi, far *big.Rat
	for _, element := range elements {
		spread, lean := new(big.Rat), new(big.Rat)
		if element.radius != nil {
			spread.Mul(element.radius, stretch)
			lean.Mul(element.radius, rise)
		}
		for _, point := range element.at {
			for _, level := range prism.z {
				if err := c.budget.Step(); err != nil {
					return false, err
				}
				at := c.toBore(lift, ratVec{point.u, point.v, level})
				radial := ratOfFloat(normUp(new(big.Rat).Sub(at[0], c.bore.centre.u), new(big.Rat).Sub(at[1], c.bore.centre.v)))
				if radial == nil {
					return false, nil
				}
				radial.Add(radial, spread)
				if far == nil || radial.Cmp(far) > 0 {
					far = radial
				}
				if below := new(big.Rat).Sub(at[2], lean); lo == nil || below.Cmp(lo) < 0 {
					lo = below
				}
				if above := new(big.Rat).Add(at[2], lean); hi == nil || above.Cmp(hi) > 0 {
					hi = above
				}
			}
		}
	}
	if hi.Cmp(c.bore.prism.z[0]) <= 0 || lo.Cmp(c.bore.prism.z[1]) >= 0 {
		return true, nil
	}
	if past := far.Sub(far, c.bore.radius); past.Cmp(c.excess) > 0 {
		c.excess = past
	}
	return true, nil
}

// removed reports whether p may lie in one of the tools: false only where it is outside each tool's levels or the box
// of its section.
func removed(tools []placedPrism, p ratVec) bool {
	for _, tool := range tools {
		local, ok := newPartMap(tool.lift.m, tool.lift.t)
		if !ok {
			return true
		}
		at := local.exact(&queryPoint{known: p})
		if at[2].Cmp(tool.prism.z[0]) < 0 || at[2].Cmp(tool.prism.z[1]) > 0 {
			continue
		}
		elements, ok := loopElements(tool.prism.record.Profile.Outer)
		if !ok {
			return true
		}
		var lo, hi [2]*big.Rat
		for _, element := range elements {
			for _, point := range element.at {
				for axis, value := range []*big.Rat{point.u, point.v} {
					below, above := new(big.Rat).Set(value), new(big.Rat).Set(value)
					if element.radius != nil {
						below.Sub(below, element.radius)
						above.Add(above, element.radius)
					}
					if lo[axis] == nil || below.Cmp(lo[axis]) < 0 {
						lo[axis] = below
					}
					if hi[axis] == nil || above.Cmp(hi[axis]) > 0 {
						hi[axis] = above
					}
				}
			}
		}
		if !(at[0].Cmp(lo[0]) < 0 || at[0].Cmp(hi[0]) > 0 || at[1].Cmp(lo[1]) < 0 || at[1].Cmp(hi[1]) > 0) {
			return true
		}
	}
	return false
}

// placedPrism is a prism with the lift that carries it into the world.
type placedPrism struct {
	prism exactPrism
	lift  affine
}

// witness looks for a point of the prism's boundary near the bore wall, between the bore's levels and outside every
// tool, and keeps the smallest bound on its distance from the wall.
func (c *coaxialShaft) witness(prism exactPrism, lift affine, tools []placedPrism) error {
	elements, ok := loopElements(prism.record.Profile.Outer)
	if !ok {
		return nil
	}
	var points []planePoint
	for _, element := range elements {
		if element.radius == nil {
			points = append(points, element.at...)
			continue
		}
		if !element.whole {
			continue
		}
		// Rational points of the circle.
		for _, d := range [][2]int64{{5, 0}, {0, 5}, {-5, 0}, {0, -5}, {3, 4}, {-4, 3}, {-3, -4}, {4, -3}} {
			points = append(points, planePoint{
				u: new(big.Rat).Add(element.at[0].u, proofbound.RatMul(element.radius, big.NewRat(d[0], 5))),
				v: new(big.Rat).Add(element.at[0].v, proofbound.RatMul(element.radius, big.NewRat(d[1], 5))),
			})
		}
	}
	z0, z1 := c.bore.prism.z[0], c.bore.prism.z[1]
	for _, point := range points {
		if err := c.budget.Step(); err != nil {
			return err
		}
		a := c.toBore(lift, ratVec{point.u, point.v, prism.z[0]})[2]
		b := c.toBore(lift, ratVec{point.u, point.v, prism.z[1]})[2]
		from, to := a, b
		if from.Cmp(to) > 0 {
			from, to = to, from
		}
		if from.Cmp(z0) < 0 {
			from = z0
		}
		if to.Cmp(z1) > 0 {
			to = z1
		}
		if from.Cmp(to) >= 0 {
			continue
		}
		mid := new(big.Rat).Quo(new(big.Rat).Add(from, to), big.NewRat(2, 1))
		share := new(big.Rat).Quo(mid.Sub(mid, a), new(big.Rat).Sub(b, a))
		level := new(big.Rat).Add(prism.z[0], proofbound.RatMul(share, new(big.Rat).Sub(prism.z[1], prism.z[0])))
		local := ratVec{point.u, point.v, level}
		at := c.toBore(lift, local)
		if at[2].Cmp(z0) <= 0 || at[2].Cmp(z1) >= 0 || removed(tools, lift.apply(local)) {
			continue
		}
		du, dv := new(big.Rat).Sub(at[0], c.bore.centre.u), new(big.Rat).Sub(at[1], c.bore.centre.v)
		// |ρ − r| = |ρ² − r²| / (ρ + r), and ρ is not negative.
		gap := new(big.Rat).Add(proofbound.RatMul(du, du), proofbound.RatMul(dv, dv))
		gap.Sub(gap, proofbound.RatMul(c.bore.radius, c.bore.radius))
		gap.Quo(gap.Abs(gap), c.bore.radius)
		if c.gap == nil || gap.Cmp(c.gap) < 0 {
			c.gap = gap
		}
	}
	return nil
}

// resolve follows body back through the placements that made it, composing them into outer.
func (c *coaxialShaft) resolve(body *topo.Body, outer affine) (*topo.Body, affine, bool, error) {
	for range coaxialMaxDepth {
		move, moved := c.history.PlacementMove(body)
		if !moved {
			return body, outer, true, nil
		}
		if err := c.budget.SpendWork(uint64(len(body.OperationWarnings)) + 1); err != nil {
			return nil, affine{}, false, err
		}
		if body.PrivateShift != nil || !boolchain.WarningsMoveNoGeometry(body) {
			return nil, affine{}, false, nil
		}
		// A prism's own record already states its placement.
		if _, prism := body.Payload.(prismrecord.Payload); prism {
			return body, outer, true, nil
		}
		into, ok := readMotion(body.Payload, move)
		if !ok || move.Mirrored && into.det.Sign() > 0 {
			return nil, affine{}, false, nil
		}
		outer = outer.after(affine{m: into.forward, t: into.offset})
		body = move.Source
	}
	return nil, affine{}, false, nil
}

// solids walks body down to prisms that together hold it, folding each into excess and, where witnessing, taking
// witnesses from it. It reports false where it cannot read a part.
func (c *coaxialShaft) solids(body *topo.Body, outer affine, tools []placedPrism, witnessing bool, depth int) (bool, error) {
	if depth > coaxialMaxDepth {
		return false, nil
	}
	body, outer, ok, err := c.resolve(body, outer)
	if err != nil || !ok || body.PrivateShift != nil {
		return false, err
	}
	if _, isPrism := body.Payload.(prismrecord.Payload); isPrism {
		if prism, ok := readExactPrism(body); ok {
			lift := outer.after(prism.lift)
			if ok, err := c.reach(prism, lift); err != nil || !ok {
				return false, err
			}
			if witnessing {
				return true, c.witness(prism, lift, tools)
			}
			return true, nil
		}
	}
	op, inputs, ok, err := boolchain.RecordedOperands(c.budget, c.history, body)
	if err != nil || !ok {
		return false, err
	}
	switch op {
	case meshbool.OpUnion:
		for _, part := range inputs {
			if ok, err := c.solids(part, outer, tools, witnessing, depth+1); err != nil || !ok {
				return false, err
			}
		}
		return true, nil
	case meshbool.OpCut:
		// The result lies in the target. A witness must also miss the tool, which is read where it is one prism.
		tool, at, ok, err := c.resolve(inputs[1], outer)
		if err != nil {
			return false, err
		}
		if ok {
			var prism exactPrism
			if prism, ok = readExactPrism(tool); ok {
				tools = append(tools[:len(tools):len(tools)], placedPrism{prism: prism, lift: at.after(prism.lift)})
			}
		}
		return c.solids(inputs[0], outer, tools, witnessing && ok, depth+1)
	}
	return false, nil
}

// width bounds the touch of shaft in the bore. ok is false where it proves none no wider than limit.
func (b boreHole) width(budget *proofbound.WorkBudget, history History, shaft *topo.Body, limit float64) (float64, bool, error) {
	c := &coaxialShaft{budget: budget, history: history, bore: b, excess: new(big.Rat)}
	ok, err := c.solids(shaft, identityAffine(), nil, true, 0)
	if err != nil || !ok || c.gap == nil {
		return 0, false, err
	}
	sum := new(big.Rat).Add(c.excess, new(big.Rat).Add(c.gap, c.gap))
	lift := b.prism.lift.m
	stretch := ratOfFloat(stretchUp([]ratVec{
		{lift[0][0], lift[1][0], lift[2][0]}, {lift[0][1], lift[1][1], lift[2][1]}, {lift[0][2], lift[1][2], lift[2][2]},
	}))
	if stretch == nil {
		return 0, false, nil
	}
	width := proofbound.RatFloatUp(sum.Mul(sum, stretch))
	return width, width <= limit, nil
}

// CoaxialTouchWidth bounds the contact of a shaft with a circular hole of a prism about one axis up to rounding, in
// either order of a and b. It proves both that no point inside both bodies is farther than the width from either
// boundary and that the two boundaries come within it.
func CoaxialTouchWidth(ctx context.Context, history History, a, b *topo.Body, limit float64) (float64, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	for _, pair := range [2][2]*topo.Body{{a, b}, {b, a}} {
		prism, ok := readExactPrism(pair[1])
		if !ok {
			continue
		}
		local, ok := newPartMap(prism.lift.m, prism.lift.t)
		if !ok {
			continue
		}
		for _, hole := range prism.record.Profile.Holes {
			elements, ok := loopElements(hole)
			if !ok || len(elements) != 1 || !elements[0].whole {
				continue
			}
			bore := boreHole{prism: prism, local: local, centre: elements[0].at[0], radius: elements[0].radius}
			width, ok, err := bore.width(budget, history, pair[0], limit)
			if err != nil || ok {
				return width, ok, err
			}
		}
	}
	return 0, false, budget.Err()
}
