package pointquery

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file reads a body with blended face edges as the body before the blend and the wedges the blend took or filled
// (agent-docs/point-containment-design.md §13).

// blendReading is a receiver's reading and its wedges.
type blendReading struct {
	from   reading
	wedges []wedgeReading
}

// wedgeReading is the band along edges of one loop of a planar face: the points over the face from its level to a depth of
// side, less than reach(t) from the blended edges, where t is the height still left to side. pieces are those edges, and
// whole is set where they are the whole loop.
type wedgeReading struct {
	into                         partMap
	level                        level
	face                         regionReading
	pieces                       loopRing
	whole                        bool
	material                     []int
	along                        *big.Rat
	capReach, side               *big.Rat
	round, fills                 bool
	nearCap, nearSide, nearSlope intervaljet.Interval
}

func readBlend(ctx context.Context, budget *proofbound.WorkBudget, source breprecord.BlendSource) (reading, error) {
	from, err := readRecord(ctx, budget, source.From)
	if _, none := from.(unread); err != nil || none {
		return unread{}, err
	}
	// The wedges are taken at the recorded edges, and a displaced receiver's bevel or round may lie that far off.
	if _, displaced := from.(*displacedReading); displaced {
		return unread{}, nil
	}
	out := blendReading{from: from}
	for _, w := range source.Wedges {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		wedge, ok, err := readWedge(budget, w, source.From.Transform())
		if err != nil || !ok {
			return unread{}, err
		}
		out.wedges = append(out.wedges, wedge)
	}
	return &out, nil
}

// readCapBlend reads a prism with chamfered cap loops.
func readCapBlend(ctx context.Context, budget *proofbound.WorkBudget, cb capblend.Payload) (reading, error) {
	if !cb.PlainChamfer() {
		return unread{}, nil
	}
	pp := prismrecord.Payload{Profile: cb.Profile, Frame: cb.Frame, Xform: cb.Xform, Z0: cb.Z0, Z1: cb.Z1,
		Z0Delta: cb.Z0Delta, Z1Delta: cb.Z1Delta, Z1Denoted: cb.Z1Denoted}
	source := breprecord.BlendSource{From: pp}
	for li := range cb.Loops() {
		for _, end := range [...]struct {
			on  bool
			set capblend.Setback
			w   breprecord.CapWedge
		}{
			{cb.StartLoops[li], cb.Start, breprecord.CapWedge{Level: pp.Z0, LevelDelta: pp.Z0Delta, Denoted: pp.Z0Denoted, Into: 1}},
			{cb.EndLoops[li], cb.End, breprecord.CapWedge{Level: pp.Z1, LevelDelta: pp.Z1Delta, Denoted: pp.Z1Denoted, Into: -1}},
		} {
			if !end.on {
				continue
			}
			if end.set.DcDelta != 0 || end.set.DsDelta != 0 {
				return unread{}, nil
			}
			end.w.Frame, end.w.Region, end.w.Loop, end.w.Dc, end.w.Ds = pp.Frame, pp.Profile, li, end.set.Dc, end.set.Ds
			source.Wedges = append(source.Wedges, end.w)
		}
	}
	return readBlend(ctx, budget, source)
}

// readWedge reports false for a wedge whose face, level or setbacks it does not read exactly, and for one along an arc that
// is not the whole loop.
func readWedge(budget *proofbound.WorkBudget, w breprecord.CapWedge, xform r3.Transform) (wedgeReading, bool, error) {
	out := wedgeReading{whole: w.Selected == nil, round: w.Round, fills: w.Fills, along: proofarith.FloatRat(w.Into),
		capReach: proofarith.FloatRat(w.Dc), side: proofarith.FloatRat(w.Ds)}
	at := w.ExactLevel()
	if at == nil || out.along == nil || out.capReach == nil || out.side == nil || out.capReach.Sign() <= 0 || out.side.Sign() <= 0 {
		return out, false, nil
	}
	var ok bool
	if out.into, ok = prismMap(w.Frame, xform); !ok {
		return out, false, nil
	}
	out.level, out.nearCap, out.nearSide = newLevel(at), nearRat(out.capReach), nearRat(out.side)
	out.nearSlope = nearRat(new(big.Rat).Quo(out.capReach, out.side))
	var err error
	if out.face, err = readRegion(budget, w.Region); err != nil || !out.face.ok {
		return out, false, err
	}
	rings := append([]loopRing{out.face.rings.outer}, out.face.rings.holes...)
	if w.Loop < 0 || w.Loop >= len(rings) || !rings[w.Loop].closed {
		return out, false, nil
	}
	out.pieces = rings[w.Loop]
	if out.whole {
		return out, true, nil
	}
	edges := out.pieces.edges
	if out.pieces.circle != nil || len(edges) != len(w.Selected) {
		return out, false, nil
	}
	out.pieces = loopRing{}
	for i, selected := range w.Selected {
		if !selected {
			continue
		}
		if edges[i].chord {
			return out, false, nil
		}
		side, err := out.face.materialSide(budget, edges[i], out.capReach)
		if err != nil || side == 0 {
			return out, false, err
		}
		out.pieces.edges, out.material = append(out.pieces.edges, edges[i]), append(out.material, side)
	}
	return out, true, nil
}

// materialSide is the side of edge's directed line that holds the face beside it: 1 for the left. It asks for one point on
// either side of the edge's middle, about half of width away, and is 0 unless just one of them is in the face.
func (r regionReading) materialSide(budget *proofbound.WorkBudget, edge ringEdge, width *big.Rat) (int, error) {
	half := big.NewRat(1, 2)
	d := edge.to.sub(edge.from)
	long := proofbound.RatSqrtUp(d.dot(d))
	length := proofarith.FloatRat(long)
	if length == nil || length.Sign() <= 0 {
		return 0, nil
	}
	step := new(big.Rat).Quo(new(big.Rat).Mul(half, width), length)
	found := 0
	for _, side := range [2]int{1, -1} {
		s := new(big.Rat).Mul(step, big.NewRat(int64(side), 1))
		q := planePoint{
			u: new(big.Rat).Sub(new(big.Rat).Add(edge.from.u, new(big.Rat).Mul(half, d.u)), new(big.Rat).Mul(s, d.v)),
			v: new(big.Rat).Add(new(big.Rat).Add(edge.from.v, new(big.Rat).Mul(half, d.v)), new(big.Rat).Mul(s, d.u)),
		}
		class, err := r.locate(budget, q)
		if err != nil {
			return 0, err
		}
		if class == regionInside {
			found += side
		} else if class != regionOutside {
			return 0, nil
		}
	}
	return found, nil
}

// locate takes the wedges from the receiver, or adds them. Wedges of one blend do not meet, so their order is free.
func (r *blendReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	at, _, err := r.from.locate(budget, p)
	for i := range r.wedges {
		if err != nil {
			return Undecided, false, err
		}
		w := &r.wedges[i]
		if (at == Outside && !w.fills) || (at == Inside && w.fills) {
			continue
		}
		var in Location
		if in, err = w.locate(budget, p); w.fills {
			at = join(at, in)
		} else {
			at = meet(at, complement(in))
		}
	}
	return at, at != Undecided && err == nil, err
}

// locate classifies p against the wedge. A point of the face's own plane, or of a wall under a blended edge, counts as in
// the wedge where the wedge meets it: what lies on its other side is the receiver's outside, or its material where the
// wedge fills a corner.
func (w *wedgeReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, error) {
	near := w.into.rounded(p)
	depth := near[2].Sub(w.level.near).Mul(nearRat(w.along))
	left, q := w.nearSide.Sub(depth), &roundedPoint{u: near[0], v: near[1]}
	if depth.Hi < 0 || left.Hi < 0 {
		return Outside, nil
	}
	if depth.Lo > 0 && left.Lo > 0 {
		at, certain, err := w.beside(budget, q, left)
		if err != nil || certain {
			return at, err
		}
	}
	local := w.into.exact(p)
	below := new(big.Rat).Sub(local[2], w.level.z)
	below.Mul(below, w.along)
	rest := new(big.Rat).Sub(w.side, below)
	if below.Sign() < 0 || rest.Sign() < 0 {
		return Outside, nil
	}
	return w.exactBeside(budget, planePoint{u: local[0], v: local[1]}, rest)
}

// nearReach encloses how far the wedge reaches from the edge where the height left is t, positive and below side.
func (w *wedgeReading) nearReach(t intervaljet.Interval) (intervaljet.Interval, bool) {
	if !w.round {
		return t.Mul(w.nearSlope), true
	}
	root, ok := w.nearSide.Sub(t).Mul(w.nearSide.Add(t)).Sqrt()
	if !ok {
		return intervaljet.Interval{}, false
	}
	return t.Sq().Div(w.nearSide.Add(root))
}

// beside classifies a point over the face by its distance from the blended edges, in floats. certain is false where the
// exact test must answer.
func (w *wedgeReading) beside(budget *proofbound.WorkBudget, q *roundedPoint, t intervaljet.Interval) (at Location, certain bool, err error) {
	reach, ok := w.nearReach(t)
	if !ok || !reach.FiniteOrdered() || !(reach.Lo > 0) {
		return Undecided, false, nil
	}
	class, err := w.face.rings.locateRounded(budget, q)
	if err != nil || q.uncertain || class == regionUndecided || class == regionBoundary {
		return Undecided, false, err
	}
	if class == regionOutside {
		return Outside, true, nil
	}
	square, plane := reach.Sq(), nearPoint{u: q.u, v: q.v}
	if w.whole {
		distance, _, ok, err := profileRing{outer: w.pieces}.nearest(budget, plane)
		switch {
		case err != nil || !ok:
			return Undecided, false, err
		case distance.Lo > square.Hi:
			return Outside, true, nil
		case distance.Hi < square.Lo:
			return Inside, true, nil
		}
		return Undecided, false, nil
	}
	outsideAll := true
	for i, edge := range w.pieces.edges {
		if err := budget.Step(); err != nil {
			return Undecided, false, err
		}
		a, b := *edge.from.near, *edge.to.near
		du, dv, wu, wv := b.u.Sub(a.u), b.v.Sub(a.v), q.u.Sub(a.u), q.v.Sub(a.v)
		along, length := wu.Mul(du).Add(wv.Mul(dv)), du.Sq().Add(dv.Sq())
		off := du.Mul(wv).Sub(dv.Mul(wu)).Mul(intervaljet.Point(float64(w.material[i])))
		bound := square.Mul(length)
		switch {
		case off.Lo > 0 && off.Sq().Hi < bound.Lo && along.Lo > 0 && along.Hi < length.Lo:
			return Inside, true, nil
		case !(off.Hi < 0 || off.Sq().Lo > bound.Hi):
			outsideAll = false
		}
	}
	return Outside, outsideAll, nil
}

// exactBeside is beside for an exact point with a height of t left, from zero to side.
func (w *wedgeReading) exactBeside(budget *proofbound.WorkBudget, q planePoint, t *big.Rat) (Location, error) {
	class, err := w.face.locate(budget, q)
	if err != nil || class == regionOutside {
		return Outside, err
	}
	if class == regionUndecided {
		return Undecided, nil
	}
	sign, touches, known, err := w.pieceSign(budget, q, t)
	switch {
	case err != nil || !known:
		return Undecided, err
	case sign > 0:
		return Outside, nil
	case class == regionBoundary && !touches:
		return Undecided, nil // the wedge reaches another edge of the face
	case sign == 0:
		return OnBoundary, nil
	}
	return Inside, nil
}

// pieceSign is the sign of q's distance from the blended edges less the wedge's reach at t. touches is set for a point on
// one of them. known is false beyond the end of a blended edge whose line is near, and where an arc's radius is no
// rational.
func (w *wedgeReading) pieceSign(budget *proofbound.WorkBudget, q planePoint, t *big.Rat) (sign int, touches, known bool, err error) {
	sign = 1 // above every piece; each return states known itself
	take := func(s int, on bool) { sign, touches = min(sign, s), touches || on }
	if c := w.pieces.circle; c != nil {
		s, on, ok := w.arcSign(*c, q, t)
		return s, on, ok, nil
	}
	for _, arc := range w.pieces.arcs {
		if err := budget.Step(); err != nil {
			return 0, false, false, err
		}
		if !arc.faces(q) {
			continue // the arc's ends are ends of its neighbours, or are read below
		}
		s, on, ok := w.arcSign(arc.disk, q, t)
		if !ok {
			return 0, false, false, nil
		}
		take(s, on)
	}
	open := false
	for i, edge := range w.pieces.edges {
		if err := budget.Step(); err != nil {
			return 0, false, false, err
		}
		if w.whole {
			d := q.sub(edge.from)
			take(w.reachSign(d.dot(d), t), d.dot(d).Sign() == 0)
		}
		if edge.chord {
			continue
		}
		d, e := edge.to.sub(edge.from), q.sub(edge.from)
		length, along := d.dot(d), d.dot(e)
		off := side(edge.from, edge.to, q)
		if length.Sign() == 0 || !w.whole && off*w.material[i] < 0 {
			continue
		}
		cross := new(big.Rat).Sub(proofbound.RatMul(d.u, e.v), proofbound.RatMul(d.v, e.u))
		s := w.reachSign(cross.Quo(proofbound.RatMul(cross, cross), length), t)
		if along.Sign() > 0 && along.Cmp(length) < 0 {
			take(s, off == 0)
		} else if !w.whole && s <= 0 {
			open = true
		}
	}
	return sign, touches, sign < 0 || !open, nil
}

// faces reports whether the ray from the arc's center through q meets the arc. The arc turns left from start to end. The
// center itself meets it everywhere.
func (a ringArc) faces(q planePoint) bool {
	past, before := side(a.center, a.start, q) >= 0, side(a.center, a.end, q) <= 0
	switch turn := side(a.center, a.start, a.end); {
	case turn > 0:
		return past && before
	case turn < 0:
		return past || before
	}
	return past // half a turn, whose ends lie on one line
}

// reachSign is the sign of the root of square less the wedge's reach where the height left is t. A chamfer reaches
// t·cap/side. A rounding reaches the d ≤ side with d² + t² = 2·side·d.
func (w *wedgeReading) reachSign(square, t *big.Rat) int {
	if !w.round {
		reach := new(big.Rat).Quo(new(big.Rat).Mul(t, w.capReach), w.side)
		return square.Cmp(reach.Mul(reach, reach))
	}
	radius := new(big.Rat).Mul(w.side, w.side)
	if square.Cmp(radius) >= 0 {
		return 1 - boolInt(square.Cmp(radius) == 0 && t.Cmp(w.side) == 0)
	}
	sum := new(big.Rat).Add(square, new(big.Rat).Mul(t, t))
	left := new(big.Rat).Mul(big.NewRat(4, 1), new(big.Rat).Mul(radius, square))
	return left.Cmp(sum.Mul(sum, sum))
}

func boolInt(b bool) int {
	if b {
		return 1
	}
	return 0
}

// arcSign is reachSign for q's distance from a circle, on is set for a point on it. ok is false for a radius that is no
// rational.
func (w *wedgeReading) arcSign(d disk, q planePoint, t *big.Rat) (sign int, on, ok bool) {
	if d.radiusSquared == nil {
		return 0, false, false
	}
	radius, ok := ratRoot(d.radiusSquared)
	if !ok {
		return 0, false, false
	}
	offset := q.sub(d.center)
	square := offset.dot(offset)
	out := square.Cmp(d.radiusSquared)
	// The distance is s·(ρ − radius) for ρ the root of square and s the sign of that difference.
	s := big.NewRat(int64(1-2*boolInt(out < 0)), 1)
	beyond := func(reach *big.Rat) int { // the sign of the distance less reach
		return surdSign(new(big.Rat).Neg(new(big.Rat).Add(reach, new(big.Rat).Mul(s, radius))), s, square)
	}
	if !w.round {
		return beyond(new(big.Rat).Quo(new(big.Rat).Mul(t, w.capReach), w.side)), out == 0, true
	}
	if at := beyond(w.side); at >= 0 {
		return 1 - boolInt(at == 0 && t.Cmp(w.side) == 0), out == 0, true
	}
	// 2·side·d − d² − t², with d² = square + radius² − 2·radius·ρ.
	two := big.NewRat(2, 1)
	constant := new(big.Rat).Mul(new(big.Rat).Mul(two, w.side), new(big.Rat).Mul(s, radius))
	constant.Neg(constant).Sub(constant, square).Sub(constant, d.radiusSquared).Sub(constant, new(big.Rat).Mul(t, t))
	linear := new(big.Rat).Add(new(big.Rat).Mul(w.side, s), radius)
	return surdSign(constant, linear.Mul(linear, two), square), out == 0, true
}

// ratRoot is the root of a square of a rational. ok is false for any other x.
func ratRoot(x *big.Rat) (*big.Rat, bool) {
	if x.Sign() < 0 {
		return nil, false
	}
	n, d := new(big.Int).Sqrt(x.Num()), new(big.Int).Sqrt(x.Denom())
	root := new(big.Rat).SetFrac(n, d)
	return root, new(big.Rat).Mul(root, root).Cmp(x) == 0
}
