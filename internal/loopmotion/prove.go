// Package loopmotion proves that a fillet or chamfer of a complete loop keeps
// its faces when the recorded outline stands within a known distance of the
// true one, and bounds how far the blend then moves
// (agent-docs/modify-design.md Part L §5.11).
package loopmotion

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// parts is how many equal parts of the offset range the crossing angle and the
// miter balls are read over.
const parts = 16

// Input is one selected loop of a displaced outline. Loops holds every loop's
// walks, the outer loop first, one walk per recorded segment. Slack is Lemma H's
// bound h between the recorded outline and the true one. Reach is the largest
// contour setback and Height the band's height. Smooth[k] reports that junction
// k of the selected loop, at walk k's start, is tangent in the true outline.
type Input struct {
	Loops  [][]survey2d.SideWalk
	Loop   int
	Smooth []bool
	Slack  float64
	Reach  float64
	Height float64
}

// Motion bounds what the outline's displacement does to one blended loop. Shift
// is how far any point of the contour, at any height, lies from its true point.
// Volume bounds the symmetric difference of the two bands and Strip the band's
// own volume. Seam bounds the change of a corner seam's length and Turn the
// turn of a patch's normal. Radius is how far the band's radius is from its
// recorded one; only Parallel sets it.
type Motion struct {
	Shift, Volume, Strip, Reach, Seam, Turn, Radius float64
}

// Parallel is the motion of a fillet of radius r along a whole loop of right-angle
// or tangent corners when the true body has every wall moved along its
// normal by at most inset, and the fillet's radius changed by as much
// (agent-docs/modify-design.md §3.1f). No normal turns. A miter moves by at most √2
// times the inset, so twice the inset bounds every shift. ok is false for a wall
// that is no line, arc or circle.
func Parallel(walks []survey2d.SideWalk, inset, r float64) (Motion, bool) {
	p := &proof{in: Input{Reach: r, Height: r}, h: proofbound.ProductUpper(2, inset)}
	p.shift = p.h
	for _, w := range walks {
		own, ok := newWall(w.SegmentWalk)
		if !ok {
			return Motion{}, false
		}
		p.own = append(p.own, own)
	}
	out := p.motion()
	out.Turn, out.Radius = 0, inset
	return out, !proofbound.IsNonFinite(out.Volume) && !proofbound.IsNonFinite(out.Strip)
}

type cornerKind int

const (
	miter cornerKind = iota + 1
	reflex
	tangent
)

// corner is what the proof knows about one junction of the selected loop.
type corner struct {
	kind cornerKind
	pair pair
	sine float64
	ball float64 // the radius ρ the sine holds in, +Inf between two lines
	move float64 // D
	turn float64 // the sum of the two walls' tilts
	seam float64
}

type proof struct {
	in      Input
	budget  *proofbound.WorkBudget
	h       float64
	walls   [][]wall
	own     []wall
	corners []corner
	contour []stretch
	conn    []stretch
	round   float64 // how far a held contour point lies from its exact one
	shift   float64
	margin  float64 // what a gap must keep beyond the reach
	need    float64
}

// Prove runs §5.11's conditions. why is the reason for a refusal, "" when the
// blend is proven. err is a budget or context error.
func Prove(budget *proofbound.WorkBudget, in Input) (Motion, string, error) {
	p := &proof{in: in, budget: budget, h: in.Slack}
	if proofbound.IsNonFinite(in.Slack) || !(in.Slack >= 0) || !(in.Reach > 0) || in.Loop < 0 || in.Loop >= len(in.Loops) {
		return Motion{}, whyRecord, nil
	}
	spread := 0.0
	for _, loop := range in.Loops {
		walls := make([]wall, len(loop))
		for i, w := range loop {
			if err := survey2d.WallBudgetStep(budget); err != nil {
				return Motion{}, "", err
			}
			var ok bool
			if walls[i], ok = newWall(w.SegmentWalk); !ok {
				return Motion{}, whyRecord, nil
			}
			spread = max(spread, walls[i].spread)
		}
		p.walls = append(p.walls, walls)
	}
	p.h = proofbound.AbsSumUpper(p.h, spread)
	p.own = p.walls[in.Loop]
	for _, w := range p.own {
		if !w.line && w.sense > 0 && !(in.Reach < down(w.radiusLo-p.h)) {
			return Motion{}, whyArc, nil
		}
	}
	if len(p.own) == 0 || len(p.own) == 1 && !p.own[0].closed {
		return Motion{}, whyRecord, nil
	}
	if !p.own[0].closed {
		if len(in.Smooth) != len(p.own) {
			return Motion{}, whyRecord, nil
		}
		for k := range p.own {
			c, why, err := p.readCorner(k)
			if err != nil || why != "" {
				return Motion{}, why, err
			}
			p.corners = append(p.corners, c)
		}
	}
	largest := 0.0
	for _, w := range p.own {
		largest = max(largest, w.carrierShift(p.h, in.Reach))
	}
	for _, c := range p.corners {
		largest = max(largest, c.move)
	}
	p.shift = proofbound.ProductUpper(3, proofbound.AbsSumUpper(p.h, largest))
	if why := p.layOut(); why != "" {
		return Motion{}, why, nil
	}
	p.margin = proofbound.AbsSumUpper(p.round, proofbound.ProductUpper(2, proofbound.AbsSumUpper(p.shift, p.h)))
	p.need = proofbound.AbsSumUpper(in.Reach, p.margin)
	for _, run := range []func() (string, error){p.contourClear, p.connectorsClear, p.mitersClear} {
		if why, err := run(); err != nil || why != "" {
			return Motion{}, why, err
		}
	}
	return p.motion(), "", nil
}

const (
	whyRecord = `the outline has no usable bound between its recorded and its true walls`
	whyArc    = `the blend reaches the centre of a rounded wall`
	whyCorner = `two walls meet at a corner too close to tangent for the blend to be located`
	whyShort  = `a wall beside the blend is used up`
	whyClose  = `another wall is too close to the blend`
)

func (p *proof) prev(k int) int { return (k + len(p.own) - 1) % len(p.own) }

// readCorner is sections 4 and 5: the corner's kind, which the true outline
// shares, and how far its blend point moves.
func (p *proof) readCorner(k int) (corner, string, error) {
	prev, cur := p.own[p.prev(k)], p.own[k]
	if prev.b[0].Cmp(cur.a[0]) != 0 || prev.b[1].Cmp(cur.a[1]) != 0 {
		return corner{}, whyRecord, nil
	}
	T, h := p.in.Reach, p.h
	c := corner{pair: newPair(prev, cur), ball: math.Inf(1)}
	c.turn = proofbound.AbsSumUpper(prev.tilt(h), cur.tilt(h))
	straight := proofbound.AbsSumUpper(h, proofbound.ProductUpper(T, c.turn))
	if p.in.Smooth[k] {
		c.kind, c.move = tangent, straight
		return c, "", nil
	}
	a, b := prev.tangent(c.pair.corner), cur.tangent(c.pair.corner)
	turn := a.cross(b).Sign()
	if turn == 0 {
		return corner{}, whyCorner, nil
	}
	if turn < 0 {
		c.kind, c.move, c.sine = reflex, straight, sineOf(a, b)
		if !(c.turn <= c.sine/2) {
			return corner{}, whyCorner, nil
		}
		for _, w := range [2]wall{prev, cur} {
			if !w.line {
				c.ball = min(c.ball, down(down(c.sine/2)*w.radiusLo))
			}
		}
		return c, "", nil
	}
	c.kind, c.sine = miter, 1
	if prev.line && cur.line {
		c.sine = c.pair.sine(interval{})
	} else {
		reach := rat(T)
		for i := range int64(parts) {
			if err := survey2d.WallBudgetStep(p.budget); err != nil {
				return corner{}, "", err
			}
			t := proofbound.IntervalOwned(new(big.Rat).Mul(reach, big.NewRat(i, parts)),
				new(big.Rat).Mul(reach, big.NewRat(i+1, parts)))
			c.sine = min(c.sine, c.pair.sine(t))
		}
	}
	// Half of the sine pays for the curvature inside the ball.
	bend, normal := 0.0, c.turn
	for _, w := range [2]wall{prev, cur} {
		if !w.line {
			bend = proofbound.AbsSumUpper(bend, proofbound.DivUpper(halfPi, w.movedLo(T)))
		}
	}
	if bend > 0 {
		c.sine = down(c.sine / 2)
		c.ball = down(c.sine / bend)
	}
	if !(c.sine > 0) || !(c.turn <= c.sine/2) {
		return corner{}, whyCorner, nil
	}
	qa, qb := prev.carrierShift(h, T), cur.carrierShift(h, T)
	c.move = proofbound.AbsSumUpper(proofbound.DivUpper(proofbound.AbsSumUpper(qa, qb), c.sine), min(qa, qb))
	twice := proofbound.ProductUpper(2, c.move)
	if !(twice <= c.ball) {
		return corner{}, whyCorner, nil
	}
	for _, w := range [2]wall{prev, cur} {
		if w.line && !(twice <= w.lengthLo/4) {
			return corner{}, whyCorner, nil
		}
		if !w.line {
			normal = proofbound.AbsSumUpper(normal, proofbound.DivUpper(
				proofbound.ProductUpper(halfPi, proofbound.AbsSumUpper(c.move, h)), down(w.movedLo(T)-h)))
		}
	}
	// The seam's velocity solves two unit-rate equations whose normals turn by
	// at most normal, so it changes by at most 6·normal/sine².
	c.seam = proofbound.DivUpper(proofbound.ProductUpper(proofbound.ProductUpper(6, T), normal), down(c.sine*c.sine))
	return c, "", nil
}

// layOut places the contour at the full reach and is condition 1: each wall
// keeps a foot interval longer than its two feet can move.
func (p *proof) layOut() string {
	T := p.in.Reach
	reach := rat(T)
	n := len(p.own)
	p.conn = make([]stretch, n)
	if p.own[0].closed {
		s := stretchOf(p.own[0].walk)
		s.r -= float64(p.own[0].sense) * T
		p.contour = []stretch{s}
		p.round = p.slop(s.c, s.r)
		return ""
	}
	held := func(b boxPoint) [2]float64 {
		q, bound := b.held()
		p.round = max(p.round, bound)
		return q
	}
	starts, ends := make([][2]float64, n), make([][2]float64, n)
	for k, c := range p.corners {
		i := p.prev(k)
		if c.kind == miter {
			at, ok := c.pair.at(reach)
			if !ok {
				return whyCorner
			}
			ends[i] = held(at)
			starts[k] = ends[i]
			continue
		}
		foot := func(w wall) (boxPoint, bool) {
			normal := w.tangent(c.pair.corner).left()
			size, ok := sqrtRat(normal.dot(normal))
			if !ok {
				return boxPoint{}, false
			}
			step, ok := proofbound.IntervalQuo(point(reach), size)
			return c.pair.corner.box().add(along(normal, step)), ok
		}
		a, okA := foot(p.own[i])
		b, okB := foot(p.own[k])
		if !okA || !okB {
			return whyCorner
		}
		ends[i], starts[k] = held(a), held(b)
		if c.kind == reflex {
			centre := [2]float64{p.own[k].walk.StartU, p.own[k].walk.StartV}
			p.conn[k] = arcStretch(ends[i], starts[k], centre, T, -1)
		}
	}
	size := 0.0
	for i, w := range p.own {
		if w.line {
			p.contour = append(p.contour, stretch{line: true, p: starts[i], q: ends[i]})
			size = max(size, p.slop(starts[i], 0), p.slop(ends[i], 0))
			continue
		}
		c := [2]float64{w.walk.CU, w.walk.CV}
		r := w.walk.Radius - float64(w.sense)*T
		p.contour = append(p.contour, arcStretch(starts[i], ends[i], c, r, w.sense))
		size = max(size, p.slop(c, r))
	}
	// An arc's held radius and split points add their own rounding, and its
	// bearings follow held ends.
	p.round = proofbound.AbsSumUpper(proofbound.ProductUpper(4, p.round), size)
	for i, w := range p.own {
		chord := math.Hypot(ends[i][0]-starts[i][0], ends[i][1]-starts[i][1])
		kept := down(chord*(1-0x1p-40) - 2*p.round)
		if w.line {
			if (ends[i][0]-starts[i][0])*(w.walk.EndU-w.walk.StartU)+(ends[i][1]-starts[i][1])*(w.walk.EndV-w.walk.StartV) <= 0 {
				return whyShort
			}
		} else {
			kept = down(kept * down(w.radiusLo/p.contour[i].r) * (1 - 0x1p-40))
		}
		if !(kept > proofbound.AbsSumUpper(p.footMotion(w, p.corners[i]), p.footMotion(w, p.corners[(i+1)%n]))) {
			return whyShort
		}
	}
	return ""
}

func (p *proof) slop(c [2]float64, r float64) float64 {
	spread := 0.0
	for _, w := range p.own {
		spread = max(spread, w.spread)
	}
	return proofbound.AbsSumUpper(spread,
		proofbound.ProductUpper(0x1p-48, proofbound.AbsSumUpper(c[0], c[1], r, p.in.Reach)))
}

// footMotion is Lemma 3: how far a corner's foot moves along wall w.
func (p *proof) footMotion(w wall, c corner) float64 {
	h, T := p.h, p.in.Reach
	if w.line {
		return proofbound.AbsSumUpper(c.move, proofbound.ProductUpper(1.5, h), proofbound.ProductUpper(T, w.tilt(h)))
	}
	ratio := proofbound.DivUpper(proofbound.RatFloatUp(w.radius.Hi), down(w.movedLo(T)-h))
	return proofbound.AbsSumUpper(h, proofbound.ProductUpper(
		proofbound.ProductUpper(halfPi, ratio), proofbound.AbsSumUpper(c.move, h)))
}

// eachWall calls visit for every wall on every loop.
func (p *proof) eachWall(visit func(l, m int, w wall) (bool, error)) (string, error) {
	for l, loop := range p.walls {
		for m, w := range loop {
			ok, err := visit(l, m, w)
			if err != nil {
				return "", err
			}
			if !ok {
				return whyClose, nil
			}
		}
	}
	return "", nil
}

// contourClear is condition 2 for the moved walls: no wall enters a ball of
// radius T along them. Next to a shared corner only the part each rule leaves
// open is measured.
func (p *proof) contourClear() (string, error) {
	n := len(p.own)
	for i, piece := range p.contour {
		why, err := p.eachWall(func(l, m int, w wall) (bool, error) {
			if l == p.in.Loop && m == i {
				return true, nil
			}
			other := stretchOf(w.walk)
			var after, before *corner // the corner m shares at i's end and at i's start
			if l == p.in.Loop && m == (i+1)%n {
				after = &p.corners[m]
			}
			if l == p.in.Loop && i == (m+1)%n {
				before = &p.corners[i]
			}
			return p.pairClear(piece, other, after, before)
		})
		if err != nil || why != "" {
			return why, err
		}
	}
	return "", nil
}

func (p *proof) pairClear(piece, other stretch, after, before *corner) (bool, error) {
	// piece ends at after, where other starts; it starts at before, where
	// other ends.
	cut := func(s stretch, start, end *corner, kind cornerKind) (stretch, bool) {
		var from, to float64
		if start != nil && start.kind == kind {
			from = s.lengths(start.ball)
		}
		if end != nil && end.kind == kind {
			to = s.lengths(end.ball)
		}
		return s.cut(from, to)
	}
	piece, ok := cut(piece, before, after, miter)
	if !ok {
		return true, nil
	}
	if other, ok = cut(other, after, before, reflex); !ok {
		return true, nil
	}
	smoothEnd := after != nil && after.kind == tangent
	smoothStart := before != nil && before.kind == tangent
	switch {
	case smoothEnd && smoothStart:
		return false, nil
	case !smoothEnd && !smoothStart:
		return apart(p.budget, piece, other, p.need)
	}
	// Lemma 4: near parts of both walls clear each other, so each far part is
	// measured against the whole of the other.
	far := func(s stretch, atEnd bool) (stretch, bool) {
		if atEnd {
			return s.cut(0, s.near())
		}
		return s.cut(s.near(), 0)
	}
	if rest, left := far(piece, smoothEnd); left {
		if ok, err := apart(p.budget, rest, other, p.need); err != nil || !ok {
			return false, err
		}
	}
	if rest, left := far(other, smoothStart); left {
		return apart(p.budget, piece, rest, p.need)
	}
	return true, nil
}

// connectorsClear is condition 2 for the arcs about reflex corners.
func (p *proof) connectorsClear() (string, error) {
	for k, c := range p.corners {
		if c.kind != reflex {
			continue
		}
		i := p.prev(k)
		for _, w := range [2]wall{p.own[i], p.own[k]} {
			if !w.line && !(p.in.Reach < down(w.radiusLo-p.h)) && !c.withinQuarterTurn() {
				return whyClose, nil
			}
		}
		why, err := p.eachWall(func(l, m int, w wall) (bool, error) {
			other := stretchOf(w.walk)
			if l == p.in.Loop {
				var from, to float64
				if m == k {
					from = other.near()
				}
				if m == i {
					to = other.near()
				}
				var left bool
				if other, left = other.cut(from, to); !left {
					return true, nil
				}
			}
			return apart(p.budget, p.conn[k], other, p.need)
		})
		if err != nil || why != "" {
			return why, err
		}
	}
	return "", nil
}

// withinQuarterTurn reports that the true corner turns by at most π/2.
func (c corner) withinQuarterTurn() bool {
	a, b := c.pair.prev.tangent(c.pair.corner), c.pair.cur.tangent(c.pair.corner)
	d := a.dot(b)
	if d.Sign() <= 0 {
		return false
	}
	q := new(big.Rat).Mul(d, d)
	q.Quo(q, new(big.Rat).Mul(a.dot(a), b.dot(b)))
	return proofbound.RatSqrtDown(q) >= c.turn
}

// mitersClear is condition 3: no third wall enters a ball about a miter's
// crossing at any offset.
func (p *proof) mitersClear() (string, error) {
	T := p.in.Reach
	margin := p.margin
	for k, c := range p.corners {
		if c.kind != miter {
			continue
		}
		speed := proofbound.DivUpper(2, c.sine)
		dot := func(q [2]float64) stretch { return stretch{line: true, p: q, q: q} }
		corner := dot([2]float64{p.own[k].walk.StartU, p.own[k].walk.StartV})
		var along [parts][2]float64
		ready := false
		why, err := p.eachWall(func(l, m int, w wall) (bool, error) {
			if l == p.in.Loop && (m == k || m == p.prev(k)) {
				return true, nil
			}
			other := stretchOf(w.walk)
			quick := proofbound.AbsSumUpper(proofbound.ProductUpper(T, proofbound.AbsSumUpper(1, speed)), margin)
			if ok, err := apart(p.budget, corner, other, quick); ok || err != nil {
				return ok, err
			}
			if !ready {
				reach := rat(T)
				for i := range int64(parts) {
					at, ok := c.pair.at(new(big.Rat).Mul(reach, big.NewRat(i, parts)))
					if !ok {
						return false, nil
					}
					q, bound := at.held()
					if !(bound <= p.round) {
						return false, nil
					}
					along[i] = q
				}
				ready = true
			}
			step := proofbound.DivUpper(T, parts)
			for i := range parts {
				need := proofbound.AbsSumUpper(proofbound.ProductUpper(step, float64(i+1)),
					proofbound.ProductUpper(step, speed), margin)
				if ok, err := apart(p.budget, dot(along[i]), other, need); err != nil || !ok {
					return false, err
				}
			}
			return true, nil
		})
		if err != nil || why != "" {
			return why, err
		}
	}
	return "", nil
}

// motion is section 7's charges.
func (p *proof) motion() Motion {
	T, h := p.in.Reach, p.h
	out := Motion{Shift: p.shift, Reach: proofbound.AbsSumUpper(T, h)}
	// The longest signed level of the distance to the loop.
	perimeter := proofbound.ProductUpper(proofbound.ProductUpper(4*halfPi, out.Reach), float64(len(p.corners)))
	tilt, tightest := 0.0, T
	for _, w := range p.own {
		tilt = max(tilt, w.tilt(h))
		if w.line {
			perimeter = proofbound.AbsSumUpper(perimeter, proofbound.RatFloatUp(w.length.Hi))
			continue
		}
		turn := proofbound.UpRound(math.Abs(w.walk.Th1-w.walk.Th0) * (1 + 0x1p-40))
		perimeter = proofbound.AbsSumUpper(perimeter, proofbound.ProductUpper(turn,
			proofbound.AbsSumUpper(proofbound.RatFloatUp(w.radius.Hi), out.Reach)))
		tightest = min(tightest, w.movedLo(T))
	}
	out.Volume = proofbound.ProductUpper(proofbound.ProductUpper(p.in.Height, proofbound.ProductUpper(2, h)), perimeter)
	out.Strip = proofbound.ProductUpper(proofbound.ProductUpper(p.in.Height, out.Reach), perimeter)
	for _, c := range p.corners {
		out.Seam = max(out.Seam, c.seam)
	}
	out.Turn = proofbound.AbsSumUpper(tilt, proofbound.DivUpper(proofbound.ProductUpper(halfPi, p.shift), down(tightest)))
	return out
}
