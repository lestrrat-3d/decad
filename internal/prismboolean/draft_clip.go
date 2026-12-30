package prismboolean

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// TryDraftClip reads an Intersect of a tapered body with a rectangular prism
// that acts as a half-space along the sweep as the draft of the clipped near
// section, with the new flat wall kept vertical (agent-docs/modify-design.md
// Part D §10.3a). The caller builds the record, which runs the draft's gates.
// ok is false, with a nil error, where the pair is outside that class.
func TryDraftClip(ctx context.Context, a, b topo.Payload) (draftrecord.Payload, bool, error) {
	miss := draftrecord.Payload{}
	dp, draft := a.(draftrecord.Payload)
	if !draft {
		dp, draft = b.(draftrecord.Payload)
		b = a
	}
	tool, prism := b.(prismrecord.Payload)
	if !draft || !prism || !draftClipReach(dp, tool) {
		return miss, false, nil
	}
	line, ok := draftClipSide(dp, tool.Profile)
	if !ok {
		return miss, false, nil
	}
	refusal, err := capblend.OccupiedVolumeAdmission(proofbound.NewWorkBudget(ctx), dp.Band())
	if err != nil || refusal != nil {
		// The ordinary Boolean supplies the diagnostic for a band refusal.
		return miss, false, err
	}
	profile, kept, ok := clipDraftSection(proofbound.NewWorkBudget(ctx), dp, line)
	if !ok {
		return miss, false, ctx.Err()
	}
	dp.Profile, dp.Kept = profile, kept
	return dp, true, nil
}

// draftClipReach says the tool stands on the draft's own plane and placement,
// holds no displacement, and covers both of the draft's levels.
func draftClipReach(dp draftrecord.Payload, tool prismrecord.Payload) bool {
	return !dp.HasInset() && dp.Rounded == nil && dp.Z0Delta == 0 && dp.Z1Delta == 0 &&
		tool.SectionDelta == 0 && tool.Z0Delta == 0 && tool.Z1Delta == 0 && tool.BlendKind == "" &&
		!tool.SurfaceResult && len(tool.Profile.Holes) == 0 &&
		tool.Frame == dp.Frame && tool.Xform == dp.Xform && tool.Z0 <= dp.Z0 && tool.Z1 >= dp.Z1
}

// clipLine keeps the points p with sign*(p[axis]-at) >= 0; axis 0 is u.
type clipLine struct {
	axis     int
	at, sign float64
}

// side is the exact sign of p against the line: 1 on the kept side.
func (l clipLine) side(p sectionrecord.Point2) int {
	v := p.U
	if l.axis == 1 {
		v = p.V
	}
	switch {
	case v == l.at:
		return 0
	case (v > l.at) == (l.sign > 0):
		return 1
	}
	return -1
}

// clear says p lies more than margin from the line.
func (l clipLine) clear(p sectionrecord.Point2, margin float64) bool {
	v := p.U
	if l.axis == 1 {
		v = p.V
	}
	return math.Abs(v-l.at) > proofbound.AbsSumUpper(margin, proofbound.UlpOf(v), proofbound.UlpOf(l.at))
}

// along orders points of the line in the direction a cut wall walks, which
// keeps the material on its left.
func (l clipLine) along(p sectionrecord.Point2) float64 {
	if l.axis == 0 {
		return -l.sign * p.V
	}
	return l.sign * p.U
}

// draftClipSide reads tool as an axis-parallel rectangle of the draft's plane
// with exactly one side that reaches the draft's near or far section. The
// other three lie strictly beyond both sections, so they clip nothing.
func draftClipSide(dp draftrecord.Payload, tool momentinput.Profile) (clipLine, bool) {
	rect := tool.Outer.Segments
	if len(rect) != 4 {
		return clipLine{}, false
	}
	lo, hi := [2]float64{math.Inf(1), math.Inf(1)}, [2]float64{math.Inf(-1), math.Inf(-1)}
	for _, seg := range rect {
		l, ok := seg.(sectionrecord.LineSeg)
		if !ok || !wholeRange(l.TStart, l.TEnd) || (l.Start.U == l.End.U) == (l.Start.V == l.End.V) {
			return clipLine{}, false
		}
		for _, p := range [2]sectionrecord.Point2{l.Start, l.End} {
			lo = [2]float64{min(lo[0], p.U), min(lo[1], p.V)}
			hi = [2]float64{max(hi[0], p.U), max(hi[1], p.V)}
		}
	}
	from, to := [2]float64{math.Inf(1), math.Inf(1)}, [2]float64{math.Inf(-1), math.Inf(-1)}
	include := func(u, v, reach float64) {
		from = [2]float64{min(from[0], u-reach), min(from[1], v-reach)}
		to = [2]float64{max(to[0], u+reach), max(to[1], v+reach)}
	}
	for _, profile := range [2]momentinput.Profile{dp.Profile, dp.Far} {
		for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
			for _, seg := range loop.Segments {
				switch s := seg.(type) {
				case sectionrecord.LineSeg:
					include(s.Start.U, s.Start.V, 0)
					include(s.End.U, s.End.V, 0)
				case sectionrecord.CircleSeg:
					r, err := s.Radius.In(units.Millimeter)
					if err != nil {
						return clipLine{}, false
					}
					include(s.Center.U, s.Center.V, r)
				case sectionrecord.ArcSeg:
					include(s.Center.U, s.Center.V, proofbound.AbsSumUpper(s.Start.U-s.Center.U, s.Start.V-s.Center.V))
				default:
					return clipLine{}, false
				}
			}
		}
	}
	var out clipLine
	crossing := 0
	for axis := range 2 {
		// The rectangle's low side keeps what lies above it, and its high side what lies below.
		for _, side := range [2]struct{ at, sign float64 }{{lo[axis], 1}, {hi[axis], -1}} {
			beyond := from[axis]
			if side.sign < 0 {
				beyond = to[axis]
			}
			if side.sign*(beyond-side.at) > dp.FarDelta {
				continue
			}
			out, crossing = clipLine{axis: axis, at: side.at, sign: side.sign}, crossing+1
		}
	}
	return out, crossing == 1
}

func wholeRange(t0, t1 float64) bool { return t0 == 0 && t1 == 1 || t0 == 1 && t1 == 0 }

// clipPiece is one walked segment of the clipped section.
type clipPiece struct {
	seg      sectionrecord.CurveSegment
	from, to sectionrecord.Point2
	kept     bool
}

// clipDraftSection is the draft's near section on the kept side of line, with
// the set of its walls the draft keeps vertical. Every cut point must be an
// exact float64, so each new segment is a whole segment of the carrier it came
// from. Each moving wall must be straight, and each corner of the near section
// must stay on its own side of the line up to the far end, so the far section
// of the clipped draft is the clipped far section.
func clipDraftSection(budget *proofbound.WorkBudget, dp draftrecord.Payload, line clipLine) (momentinput.Profile, map[offset2d.DraftWall]struct{}, bool) {
	miss := func() (momentinput.Profile, map[offset2d.DraftWall]struct{}, bool) {
		return momentinput.Profile{}, nil, false
	}
	near := append([]sectionrecord.LoopRecord{dp.Profile.Outer}, dp.Profile.Holes...)
	far := append([]sectionrecord.LoopRecord{dp.Far.Outer}, dp.Far.Holes...)
	if len(far) != len(near) {
		return miss()
	}
	var pieces []clipPiece
	var whole [][]clipPiece // holes the line does not reach
	for li, loop := range near {
		if len(far[li].Segments) != len(loop.Segments) {
			return miss()
		}
		walked := make([]clipPiece, len(loop.Segments))
		for i, seg := range loop.Segments {
			if budget.Step() != nil {
				return miss()
			}
			_, kept := dp.Kept[offset2d.DraftWall{Loop: li, Seg: i}]
			p, ok := walkedPiece(seg, kept)
			if !ok {
				return miss()
			}
			walked[i] = p
		}
		if circle, ok := loop.Segments[0].(sectionrecord.CircleSeg); ok {
			if len(loop.Segments) != 1 {
				return miss()
			}
			cut, side, ok := clipCircle(circle, walked[0].kept, li > 0, line)
			switch {
			case !ok:
				return miss()
			case side == 0:
				pieces = append(pieces, cut)
			case side > 0 && li > 0:
				whole = append(whole, walked)
			case li == 0:
				return miss() // the line must cross the outer loop
			}
			continue
		}
		var mine []clipPiece
		crosses, dropped := false, false
		for i, p := range walked {
			if p.from != walked[(i+len(walked)-1)%len(walked)].to {
				return miss()
			}
			if !staysOnSide(walked, i, far[li].Segments[i], line, dp.FarDelta) {
				return miss()
			}
			if arc, ok := p.seg.(sectionrecord.ArcSeg); ok {
				reach := proofbound.AbsSumUpper(arc.Start.U-arc.Center.U, arc.Start.V-arc.Center.V)
				if !p.kept || !line.clear(arc.Center, reach) {
					return miss()
				}
				if line.side(arc.Center) > 0 {
					mine = append(mine, p)
				} else {
					dropped = true
				}
				continue
			}
			from, to := line.side(p.from), line.side(p.to)
			switch {
			case from >= 0 && to >= 0 && from+to > 0:
				mine = append(mine, p)
			case from <= 0 && to <= 0 && from+to < 0:
				dropped = true
			case from == 0 && to == 0:
				return miss() // a wall on the line
			default:
				at := p.from
				switch {
				case from == 0:
				case to == 0:
					at = p.to
				default:
					var ok bool
					if at, ok = cutPoint(p.from, p.to, line); !ok {
						return miss()
					}
				}
				crosses = true
				if from > 0 {
					p.to = at
				} else {
					p.from = at
				}
				p.seg = sectionrecord.LineSeg{Start: p.from, End: p.to, TEnd: 1}
				mine = append(mine, p)
			}
		}
		switch {
		case !crosses && !dropped && li > 0:
			whole = append(whole, mine)
		case li == 0 && !crosses:
			return miss()
		default:
			pieces = append(pieces, mine...)
		}
	}
	outer, ok := stitchClip(budget, pieces, line)
	if !ok {
		return miss()
	}
	kept := map[offset2d.DraftWall]struct{}{}
	var profile momentinput.Profile
	for li, loop := range append([][]clipPiece{outer}, whole...) {
		rec := sectionrecord.LoopRecord{Segments: make([]sectionrecord.CurveSegment, len(loop))}
		for i, p := range loop {
			rec.Segments[i] = p.seg
			if p.kept {
				kept[offset2d.DraftWall{Loop: li, Seg: i}] = struct{}{}
			}
		}
		if li == 0 {
			profile.Outer = rec
		} else {
			profile.Holes = append(profile.Holes, rec)
		}
	}
	return profile, kept, true
}

// walkedPiece reads a whole recorded segment with the points its walk joins. A
// circle has none.
func walkedPiece(seg sectionrecord.CurveSegment, kept bool) (clipPiece, bool) {
	p := clipPiece{seg: seg, kept: kept}
	var t0, t1 float64
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		p.from, p.to, t0, t1 = s.Start, s.End, s.TStart, s.TEnd
	case sectionrecord.ArcSeg:
		p.from, p.to, t0, t1 = s.Start, s.End, s.TStart, s.TEnd
	case sectionrecord.CircleSeg:
		return p, math.Abs(s.TEnd-s.TStart) == 1
	default:
		return p, false
	}
	if t0 == 1 {
		p.from, p.to = p.to, p.from
	}
	return p, wholeRange(t0, t1)
}

// staysOnSide reports that the corner where walk i starts keeps its side of
// line at every level. A corner off the line moves along a straight segment to
// its far corner, so its two ends decide. A corner on the line stays there
// where its two walls are mirror images across the line and both move or both
// stay.
func staysOnSide(walked []clipPiece, i int, farSeg sectionrecord.CurveSegment, line clipLine, farDelta float64) bool {
	prev, cur := walked[(i+len(walked)-1)%len(walked)], walked[i]
	side := line.side(cur.from)
	if side == 0 {
		_, a := prev.seg.(sectionrecord.LineSeg)
		_, b := cur.seg.(sectionrecord.LineSeg)
		return a && b && prev.kept == cur.kept && mirrored(prev.from, cur.from, cur.to, line)
	}
	if prev.kept && cur.kept {
		return true // the corner does not move
	}
	far, ok := walkedPiece(farSeg, false)
	return ok && line.side(far.from) == side && line.clear(far.from, farDelta)
}

// mirrored says the rays from v to p and to q are mirror images across line.
func mirrored(p, v, q sectionrecord.Point2, line clipLine) bool {
	diff := func(a, b float64) *big.Rat {
		return new(big.Rat).Sub(proofarith.FloatRat(a), proofarith.FloatRat(b))
	}
	pu, pv := diff(p.U, v.U), diff(p.V, v.V)
	qu, qv := diff(q.U, v.U), diff(q.V, v.V)
	if line.axis == 0 {
		pu.Neg(pu)
	} else {
		pv.Neg(pv)
	}
	cross := new(big.Rat).Sub(new(big.Rat).Mul(pu, qv), new(big.Rat).Mul(pv, qu))
	dot := new(big.Rat).Add(new(big.Rat).Mul(pu, qu), new(big.Rat).Mul(pv, qv))
	return cross.Sign() == 0 && dot.Sign() > 0
}

// cutPoint is where the segment from a to b meets line, where float64 holds it
// exactly.
func cutPoint(a, b sectionrecord.Point2, line clipLine) (sectionrecord.Point2, bool) {
	p, q := [2]float64{a.U, a.V}, [2]float64{b.U, b.V}
	other := 1 - line.axis
	rise := new(big.Rat).Sub(proofarith.FloatRat(q[line.axis]), proofarith.FloatRat(p[line.axis]))
	part := new(big.Rat).Sub(proofarith.FloatRat(line.at), proofarith.FloatRat(p[line.axis]))
	v := new(big.Rat).Sub(proofarith.FloatRat(q[other]), proofarith.FloatRat(p[other]))
	v.Mul(v, part.Quo(part, rise)).Add(v, proofarith.FloatRat(p[other]))
	f, exact := v.Float64()
	var out [2]float64
	out[line.axis], out[other] = line.at, f
	return sectionrecord.Point2{U: out[0], V: out[1]}, exact
}

// clipCircle reads a whole circle against line. side is 1 or -1 where the
// circle lies clear on the kept or the removed side, and 0 where the line runs
// through its center, which cut then halves. A moving circle is not admitted.
func clipCircle(circle sectionrecord.CircleSeg, kept, hole bool, line clipLine) (clipPiece, int, bool) {
	if !kept || circle.Radius.Unit() != units.Millimeter {
		return clipPiece{}, 0, false
	}
	r, err := circle.Radius.In(units.Millimeter)
	if err != nil || !(r > 0) {
		return clipPiece{}, 0, false
	}
	if line.side(circle.Center) != 0 {
		return clipPiece{}, line.side(circle.Center), line.clear(circle.Center, r)
	}
	// The ends of the half on the kept side, in counter-clockwise order.
	c := [2]float64{circle.Center.U, circle.Center.V}
	other := 1 - line.axis
	turn := line.sign
	if line.axis == 1 {
		turn = -turn
	}
	var ends [2]sectionrecord.Point2
	for i, sign := range [2]float64{-turn, turn} {
		v, exact := new(big.Rat).Add(proofarith.FloatRat(c[other]), proofarith.FloatRat(sign*r)).Float64()
		if !exact {
			return clipPiece{}, 0, false
		}
		var p [2]float64
		p[line.axis], p[other] = line.at, v
		ends[i] = sectionrecord.Point2{U: p[0], V: p[1]}
	}
	arc := sectionrecord.ArcSeg{Center: circle.Center, Start: ends[0], End: ends[1], TEnd: 1}
	out := clipPiece{seg: arc, from: ends[0], to: ends[1], kept: true}
	if hole {
		arc.TStart, arc.TEnd = 1, 0
		out.seg, out.from, out.to = arc, ends[1], ends[0]
	}
	return out, 0, true
}

// stitchClip closes the clipped pieces into one loop with walls along line,
// which the draft keeps vertical. The cut ends must alternate along the line,
// and the loop must take every piece.
func stitchClip(budget *proofbound.WorkBudget, pieces []clipPiece, line clipLine) ([]clipPiece, bool) {
	next := make(map[sectionrecord.Point2]clipPiece, len(pieces))
	ends := make(map[sectionrecord.Point2]struct{}, len(pieces))
	for _, p := range pieces {
		if _, seen := next[p.from]; seen || p.from == p.to {
			return nil, false
		}
		next[p.from] = p
		ends[p.to] = struct{}{}
	}
	type cutEnd struct {
		at     sectionrecord.Point2
		starts bool // a cut wall starts here
	}
	var cuts []cutEnd
	for _, p := range pieces {
		if _, follows := next[p.to]; !follows {
			if line.side(p.to) != 0 {
				return nil, false
			}
			cuts = append(cuts, cutEnd{p.to, true})
		}
		if _, preceded := ends[p.from]; !preceded {
			if line.side(p.from) != 0 {
				return nil, false
			}
			cuts = append(cuts, cutEnd{p.from, false})
		}
	}
	if len(cuts) == 0 || len(cuts)%2 != 0 {
		return nil, false
	}
	slices.SortFunc(cuts, func(a, b cutEnd) int {
		switch x, y := line.along(a.at), line.along(b.at); {
		case x < y:
			return -1
		case x > y:
			return 1
		}
		return 0
	})
	for i := 0; i < len(cuts); i += 2 {
		from, to := cuts[i], cuts[i+1]
		if !from.starts || to.starts || from.at == to.at {
			return nil, false
		}
		next[from.at] = clipPiece{seg: sectionrecord.LineSeg{Start: from.at, End: to.at, TEnd: 1},
			from: from.at, to: to.at, kept: true}
	}
	loop := make([]clipPiece, 0, len(next))
	for at := pieces[0].from; len(loop) < len(next); {
		p, ok := next[at]
		if !ok || budget.Step() != nil {
			return nil, false
		}
		loop = append(loop, p)
		at = p.to
		if at == pieces[0].from {
			break
		}
	}
	return loop, len(loop) == len(next)
}
