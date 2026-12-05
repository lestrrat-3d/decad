package brepmodify

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/units"
)

// seamResultJunctions checks every junction, including both ends of each
// re-emitted segment, using the unsnapped connector for its denoted geometry.
func seamResultJunctions(hook *SeamTestHook, budget *proofbound.WorkBudget, original prismrecord.Payload, seam *prismrecord.CircleSeam,
	loops []survey2d.CornerLoop, blends []map[int]*offset2d.Blend, corners []map[int]*cbCorner,
	output momentinput.Profile, moves [][]seamMove, record prismrecord.CarrierRecord) (bool, error) {
	if len(loops) != 1 || len(blends) != 1 || len(corners) != 1 || len(output.Holes) != 0 || len(moves) != 1 {
		return false, nil
	}
	if hook != nil && hook.Assemble != nil {
		hook.Assemble(&original, &output, blends, &record)
	}
	old := original.Profile.Outer.Segments
	out := output.Outer.Segments
	walks := loops[0].Walks
	if len(out) != len(walks)+len(corners[0]) || len(moves[0]) != len(out) {
		return false, nil
	}
	var recorded, denoted []seamCurve
	appendConnector := func(ci int) bool {
		if len(recorded) >= len(out) {
			return false
		}
		c, yes := seamCurveOf(out[len(recorded)])
		if !yes || c.arc == nil {
			return false
		}
		blend := blends[0][ci]
		if blend == nil {
			return false
		}
		d, yes := seamCurveOf(blend.Connector)
		if !yes || d.arc == nil {
			return false
		}
		recorded, denoted = append(recorded, c), append(denoted, d)
		return true
	}
	for i, w := range walks {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if len(w.Segs) != 1 || w.Segs[0] != i || len(recorded) >= len(out) {
			return false, nil
		}
		cs, ce := corners[0][i], corners[0][(i+1)%len(walks)]
		if line, isLine := out[len(recorded)].(sectionrecord.LineSeg); isLine {
			if i == seam.First {
				return false, nil
			}
			j := i
			if i > seam.First {
				j++
			}
			if j >= len(old) {
				return false, nil
			}
			src, yes := old[j].(sectionrecord.LineSeg)
			if !yes {
				return false, nil
			}
			rec, yes := seamLineOf(line)
			if !yes {
				return false, nil
			}
			field := func(t float64) (seamPoint, bool) {
				switch t {
				case 0:
					return seamPointOf(src.Start)
				case 1:
					return seamPointOf(src.End)
				default:
					return seamPoint{}, false
				}
			}
			var den seamLine
			if cs == nil {
				den.start, yes = field(src.TStart)
			} else if blend := blends[0][i]; blend != nil {
				den.start, yes = seamProjection(blend.FB, src)
			} else {
				return false, nil
			}
			if !yes {
				return false, nil
			}
			if ce == nil {
				den.end, yes = field(src.TEnd)
			} else if blend := blends[0][(i+1)%len(walks)]; blend != nil {
				den.end, yes = seamProjection(blend.FA, src)
			} else {
				return false, nil
			}
			if !yes || seamPointEqual(den.start, den.end) {
				return false, nil
			}
			recorded, denoted = append(recorded, seamCurve{line: &rec}), append(denoted, seamCurve{line: &den})
			if ce != nil && !appendConnector((i+1)%len(walks)) {
				return false, nil
			}
			continue
		}
		arc, ok := out[len(recorded)].(sectionrecord.ArcSeg)
		if !ok {
			return false, nil
		}
		rec, ok := seamArcOf(arc, nil)
		if !ok || rec.reverse != (w.Th1 < w.Th0) {
			return false, nil
		}
		var den seamArc
		if i == seam.First {
			if cs == nil || ce == nil {
				return false, nil
			}
			r, err := seam.Source.Radius.In(units.Millimeter)
			rq, finite := proofbound.RatOf(r)
			if err != nil || !finite || rq.Sign() <= 0 {
				return false, nil //nolint:nilerr // An invalid carrier cannot pass the proof gate.
			}
			den, ok = seamArcOf(arc, new(big.Rat).Mul(rq, rq))
		} else {
			j := i
			if i > seam.First {
				j++
			}
			if j >= len(old) {
				return false, nil
			}
			src, isArc := old[j].(sectionrecord.ArcSeg)
			if !isArc || src.Center != arc.Center || (src.TStart > src.TEnd) != rec.reverse {
				return false, nil
			}
			c, okc := seamPointOf(src.Center)
			s, oks := seamPointOf(src.Start)
			if !okc || !oks {
				return false, nil
			}
			v := seamPointSub(s, c)
			den, ok = seamArcOf(arc, seamPointDot(v, v))
			if !ok {
				return false, nil
			}
			field := func(t float64) (seamPoint, bool) {
				switch t {
				case 0:
					return seamPointOf(src.Start)
				case 1:
					return seamPointOf(src.End)
				default:
					return seamPoint{}, false
				}
			}
			if cs == nil {
				p, yes := field(src.TStart)
				if !yes {
					return false, nil
				}
				if den.reverse {
					den.end = p
				} else {
					den.start = p
				}
			}
			if ce == nil {
				p, yes := field(src.TEnd)
				if !yes {
					return false, nil
				}
				if den.reverse {
					den.start = p
				} else {
					den.end = p
				}
			}
		}
		if !ok {
			return false, nil
		}
		// A snap changes the record, not the fillet's exact-carrier
		// convention. Its denoted feet are the original float feet.
		setStart := func(p sectionrecord.Point2) bool {
			v, yes := seamPointOf(p)
			if !yes {
				return false
			}
			if den.reverse {
				den.end = v
			} else {
				den.start = v
			}
			return true
		}
		setEnd := func(p sectionrecord.Point2) bool {
			v, yes := seamPointOf(p)
			if !yes {
				return false
			}
			if den.reverse {
				den.start = v
			} else {
				den.end = v
			}
			return true
		}
		if cs != nil && (blends[0][i] == nil || !setStart(blends[0][i].FB)) {
			return false, nil
		}
		if ce != nil && (blends[0][(i+1)%len(walks)] == nil || !setEnd(blends[0][(i+1)%len(walks)].FA)) {
			return false, nil
		}
		recorded, denoted = append(recorded, seamCurve{arc: &rec}), append(denoted, seamCurve{arc: &den})
		if ce != nil {
			if !appendConnector((i + 1) % len(walks)) {
				return false, nil
			}
		}
	}
	if len(recorded) != len(out) {
		return false, nil
	}
	if len(record.Segment) != 1 || len(record.Junction) != 1 || len(record.Segment[0]) != len(out) ||
		len(record.Junction[0]) != len(out) {
		return false, nil
	}
	for i := range recorded {
		if recorded[i].arc == nil {
			continue
		}
		if denoted[i].arc == nil {
			return false, nil
		}
		delta := math.Max(record.Junction[0][(i+len(out)-1)%len(out)], record.Junction[0][i])
		ok := seamArcCR1(*recorded[i].arc, *denoted[i].arc, record.Segment[0][i], delta, 0, 0)
		if hook != nil && hook.Arc != nil {
			hook.Arc(i, ok)
		}
		if !ok {
			return false, nil
		}
	}
	if hook != nil && hook.Pair != nil {
		for i := range recorded {
			first, second, inject := hook.Pair(i)
			if !inject {
				continue
			}
			a, oka := seamCurveOf(first)
			b, okb := seamCurveOf(second)
			if !oka || !okb {
				return false, nil
			}
			recorded[i], recorded[(i+1)%len(recorded)] = a, b
		}
	}
	for pass, curves := range [][]seamCurve{recorded, denoted} {
		for i := range curves {
			ok, err := seamCurvesClear(budget, curves[i], curves[(i+1)%len(curves)])
			if hook != nil && hook.Junction != nil {
				hook.Junction(pass == 1, i, ok, err)
			}
			if err != nil || !ok {
				return false, err
			}
		}
	}
	return true, nil
}
