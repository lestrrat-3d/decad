package revolveplan

import (
	"cmp"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// TurnedCell is one coaxial ring of a turned solid: the cylinder Outer over
// [Z0, Z1] along a frame's normal, less the cylinder Inner over the same span.
// Bored is false for a ring that reaches the axis, which has no Inner. A solid
// turned part of the way has sectors instead: Outer is then the sector's whole
// outline, between its own two radii, and Bored is false.
type TurnedCell struct {
	Z0, Z1       float64
	Outer, Inner sectionrecord.LoopRecord
	Bored        bool
}

// TurnedCells is the rings that together are exactly the solid rp denotes,
// stated in frame ref under rp's own placement, when rp is a full solid
// revolution of a section whose every edge runs along or across the axis, or
// one through whole quarter turns (quarterSweep)
// (agent-docs/prism-boolean-design.md Part G §3 "Turned solid as source prisms").
// ok=false is a silent miss: every condition is an exact comparison of recorded
// data, or the rings would hold more than limit cylinders. budget is charged
// inside the scan, and its error ends the reading.
//
// The section's boundary is one closed loop of whole lines. Between two
// neighbouring levels along the axis no line across the axis stands, so the
// boundary there is the set of lines along the axis that cover the span, and by
// parity the section fills the space between the first and second of them, the
// third and fourth, and so on. Each filled gap revolves to one ring, or to the
// sector of it between the two end planes.
func (rp Payload) TurnedCells(budget *proofbound.WorkBudget, ref r3.Frame, limit int) ([]TurnedCell, bool, error) {
	from, quarters, whole := rp.quarterSweep()
	if !rp.Full && !whole || rp.SurfaceResult || rp.OutlineDelta() != 0 || rp.SectionWhole || rp.OriginRest != (r3.Vec{}) ||
		len(rp.BlendSegs) != 0 || rp.DraftCircleCaps || rp.DraftCircleShellRoles || len(rp.Profile.Holes) != 0 {
		return nil, false, nil
	}
	ax := rp.Ax
	if ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 ||
		ax.RadialAdmitAllow != 0 || ax.Snap != (revolveaxis.SnapAllow{}) {
		return nil, false, nil
	}
	onU := (ax.DU == 1 || ax.DU == -1) && ax.DV == 0
	if onV := (ax.DV == 1 || ax.DV == -1) && ax.DU == 0; !onU && !onV {
		return nil, false, nil
	}
	// A rim turns through U×V of the frame's held axes (revolvemesh.IdealBasis),
	// while the map below states the held Frame.N(). The two are the same vector
	// only where the held normal is that product exactly.
	if !proof.DvEqual(proof.DvCross(proof.DyVec(rp.Frame.U()), proof.DyVec(rp.Frame.V())), proof.DyVec(rp.Frame.N())) {
		return nil, false, nil
	}
	// The circles about the axis are the same sets in both frames only when
	// the frames' axes are the same vectors up to order and sign.
	place, stated, err := prismplacement.ComposeExact(
		prismplacement.Operand{Frame: ref, Xform: rp.Xform}, prismplacement.Operand{Frame: rp.Frame, Xform: rp.Xform})
	if err != nil || !stated || place.Identity {
		return nil, false, nil //nolint:nilerr // Frames with no stated map have no ring reading, which is a miss.
	}
	basis, offset := place.Map.Basis(), place.Map.Translation()
	along, across, axisAt := basis.EX, basis.EY, ax.AV
	if !onU {
		along, across, axisAt = basis.EY, basis.EX, ax.AU
	}
	if along != (r3.Vec{Z: 1}) && along != (r3.Vec{Z: -1}) || !signedUnit(across) || !signedUnit(basis.EZ) {
		return nil, false, nil
	}
	// A point of the section on the side V (or U) of the axis turns from there
	// towards the axis direction crossed with it, which is ±N.
	turnTo := basis.EZ.Scale(ax.DU - ax.DV)
	center := sectionrecord.Point2{}
	var okU, okV bool
	center.U, okU = exactSum(offset.X, across.X*axisAt)
	center.V, okV = exactSum(offset.Y, across.Y*axisAt)
	if !okU || !okV {
		return nil, false, nil
	}

	spans, ok, err := turnedSpans(budget, rp.Profile.Outer.Segments, onU, limit)
	if err != nil || !ok {
		return nil, false, err
	}
	var cells []TurnedCell
	var sector sectionrecord.Sector
	for _, span := range spans {
		z0, ok0 := exactSum(offset.Z, along.Z*span.lo)
		z1, ok1 := exactSum(offset.Z, along.Z*span.hi)
		if !ok0 || !ok1 {
			return nil, false, nil
		}
		radii := make([]float64, len(span.rims))
		var above, below bool // rims on each side of the axis
		for i, rim := range span.rims {
			if err := budget.Step(); err != nil {
				return nil, false, err
			}
			r, exact := exactSum(rim, -axisAt)
			above, below = above || r > 0, below || r < 0
			if !exact || above && below {
				return nil, false, nil
			}
			radii[i] = max(r, -r)
			// A rim within the axis classification tolerance could read as
			// the axis.
			if r != 0 && radii[i] <= ax.SnapTol {
				return nil, false, nil
			}
		}
		slices.Sort(radii)
		if !rp.Full {
			start, to := across, turnTo
			if below {
				start, to = across.Scale(-1), turnTo.Scale(-1)
			}
			sector = sectorBetween(start, to, from, quarters)
			sector.Center = center
		}
		for i := 0; i < len(radii); i += 2 {
			inner, outer := radii[i], radii[i+1]
			if inner == outer {
				return nil, false, nil
			}
			cell := TurnedCell{Z0: min(z0, z1), Z1: max(z0, z1)}
			if !rp.Full {
				sector.Inner, sector.Outer = inner, outer
				if cell.Outer, ok = sector.Loop(); !ok {
					return nil, false, nil
				}
				cells = append(cells, cell)
				continue
			}
			cell.Outer, cell.Bored = circleLoop(center, outer), inner != 0
			if cell.Bored {
				cell.Inner = circleLoop(center, inner)
			}
			cells = append(cells, cell)
		}
	}
	return cells, true, nil
}

// turnedSpan is the part of a section between two neighbouring levels, and the
// across coordinate of every line along the axis that covers it.
type turnedSpan struct {
	lo, hi float64
	rims   []float64
}

// turnedSpans reads a loop of whole lines, joined end to start bit for bit and
// each along or across the axis with nonzero length, as its spans in order. The
// spans hold at most limit rims in all. Every line along the axis covers a
// span, so more lines than that miss before any span is scanned.
func turnedSpans(budget *proofbound.WorkBudget, segs []sectionrecord.CurveSegment, onU bool, limit int) ([]turnedSpan, bool, error) {
	type rim struct{ lo, hi, at float64 }
	var rims []rim
	var levels []float64
	for i, seg := range segs {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		l, ok := seg.(sectionrecord.LineSeg)
		if !ok || l.TStart != 0 || l.TEnd != 1 {
			return nil, false, nil
		}
		next, ok := segs[(i+1)%len(segs)].(sectionrecord.LineSeg)
		if !ok || next.Start != l.End {
			return nil, false, nil
		}
		a0, c0, a1, c1 := l.Start.U, l.Start.V, l.End.U, l.End.V
		if !onU {
			a0, c0, a1, c1 = c0, a0, c1, a1
		}
		if (a0 == a1) == (c0 == c1) {
			// Zero length or slanted.
			return nil, false, nil
		}
		if c0 == c1 {
			if len(rims) == limit {
				return nil, false, nil
			}
			rims = append(rims, rim{lo: min(a0, a1), hi: max(a0, a1), at: c0})
			levels = append(levels, a0, a1)
		}
	}
	slices.SortFunc(levels, cmp.Compare[float64])
	levels = slices.Compact(levels)
	if len(levels) < 2 {
		return nil, false, nil
	}
	spans, held := make([]turnedSpan, len(levels)-1), 0
	for k := range spans {
		spans[k] = turnedSpan{lo: levels[k], hi: levels[k+1]}
		for _, r := range rims {
			if err := budget.Step(); err != nil {
				return nil, false, err
			}
			if r.lo <= levels[k] && r.hi >= levels[k+1] {
				if held++; held > limit {
					return nil, false, nil
				}
				spans[k].rims = append(spans[k].rims, r.at)
			}
		}
		// A closed loop crosses each level an even number of times.
		if n := len(spans[k].rims); n == 0 || n%2 != 0 {
			return nil, false, nil
		}
	}
	return spans, true, nil
}

func circleLoop(center sectionrecord.Point2, radius float64) sectionrecord.LoopRecord {
	return sectionrecord.LoopRecord{Segments: []momentinput.CurveSegment{
		sectionrecord.CircleSeg{Center: center, Radius: units.Millimeters(radius), CCW: true, TStart: 0, TEnd: 1},
	}}
}

// signedUnit reports whether v is a coordinate axis or its reverse.
func signedUnit(v r3.Vec) bool {
	n := 0
	for _, c := range [3]float64{v.X, v.Y, v.Z} {
		if c == 1 || c == -1 {
			n++
		} else if c != 0 {
			return false
		}
	}
	return n == 1
}

// exactSum is a + b, and whether that float is the sum exactly.
func exactSum(a, b float64) (float64, bool) {
	sum := a + b
	ra, rb, rs := proof.FloatRat(a), proof.FloatRat(b), proof.FloatRat(sum)
	if ra == nil || rb == nil || rs == nil {
		return 0, false
	}
	return sum, new(big.Rat).Add(ra, rb).Cmp(rs) == 0
}

// quarterSweep reads the angles rp denotes as whole quarter turns: the quarter
// it starts at and how many it runs through, one to three. ok=false for any
// other angle, and for one whose exact value the record does not state.
func (rp Payload) quarterSweep() (from, quarters int, ok bool) {
	at := func(a revolveangle.Angle) (int64, bool) {
		if a.Span != nil || a.Rad == nil || a.Turn == nil || a.Rad.Sign() != 0 {
			return 0, false
		}
		q := new(big.Rat).Mul(a.Turn, big.NewRat(4, 1))
		return q.Num().Int64(), q.IsInt() && q.Num().IsInt64()
	}
	lo, okLo := at(rp.Den.Phi0)
	hi, okHi := at(rp.Den.Phi1)
	if !okLo || !okHi || lo < -4 || hi > 4 || hi <= lo || hi-lo > 3 {
		return 0, 0, false
	}
	return int(lo+4) % 4, int(hi - lo), true
}

// sectorBetween is the sector swept through quarters quarter turns, beginning
// at the quarter from, where start is the ray at angle zero and to the ray a
// quarter turn on. A map that turns the sweep clockwise swaps the two ends. The
// center and radii are the caller's to set.
func sectorBetween(start, to r3.Vec, from, quarters int) sectionrecord.Sector {
	ray := func(q int) sectionrecord.Point2 {
		v := [4]r3.Vec{start, to, start.Scale(-1), to.Scale(-1)}[q%4]
		return sectionrecord.Point2{U: v.X, V: v.Y}
	}
	if start.Cross(to).Z < 0 {
		return sectionrecord.Sector{First: ray(from + quarters), Last: ray(from)}
	}
	return sectionrecord.Sector{First: ray(from), Last: ray(from + quarters)}
}
