package prismshell

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

type circleSeg = sectionrecord.CircleSeg

type curveSegment = sectionrecord.CurveSegment

type lineSeg = sectionrecord.LineSeg

type loopRecord = sectionrecord.LoopRecord

// planePoint is the evaluator's plane-local coordinate. Point2 is its public
// spelling; both share one underlying struct, so a value assigns either way.
type planePoint = sectionrecord.Point2

type profileRecord = momentinput.Profile

// PocketShellBand records the rounded transition below an exact rectangular
// blind pocket or across a coaxial counterbore shoulder. A blind pocket has
// an outward-rounded side ring and a square cap ring; its four circular side
// walks collapse to sphere poles. A counterbore has a quarter-torus side ring
// and a circular cap ring.
type PocketShellBand struct {
	Outer, Pocket, Inner BossRect
	Round                *CounterboreShellRound
	Rounded              profileRecord
	// More holds the further blind pockets of the same depth, beside the one Pocket, Rounded and FloorFace state.
	More             []PocketShellSite
	Z0, FloorZ, TopZ float64
	LowerZ, T        float64
	// CavityBottomZ and CavityTopZ are the levels of the cavity round a blind
	// pocket: Z0+T above a kept bottom and TopZ-T below a kept top, Z0 and TopZ
	// where the cavity is open there. A counterbore states neither.
	CavityBottomZ, CavityTopZ float64
	FloorFace                 int
	// OuterFaceCount is the number of leading record faces on the outside, and
	// Closed reports a cavity with no opening.
	OuterFaceCount int
	Closed         bool
	Frame          r3.Frame
}

// PocketShellSite is one pocket of a PocketShellBand: its outline, the outline moved outward by the wall, and the
// record face of its floor.
type PocketShellSite struct {
	Pocket    BossRect
	Rounded   profileRecord
	FloorFace int
}

// Sites returns every pocket of the band, the one in Pocket first. A counterbore has one.
func (b *PocketShellBand) Sites() []PocketShellSite {
	return append([]PocketShellSite{{Pocket: b.Pocket, Rounded: b.Rounded, FloorFace: b.FloorFace}}, b.More...)
}

// CapProfile returns the profile of the cap ring round site.
func (b *PocketShellBand) CapProfile(site PocketShellSite) profileRecord {
	if b.Round != nil {
		return b.Round.Large.Outer
	}
	return site.Pocket.Profile()
}

// CapOutward reports whether the cap ring rounds outward.
func (b *PocketShellBand) CapOutward() bool {
	return b.Round == nil || b.Round.Sign > 0
}

// CounterboreShellRound is the source-authenticated two-level through bore.
// Its shell uses PocketShellBand's whole-circle fillet between the larger
// bore's shoulder and the new cavity wall. Sign points from the kept far cap
// toward the removed cap in the producer's frame.
type CounterboreShellRound struct {
	Small, Large       RoundBossCircle
	Plate, Inset       BossRect
	FarZ, StepZ, NearZ float64
	Sign, T            float64
	Center             planePoint
	Frame              r3.Frame
}

// CounterboreHoleCircle reads the single hole of a profile as a whole circle.
func CounterboreHoleCircle(ctx context.Context, p profileRecord) (RoundBossCircle, bool, error) {
	if len(p.Holes) != 1 {
		return RoundBossCircle{}, false, nil
	}
	loop, err := offset2d.ReverseLoopRecordContext(ctx, p.Holes[0])
	if err != nil {
		return RoundBossCircle{}, false, err
	}
	c, ok := RecordedBossCircle(profileRecord{Outer: loop})
	return c, ok, nil
}

// PrismUnionBossShellCorners returns the rectangle's four corners in order.
func PrismUnionBossShellCorners(r BossRect) [4][2]float64 {
	return [4][2]float64{{r.U0, r.V0}, {r.U1, r.V0}, {r.U1, r.V1}, {r.U0, r.V1}}
}

// PrismUnionBossShellRoom requires room for two wall offsets in a scaled width.
func PrismUnionBossShellRoom(width, scaleLo, t float64) bool {
	left := new(big.Rat).Mul(proofarith.FloatRat(width), proofarith.FloatRat(scaleLo))
	return left.Cmp(new(big.Rat).Mul(big.NewRat(2, 1), proofarith.FloatRat(t))) > 0
}

// PrismUnionBossShellInside requires a bounded point strictly inside an interval.
func PrismUnionBossShellInside(value, beta, lo, hi float64) bool {
	pt := func(v float64) *big.Rat { return proofarith.FloatRat(v) }
	return new(big.Rat).Sub(pt(value), pt(beta)).Cmp(pt(lo)) > 0 &&
		new(big.Rat).Add(pt(value), pt(beta)).Cmp(pt(hi)) < 0
}

// PrismUnionBossShellCompleteCap requires two triangles covering the boss cap.
func PrismUnionBossShellCompleteCap(corners [4]int, tris [][3]int) bool {
	if len(tris) != 2 {
		return false
	}
	var masks [2]uint8
	for i, tri := range tris {
		for _, v := range tri {
			corner := -1
			for j, index := range corners {
				if index == v {
					corner = j
					break
				}
			}
			if corner < 0 || masks[i]&(1<<corner) != 0 {
				return false
			}
			masks[i] |= 1 << corner
		}
	}
	return masks[0] != masks[1] &&
		((masks[0] == 0b0111 && masks[1] == 0b1101) ||
			(masks[0] == 0b1101 && masks[1] == 0b0111) ||
			(masks[0] == 0b1011 && masks[1] == 0b1110) ||
			(masks[0] == 0b1110 && masks[1] == 0b1011))
}

// RoundBossCircle is the exact whole-circle variant of BossShellBand's two rings.
// The plate remains rectangular; each circle's transition is a quarter torus.
type RoundBossCircle struct {
	Outer, Inner profileRecord
	Center       planePoint
	Radius       float64
}

// RoundPost is a round through hole of the plate of a round boss shell. Hole is
// its circle and Wall the circle thickness T larger, both counter-clockwise: the
// cavity keeps the post between them.
type RoundPost struct{ Hole, Wall RoundBossCircle }

// RecordedBossCircle accepts a complete counter-clockwise whole circle only.
func RecordedBossCircle(p profileRecord) (RoundBossCircle, bool) {
	if len(p.Holes) != 0 || len(p.Outer.Segments) != 1 {
		return RoundBossCircle{}, false
	}
	c, ok := p.Outer.Segments[0].(circleSeg)
	if !ok || !c.CCW || c.TStart != 0 || c.TEnd != 1 {
		return RoundBossCircle{}, false
	}
	r, delta, err := extent.MagnitudeInBounded(c.Radius, units.Length, units.Millimeter, "boss radius")
	if err != nil || delta != 0 || !(r > 0) || proofbound.IsNonFinite(r) ||
		proofbound.IsNonFinite(c.Center.U) || proofbound.IsNonFinite(c.Center.V) {
		return RoundBossCircle{}, false
	}
	return RoundBossCircle{Outer: p, Center: c.Center, Radius: r}, true
}

// BossShellRect is one rectangular boss: its outline and the outline of the
// cavity above the plate top inside it.
type BossShellRect struct {
	Boss, Upper BossRect
	// Flush is set where the boss stands flush with one or two adjacent sides of the plate.
	Flush *FlushBoss
}

// FlushBoss is the part of a flush boss's root that is rounded: its sides inside the plate. Root is the boss
// clipped to the plate's inset rectangle, and Side and Cap are the chains of its and Upper's inner sides, which
// end on the flush walls. Selected, CapWalk and CapArc are the partial fillet band over Root whose contour is
// Upper. Terminals are the quarter arcs on the flush walls, at the start and at the end of the chains.
type FlushBoss struct {
	Root            BossRect
	Side, Cap       []sectionrecord.CurveSegment
	Selected        []bool
	CapWalk, CapArc []int
	Terminals       [2]FlushTerminal
}

// FlushTerminal is one quarter arc of a flush wall: a record face, the segment of its outline, and the side of
// Root the arc closes.
type FlushTerminal struct{ Face, Seg, Walk int }

// Flush reports a band with a boss flush with the plate's sides.
func (b *BossShellBand) Flush() bool {
	return slices.ContainsFunc(b.Rects, func(r BossShellRect) bool { return r.Flush != nil })
}

// BossPlateSections holds the plate and lower cavity profiles of an
// orthogonal boss shell whose plate is not a hole-free rectangle.
type BossPlateSections struct{ Outer, Inner profileRecord }

// BossShellBand records the rounded cavity transition of an inward shell on an
// orthogonal plate with rectangular bosses or a rectangular plate with round
// bosses. The bosses all have the same height. Each boss has two open rings: a hole
// of the inner ledge at LowerZ and its upper cavity walls at InterfaceZ. The
// ledge's hole k is Rounds[k]'s, and the holes after those are the Posts',
// which have no ring. CavityBottomZ is
// the level of the lower cavity's bottom: Z0+T above a kept floor, Z0 where
// the cavity is open through the plate bottom.
type BossShellBand struct {
	Plate, Lower                             BossRect
	PlateSections                            *BossPlateSections
	Rects                                    []BossShellRect
	Rounds                                   []RoundBossCircle
	Posts                                    []RoundPost
	Z0, InterfaceZ, TopZ, CavityTopZ, LowerZ float64
	CavityBottomZ                            float64
	T                                        float64
	LedgeFace                                int
	OuterFaceCount                           int
	Closed                                   bool
	Frame                                    r3.Frame
}

// Rings returns the segments of the band's side rings and of its cap rings, boss by
// boss: the four sides of each rectangular boss, or one whole circle for each round boss.
func (b *BossShellBand) Rings() (side, caps []sectionrecord.CurveSegment) {
	for _, r := range b.Rects {
		if r.Flush != nil {
			side, caps = append(side, r.Flush.Side...), append(caps, r.Flush.Cap...)
			continue
		}
		side = append(side, r.Boss.Profile().Outer.Segments...)
		caps = append(caps, r.Upper.Profile().Outer.Segments...)
	}
	for _, c := range b.Rounds {
		side = append(side, c.Outer.Outer.Segments...)
		caps = append(caps, c.Inner.Outer.Segments...)
	}
	return side, caps
}

// Bosses returns the outline of every boss and the outline of the cavity above
// the plate top inside it.
func (b *BossShellBand) Bosses() (outer, inner []profileRecord) {
	for _, r := range b.Rects {
		outer, inner = append(outer, r.Boss.Profile()), append(inner, r.Upper.Profile())
	}
	for _, c := range b.Rounds {
		outer, inner = append(outer, c.Outer), append(inner, c.Inner)
	}
	return outer, inner
}

// BossRect is an axis-aligned rectangle in the plane-local frame.
type BossRect struct{ U0, V0, U1, V1 float64 }

// Width returns the extent along U.
func (r BossRect) Width() float64 { return r.U1 - r.U0 }

// Height returns the extent along V.
func (r BossRect) Height() float64 { return r.V1 - r.V0 }

// Inset returns the rectangle moved inward by t on every side.
func (r BossRect) Inset(t float64) BossRect {
	return BossRect{r.U0 + t, r.V0 + t, r.U1 - t, r.V1 - t}
}

// BossRectArithmeticExact checks that rectangle and inset arithmetic is exact.
func BossRectArithmeticExact(r BossRect, t float64) bool {
	if proofbound.ExactSumRound(r.Width(), r.U1, -r.U0) != 0 ||
		proofbound.ExactSumRound(r.Height(), r.V1, -r.V0) != 0 {
		return false
	}
	for _, x := range [4]float64{r.U0, r.V0, r.U1, r.V1} {
		if proofbound.ExactSumRound(x+t, x, t) != 0 || proofbound.ExactSumRound(x-t, x, -t) != 0 {
			return false
		}
	}
	in := r.Inset(t)
	if proofbound.ExactSumRound(in.Width(), in.U1, -in.U0) != 0 ||
		proofbound.ExactSumRound(in.Height(), in.V1, -in.V0) != 0 {
		return false
	}
	return true
}

// Profile returns the rectangle as a counter-clockwise recorded profile.
func (r BossRect) Profile() profileRecord {
	pts := [4]planePoint{{U: r.U0, V: r.V0}, {U: r.U1, V: r.V0}, {U: r.U1, V: r.V1}, {U: r.U0, V: r.V1}}
	segs := make([]curveSegment, 4)
	for i := range segs {
		segs[i] = lineSeg{Start: pts[i], End: pts[(i+1)%4], TEnd: 1}
	}
	return profileRecord{Outer: loopRecord{Segments: segs}}
}

// RecordedBossRect accepts a complete, counter-clockwise axis-aligned
// rectangle only. It reads the producer's segments, never a sampled outline.
func RecordedBossRect(p profileRecord) (BossRect, bool) {
	if len(p.Holes) != 0 || len(p.Outer.Segments) != 4 {
		return BossRect{}, false
	}
	var r BossRect
	var pts [4]planePoint
	for i, seg := range p.Outer.Segments {
		line, ok := seg.(lineSeg)
		if !ok || line.TStart != 0 || line.TEnd != 1 {
			return BossRect{}, false
		}
		if (line.Start.U == line.End.U) == (line.Start.V == line.End.V) {
			return BossRect{}, false
		}
		pts[i] = line.Start
		if i > 0 {
			prev, ok := p.Outer.Segments[i-1].(lineSeg)
			if !ok || prev.End != line.Start {
				return BossRect{}, false
			}
		}
		if i == 0 {
			r = BossRect{line.Start.U, line.Start.V, line.Start.U, line.Start.V}
		}
		r.U0, r.U1 = math.Min(r.U0, line.Start.U), math.Max(r.U1, line.Start.U)
		r.V0, r.V1 = math.Min(r.V0, line.Start.V), math.Max(r.V1, line.Start.V)
		if i == 3 && line.End != pts[0] {
			return BossRect{}, false
		}
	}
	if !(r.Width() > 0 && r.Height() > 0) {
		return BossRect{}, false
	}
	seen := map[planePoint]bool{}
	for _, p := range pts {
		if seen[p] || !((p.U == r.U0 || p.U == r.U1) && (p.V == r.V0 || p.V == r.V1)) {
			return BossRect{}, false
		}
		seen[p] = true
	}
	a, b := pts[0], pts[1]
	c := pts[2]
	cross := (b.U-a.U)*(c.V-b.V) - (b.V-a.V)*(c.U-b.U)
	return r, cross > 0 && !proofbound.IsNonFinite(r.Width()) && !proofbound.IsNonFinite(r.Height())
}
