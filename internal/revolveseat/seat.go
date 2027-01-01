// Package revolveseat clips a full Revolve at the cap level of a coaxial straight prism that contains the Revolve's
// part on the prism side of that level (agent-docs/coplanar-contact-design.md §29).
package revolveseat

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// maxSegments bounds the work of one admission over either record. overhangULPs is the clearance, in units in the
// last place of the band radius, that the route gives up when a prism wall meets the band circle within rounding.
const (
	maxSegments  = 256
	overhangULPs = 4
)

// Seat is a Revolve clipped at a prism cap level. Clipped is the Revolve's part on the far side of Level, closed by
// a whole cap segment at Level. The removed part lies inside the prism except for at most Overhang, so the Union of
// the prism and Clipped stays within Overhang of the Union of the prism and the Revolve. VolumeCharge and AreaCharge
// bound how far that difference moves the Union's volume and boundary area; all three are zero without an overhang.
// Past lists the segments of the prism's outer loop that the removed part may reach beyond, by their index in the prism's
// own record. Beside such a wall the boundary of the Union follows the Revolve. A line the removed part only touches is not
// listed.
type Seat struct {
	Clipped                                   revolveplan.Payload
	Level, Overhang, VolumeCharge, AreaCharge float64
	Past                                      []int
}

// CapSegment is the outer segment of Clipped that closes it at Level.
func (s Seat) CapSegment() int { return len(s.Clipped.Profile.Outer.Segments) - 1 }

// Prepare clips host at a cap level of prism. ok is false when either record is outside the input class or the
// containment is not proven; the caller then keeps its own path.
func Prepare(ctx context.Context, host, prism *topo.Body) (Seat, bool, error) {
	rp, pp, ok := operands(host, prism)
	// The seat's charges are read off the recorded walls, which a shifted arc is not on.
	if !ok || rp.ArcShift != 0 {
		return Seat{}, false, nil
	}
	m, ok := readMeridian(rp)
	if !ok {
		return Seat{}, false, nil
	}
	low, _ := m.runStart.z.Float64()
	high, _ := m.runEnd.z.Float64()
	if proofarith.RationalFloatError(m.runStart.z, low) != 0 || proofarith.RationalFloatError(m.runEnd.z, high) != 0 {
		return Seat{}, false, nil
	}
	mapped, ok, err := revolvebore.MapAxial(ctx, rp, min(low, high), max(low, high), pp)
	if err != nil || !ok {
		return Seat{}, false, err
	}
	walls := make([]carrier, len(mapped.Profile.Outer.Segments))
	for i, seg := range mapped.Profile.Outer.Segments {
		if walls[i], ok = readCarrier(seg); !ok {
			return Seat{}, false, nil
		}
	}
	turns, decided := insideLoop(walls)
	if !decided || turns == 0 {
		return Seat{}, false, nil
	}
	z0, z1 := ratOf(mapped.Z0), ratOf(mapped.Z1)
	for _, side := range []int{1, -1} {
		level, floor := z1, z0
		if side < 0 {
			level, floor = z0, z1
		}
		clip, ok := m.clip(level, floor, side)
		if !ok {
			continue
		}
		overhang, ok := clearance(walls, clip.band, turns)
		if !ok {
			continue
		}
		clipped, ok, err := clipped(ctx, host, rp, m, clip)
		if err != nil || !ok {
			return Seat{}, false, err
		}
		levelF, _ := level.Float64()
		seat := Seat{Clipped: clipped, Level: levelF, Overhang: overhang}
		if overhang != 0 {
			seat.VolumeCharge, seat.AreaCharge = charges(walls, clip, new(big.Rat).Neg(clip.depth), overhang)
			for i, k := range walls {
				if k.entered(clip.band) {
					seat.Past = append(seat.Past, mapped.SourceSegment(i))
				}
			}
		}
		return seat, true, nil
	}
	return Seat{}, false, nil
}

// plainRevolve reports a full solid Revolve with an exact axis, no hole, blend or draft roles, and no section
// displacement beyond cut rounding. It does not ask for an unshifted meridian: a route that keeps a Revolve carries
// ArcShift, and every other one refuses it itself.
func plainRevolve(rp revolveplan.Payload) bool {
	return rp.Full && !rp.SurfaceResult && !rp.SectionWhole && (rp.SectionDelta == 0 || rp.SectionCutsOnly) &&
		len(rp.Profile.Holes) == 0 && len(rp.Profile.Outer.Segments) <= maxSegments &&
		len(rp.BlendSegs) == 0 && rp.BlendKind == "" && !rp.DraftCircleCaps && !rp.DraftCircleShellRoles &&
		rp.Ax.AUBound == 0 && rp.Ax.AVBound == 0 && rp.Ax.DUBound == 0 && rp.Ax.DVBound == 0 &&
		rp.Ax.Snap == (revolveaxis.SnapAllow{}) && rp.Ax.RadialAdmitAllow == 0
}

// operands reads the two records this route admits: a full solid Revolve whose axis is exact and whose section
// displacement, if any, is cut rounding alone, and a straight solid prism with exact levels and no section
// displacement or hole, both under one placement.
func operands(host, prism *topo.Body) (revolveplan.Payload, prismrecord.Payload, bool) {
	return operandsHoled(host, prism, false)
}

// operandsHoled is operands, with a prism whose section has holes taken too when holed is set.
func operandsHoled(host, prism *topo.Body, holed bool) (revolveplan.Payload, prismrecord.Payload, bool) {
	if host == nil || prism == nil || !host.Solid || !prism.Solid ||
		host.Kind != topo.BodySolid || prism.Kind != topo.BodySolid {
		return revolveplan.Payload{}, prismrecord.Payload{}, false
	}
	rp, ok := host.Payload.(revolveplan.Payload)
	if !ok || !plainRevolve(rp) {
		return revolveplan.Payload{}, prismrecord.Payload{}, false
	}
	pp, ok := prism.Payload.(prismrecord.Payload)
	if !ok || !holed && len(pp.Profile.Holes) != 0 || pp.Xform != rp.Xform || !ExactPrism(pp) {
		return revolveplan.Payload{}, prismrecord.Payload{}, false
	}
	return rp, pp, true
}

// ExactPrism reports a straight solid prism whose section and levels are held as denoted.
func ExactPrism(pp prismrecord.Payload) bool {
	if pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 || !(pp.Z0 < pp.Z1) ||
		len(pp.Profile.Outer.Segments) == 0 || len(pp.Profile.Outer.Segments) > maxSegments ||
		len(pp.BlendSegs) != 0 || pp.BlendKind != "" {
		return false
	}
	den0, den1, z0, z1 := pp.DenotedZ0(), pp.DenotedZ1(), ratOf(pp.Z0), ratOf(pp.Z1)
	return den0 != nil && den1 != nil && z0 != nil && z1 != nil && den0.Cmp(z0) == 0 && den1.Cmp(z1) == 0
}

// clearance proves the band circle of radius band inside the prism section, whose loop winds s times about the axis.
// It returns zero when no wall comes within band of the axis, else overhangULPs units in the last place of band
// when no wall comes within the band radius less that amount and every wall within band exits it.
func clearance(walls []carrier, band *big.Rat, s int) (float64, bool) {
	bandF, _ := band.Float64()
	allow := overhangULPs * (math.Nextafter(bandF, math.Inf(1)) - bandF)
	for _, give := range []float64{0, allow} {
		rho := new(big.Rat).Sub(band, ratOf(give))
		if rho.Sign() <= 0 {
			return 0, false
		}
		if !slices.ContainsFunc(walls, func(k carrier) bool {
			return !k.clears(rho) || give != 0 && !k.clears(band) && !k.exits(rho, band, s)
		}) {
			return give, true
		}
	}
	return 0, false
}

// clipped builds the clipped record: the kept far chain verbatim with its source faces, and a whole axis segment and
// a whole cap segment at the level. Its axis is resolved again, since the profile changed.
func clipped(ctx context.Context, host *topo.Body, rp revolveplan.Payload, m meridian, c clip) (revolveplan.Payload, bool, error) {
	axisPoint, ok := m.planePoint(c.level)
	if !ok {
		return revolveplan.Payload{}, false, nil
	}
	// The axis segment leads to the kept chain when axisFirst; otherwise the kept chain comes first.
	var segs []sectionrecord.CurveSegment
	var sources [][]provenance.Ref
	for _, si := range c.kept {
		segs, sources = append(segs, rp.Profile.Outer.Segments[si]), append(sources, sourceFace(host, rp, si))
	}
	if c.axisFirst {
		segs = append(append([]sectionrecord.CurveSegment{seg(axisPoint, c.far)}, segs...), seg(c.foot, axisPoint))
		sources = append(append([][]provenance.Ref{nil}, sources...), nil)
	} else {
		segs, sources = append(segs, seg(c.far, axisPoint), seg(axisPoint, c.foot)), append(sources, nil, nil)
	}
	out := rp
	out.Profile.Outer.Segments = segs
	line := revolveaxis.Line2{AU: rp.Ax.AU, AV: rp.Ax.AV, DU: rp.Ax.DU, DV: rp.Ax.DV}
	ax, side, err := revolveplan.ResolveAxisSide(ctx, out.Profile, line, freeform.NewFreeformWork())
	if err := ctx.Err(); err != nil {
		return revolveplan.Payload{}, false, err
	}
	if err != nil || side != 1 {
		//nolint:nilerr // An unresolved axis side is an admission miss; cancellation returned above.
		return revolveplan.Payload{}, false, nil
	}
	out.Ax, out.RadialProof, out.AxisVec = ax, ax.RadialProof, r3.Vec{}
	out.SourceSideOrigins = [][][]provenance.Ref{sources}
	return out, true, nil
}

func seg(a, b sectionrecord.Point2) sectionrecord.CurveSegment {
	return sectionrecord.LineSeg{Start: a, End: b, TEnd: 1}
}

// sourceFace is the host face origins of meridian segment si, with the segment's own source faces.
func sourceFace(host *topo.Body, rp revolveplan.Payload, si int) []provenance.Ref {
	ref := provenance.Ref{Producer: host.Origin.Producer, Role: fmt.Sprintf("side(0,%d)", si)}
	for _, face := range topobuild.Faces(host) {
		if slices.Contains(face.Origins, ref) {
			return slices.Clone(face.Origins)
		}
	}
	if len(rp.SourceSideOrigins) != 0 && si < len(rp.SourceSideOrigins[0]) {
		return slices.Clone(rp.SourceSideOrigins[0][si])
	}
	return nil
}

// charges bounds the removed part outside the prism, within depth h below the level and beyond rho = band − overhang:
// its volume by the shell between those radii over h, and the boundary it changes by the clipped cap's annulus beyond
// rho, each near segment there as a band-radius cylinder over its L1 length, and each wall meeting the band over h.
func charges(walls []carrier, c clip, h *big.Rat, overhang float64) (float64, float64) {
	pi := ratOf(math.Nextafter(math.Pi, 4))
	twoPiBand := new(big.Rat).Mul(new(big.Rat).Mul(big.NewRat(2, 1), pi), c.band)
	rho := new(big.Rat).Sub(c.band, ratOf(overhang))
	volume := new(big.Rat).Mul(new(big.Rat).Mul(twoPiBand, ratOf(overhang)), h)
	area := new(big.Rat).Mul(twoPiBand, ratOf(overhang)) // the clipped cap beyond rho
	for _, s := range c.near {
		lo, hi := order(s.start.r, s.end.r)
		if hi.Cmp(rho) <= 0 {
			continue
		}
		run := new(big.Rat).Add(new(big.Rat).Abs(new(big.Rat).Sub(s.end.z, s.start.z)), new(big.Rat).Sub(hi, lo))
		if lo.Cmp(rho) < 0 {
			run.Mul(run, new(big.Rat).Quo(new(big.Rat).Sub(hi, rho), new(big.Rat).Sub(hi, lo)))
		}
		area.Add(area, new(big.Rat).Mul(twoPiBand, run))
	}
	for _, k := range walls {
		if k.clears(c.band) {
			continue
		}
		var length *big.Rat
		if k.arc {
			r := math.Nextafter(math.Sqrt(proofbound.RatFloatUp(k.rMax2)), math.Inf(1))
			length = new(big.Rat).Mul(new(big.Rat).Mul(big.NewRat(2, 1), pi), ratOf(r))
		} else {
			d := k.b.sub(k.a)
			length = new(big.Rat).Add(new(big.Rat).Abs(d.u), new(big.Rat).Abs(d.v))
		}
		area.Add(area, new(big.Rat).Mul(length, h))
	}
	return proofbound.RatFloatUp(volume), proofbound.RatFloatUp(area)
}
