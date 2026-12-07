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
type Seat struct {
	Clipped                            revolveplan.Payload
	Level                              float64
	Overhang, VolumeCharge, AreaCharge float64
}

// Prepare clips host at a cap level of prism. ok is false when either record is outside the input class or the
// containment is not proven; the caller then keeps its own path.
func Prepare(ctx context.Context, host, prism *topo.Body) (Seat, bool, error) {
	rp, pp, ok := operands(host, prism)
	if !ok {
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
	if inside, decided := insideLoop(walls); !decided || !inside {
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
		overhang, ok := clearance(walls, clip.band)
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
		}
		return seat, true, nil
	}
	return Seat{}, false, nil
}

// operands reads the two records this route admits: a full solid Revolve whose axis is exact and whose section
// displacement, if any, is cut rounding alone, and a straight solid prism with exact levels and no section
// displacement or hole, both under one placement.
func operands(host, prism *topo.Body) (revolveplan.Payload, prismrecord.Payload, bool) {
	if host == nil || prism == nil || !host.Solid || !prism.Solid ||
		host.Kind != topo.BodySolid || prism.Kind != topo.BodySolid {
		return revolveplan.Payload{}, prismrecord.Payload{}, false
	}
	rp, ok := host.Payload.(revolveplan.Payload)
	if !ok || !rp.Full || rp.SurfaceResult || rp.SectionWhole || rp.SectionDelta != 0 && !rp.SectionCutsOnly ||
		len(rp.Profile.Holes) != 0 || len(rp.Profile.Outer.Segments) > maxSegments ||
		len(rp.BlendSegs) != 0 || rp.BlendKind != "" || rp.DraftCircleCaps || rp.DraftCircleShellRoles ||
		rp.Ax.AUBound != 0 || rp.Ax.AVBound != 0 || rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 ||
		rp.Ax.Snap != (revolveaxis.SnapAllow{}) || rp.Ax.RadialAdmitAllow != 0 {
		return revolveplan.Payload{}, prismrecord.Payload{}, false
	}
	pp, ok := prism.Payload.(prismrecord.Payload)
	if !ok || pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 || !(pp.Z0 < pp.Z1) ||
		len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) == 0 ||
		len(pp.Profile.Outer.Segments) > maxSegments || len(pp.BlendSegs) != 0 || pp.BlendKind != "" ||
		pp.Xform != rp.Xform {
		return revolveplan.Payload{}, prismrecord.Payload{}, false
	}
	den0, den1, z0, z1 := pp.DenotedZ0(), pp.DenotedZ1(), ratOf(pp.Z0), ratOf(pp.Z1)
	if den0 == nil || den1 == nil || z0 == nil || z1 == nil || den0.Cmp(z0) != 0 || den1.Cmp(z1) != 0 {
		return revolveplan.Payload{}, prismrecord.Payload{}, false
	}
	return rp, pp, true
}

// clearance proves the band circle of radius band inside the prism section, whose origin is already proven inside.
// It returns zero when no wall comes within band of the axis, else overhangULPs units in the last place of band
// when no wall comes within the band radius less that amount.
func clearance(walls []carrier, band *big.Rat) (float64, bool) {
	bandF, _ := band.Float64()
	allow := overhangULPs * (math.Nextafter(bandF, math.Inf(1)) - bandF)
	for _, give := range []float64{0, allow} {
		rho := new(big.Rat).Sub(band, ratOf(give))
		if rho.Sign() <= 0 {
			return 0, false
		}
		if !slices.ContainsFunc(walls, func(k carrier) bool { return !k.clears(rho) }) {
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
	// The axis segment walks from the near side to the far side when axisFirst, so the kept chain follows it;
	// otherwise the kept chain comes first and returns to the axis.
	var segs []sectionrecord.CurveSegment
	var sources [][]provenance.Ref
	if c.axisFirst {
		segs = append(segs, sectionrecord.LineSeg{Start: axisPoint, End: c.far, TStart: 0, TEnd: 1})
		sources = append(sources, nil)
	}
	for _, si := range c.kept {
		segs = append(segs, rp.Profile.Outer.Segments[si])
		sources = append(sources, sourceFace(host, rp, si))
	}
	if c.axisFirst {
		segs = append(segs, sectionrecord.LineSeg{Start: c.foot, End: axisPoint, TStart: 0, TEnd: 1})
	} else {
		segs = append(segs, sectionrecord.LineSeg{Start: c.far, End: axisPoint, TStart: 0, TEnd: 1},
			sectionrecord.LineSeg{Start: axisPoint, End: c.foot, TStart: 0, TEnd: 1})
		sources = append(sources, nil)
	}
	sources = append(sources, nil)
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

// charges bounds the removed part outside the prism, which lies within the near chain's depth h below the level and
// in the band cylinder beyond the radius band − overhang. Its volume is at most the shell between those radii over h. The
// boundary it changes is at most the clipped cap's annulus beyond that radius, the near chain's surface there, each
// segment read as a band-radius cylinder over its L1 length, and the walls that meet the band circle over h.
func charges(walls []carrier, c clip, h *big.Rat, overhang float64) (float64, float64) {
	pi := ratOf(math.Nextafter(math.Pi, 4))
	twoPiBand := new(big.Rat).Mul(new(big.Rat).Mul(big.NewRat(2, 1), pi), c.band)
	rho := new(big.Rat).Sub(c.band, ratOf(overhang))
	volume := new(big.Rat).Mul(new(big.Rat).Mul(twoPiBand, ratOf(overhang)), h)
	area := new(big.Rat).Mul(twoPiBand, ratOf(overhang)) // the clipped cap beyond rho
	for _, s := range c.near {
		lo, hi := s.start.r, s.end.r
		if lo.Cmp(hi) > 0 {
			lo, hi = hi, lo
		}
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
