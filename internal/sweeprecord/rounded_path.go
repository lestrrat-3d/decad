package sweeprecord

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismextent"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/sweeparc"
	"github.com/lestrrat-3d/decad/internal/sweepinput"
	"github.com/lestrrat-3d/decad/internal/sweeptransport"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// BuildRounded sweeps profile along an open path that misses the exact rules by the rounding of its numbers
// (agent-docs/sweep-design.md §3.6). Every piece is built in the held section frame the path reaches it with, and the body
// is charged with its distance from the one the given numbers state. A distance that the rounding of the numbers and of the
// held frames does not explain, or that is not small beside the body's sizes, is refused.
func BuildRounded(ctx context.Context, env topo.Env, profile momentinput.Profile, frame r3.Frame, path *sweepinput.Path,
	surfaceResult bool) (*topo.Body, error) {
	refused := fmt.Errorf(`%w: the sweep path misses its tangent joins by more than rounding explains`, decaderr.ErrUnsupported)
	work := NewCompositeWork(profile)
	reach, err := momentinput.CoordinateEnvelope(profile, work, nil)
	if err != nil {
		return nil, err
	}
	allowed := roundingAllowance(path)
	section, err := sweeptransport.InitialFrame(frame)
	if err != nil {
		return nil, err
	}
	if off := math.Abs(path.Start.Sub(frame.Origin()).Dot(frame.N())); !(off <= allowed) {
		return nil, refused
	}

	payload := Payload{Prism: prismrecord.Payload{Profile: profile, Frame: frame, Xform: r3.Identity()}, Path: path, SurfaceResult: surfaceResult}
	least := math.Inf(1)
	// These three are over the bends: the least gap between section and axis, the farthest point from an axis, and how far
	// a given axis misses its section's plane over the section.
	gap, arm, axisMiss := math.Inf(1), 0.0, 0.0
	for i, record := range path.Records {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		entry := proofbound.AbsSumUpper(section.OriginBound, proofbound.ProductUpper(reach, proofbound.AbsSumUpper(section.UBound, section.VBound)))
		var span SpanPayload
		var miss pathMiss
		var ok bool
		next := section
		if record.Arc == nil {
			span, miss, ok = roundedLine(profile, section, record)
			least = min(least, span.Prism.Z1)
			next, err = sweeptransport.Line(section, record.Start, record.End)
		} else {
			var geometry sweeparc.Geometry
			geometry, miss, ok = roundedArc(section, record, reach)
			if !ok {
				return nil, refused
			}
			radial, radialErr := axisGap(ctx, profile, geometry.Line, reach, work)
			if radialErr != nil {
				return nil, radialErr
			}
			least, gap = min(least, radial), min(gap, radial)
			offset := proofbound.AbsSumUpper(reach, geometry.Line.AU, geometry.Line.AV)
			arm = max(arm, offset)
			// The held frame's own turn away from the exact section moves the axis over the whole offset, not the section alone.
			turned := proofbound.ProductUpper(offset, proofbound.AbsSumUpper(section.UBound, section.VBound, section.NBound))
			axisMiss = max(axisMiss, 2*proofbound.AbsSumUpper(section.OriginBound, turned, miss.axis))
			if span, err = arcSpanAbout(ctx, profile, section.Frame, geometry, work); err == nil {
				next, err = sweeptransport.RecordArc(section, record)
			}
		}
		if err != nil {
			return nil, fmt.Errorf(`sweep path span %d: %w`, i, err)
		}
		if !ok {
			return nil, refused
		}
		if !(miss.distance <= allowed+miss.held) {
			return nil, refused
		}
		payload.Off.Distance = max(payload.Off.Distance, proofbound.AbsSumUpper(entry, miss.distance))
		payload.Spans = append(payload.Spans, span)
		section = next
	}
	if !(payload.Off.Distance <= math.Ldexp(least, -20)) {
		return nil, refused
	}
	// The separation audit's proof for neighbours needs these two (agent-docs/sweep-design.md §3.6).
	if !(axisMiss <= math.Ldexp(gap, -20) && arm <= math.Ldexp(gap, 12)) {
		return nil, refused
	}

	if len(payload.Spans) == 1 {
		span := payload.Spans[0]
		payload.Spans = nil
		if payload.Arc = span.Arc; span.Arc {
			payload.Revolve, payload.ReverseArcCaps = span.Revolve, span.ReverseArcCaps
			payload.Revolve.SurfaceResult = surfaceResult
		} else {
			payload.Prism = span.Prism
			payload.Prism.SurfaceResult = surfaceResult
		}
	}
	body, err := payload.placed(ctx, env, r3.Identity())
	if err != nil {
		return nil, err
	}
	for _, edge := range topobuild.Edges(body) {
		least = min(least, edge.Length-edge.LengthBound)
	}
	if !(payload.Off.Distance <= math.Ldexp(least, -20)) {
		return nil, refused
	}
	return chargeOff(body, proofbound.UpRound(64*proofbound.DivUpper(payload.Off.Distance, least)))
}

// pathMiss bounds how far a built piece lies from its given one. distance is for a section point that both start from. held
// is the allowance for what the rounding of the held frame and axis adds to distance; it only decides which paths are
// taken and is no part of a bound. axis is how far the given axis misses the section plane and the projected axis, over a section
// point's distance from it.
type pathMiss struct{ distance, held, axis float64 }

// roundedLine is a line's piece along the normal of its held frame, and how far the given shift ends from it.
func roundedLine(profile momentinput.Profile, section sweeptransport.Frame, record sweepinput.PathRecord) (SpanPayload, pathMiss, bool) {
	frame := section.Frame
	length := record.End.Sub(record.Start).Len()
	span := SpanPayload{Prism: prismrecord.Payload{Profile: profile, Frame: frame, Z1: length, Xform: r3.Identity()}}
	normal, okN := proofbound.IvVec3Of(frame.N())
	reach, okL := proofbound.IvVec3Of(r3.NewVec(length, 0, 0))
	if !okN || !okL || length == 0 {
		return span, pathMiss{}, false
	}
	return span, pathMiss{
		distance: ivLengthUpper(proofbound.IvVec3Sub(ratVec(record.TangentIn), proofbound.IvVec3Mul(normal, reach[0]))),
		held:     proofbound.ProductUpper(length, proofbound.AbsSumUpper(section.NBound, defectUpper(normal, normal, 1))),
	}, true
}

// roundedArc is the arc about the given axis projected onto the section plane of frame, by the given angle, and a bound on
// how far a point of the section within reach of the frame's origin gets from its partner that turns about the given axis
// itself. Two turns exp(p), exp(q) differ by at most |p - q|, so the bound holds along the whole arc.
func roundedArc(section sweeptransport.Frame, record sweepinput.PathRecord, reach float64) (sweeparc.Geometry, pathMiss, bool) {
	frame := section.Frame
	arc := *record.Arc
	line, err := sweeparc.AxisLine(arc.Center, arc.Axis, frame.Origin(), frame.U(), frame.V())
	if err != nil {
		return sweeparc.Geometry{}, pathMiss{}, false
	}
	// The given turn must leave the section along its normal.
	if sweeparc.Dot(sweeparc.Cross(arc.Axis, arc.RadiusStart), sweeparc.VecOf(frame.N())).Sign() <= 0 {
		return sweeparc.Geometry{}, pathMiss{}, false
	}
	allowed := sweeparc.RoundingAllowance(record.Start, record.End, sweeparc.HeldVec(arc.Center))
	phi, angle := record.ArcPhi, record.ArcAngle
	radius := record.Start.Sub(sweeparc.HeldVec(arc.Center)).Len()
	for quarter := int64(1); quarter <= 3; quarter++ {
		if held := float64(quarter) * math.Pi / 2; math.Abs(phi-held)*radius <= allowed {
			phi, angle = held, revolveangle.Angle{Rad: new(big.Rat), Turn: big.NewRat(quarter, 4)}
		}
	}

	origin, okO := proofbound.IvVec3Of(frame.Origin())
	u, okU := proofbound.IvVec3Of(frame.U())
	v, okV := proofbound.IvVec3Of(frame.V())
	n, okN := proofbound.IvVec3Of(frame.N())
	at, okA := proofbound.IvVec3Of(r3.NewVec(line.AU, line.AV, 0))
	along, okD := proofbound.IvVec3Of(r3.NewVec(line.DU, line.DV, 0))
	givenAxis, status := surfacenormal.UnitVec3(ratVec(arc.Axis))
	given, okG := record.ArcAngle.EnclosureFor(record.ArcPhi)
	held, okH := angle.EnclosureFor(phi)
	miss, okM := arc.EndMiss()
	if !okO || !okU || !okV || !okN || !okA || !okD || status != surfacenormal.Proven || !okG || !okH || !okM {
		return sweeparc.Geometry{}, pathMiss{}, false
	}
	center := proofbound.IvVec3Add3(origin, proofbound.IvVec3Mul(u, at[0]), proofbound.IvVec3Mul(v, at[1]))
	axis := proofbound.IvVec3Add(proofbound.IvVec3Mul(u, along[0]), proofbound.IvVec3Mul(v, along[1]))

	// skew bounds how far the held frame and axis are from unit length and square.
	skew := defectUpper(axis, axis, 1)
	columns := [3]proofbound.IvVec3{u, v, n}
	for i := range columns {
		for j := range columns {
			want := int64(0)
			if i == j {
				want = 1
			}
			skew = proofbound.AbsSumUpper(skew, defectUpper(columns[i], columns[j], want))
		}
	}
	round := proofbound.ProductUpper(8, proofbound.AbsSumUpper(skew, line.DUBound, line.DVBound))
	turn := ivLengthUpper(proofbound.IvVec3Sub(proofbound.IvVec3Mul(givenAxis, given), proofbound.IvVec3Mul(axis, held)))
	arm := proofbound.AbsSumUpper(reach, line.AU, line.AUBound, line.AV, line.AVBound)
	shift := proofbound.AbsSumUpper(ivLengthUpper(proofbound.IvVec3Sub(ratVec(arc.Center), center)), line.AUBound, line.AVBound)
	turn = proofbound.AbsSumUpper(turn, round)
	lean := proofbound.AbsSumUpper(ivLengthUpper(proofbound.IvVec3Sub(givenAxis, axis)), round)
	// The frame's bounds count twice in the centre and by the turn, below 2 pi, in the axis. Its skew counts twice, twice that
	// turn, and in round itself. The sums are below 9 and 3 round (agent-docs/sweep-design.md §3.6).
	lost := proofbound.AbsSumUpper(proofbound.ProductUpper(9, proofbound.AbsSumUpper(section.UBound, section.VBound, section.NBound)),
		proofbound.ProductUpper(3, round))
	return sweeparc.Geometry{Line: line, Phi: phi, Angle: angle}, pathMiss{
		distance: proofbound.AbsSumUpper(miss,
			proofbound.ProductUpper(min(2, proofbound.RatFloatUp(given.Hi)), shift), proofbound.ProductUpper(arm, turn)),
		held: proofbound.AbsSumUpper(proofbound.ProductUpper(2, proofbound.AbsSumUpper(section.OriginBound, line.AUBound, line.AVBound)),
			proofbound.ProductUpper(arm, lost)),
		axis: proofbound.AbsSumUpper(shift, proofbound.ProductUpper(arm, lean)),
	}, true
}

// axisGap is a lower bound on the section's distance from the axis line.
func axisGap(ctx context.Context, profile momentinput.Profile, line revolveaxis.Line2, reach float64,
	work *freeform.FreeformWork) (float64, error) {
	nU, nV := -line.DV, line.DU
	low, high, bound, err := prismextent.ProfileBoundaryExtremes(ctx, profile, nU, nV, work, nil)
	if err != nil {
		return 0, err
	}
	at := line.AU*nU + line.AV*nV
	round := math.Ldexp(proofbound.AbsSumUpper(line.AU, line.AV, reach), -48)
	return max(low-at, at-high) - proofbound.AbsSumUpper(bound, line.AUBound, line.AVBound, round), nil
}

// roundingAllowance is the largest distance that the rounding of the given numbers explains along the whole path.
func roundingAllowance(path *sweepinput.Path) float64 {
	points := []r3.Vec{path.Start}
	for _, record := range path.Records {
		points = append(points, record.End)
		if record.Arc != nil {
			points = append(points, sweeparc.HeldVec(record.Arc.Center))
		}
	}
	return float64(len(path.Records)) * sweeparc.RoundingAllowance(points...)
}

// defectUpper bounds |a·b - want|.
func defectUpper(a, b proofbound.IvVec3, want int64) float64 {
	return proofbound.RatFloatUp(proofbound.IntervalAbsUpper(
		proofbound.IntervalSub(proofbound.IvVec3Dot(a, b), proofbound.PointInterval(big.NewRat(want, 1)))))
}

func ratVec(v sweeparc.RatVec) proofbound.IvVec3 {
	return proofbound.IvVec3{proofbound.PointInterval(v[0]), proofbound.PointInterval(v[1]), proofbound.PointInterval(v[2])}
}

func ivLengthUpper(v proofbound.IvVec3) float64 {
	return proofbound.RatSqrtUp(proofbound.IvVec3NormSq(v).Hi)
}
