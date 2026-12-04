package sweepinput

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/sweeparc"
	"github.com/lestrrat-3d/r3"
)

// Segment is one owned public path segment expressed without public CAD types.
type Segment struct {
	End, Through, Center, Axis r3.Vec
	Arc, Around                bool
	Helix                      *helicalpath.Input
	TangentLength              float64
}

// PathRecord holds exact derived geometry of one recorded path segment.
type PathRecord struct {
	Start, End            r3.Vec
	TangentIn, TangentOut sweeparc.RatVec
	Arc                   *sweeparc.Record
	ArcPhi                float64
	ArcAngle              revolveangle.Angle
	Helix                 *helicalpath.Record
}

// RecordSegment derives one segment after the root has copied its public
// input. The caller records each segment in input order, preserving refusals.
func RecordSegment(start r3.Vec, segment Segment, index int) (PathRecord, error) {
	if segment.Helix != nil {
		input := *segment.Helix
		input.Start = start
		rec, err := helicalpath.Read(input)
		if err != nil {
			return PathRecord{}, fmt.Errorf("path segment %d: %w", index, err)
		}
		end, _, ok := helicalpath.Held(rec.At(rec.TotalTurns, nil).Center)
		if !ok {
			return PathRecord{}, fmt.Errorf("%w: path segment %d has an unrepresentable helix end", decaderr.ErrUnsupported, index)
		}
		return PathRecord{Start: start, End: end, Helix: &rec}, nil
	}
	if !segment.Arc {
		if !proofbound.FiniteVec(segment.End) {
			return PathRecord{}, fmt.Errorf(`%w: path segment %d has a non-finite endpoint`, decaderr.ErrNotFinite, index)
		}
		if segment.End == start {
			return PathRecord{}, fmt.Errorf(`%w: path segment %d is a zero-length line`, decaderr.ErrDegenerate, index)
		}
		tangent := sweeparc.Sub(sweeparc.VecOf(segment.End), sweeparc.VecOf(start))
		return PathRecord{
			Start: start, End: segment.End,
			TangentIn: tangent, TangentOut: tangent,
		}, nil
	}
	if segment.Around {
		if !proofbound.FiniteVec(segment.Center) || !proofbound.FiniteVec(segment.Axis) || !proofbound.FiniteVec(segment.End) {
			return PathRecord{}, fmt.Errorf(`%w: path segment %d has a non-finite arc input`, decaderr.ErrNotFinite, index)
		}
		carrier, err := sweeparc.RecordAround(start, segment.Center, segment.Axis, segment.End)
		if err != nil {
			return PathRecord{}, fmt.Errorf(`path segment %d: %w`, index, err)
		}
		return recordCarrier(start, segment.End, carrier, index)
	}
	if !proofbound.FiniteVec(segment.Through) || !proofbound.FiniteVec(segment.End) {
		return PathRecord{}, fmt.Errorf(`%w: path segment %d has a non-finite point`, decaderr.ErrNotFinite, index)
	}
	if segment.Through == start || segment.End == start || segment.Through == segment.End {
		return PathRecord{}, fmt.Errorf(`%w: path segment %d repeats an arc point`, decaderr.ErrDegenerate, index)
	}
	fromStart := proofarith.DvSub(proofarith.DyVec(segment.Through), proofarith.DyVec(start))
	toEnd := proofarith.DvSub(proofarith.DyVec(segment.End), proofarith.DyVec(start))
	if proofarith.DvIsZero(proofarith.DvCross(fromStart, toEnd)) {
		return PathRecord{}, fmt.Errorf(`%w: path segment %d has collinear arc points`, decaderr.ErrDegenerate, index)
	}
	carrier, err := sweeparc.RecordArc(start, segment.Through, segment.End)
	if err != nil {
		return PathRecord{}, fmt.Errorf(`path segment %d: %w`, index, err)
	}
	return recordCarrier(start, segment.End, carrier, index)
}

func recordCarrier(start, end r3.Vec, carrier sweeparc.Record, index int) (PathRecord, error) {
	phi, angle, err := sweeparc.ArcAngle(carrier.RadiusStart, carrier.RadiusEnd, carrier.Axis)
	if err != nil {
		return PathRecord{}, fmt.Errorf(`path segment %d: %w`, index, err)
	}
	for _, coordinate := range carrier.Center {
		if _, _, ok := sweeparc.Held(coordinate); !ok {
			return PathRecord{}, fmt.Errorf(`%w: path segment %d has an unrepresentable circular carrier`, decaderr.ErrUnsupported, index)
		}
	}
	return PathRecord{
		Start: start, End: end,
		TangentIn:  sweeparc.Cross(carrier.Axis, carrier.RadiusStart),
		TangentOut: sweeparc.Cross(carrier.Axis, carrier.RadiusEnd),
		Arc:        &carrier,
		ArcPhi:     phi,
		ArcAngle:   angle,
	}, nil
}

// Path is the recorded form of a root Path: its start and end points, the
// owned segment inputs in order, and each segment's exact derived geometry.
type Path struct {
	Start, End r3.Vec
	Segments   []Segment
	Records    []PathRecord
}

// HasHelix reports whether a consumer needs derived endpoint support.
func (p *Path) HasHelix() bool {
	for _, rec := range p.Records {
		if rec.Helix != nil {
			return true
		}
	}
	return false
}

// ExtendedHelix reads the one helical span and its tangent extensions.
func (p *Path) ExtendedHelix() (PathRecord, bool) {
	for i, rec := range p.Records {
		if rec.Helix == nil {
			continue
		}
		for j, seg := range p.Segments {
			if j != i && seg.TangentLength <= 0 {
				return PathRecord{}, false
			}
		}
		return rec, true
	}
	return PathRecord{}, false
}

// ExtendHelix replaces the two tangent lengths of the one-helix path.
func (p *Path) ExtendHelix(before, after float64) (Path, error) {
	base, ok := p.ExtendedHelix()
	if !ok {
		return Path{}, fmt.Errorf("%w: tangent extensions require a single helix", decaderr.ErrUnsupported)
	}
	rec := *base.Helix
	rec.Before, rec.After = before, after
	base.Helix = &rec
	out := Path{Start: base.Start, End: base.End}
	if before > 0 {
		tip, _, ok := helicalpath.Held(rec.At(new(big.Rat), nil).Tip(-before).Center)
		if !ok {
			return Path{}, fmt.Errorf("%w: unrepresentable incoming tangent extension", decaderr.ErrUnsupported)
		}
		out.Start = tip
		out.Segments = append(out.Segments, Segment{TangentLength: before})
		out.Records = append(out.Records, PathRecord{Start: tip, End: base.Start})
	}
	out.Segments = append(out.Segments, Segment{Helix: &rec.Input})
	out.Records = append(out.Records, base)
	if after > 0 {
		tip, _, ok := helicalpath.Held(rec.At(rec.TotalTurns, nil).Tip(after).Center)
		if !ok {
			return Path{}, fmt.Errorf("%w: unrepresentable outgoing tangent extension", decaderr.ErrUnsupported)
		}
		out.End = tip
		out.Segments = append(out.Segments, Segment{TangentLength: after})
		out.Records = append(out.Records, PathRecord{Start: base.End, End: tip})
	}
	return out, nil
}
