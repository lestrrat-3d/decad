package stationbound

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// This file owns the proven bound on ONE interior chord station of a circular
// walk — the coordinate-construction half of agent-docs/tessellation-design.md §2's
// sourceBound(face), which agent-docs/tessellation-reach-design.md §3 names deltaStore.
//
// A walk's own two endpoints already state what they are worth
// (survey2d.SegmentWalk.startBound/endBound, extrude.go). Every sample BETWEEN
// them is a point the tessellator computed: tessellation.ChordLoop evaluates math.Cos/math.Sin at an angle
// it formed itself, from a centre, a radius and a sweep the walk had already
// rounded. None of that arithmetic is a quantity the record states, so the
// station's held (u, v) is not a recorded coordinate and publishing it as one
// would claim an exactness the build never proved.

type chordTrigMemoKey struct{}

const chordMemoLimit = 16384

// The displacement depends on the radius and exact station turn. The
// circle's center and the held sample enter only when measuring the bound.
type circleStationKey struct {
	radius     units.Value
	start, end float64
	k, n       int
}

// arcKey is an arc's whole record by its bits. An angle on the branch cut of
// atan2 reads the sign of a zero, which comparing floats would lose.
type arcKey [8]uint64

func arcKeyOf(arc sectionrecord.ArcSeg) arcKey {
	return arcKey{
		math.Float64bits(arc.Center.U), math.Float64bits(arc.Center.V),
		math.Float64bits(arc.Start.U), math.Float64bits(arc.Start.V),
		math.Float64bits(arc.End.U), math.Float64bits(arc.End.V),
		math.Float64bits(arc.TStart), math.Float64bits(arc.TEnd),
	}
}

type arcStationKey struct {
	arc  arcKey
	k, n int
}

// arcReading is an arc's parameter-independent bounds and its recorded window.
type arcReading struct {
	end         circularbounds.PreparedEndpoint
	start, span *big.Rat
	ok          bool
}

type chordMemo struct {
	trig    *proofbound.TurnTrigMemo
	offsets map[circleStationKey][2]proofbound.RatInterval
	arcs    map[arcKey]arcReading
	points  map[arcStationKey][2]proofbound.RatInterval
	// walls holds the offset walls' bounds; wallCount bounds its size.
	walls     map[wallKey][]wallReading
	wallCount int
}

// wallKey is a circular record by its bits, an arc's or a circle's.
type wallKey struct {
	circle bool
	bits   arcKey
	radius units.Value
}

// wallReading is one offset wall's parameter-independent bounds and window.
type wallReading struct {
	offset  *big.Rat
	reading arcReading
}

func newChordMemo() *chordMemo {
	return &chordMemo{
		trig:    proofbound.NewBoundedTurnTrigMemo(chordMemoLimit),
		offsets: make(map[circleStationKey][2]proofbound.RatInterval),
		arcs:    make(map[arcKey]arcReading),
		points:  make(map[arcStationKey][2]proofbound.RatInterval),
		walls:   make(map[wallKey][]wallReading),
	}
}

// wallReadingOf is the prepared bounds of the normalized circular record seg
// offset by radiusOffset, kept for the other stations of the same wall.
func (m *chordMemo) wallReadingOf(seg sectionrecord.CurveSegment, radiusOffset *big.Rat) arcReading {
	var key wallKey
	switch record := seg.(type) {
	case sectionrecord.ArcSeg:
		key = wallKey{bits: arcKeyOf(record)}
	case sectionrecord.CircleSeg:
		key = wallKey{circle: true, radius: record.Radius, bits: arcKey{
			math.Float64bits(record.Center.U), math.Float64bits(record.Center.V),
			math.Float64bits(record.TStart), math.Float64bits(record.TEnd),
		}}
	default:
		return arcReading{}
	}
	for _, wall := range m.walls[key] {
		if wall.offset.Cmp(radiusOffset) == 0 {
			return wall.reading
		}
	}
	reading := offsetReadingOf(seg, radiusOffset)
	if m.wallCount < chordMemoLimit {
		m.walls[key] = append(m.walls[key], wallReading{offset: new(big.Rat).Set(radiusOffset), reading: reading})
		m.wallCount++
	}
	return reading
}

// offsetReadingOf prepares the normalized record seg at radiusOffset.
func offsetReadingOf(seg sectionrecord.CurveSegment, radiusOffset *big.Rat) arcReading {
	start, span, ok := loftmesh.CircularSegmentRange(seg)
	if !ok {
		return arcReading{}
	}
	end, ok := circularbounds.PrepareOffsetEndpoint(circularbounds.RecordSegment(seg), radiusOffset)
	return arcReading{end: end, start: start, span: span, ok: ok}
}

// arcReadingOf prepares arc as ChordStationBound reads it.
func arcReadingOf(arc sectionrecord.ArcSeg) arcReading {
	seg, err := sectionrecord.NormalizeSegment(arc)
	if err != nil {
		return arcReading{}
	}
	end, ok := circularbounds.PrepareEndpoint(circularbounds.RecordSegment(seg))
	if !ok {
		return arcReading{}
	}
	start, span, ok := loftmesh.CircularSegmentRange(seg)
	return arcReading{end: end, start: start, span: span, ok: ok}
}

// arcBound is ChordStationBound at an arc's interior station, with the arc's
// bounds and the station's enclosure kept for walls that share the record.
func (m *chordMemo) arcBound(arc sectionrecord.ArcSeg, k, n int, heldU, heldV float64) proofbound.WalkEndBound {
	underivable := proofbound.WalkEndBound{U: math.Inf(1), V: math.Inf(1)}
	record := arcKeyOf(arc)
	key := arcStationKey{arc: record, k: k, n: n}
	point, cached := m.points[key]
	if !cached {
		reading, ok := m.arcs[record]
		if !ok {
			reading = arcReadingOf(arc)
			if len(m.arcs) < chordMemoLimit {
				m.arcs[record] = reading
			}
		}
		if !reading.ok {
			return underivable
		}
		rt := new(big.Rat).SetFrac64(int64(k), int64(n))
		rt.Add(reading.start, rt.Mul(rt, reading.span))
		u, v, ok := reading.end.At(rt)
		if !ok {
			return underivable
		}
		point = [2]proofbound.RatInterval{u, v}
		if len(m.points) < chordMemoLimit {
			m.points[key] = point
		}
	}
	return proofbound.WalkEndBound{
		U: proofbound.IntervalFloatError(point[0], heldU), V: proofbound.IntervalFloatError(point[1], heldV),
	}
}

// WithChordTrigMemo starts fresh, bounded circle station caches for one sequential STEP export.
func WithChordTrigMemo(ctx context.Context) context.Context {
	return context.WithValue(ctx, chordTrigMemoKey{}, newChordMemo())
}

// SharedStations gives ctx one set of station caches for one body's mesh, or
// returns ctx when its caller already did. The caches are for sequential use.
func SharedStations(ctx context.Context) context.Context {
	if memo, _ := ctx.Value(chordTrigMemoKey{}).(*chordMemo); memo != nil {
		return ctx
	}
	return WithChordTrigMemo(ctx)
}

// ChordStationBoundFunc is ChordStationBound, bit for bit, reusing exact circle
// station offsets and arc station points during one build. It uses the caller's
// cache when provided. The returned function is for sequential use.
func ChordStationBoundFunc(ctx context.Context) func(sectionrecord.CurveSegment, int, int, float64, float64) proofbound.WalkEndBound {
	memo, _ := ctx.Value(chordTrigMemoKey{}).(*chordMemo)
	return func(seg sectionrecord.CurveSegment, k, n int, heldU, heldV float64) proofbound.WalkEndBound {
		if memo == nil {
			memo = newChordMemo()
		}
		if arc, ok := seg.(sectionrecord.ArcSeg); ok && k > 0 && k < n {
			return memo.arcBound(arc, k, n, heldU, heldV)
		}
		record, ok := seg.(sectionrecord.CircleSeg)
		if !ok || k <= 0 || k >= n {
			return ChordStationBound(seg, k, n, heldU, heldV)
		}
		underivable := proofbound.WalkEndBound{U: math.Inf(1), V: math.Inf(1)}
		key := circleStationKey{radius: record.Radius, start: record.TStart, end: record.TEnd, k: k, n: n}
		offset, cached := memo.offsets[key]
		if cached {
			u, v := heldU-record.Center.U, heldV-record.Center.V
			// The same rational errors can be measured from the center
			// when the held differences are exact.
			if proofarith.AddRoundError(heldU, -record.Center.U, u) == 0 &&
				proofarith.AddRoundError(heldV, -record.Center.V, v) == 0 {
				return proofbound.WalkEndBound{
					U: proofbound.IntervalFloatError(offset[0], u), V: proofbound.IntervalFloatError(offset[1], v),
				}
			}
		}
		circle, ok := circularbounds.PrepareEndpoint(circularbounds.RecordSegment(seg))
		if !ok {
			return underivable
		}
		if !cached {
			start, span, ok := loftmesh.CircularSegmentRange(record)
			if !ok {
				return underivable
			}
			frac := new(big.Rat).SetFrac64(int64(k), int64(n))
			turn := new(big.Rat).Add(start, new(big.Rat).Mul(frac, span))
			offset[0], offset[1] = circle.CircleOffsetAtTurn(turn, memo.trig)
			if len(memo.offsets) < chordMemoLimit {
				memo.offsets[key] = offset
			}
		}
		u, v := circle.CirclePointFromOffset(offset[0], offset[1])
		return proofbound.WalkEndBound{U: proofbound.IntervalFloatError(u, heldU), V: proofbound.IntervalFloatError(v, heldV)}
	}
}

// ChordStationBound is circularWalkEndBound's interior-sample twin: the proven
// per-component gap between a chord station's held (u, v) and the point the
// RECORD denotes at that station's own parameter.
//
// tessellation.ChordLoop divides a circular walk into n chords and emits station k at
// angle th0 + k·(th1 − th0)/n. Both circular walk kinds parameterise their
// angle affinely in the recorded parameter — a CircleSeg's angle is 2π·T, an
// ArcSeg's is a0 + T·sweep (walkOf) — so that station is the recorded
// parameter TStart + (k/n)·(TEnd − TStart), and k/n is an EXACT rational. It
// is handed to circularEndpointInterval unrounded, through circularPointBound:
// rounding it to a float first would enclose the recorded curve at a
// NEIGHBOURING parameter, and the answer would then be a proof about a point
// this chording never named.
//
// The mechanism per kind is circularEndpointInterval's own: proofbound.TurnSinCosInterval
// for a CircleSeg's exactly-rational turn, proofbound.RadSinCosSpan over proofbound.Atan2Interval for
// an ArcSeg's enclosed angle. Neither ever compares against π.
//
// An enclosure the recorded data cannot state, a parameter that is not
// representable as a rational, and a station index outside the walk's own
// interior all answer +Inf on both components — the underivable bound the
// tessellation refuses on (agent-docs/tessellation-design.md §12), never a zero.
func ChordStationBound(seg sectionrecord.CurveSegment, k, n int, heldU, heldV float64) proofbound.WalkEndBound {
	underivable := proofbound.WalkEndBound{U: math.Inf(1), V: math.Inf(1)}
	if n <= 0 || k <= 0 || k >= n {
		return underivable
	}
	seg, err := sectionrecord.NormalizeSegment(seg)
	if err != nil {
		return underivable
	}
	start, span, ok := loftmesh.CircularSegmentRange(seg)
	if !ok {
		return underivable
	}
	frac := new(big.Rat).SetFrac64(int64(k), int64(n))
	rt := new(big.Rat).Add(start, new(big.Rat).Mul(frac, span))
	return boundarywalk.CircularPointBound(seg, rt, heldU, heldV)
}

// CapOffsetStationBound is ChordStationBound read on a wall's exact OFFSET
// circle at the exact fraction k/n of the wall's own recorded window, k in
// [0, n] inclusive: the gap between a held cap-contour sample and the point
// agent-docs/tessellation-reach-design.md §7's ideal polyhedron B1 places there.
// k == 0 and k == n are the two corner feet.
//
// radiusOffset is the exact rational the offset adds to the segment's own
// radius — −insideSign·d, the value capcontour.CapWallRadiusOffset returns — and the enclosure
// is circularbounds.OffsetEndpointInterval's, so neither the offset nor the station's
// parameter is ever rounded to a float before it is enclosed.
//
// An index outside [0, n], an enclosure the record cannot state and a held
// coordinate that is not finite all answer +Inf on both components — the
// underivable bound the tessellation refuses on (agent-docs/tessellation-design.md
// §12), never a zero.
func CapOffsetStationBound(seg sectionrecord.CurveSegment, k, n int, radiusOffset *big.Rat, heldU, heldV float64) proofbound.WalkEndBound {
	return capOffsetStationBound(seg, k, n, radiusOffset, heldU, heldV, nil)
}

// CapOffsetStationBoundFunc is CapOffsetStationBound, bit for bit, reading a
// wall's fixed bounds and a circle's turns through ctx's station caches when it
// carries them.
func CapOffsetStationBoundFunc(ctx context.Context) func(sectionrecord.CurveSegment, int, int, *big.Rat, float64, float64) proofbound.WalkEndBound {
	memo, _ := ctx.Value(chordTrigMemoKey{}).(*chordMemo)
	if memo == nil {
		return CapOffsetStationBound
	}
	return func(seg sectionrecord.CurveSegment, k, n int, radiusOffset *big.Rat, heldU, heldV float64) proofbound.WalkEndBound {
		return capOffsetStationBound(seg, k, n, radiusOffset, heldU, heldV, memo)
	}
}

func capOffsetStationBound(seg sectionrecord.CurveSegment, k, n int, radiusOffset *big.Rat, heldU, heldV float64,
	memo *chordMemo) proofbound.WalkEndBound {
	underivable := proofbound.WalkEndBound{U: math.Inf(1), V: math.Inf(1)}
	if n <= 0 || k < 0 || k > n || radiusOffset == nil {
		return underivable
	}
	seg, err := sectionrecord.NormalizeSegment(seg)
	if err != nil {
		return underivable
	}
	var reading arcReading
	var trig *proofbound.TurnTrigMemo
	if memo == nil {
		reading = offsetReadingOf(seg, radiusOffset)
	} else {
		reading, trig = memo.wallReadingOf(seg, radiusOffset), memo.trig
	}
	if !reading.ok {
		return underivable
	}
	frac := new(big.Rat).SetFrac64(int64(k), int64(n))
	rt := new(big.Rat).Add(reading.start, new(big.Rat).Mul(frac, reading.span))
	uIv, vIv, ok := reading.end.AtWithMemo(rt, trig)
	if !ok {
		return underivable
	}
	return proofbound.WalkEndBound{U: proofbound.IntervalFloatError(uIv, heldU), V: proofbound.IntervalFloatError(vIv, heldV)}
}
