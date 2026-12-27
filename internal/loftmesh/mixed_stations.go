package loftmesh

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// lineCircularCellPoints is the arm of a line paired with a circular segment (agent-docs/loft-design.md §3.2). The
// circular side decides the station count and is walked as a circular pair's side is. The line is divided into as many
// equal parts, so both sides are joined at equal shares of their lengths. A line cell is its own chord, so the
// per-cell departure is the circular side's sagitta.
func lineCircularCellPoints(w0, w1 survey2d.SegmentWalk, seg0, seg1 sectionrecord.CurveSegment, target float64) ([]sectionrecord.Point2, []sectionrecord.Point2, float64, []float64, float64, error) {
	m, s0, s1, err := SettleRecordStationCount(w0, w1, seg0, seg1, target)
	if err != nil {
		return nil, nil, 0, nil, 0, err
	}
	var sides [2][]LoftStation
	var round [2]float64
	walks := [2]survey2d.SegmentWalk{w0, w1}
	for i, seg := range [2]sectionrecord.CurveSegment{seg0, seg1} {
		if walks[i].IsLine() {
			sides[i], round[i] = lineStationChain(walks[i], seg, m)
		} else {
			sides[i], round[i] = LoftCircularStationChain(RecordCircularSide(walks[i], seg), m)
		}
	}
	stationUpper := math.Max(round[0], round[1])
	if proofbound.IsNonFinite(stationUpper) {
		return nil, nil, 0, nil, 0, ErrLoftStationDisplacementUnderivable
	}
	for k := range m - 1 {
		if (sides[0][k] == sides[0][k+1]) != (sides[1][k] == sides[1][k+1]) {
			return nil, nil, 0, nil, 0, fmt.Errorf(`%w: chord cell %d of this paired segment collapses to one point on only one of the two sections`, decaderr.ErrUnsupported, k)
		}
	}
	sagitta := math.Max(s0, s1)
	matched := make([]float64, m)
	for i := range matched {
		matched[i] = sagitta
	}
	return stationPoints(sides[0]), stationPoints(sides[1]), sagitta, matched, stationUpper, nil
}

// lineStationChain is the stations of a line divided into m equal parts, without its end, and how far one of them lies at
// most from the point the record denotes there. Station k denotes the recorded line at the exact parameter
// TStart + (k/m)(TEnd - TStart) and holds the floats nearest it. It answers +Inf where the record states no such point.
func lineStationChain(w survey2d.SegmentWalk, seg sectionrecord.CurveSegment, m int) ([]LoftStation, float64) {
	pts := make([]LoftStation, m)
	pts[0] = LoftStation{U: w.StartU, V: w.StartV}
	round := math.Max(WalkEndPlaneDelta(w.StartBound), WalkEndPlaneDelta(w.EndBound))
	normal, err := sectionrecord.NormalizeSegment(seg)
	line, ok := normal.(sectionrecord.LineSeg)
	if err != nil || !ok {
		return pts, math.Inf(1)
	}
	var exact [6]*big.Rat
	for i, f := range [6]float64{line.Start.U, line.Start.V, line.End.U, line.End.V, line.TStart, line.TEnd} {
		if exact[i] = proofarith.FloatRat(f); exact[i] == nil {
			return pts, math.Inf(1)
		}
	}
	span := new(big.Rat).Sub(exact[5], exact[4])
	for k := 1; k < m; k++ {
		t := new(big.Rat).Mul(span, big.NewRat(int64(k), int64(m)))
		t.Add(t, exact[4])
		var held, off [2]float64
		for i := range 2 {
			at := new(big.Rat).Sub(exact[2+i], exact[i])
			at.Add(at.Mul(at, t), exact[i])
			held[i], _ = proofarith.RatFloat64(at)
			off[i] = proofbound.IntervalFloatError(proofbound.PointInterval(at), held[i])
		}
		pts[k] = LoftStation{U: held[0], V: held[1]}
		round = math.Max(round, proofbound.Radius2D(off[0], off[1]))
	}
	return pts, round
}
