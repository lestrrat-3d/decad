package prismcells

import (
	"context"
	"errors"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

func retainCertifiedDisjointCut(ctx context.Context, budget *proofbound.WorkBudget,
	target, tool, existing prismrecord.Payload) (prismrecord.Payload, error) {
	unchanged, err := certifiedDisjointRectangleCut(ctx, budget, target, tool)
	if err != nil {
		if ctx.Err() != nil {
			return prismrecord.Payload{}, ctx.Err()
		}
		var limit *proofbound.WorkLimitError
		if errors.As(err, &limit) || errors.Is(err, proofbound.ErrWallWorkBudget) {
			return existing, nil
		}
		return prismrecord.Payload{}, err
	}
	if unchanged {
		return unchangedCutPayload(target), nil
	}
	return existing, nil
}

// optionalCertifiedDisjointCut checks separation after a coplanarity miss.
// A proof-budget miss keeps the existing fallback.
// Cancellation and other errors propagate.
func optionalCertifiedDisjointCut(ctx context.Context, budget *proofbound.WorkBudget,
	target, tool prismrecord.Payload) (bool, error) {
	unchanged, err := certifiedDisjointRectangleCut(ctx, budget, target, tool)
	if err == nil {
		return unchanged, nil
	}
	if ctx.Err() != nil {
		return false, ctx.Err()
	}
	var limit *proofbound.WorkLimitError
	if errors.As(err, &limit) || errors.Is(err, proofbound.ErrWallWorkBudget) {
		return false, nil
	}
	return false, err
}

// certifiedDisjointRectangleCut proves that two undisplaced rectangular
// sections are strictly apart in one shared frame coordinate. It returns
// false for every shape or placement outside that narrow proof.
func certifiedDisjointRectangleCut(ctx context.Context, budget *proofbound.WorkBudget,
	a, b prismrecord.Payload) (bool, error) {
	if budget.Replay {
		return false, nil
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	if !rectCutPayload(a) || !rectCutPayload(b) ||
		a.Frame.U() != b.Frame.U() || a.Frame.V() != b.Frame.V() || a.Frame.N() != b.Frame.N() || a.Xform != b.Xform {
		return false, nil
	}
	if !rectangleLineEnds(a.Profile.Outer) || !rectangleLineEnds(b.Profile.Outer) {
		return false, nil
	}
	if _, err := budget.StepN(48); err != nil {
		return false, err
	}
	// Sections at one frame origin have no offset between them, so their float
	// coordinates order exactly: ranges that meet on both axes prove nothing
	// apart, whatever shape the loops are.
	if a.Frame.Origin() == b.Frame.Origin() && boundsMeet(a.Profile.Outer, b.Profile.Outer) {
		return false, ctx.Err()
	}
	aPoints, ok := exactRectangle(a.Profile.Outer)
	if err := ctx.Err(); err != nil {
		return false, err
	}
	if !ok {
		return false, nil
	}
	bPoints, ok := exactRectangle(b.Profile.Outer)
	if err := ctx.Err(); err != nil {
		return false, err
	}
	if !ok {
		return false, nil
	}
	offset, ok := exactFrameOffset(a.Frame, b.Frame)
	if err := ctx.Err(); err != nil {
		return false, err
	}
	if !ok {
		return false, nil
	}
	for axis := range 2 {
		aLo, aHi := exactRange(aPoints, axis, nil)
		bLo, bHi := exactRange(bPoints, axis, offset[axis])
		if aHi.Cmp(bLo) < 0 || bHi.Cmp(aLo) < 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
			return true, nil
		}
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	return false, nil
}

func rectCutPayload(p prismrecord.Payload) bool {
	return !p.SurfaceResult && len(p.Profile.Holes) == 0 && len(p.Profile.Outer.Segments) == 4 &&
		p.SectionDelta == 0 && p.Z0Delta == 0 && p.Z1Delta == 0 &&
		len(p.BlendSegs) == 0 && p.BlendKind == "" && p.Frame.IsValid() && p.Xform.IsValid() &&
		finiteFloat(p.Z0) && finiteFloat(p.Z1) && p.Z0 < p.Z1
}

func rectangleLineEnds(loop sectionrecord.LoopRecord) bool {
	for i, segment := range loop.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok || line.TStart != 0 || line.TEnd != 1 || line.Start == line.End ||
			!finitePoint2(line.Start) || !finitePoint2(line.End) {
			return false
		}
		next, ok := loop.Segments[(i+1)%len(loop.Segments)].(sectionrecord.LineSeg)
		if !ok || line.End != next.Start {
			return false
		}
	}
	return true
}

// boundsMeet reports whether the ranges of the two loops' segment starts meet
// on both axes. Both loops have passed rectangleLineEnds.
func boundsMeet(a, b sectionrecord.LoopRecord) bool {
	bounds := func(loop sectionrecord.LoopRecord) (lo, hi sectionrecord.Point2) {
		for i, segment := range loop.Segments {
			line, ok := segment.(sectionrecord.LineSeg)
			if !ok {
				continue
			}
			p := line.Start
			if i == 0 {
				lo, hi = p, p
			}
			lo.U, lo.V = min(lo.U, p.U), min(lo.V, p.V)
			hi.U, hi.V = max(hi.U, p.U), max(hi.V, p.V)
		}
		return lo, hi
	}
	aLo, aHi := bounds(a)
	bLo, bHi := bounds(b)
	return aHi.U >= bLo.U && bHi.U >= aLo.U && aHi.V >= bLo.V && bHi.V >= aLo.V
}

type exactPoint2 struct{ u, v *big.Rat }

func exactRectangle(loop sectionrecord.LoopRecord) ([4]exactPoint2, bool) {
	var points [4]exactPoint2
	for i, segment := range loop.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return points, false
		}
		u, v := proofarith.FloatRat(line.Start.U), proofarith.FloatRat(line.Start.V)
		if u == nil || v == nil {
			return points, false
		}
		points[i] = exactPoint2{u: u, v: v}
	}
	for i := range 4 {
		prev, curr, next := points[i], points[(i+1)%4], points[(i+2)%4]
		e1u := new(big.Rat).Sub(curr.u, prev.u)
		e1v := new(big.Rat).Sub(curr.v, prev.v)
		e2u := new(big.Rat).Sub(next.u, curr.u)
		e2v := new(big.Rat).Sub(next.v, curr.v)
		cross := new(big.Rat).Sub(new(big.Rat).Mul(e1u, e2v), new(big.Rat).Mul(e1v, e2u))
		if cross.Sign() == 0 || (i > 0 && cross.Sign() != exactTurn(points)) {
			return points, false
		}
	}
	if !sameDiagonalMidpoint(points) {
		return points, false
	}
	dot := new(big.Rat).Add(
		new(big.Rat).Mul(new(big.Rat).Sub(points[1].u, points[0].u), new(big.Rat).Sub(points[2].u, points[1].u)),
		new(big.Rat).Mul(new(big.Rat).Sub(points[1].v, points[0].v), new(big.Rat).Sub(points[2].v, points[1].v)),
	)
	return points, dot.Sign() == 0
}

func exactTurn(points [4]exactPoint2) int {
	p0, p1, p2 := points[0], points[1], points[2]
	x1 := new(big.Rat).Sub(p1.u, p0.u)
	y1 := new(big.Rat).Sub(p1.v, p0.v)
	x2 := new(big.Rat).Sub(p2.u, p1.u)
	y2 := new(big.Rat).Sub(p2.v, p1.v)
	return new(big.Rat).Sub(new(big.Rat).Mul(x1, y2), new(big.Rat).Mul(y1, x2)).Sign()
}

func sameDiagonalMidpoint(points [4]exactPoint2) bool {
	return new(big.Rat).Add(points[0].u, points[2].u).Cmp(new(big.Rat).Add(points[1].u, points[3].u)) == 0 &&
		new(big.Rat).Add(points[0].v, points[2].v).Cmp(new(big.Rat).Add(points[1].v, points[3].v)) == 0
}

func exactFrameOffset(a, b interface {
	Origin() r3.Vec
	U() r3.Vec
	V() r3.Vec
	N() r3.Vec
}) ([3]*big.Rat, bool) {
	var result [3]*big.Rat
	aOrigin, bOrigin := a.Origin(), b.Origin()
	aAxes := [3]r3.Vec{a.U(), a.V(), a.N()}
	rows := [3][4]*big.Rat{}
	for row := range 3 {
		for col := range 3 {
			value := []float64{aAxes[col].X, aAxes[col].Y, aAxes[col].Z}[row]
			rows[row][col] = proofarith.FloatRat(value)
			if rows[row][col] == nil {
				return result, false
			}
		}
		aValue := []float64{aOrigin.X, aOrigin.Y, aOrigin.Z}[row]
		bValue := []float64{bOrigin.X, bOrigin.Y, bOrigin.Z}[row]
		aRat, bRat := proofarith.FloatRat(aValue), proofarith.FloatRat(bValue)
		if aRat == nil || bRat == nil {
			return result, false
		}
		rows[row][3] = new(big.Rat).Sub(bRat, aRat)
	}
	for col := range 3 {
		pivot := col
		for pivot < 3 && rows[pivot][col].Sign() == 0 {
			pivot++
		}
		if pivot == 3 {
			return result, false
		}
		rows[col], rows[pivot] = rows[pivot], rows[col]
		divisor := new(big.Rat).Set(rows[col][col])
		for j := col; j < 4; j++ {
			rows[col][j].Quo(rows[col][j], divisor)
		}
		for row := range 3 {
			if row == col {
				continue
			}
			factor := new(big.Rat).Set(rows[row][col])
			for j := col; j < 4; j++ {
				rows[row][j].Sub(rows[row][j], new(big.Rat).Mul(factor, rows[col][j]))
			}
		}
	}
	for i := range 3 {
		result[i] = new(big.Rat).Set(rows[i][3])
	}
	return result, true
}

func exactRange(points [4]exactPoint2, axis int, offset *big.Rat) (*big.Rat, *big.Rat) {
	coord := func(p exactPoint2) *big.Rat {
		v := p.u
		if axis == 1 {
			v = p.v
		}
		if offset == nil {
			return new(big.Rat).Set(v)
		}
		return new(big.Rat).Add(v, offset)
	}
	lo, hi := coord(points[0]), coord(points[0])
	for i := 1; i < len(points); i++ {
		v := coord(points[i])
		if v.Cmp(lo) < 0 {
			lo = v
		}
		if v.Cmp(hi) > 0 {
			hi = v
		}
	}
	return lo, hi
}

func finitePoint2(p sectionrecord.Point2) bool {
	return finiteFloat(p.U) && finiteFloat(p.V)
}

func finiteFloat(value float64) bool {
	return !math.IsNaN(value) && !math.IsInf(value, 0)
}

func unchangedCutPayload(target prismrecord.Payload) prismrecord.Payload {
	profile := momentinput.Profile{Outer: target.Profile.Outer}
	profile.Outer.Segments = append([]sectionrecord.CurveSegment(nil), target.Profile.Outer.Segments...)
	return prismrecord.Payload{
		Profile:   profile,
		Frame:     target.Frame,
		Xform:     target.Xform,
		Z0:        target.Z0,
		Z1:        target.Z1,
		Z0Denoted: target.Z0Denoted,
		Z1Denoted: target.Z1Denoted,
	}
}
