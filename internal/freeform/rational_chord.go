package freeform

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// RationalStation is a rounded span point at an exactly representable dyadic
// parameter. Neighboring chords share the station and its coordinates.
type RationalStation struct {
	Parameter float64
	Point     r3.Vec
}

// RationalChordChain encloses the departure to the rounded chords at matching
// parameters. Bound is an outward millimetre bound in both directions.
type RationalChordChain struct {
	Stations []RationalStation
	Bound    float64
}

// Chords bisects the span in parameter order. The caller supplies a positive
// finite millimetre target, a positive chord limit at most MaxChordsPerWalk,
// and the same work meter it uses for the rest of the net.
func (s RationalSpan) Chords(ctx context.Context, work *FreeformWork, target float64, maxChords int) (RationalChordChain, error) {
	if math.IsNaN(target) || math.IsInf(target, 0) {
		return RationalChordChain{}, decaderr.ErrNotFinite
	}
	if target <= 0 || maxChords <= 0 || maxChords > MaxChordsPerWalk {
		return RationalChordChain{}, fmt.Errorf("%w: invalid rational span chord allowance", decaderr.ErrDegenerate)
	}
	if err := s.charge(ctx, work, 12); err != nil {
		return RationalChordChain{}, err
	}
	start, err := roundedControl(&s.controls[0])
	if err != nil {
		return RationalChordChain{}, err
	}
	end, err := roundedControl(&s.controls[len(s.controls)-1])
	if err != nil {
		return RationalChordChain{}, err
	}
	walk := rationalChordWalk{
		ctx: ctx, work: work, target: new(big.Rat).SetFloat64(target),
		maxChords: maxChords, stations: []RationalStation{{Point: start}},
	}
	if err := walk.visit(s, 0, 1, start, end); err != nil {
		return RationalChordChain{}, err
	}
	return RationalChordChain{Stations: walk.stations, Bound: proofbound.RatFloatUp(&walk.bound)}, nil
}

func roundedControl(control *integerControl) (r3.Vec, error) {
	point := coordinates(control)
	x, _ := point[0].Float64()
	y, _ := point[1].Float64()
	z, _ := point[2].Float64()
	value := r3.NewVec(x, y, z)
	if !proofbound.FiniteVec(value) {
		return r3.Vec{}, fmt.Errorf("%w: rational span point exceeds the coordinate range", decaderr.ErrUnsupported)
	}
	return value, nil
}

type rationalChordWalk struct {
	ctx       context.Context
	work      *FreeformWork
	target    *big.Rat
	maxChords int
	stations  []RationalStation
	bound     big.Rat
}

func (w *rationalChordWalk) visit(span RationalSpan, lo, hi float64, start, end r3.Vec) error {
	if len(w.stations) > w.maxChords {
		return fmt.Errorf("%w: rational span exceeds %d chords", decaderr.ErrUnsupported, w.maxChords)
	}
	if err := span.charge(w.ctx, w.work, uint64(32*len(span.controls))); err != nil {
		return err
	}
	bound := span.chordBound(start, end)
	if bound.Cmp(w.target) <= 0 {
		if bound.Cmp(&w.bound) > 0 {
			w.bound.Set(bound)
		}
		w.stations = append(w.stations, RationalStation{Parameter: hi, Point: end})
		return nil
	}
	// Every accepted cell needs two distinct dyadic parameters even after
	// rounding. Refuse before attempting a split past the common precision.
	if hi-lo <= 0x1p-52 {
		return fmt.Errorf("%w: rational span chord exceeds dyadic parameter precision", decaderr.ErrUnsupported)
	}
	left, right, err := span.split(w.ctx, w.work)
	if err != nil {
		return err
	}
	point, err := roundedControl(&right.controls[0])
	if err != nil {
		return err
	}
	middle := (lo + hi) / 2
	if err := w.visit(left, lo, middle, start, point); err != nil {
		return err
	}
	return w.visit(right, middle, hi, point, end)
}

// chordBound uses the degree-(n+1) Bernstein controls of P − W·L over the
// positive controls of the elevated W. L is the chord between rounded end
// points. Each coordinate ratio stays inside its control-ratio hull. Summing
// the largest absolute coordinate errors bounds the Euclidean displacement.
func (s RationalSpan) chordBound(start, end r3.Vec) *big.Rat {
	n := len(s.controls)
	a := [3]float64{start.X, start.Y, start.Z}
	b := [3]float64{end.X, end.Y, end.Z}
	var total big.Rat
	for axis := range a {
		first, last := new(big.Rat).SetFloat64(a[axis]), new(big.Rat).SetFloat64(b[axis])
		var upper big.Rat
		for i := 0; i <= n; i++ {
			var position, weight, startWeight, endWeight big.Int
			if i < n {
				factor := big.NewInt(int64(n - i))
				position.Mul(&s.controls[i][axis], factor)
				startWeight.Mul(&s.controls[i][3], factor)
			}
			if i > 0 {
				factor := big.NewInt(int64(i))
				var term big.Int
				position.Add(&position, term.Mul(&s.controls[i-1][axis], factor))
				endWeight.Mul(&s.controls[i-1][3], factor)
			}
			weight.Add(&startWeight, &endWeight)
			var gap, term big.Rat
			gap.SetInt(&position)
			gap.Sub(&gap, term.Mul(term.SetInt(&startWeight), first))
			gap.Sub(&gap, term.Mul(term.SetInt(&endWeight), last))
			gap.Abs(&gap).Quo(&gap, term.SetInt(&weight))
			if gap.Cmp(&upper) > 0 {
				upper.Set(&gap)
			}
		}
		total.Add(&total, &upper)
	}
	return &total
}

func (s RationalSpan) split(ctx context.Context, work *FreeformWork) (RationalSpan, RationalSpan, error) {
	n := len(s.controls)
	width := s.bits + n - 1
	if err := ctx.Err(); err != nil {
		return RationalSpan{}, RationalSpan{}, err
	}
	if err := work.Step(CostMul(uint64(2*n*n+18*n), WidthUnits(width))); err != nil {
		return RationalSpan{}, RationalSpan{}, err
	}
	left := RationalSpan{controls: make([]integerControl, n)}
	right := RationalSpan{controls: make([]integerControl, n)}
	level := s.copyControls()
	// Skip division by two during de Casteljau. Shift each extracted row's
	// endpoints so every child control has the same common factor 2^(n-1).
	for last := n - 1; last >= 0; last-- {
		for axis := range 4 {
			left.controls[n-1-last][axis].Lsh(&level[0][axis], uint(last))
			right.controls[last][axis].Lsh(&level[last][axis], uint(last))
			left.bits = max(left.bits, left.controls[n-1-last][axis].BitLen())
			right.bits = max(right.bits, right.controls[last][axis].BitLen())
		}
		for i := range last {
			for axis := range 4 {
				level[i][axis].Add(&level[i][axis], &level[i+1][axis])
			}
		}
	}
	return left, right, nil
}
