package saddlecanal

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// ExteriorFootBound encloses a paired boundary walk on one swept wall,
// before and after clipping it at the upper base cap. Add any subsequent
// clipping-coordinate movement and edge-lifting error separately.
type ExteriorFootBound struct{ Walk, Trimmed float64 }

// ProveExteriorFeet bounds the two attachment walks, on the base and arm
// respectively. stationError bounds the deviations of the stored grid
// stations from their nominal points, plus any motion to the source pipe.
func (s ExteriorCollar) ProveExteriorFeet(ctx context.Context, grid ExteriorCollarGrid,
	level, stationError float64,
) ([2]ExteriorFootBound, error) {
	var result [2]ExteriorFootBound
	if !grid.valid() || !s.admitted() || !(stationError >= 0) ||
		proofbound.IsNonFinite(level) || proofbound.IsNonFinite(stationError) {
		return result, exteriorFootRefusal()
	}
	for i, row := range [2]int{0, grid.Rows} {
		b, err := s.exteriorFootTrim(ctx, grid, i, row, level, stationError)
		if err != nil {
			return [2]ExteriorFootBound{}, err
		}
		result[i] = b
	}
	return result, nil
}

func (s ExteriorCollar) exteriorFootTrim(ctx context.Context, grid ExteriorCollarGrid,
	i, row int, level, stationError float64,
) (ExteriorFootBound, error) {
	v := big.NewRat(int64(i), 1)
	chord, slide := 0.0, 0.0
	var nearUpper, farLower float64
	count, base := grid.stationCount(), 0
	for part, span := range grid.Spans {
		for u := range len(span) - 1 {
			if err := ctx.Err(); err != nil {
				return ExteriorFootBound{}, err
			}
			start, end := proofarith.FloatRat(span[u]), proofarith.FloatRat(span[u+1])
			f, _, join, ok := s.evalExterior(part, start, end, v, v, i)
			if !ok {
				return ExteriorFootBound{}, exteriorFootRefusal()
			}
			h := proofbound.RatFloatUp(new(big.Rat).Sub(end, start))
			// The arm foot's XZ follows the capsule and its Y follows the
			// offset graph, whose slope is zero on both sides of the join.
			chord = max(chord, footChordBound(f, h, join && i == 0))
			switch part {
			case 1:
				if u == 0 || f[2].V.Lo < farLower {
					farLower = f[2].V.Lo
				}
			case 3:
				if u == 0 || f[2].V.Hi > nearUpper {
					nearUpper = f[2].V.Hi
				}
			default:
				slope := f[2].A
				a := grid.Held(base+u, row).Z
				b := grid.Held((base+u+1)%count, row).Z
				if part == 2 {
					slope, a, b = slope.Neg(), b, a
				}
				speed, ok := f[0].A.Sq().Add(f[1].A.Sq()).Sqrt()
				if !ok || slope.Lo <= 0 || a >= b {
					return ExteriorFootBound{}, exteriorFootRefusal()
				}
				slide = max(slide, proofbound.DivUpper(speed.Hi, slope.Lo))
			}
		}
		base += len(span) - 1
	}
	walk := proofbound.AbsSumUpper(chord, stationError)
	strip := intervaljet.Point(level).Add(intervaljet.Interval{Lo: -walk, Hi: walk})
	if farLower <= strip.Hi || nearUpper >= strip.Lo {
		return ExteriorFootBound{}, exteriorFootRefusal()
	}
	trimmed := proofbound.AbsSumUpper(walk, proofbound.ProductUpper(walk, slide))
	if proofbound.IsNonFinite(trimmed) {
		return ExteriorFootBound{}, exteriorFootRefusal()
	}
	return ExteriorFootBound{Walk: walk, Trimmed: trimmed}, nil
}

func footChordBound(f intervaljet.JVec, h float64, join bool) float64 {
	if join {
		width := proofbound.AbsSumUpper(f[0].A.Width(), f[1].A.Width(), f[2].A.Width())
		return proofbound.ProductUpper(width, proofbound.DivUpper(h, 4))
	}
	accel, ok := f[0].AA.Sq().Add(f[1].AA.Sq()).Add(f[2].AA.Sq()).Sqrt()
	if !ok {
		return math.Inf(1)
	}
	return proofbound.ProductUpper(accel.Hi, proofbound.DivUpper(proofbound.ProductUpper(h, h), 8))
}

func exteriorFootRefusal() error {
	return fmt.Errorf("%w: exterior collar feet have no bounded trim correspondence", decaderr.ErrUnsupported)
}
