package saddlecanal

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// ExteriorCollarCaps gives the base's two Z levels and the arm's upper Y level.
type ExteriorCollarCaps struct{ Bottom, Top, Front float64 }

// ProveExteriorCollarCaps proves the bounded patch and seams for the nominal
// pipe. Both straight spans cross the top plane. The whole nominal pipe and
// its held triangles stay inside the other two planes. Held and its triangle
// split have the same contract as in ProveExteriorCollar.
func ProveExteriorCollarCaps(ctx context.Context, s ExteriorCollar, grid ExteriorCollarGrid,
	caps ExteriorCollarCaps,
) (ExteriorCollarProof, float64, error) {
	if proofbound.IsNonFinite(caps.Top) || proofbound.IsNonFinite(caps.Bottom) ||
		proofbound.IsNonFinite(caps.Front) || !(caps.Bottom < caps.Top) || !s.admitted() {
		return ExteriorCollarProof{}, 0, fmt.Errorf("%w: invalid exterior collar cap level", decaderr.ErrUnsupported)
	}
	if !s.clearsCaps(caps) {
		return ExteriorCollarProof{}, 0, fmt.Errorf("%w: exterior collar crosses its lower Z or upper Y level", decaderr.ErrUnsupported)
	}
	patch, err := ProveExteriorCollar(ctx, s, grid)
	if err != nil {
		return ExteriorCollarProof{}, 0, err
	}
	delta := proofbound.AbsSumUpper(patch.Chord, patch.Station)
	strip := intervaljet.Point(caps.Top).Add(intervaljet.Interval{Lo: -delta, Hi: delta})
	maxSlide := 0.0
	base, count := 0, grid.stationCount()
	for part, span := range grid.Spans {
		for u := range len(span) - 1 {
			if err := ctx.Err(); err != nil {
				return ExteriorCollarProof{}, 0, err
			}
			for v := 0; v <= grid.Rows; v++ {
				p := grid.Held(base+u, v)
				if !(p.Z >= caps.Bottom && p.Y <= caps.Front) {
					return ExteriorCollarProof{}, 0, trimRefusal(part, u, v)
				}
			}
			u0, u1 := proofarith.FloatRat(span[u]), proofarith.FloatRat(span[u+1])
			for v := range grid.Rows {
				v0, v1 := big.NewRat(int64(v), int64(grid.Rows)), big.NewRat(int64(v+1), int64(grid.Rows))
				f, _, _, ok := s.eval(part, u0, u1, v0, v1)
				if !ok {
					return ExteriorCollarProof{}, 0, trimRefusal(part, u, v)
				}
				z := f[2].V
				switch part {
				case 1:
					if z.Lo <= strip.Hi {
						return ExteriorCollarProof{}, 0, trimRefusal(part, u, v)
					}
					continue
				case 3:
					if z.Hi >= strip.Lo {
						return ExteriorCollarProof{}, 0, trimRefusal(part, u, v)
					}
					continue
				}
				if z.Hi < strip.Lo || z.Lo > strip.Hi {
					continue
				}
				slope := f[2].A
				if part == 2 {
					slope = slope.Neg()
				}
				next := (base + u + 1) % count
				bottom := grid.Held(base+u, v).Z < grid.Held(next, v).Z
				top := grid.Held(base+u, v+1).Z < grid.Held(next, v+1).Z
				if part == 2 {
					bottom = grid.Held(base+u, v).Z > grid.Held(next, v).Z
					top = grid.Held(base+u, v+1).Z > grid.Held(next, v+1).Z
				}
				if slope.Lo <= 0 || !bottom || !top {
					return ExteriorCollarProof{}, 0, trimRefusal(part, u, v)
				}
				horizontal, ok := f[0].A.Sq().Add(f[1].A.Sq()).Sqrt()
				if !ok {
					return ExteriorCollarProof{}, 0, trimRefusal(part, u, v)
				}
				maxSlide = max(maxSlide, proofbound.DivUpper(horizontal.Hi, slope.Lo))
			}
		}
		base += len(span) - 1
	}
	bound := proofbound.AbsSumUpper(delta, proofbound.ProductUpper(delta, maxSlide))
	if proofbound.IsNonFinite(bound) {
		return ExteriorCollarProof{}, 0, fmt.Errorf("%w: exterior collar cap has no finite crossing bound", decaderr.ErrUnsupported)
	}
	return patch, bound, nil
}

func (s ExteriorCollar) clearsCaps(caps ExteriorCollarCaps) bool {
	r := proofarith.FloatRat(s.FilletRadius)
	// Where the arm normal points down, the pipe point stays at or above
	// the offset centre. Else it lies at most r below the capsule spine.
	minZ := proofarith.FloatRat(min(s.SpineStart.Z, s.SpineEnd.Z))
	minZ.Sub(minZ, proofarith.FloatRat(s.CapsuleRadius))
	minZ.Sub(minZ, r)
	// The pipe's normal has nonnegative Y. The top of the offset graphs
	// bounds the centre and the pipe from above.
	maxY := proofarith.FloatRat(s.WallOrigins[0].Y)
	maxY.Add(maxY, proofarith.FloatRat(s.WallRadii[0]))
	maxY.Add(maxY, r)
	return minZ.Cmp(proofarith.FloatRat(caps.Bottom)) >= 0 && maxY.Cmp(proofarith.FloatRat(caps.Front)) <= 0
}

func trimRefusal(part, u, v int) error {
	return fmt.Errorf("%w: exterior collar cap crosses an undecided cell %d/%d/%d", decaderr.ErrUnsupported, part, u, v)
}
