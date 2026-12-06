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
	return ProveExteriorCollarSourceCaps(ctx, s, grid, caps, 0)
}

// ProveExteriorCollarSourceCaps includes sourceMotion in the upper trim strip.
// The lower and front plane checks still concern the nominal pipe and its
// held triangles. The caller bounds any source events at those planes.
func ProveExteriorCollarSourceCaps(ctx context.Context, s ExteriorCollar, grid ExteriorCollarGrid,
	caps ExteriorCollarCaps, sourceMotion float64,
) (ExteriorCollarProof, float64, error) {
	if proofbound.IsNonFinite(caps.Top) || proofbound.IsNonFinite(caps.Bottom) ||
		proofbound.IsNonFinite(caps.Front) || !(caps.Bottom < caps.Top) || !s.admitted() ||
		!(sourceMotion >= 0) || proofbound.IsNonFinite(sourceMotion) {
		return ExteriorCollarProof{}, 0, fmt.Errorf("%w: invalid exterior collar cap level", decaderr.ErrUnsupported)
	}
	if !s.clearsCaps(caps) {
		return ExteriorCollarProof{}, 0, fmt.Errorf("%w: exterior collar crosses its lower Z or upper Y level", decaderr.ErrUnsupported)
	}
	patch, err := ProveExteriorCollar(ctx, s, grid)
	if err != nil {
		return ExteriorCollarProof{}, 0, err
	}
	delta := proofbound.AbsSumUpper(patch.Chord, patch.Station, sourceMotion)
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
			section := s.prepareExterior(part, u0, u1)
			for v := range grid.Rows {
				v0, v1 := big.NewRat(int64(v), int64(grid.Rows)), big.NewRat(int64(v+1), int64(grid.Rows))
				f, _, _, ok := s.evalPreparedExterior(&section, v0, v1, -1)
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
	if proofbound.IsNonFinite(caps.Bottom) || proofbound.IsNonFinite(caps.Front) {
		return false
	}
	minZ, maxY := s.exteriorCapExtrema()
	return minZ.Cmp(proofarith.FloatRat(caps.Bottom)) >= 0 && maxY.Cmp(proofarith.FloatRat(caps.Front)) <= 0
}

func (s ExteriorCollar) exteriorCapExtrema() (*big.Rat, *big.Rat) {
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
	return minZ, maxY
}

// BoundExteriorLowerContact encloses the near-tangency part of the nominal
// pipe. A source displacement of at most delta can only make the pipe cross
// bottom inside that part. The enclosure is a radius about the nominal base
// foot at the lowest station. A zero result certifies strict clearance.
func (s ExteriorCollar) BoundExteriorLowerContact(bottom, delta float64) (float64, error) {
	if !s.admitted() || proofbound.IsNonFinite(bottom) ||
		!(delta >= 0 && delta < s.CapsuleRadius) ||
		s.SpineStart.X != s.WallOrigins[0].X || !(s.SpineStart.Z < s.SpineEnd.Z) {
		return 0, exteriorLowerRefusal()
	}
	r := proofarith.FloatRat(s.FilletRadius)
	offset := new(big.Rat).Add(r, proofarith.FloatRat(s.CapsuleRadius))
	lowest := new(big.Rat).Sub(proofarith.FloatRat(s.SpineStart.Z), offset)
	clearance := new(big.Rat).Sub(lowest, proofarith.FloatRat(bottom))
	if clearance.Sign() < 0 {
		return 0, exteriorLowerRefusal()
	}
	near := new(big.Rat).Sub(proofarith.FloatRat(delta), clearance)
	if near.Sign() < 0 {
		return 0, nil
	}
	p := intervaljet.Point
	h := p(proofbound.RatFloatUp(near))
	a := exteriorXZ(s.SpineStart.X, s.SpineStart.Z)
	b := exteriorXZ(s.SpineEnd.X, s.SpineEnd.Z)
	spine := b.sub(a)
	length, ok := spine.norm()
	if !ok || spine[1].Lo <= 0 {
		return 0, exteriorLowerRefusal()
	}
	// At height lowest+h, the generating spine point rose at most h, and
	// 1+nB.Z is at most h/(R+r). The first bounds the spine travel. The
	// second bounds the direction's chord from -Z.
	d := p(s.CapsuleRadius).Add(p(s.FilletRadius))
	bend, ok := h.Div(d)
	if !ok || bend.Hi >= 1 {
		return 0, exteriorLowerRefusal()
	}
	normal, ok := p(2).Mul(bend).Sqrt()
	if !ok || normal.Hi >= 1 {
		return 0, exteriorLowerRefusal()
	}
	spineTravel, ok := h.Mul(length).Div(spine[1])
	if !ok {
		return 0, exteriorLowerRefusal()
	}
	xTravel := spineTravel.Add(d.Mul(normal))
	if xTravel.Hi >= min(s.WallRadii[0], s.WallRadii[1]) {
		return 0, exteriorLowerRefusal()
	}
	// Wall-foot X scales down from the centre X, and its graph height
	// changes by no more than that horizontal travel from the meridian.
	footTravel := p(2).Mul(xTravel).Add(h)
	// The blended normal has length at most one before normalization.
	// Its upwards contribution to pipe Z is therefore at least r*v*|nB.Z|.
	v, ok := h.Div(p(s.FilletRadius).Mul(p(1).Sub(bend)))
	bearing, bearingOK := p(1).Sub(normal).Mul(p(.5)).Sqrt()
	if !ok || !bearingOK || bearing.Lo <= 0 {
		return 0, exteriorLowerRefusal()
	}
	rowTravel := proofbound.DivUpper(p(2).Mul(p(s.FilletRadius)).Mul(v).Hi, bearing.Lo)
	bound := proofbound.AbsSumUpper(footTravel.Hi, rowTravel, delta)
	if proofbound.IsNonFinite(bound) {
		return 0, exteriorLowerRefusal()
	}
	return bound, nil
}

func exteriorLowerRefusal() error {
	return fmt.Errorf("%w: exterior collar lower contact has no bounded neighborhood", decaderr.ErrUnsupported)
}

func trimRefusal(part, u, v int) error {
	return fmt.Errorf("%w: exterior collar cap crosses an undecided cell %d/%d/%d", decaderr.ErrUnsupported, part, u, v)
}
