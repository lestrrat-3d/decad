package exactcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

func orient(a, b, c PlanePoint) int {
	x := new(big.Rat).Sub(b.X, a.X)
	y := new(big.Rat).Sub(b.Y, a.Y)
	u := new(big.Rat).Sub(c.X, a.X)
	v := new(big.Rat).Sub(c.Y, a.Y)
	return new(big.Rat).Sub(new(big.Rat).Mul(x, v), new(big.Rat).Mul(y, u)).Sign()
}

func between(a, b, x *big.Rat) bool {
	return a.Cmp(x) <= 0 && x.Cmp(b) <= 0 || b.Cmp(x) <= 0 && x.Cmp(a) <= 0
}
func onSegment(a, b, p PlanePoint) bool {
	return orient(a, b, p) == 0 && between(a.X, b.X, p.X) && between(a.Y, b.Y, p.Y)
}
func segmentsMeet(a, b, c, d PlanePoint) bool {
	x, y, z, w := orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
	if x*y < 0 && z*w < 0 {
		return true
	}
	return x == 0 && onSegment(a, b, c) || y == 0 && onSegment(a, b, d) || z == 0 && onSegment(c, d, a) || w == 0 && onSegment(c, d, b)
}

// Triangulate covers one counterclockwise, simple exact cell boundary. Returned
// triangle indices address the input positions, preserving the caller's graph
// point identities. Holes and repeated boundary points are not supported.
func Triangulate(ctx context.Context, boundary []PlanePoint) ([][3]int, error) {
	if ctx == nil || len(boundary) < 3 || len(boundary) > 4096 {
		return nil, fmt.Errorf("%w: invalid cell boundary", decaderr.ErrUnsupported)
	}
	for i, p := range boundary {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if p.X == nil || p.Y == nil {
			return nil, fmt.Errorf("%w: invalid cell point", decaderr.ErrUnsupported)
		}
		for _, r := range []*big.Rat{p.X, p.Y} {
			if r.Num().BitLen() > 4096 || r.Denom().BitLen() > 4096 {
				return nil, fmt.Errorf("%w: cell coordinate width", decaderr.ErrUnsupported)
			}
		}
	}
	area := new(big.Rat)
	for i, p := range boundary {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		q := boundary[(i+1)%len(boundary)]
		prev := boundary[(i+len(boundary)-1)%len(boundary)]
		if p.X.Cmp(q.X) == 0 && p.Y.Cmp(q.Y) == 0 {
			return nil, fmt.Errorf("%w: repeated cell point", decaderr.ErrUnsupported)
		}
		if orient(prev, p, q) == 0 && (!between(prev.X, q.X, p.X) || !between(prev.Y, q.Y, p.Y)) {
			return nil, fmt.Errorf("%w: overlapping adjacent cell edges", decaderr.ErrUnsupported)
		}
		area.Add(area, new(big.Rat).Sub(new(big.Rat).Mul(p.X, q.Y), new(big.Rat).Mul(p.Y, q.X)))
		for j := i + 1; j < len(boundary); j++ {
			if j%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			if j == i+1 || i == 0 && j == len(boundary)-1 {
				continue
			}
			if segmentsMeet(p, q, boundary[j], boundary[(j+1)%len(boundary)]) {
				return nil, fmt.Errorf("%w: intersecting cell boundary", decaderr.ErrUnsupported)
			}
		}
	}
	if area.Sign() <= 0 {
		return nil, fmt.Errorf("%w: cell boundary orientation", decaderr.ErrUnsupported)
	}
	ids := make([]int, len(boundary))
	for i := range ids {
		ids[i] = i
	}
	out := make([][3]int, 0, len(ids)-2)
	for len(ids) > 3 {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		found := false
		for i, b := range ids {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			a, c := ids[(i+len(ids)-1)%len(ids)], ids[(i+1)%len(ids)]
			if orient(boundary[a], boundary[b], boundary[c]) <= 0 {
				continue
			}
			blocked := false
			for j, k := range ids {
				if j%256 == 0 {
					if err := ctx.Err(); err != nil {
						return nil, err
					}
				}
				if k == a || k == b || k == c {
					continue
				}
				p := boundary[k]
				if orient(boundary[a], boundary[b], p) >= 0 && orient(boundary[b], boundary[c], p) >= 0 && orient(boundary[c], boundary[a], p) >= 0 {
					blocked = true
					break
				}
			}
			if blocked {
				continue
			}
			out = append(out, [3]int{a, b, c})
			ids = append(ids[:i], ids[i+1:]...)
			found = true
			break
		}
		if !found {
			return nil, fmt.Errorf("%w: cannot triangulate cell", decaderr.ErrUnsupported)
		}
	}
	if orient(boundary[ids[0]], boundary[ids[1]], boundary[ids[2]]) <= 0 {
		return nil, fmt.Errorf("%w: degenerate cell triangle", decaderr.ErrUnsupported)
	}
	out = append(out, [3]int{ids[0], ids[1], ids[2]})
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return out, nil
}
