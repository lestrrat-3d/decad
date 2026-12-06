package exactcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

func samePlanePoint(a, b PlanePoint) bool { return a.X.Cmp(b.X) == 0 && a.Y.Cmp(b.Y) == 0 }

// InsertPoints adds exact point events to a triangulated cell. The input
// triangles must be a conforming, counterclockwise triangulation of one cell.
// The returned indices map each event to the returned vertex slice.
func InsertPoints(ctx context.Context, vertices []PlanePoint, triangles [][3]int, events []PlanePoint) ([]PlanePoint, [][3]int, []int, error) {
	if ctx == nil || len(vertices) > 500000 || len(triangles) > 500000 || len(events) > 500000 {
		return nil, nil, nil, fmt.Errorf("%w: invalid cell triangulation", decaderr.ErrUnsupported)
	}
	points := make([]PlanePoint, len(vertices))
	for i, p := range vertices {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, nil, nil, err
			}
		}
		if p.X == nil || p.Y == nil {
			return nil, nil, nil, fmt.Errorf("%w: invalid cell point", decaderr.ErrUnsupported)
		}
		for _, v := range []*big.Rat{p.X, p.Y} {
			if v.Num().BitLen() > 4096 || v.Denom().BitLen() > 4096 {
				return nil, nil, nil, fmt.Errorf("%w: cell coordinate width", decaderr.ErrUnsupported)
			}
		}
		points[i] = PlanePoint{X: new(big.Rat).Set(p.X), Y: new(big.Rat).Set(p.Y)}
	}
	out := append([][3]int(nil), triangles...)
	for i, t := range out {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, nil, nil, err
			}
		}
		for _, v := range t {
			if v < 0 || v >= len(points) {
				return nil, nil, nil, fmt.Errorf("%w: invalid triangle index", decaderr.ErrUnsupported)
			}
		}
		if orient(points[t[0]], points[t[1]], points[t[2]]) <= 0 {
			return nil, nil, nil, fmt.Errorf("%w: invalid cell triangle", decaderr.ErrUnsupported)
		}
	}
	ids := make([]int, 0, len(events))
	for _, p := range events {
		if err := ctx.Err(); err != nil {
			return nil, nil, nil, err
		}
		if p.X == nil || p.Y == nil {
			return nil, nil, nil, fmt.Errorf("%w: invalid event point", decaderr.ErrUnsupported)
		}
		for _, v := range []*big.Rat{p.X, p.Y} {
			if v.Num().BitLen() > 4096 || v.Denom().BitLen() > 4096 {
				return nil, nil, nil, fmt.Errorf("%w: event coordinate width", decaderr.ErrUnsupported)
			}
		}
		id := -1
		for i, q := range points {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, nil, nil, err
				}
			}
			if samePlanePoint(p, q) {
				id = i
				break
			}
		}
		if id >= 0 {
			ids = append(ids, id)
			continue
		}
		type hit struct{ triangle, edge int }
		var hits []hit
		for i, t := range out {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, nil, nil, err
				}
			}
			a, b, c := points[t[0]], points[t[1]], points[t[2]]
			signs := [3]int{orient(a, b, p), orient(b, c, p), orient(c, a, p)}
			if signs[0] < 0 || signs[1] < 0 || signs[2] < 0 {
				continue
			}
			edge := -1
			for j, v := range signs {
				if v == 0 {
					edge = j
					break
				}
			}
			hits = append(hits, hit{i, edge})
			if len(hits) > 2 {
				return nil, nil, nil, fmt.Errorf("%w: ambiguous point insertion", decaderr.ErrUnsupported)
			}
		}
		if len(hits) == 0 || len(hits) == 2 && (hits[0].edge < 0 || hits[1].edge < 0) {
			return nil, nil, nil, fmt.Errorf("%w: point outside or ambiguous cell", decaderr.ErrUnsupported)
		}
		if len(hits) == 2 {
			a, b := out[hits[0].triangle], out[hits[1].triangle]
			i, j := hits[0].edge, hits[1].edge
			if a[i] != b[(j+1)%3] || a[(i+1)%3] != b[j] {
				return nil, nil, nil, fmt.Errorf("%w: unpaired insertion edge", decaderr.ErrUnsupported)
			}
		}
		if len(points) >= 500000 || len(out)+2 > 500000 {
			return nil, nil, nil, fmt.Errorf("%w: cell triangulation limit", decaderr.ErrUnsupported)
		}
		id = len(points)
		points = append(points, PlanePoint{X: new(big.Rat).Set(p.X), Y: new(big.Rat).Set(p.Y)})
		for _, h := range hits {
			t := out[h.triangle]
			if h.edge < 0 {
				out[h.triangle] = [3]int{t[0], t[1], id}
				out = append(out, [3]int{t[1], t[2], id}, [3]int{t[2], t[0], id})
				continue
			}
			a, b, c := t[h.edge], t[(h.edge+1)%3], t[(h.edge+2)%3]
			out[h.triangle] = [3]int{a, id, c}
			out = append(out, [3]int{id, b, c})
		}
		ids = append(ids, id)
	}
	if err := ctx.Err(); err != nil {
		return nil, nil, nil, err
	}
	return points, out, ids, nil
}
