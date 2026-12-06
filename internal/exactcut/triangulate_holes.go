package exactcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// TriangulateHoles covers a counterclockwise outer cycle minus clockwise
// holes. Returned indices address the concatenated input cycles. The caller
// supplies simple, pairwise disjoint graph boundaries with their face on the
// left. Unproved bridge or coverage configurations are refused.
func TriangulateHoles(ctx context.Context, cycles [][]PlanePoint) ([]PlanePoint, [][3]int, error) {
	if ctx == nil || len(cycles) == 0 {
		return nil, nil, fmt.Errorf("%w: missing face cycles", decaderr.ErrUnsupported)
	}
	var points []PlanePoint
	paths := make([][]int, len(cycles))
	for i, cycle := range cycles {
		if len(cycle) < 3 || len(points)+len(cycle) > 4096 {
			return nil, nil, fmt.Errorf("%w: face cycle limit", decaderr.ErrUnsupported)
		}
		area := new(big.Rat)
		for j, p := range cycle {
			if err := ctx.Err(); err != nil {
				return nil, nil, err
			}
			if p.X == nil || p.Y == nil {
				return nil, nil, fmt.Errorf("%w: invalid face point", decaderr.ErrUnsupported)
			}
			for _, v := range []*big.Rat{p.X, p.Y} {
				if v.Num().BitLen() > 4096 || v.Denom().BitLen() > 4096 {
					return nil, nil, fmt.Errorf("%w: face point width", decaderr.ErrUnsupported)
				}
			}
			q := cycle[(j+1)%len(cycle)]
			if q.X == nil || q.Y == nil || samePlanePoint(p, q) {
				return nil, nil, fmt.Errorf("%w: invalid face edge", decaderr.ErrUnsupported)
			}
			area.Add(area, new(big.Rat).Sub(new(big.Rat).Mul(p.X, q.Y), new(big.Rat).Mul(p.Y, q.X)))
			paths[i] = append(paths[i], len(points))
			points = append(points, p)
		}
		if i == 0 && area.Sign() <= 0 || i > 0 && area.Sign() >= 0 {
			return nil, nil, fmt.Errorf("%w: face cycle orientation", decaderr.ErrUnsupported)
		}
	}
	if len(cycles) == 1 {
		tris, err := Triangulate(ctx, points)
		if err != nil {
			return nil, nil, err
		}
		if err := auditFaceTriangles(ctx, points, paths, tris); err != nil {
			return nil, nil, err
		}
		return points, tris, nil
	}
	path := append([]int(nil), paths[0]...)
	var bridges [][2]int
	for h := 1; h < len(paths); h++ {
		found := false
		// Prefer the outer cycle before bridging through an earlier hole.
		var candidates []int
		for pass := range 2 {
			for i, a := range path {
				if (a < len(cycles[0])) == (pass == 0) {
					candidates = append(candidates, i)
				}
			}
		}
		for _, i := range candidates {
			a := path[i]
			for j, b := range paths[h] {
				if err := ctx.Err(); err != nil {
					return nil, nil, err
				}
				prevIndex, nextIndex := path[(i+len(path)-1)%len(path)], path[(i+1)%len(path)]
				if !bridgeInSector(points[prevIndex], points[a], points[nextIndex], points[b]) {
					continue
				}
				hole := paths[h]
				prevIndex, nextIndex = hole[(j+len(hole)-1)%len(hole)], hole[(j+1)%len(hole)]
				if !bridgeInSector(points[prevIndex], points[b], points[nextIndex], points[a]) {
					continue
				}
				unobstructed, err := clearBridge(ctx, points, a, b, paths, bridges)
				if err != nil {
					return nil, nil, err
				}
				if !unobstructed {
					continue
				}
				mid := PlanePoint{X: new(big.Rat).Quo(new(big.Rat).Add(points[a].X, points[b].X), big.NewRat(2, 1)), Y: new(big.Rat).Quo(new(big.Rat).Add(points[a].Y, points[b].Y), big.NewRat(2, 1))}
				inside, err := insideCycles(ctx, points, paths, mid)
				if err != nil {
					return nil, nil, err
				}
				if !inside {
					continue
				}
				next := append([]int(nil), path[:i+1]...)
				for k := range paths[h] {
					next = append(next, paths[h][(j+k)%len(paths[h])])
				}
				next = append(next, b, a)
				next = append(next, path[i+1:]...)
				path = next
				bridges = append(bridges, [2]int{a, b})
				found = true
				break
			}
			if found {
				break
			}
		}
		if !found {
			return nil, nil, fmt.Errorf("%w: no exact hole bridge", decaderr.ErrUnsupported)
		}
	}
	var tris [][3]int
	for len(path) > 3 {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		found := false
		for i, b := range path {
			a, c := path[(i+len(path)-1)%len(path)], path[(i+1)%len(path)]
			if orient(points[a], points[b], points[c]) <= 0 {
				continue
			}
			blocked := false
			for j, k := range path {
				if j%256 == 0 {
					if err := ctx.Err(); err != nil {
						return nil, nil, err
					}
				}
				if k == a || k == b || k == c {
					continue
				}
				p := points[k]
				if orient(points[a], points[b], p) >= 0 && orient(points[b], points[c], p) >= 0 && orient(points[c], points[a], p) >= 0 {
					blocked = true
					break
				}
			}
			if blocked {
				continue
			}
			tris = append(tris, [3]int{a, b, c})
			path = append(path[:i], path[i+1:]...)
			found = true
			break
		}
		if !found {
			return nil, nil, fmt.Errorf("%w: cannot triangulate face with holes", decaderr.ErrUnsupported)
		}
	}
	if orient(points[path[0]], points[path[1]], points[path[2]]) <= 0 {
		return nil, nil, fmt.Errorf("%w: degenerate face triangle", decaderr.ErrUnsupported)
	}
	tris = append(tris, [3]int{path[0], path[1], path[2]})
	if err := auditFaceTriangles(ctx, points, paths, tris); err != nil {
		return nil, nil, err
	}
	return points, tris, nil
}

// bridgeInSector selects the local face sector at this occurrence of a vertex.
func bridgeInSector(prev, vertex, next, target PlanePoint) bool {
	before := orient(prev, vertex, target)
	after := orient(vertex, next, target)
	if orient(prev, vertex, next) < 0 {
		return before > 0 || after > 0
	}
	return before > 0 && after > 0
}

func clearBridge(ctx context.Context, points []PlanePoint, a, b int, paths [][]int, bridges [][2]int) (bool, error) {
	if a == b || samePlanePoint(points[a], points[b]) {
		return false, nil
	}
	unobstructed := func(c, d int) bool {
		if !segmentsMeet(points[a], points[b], points[c], points[d]) {
			return true
		}
		shared := a == c || a == d || b == c || b == d
		if !shared {
			return false
		}
		if orient(points[a], points[b], points[c]) == 0 && orient(points[a], points[b], points[d]) == 0 {
			for _, v := range []int{c, d} {
				if v != a && v != b && onSegment(points[a], points[b], points[v]) {
					return false
				}
			}
			for _, v := range []int{a, b} {
				if v != c && v != d && onSegment(points[c], points[d], points[v]) {
					return false
				}
			}
		}
		return true
	}
	for _, path := range paths {
		for i, c := range path {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return false, err
				}
			}
			if !unobstructed(c, path[(i+1)%len(path)]) {
				return false, nil
			}
		}
	}
	for _, e := range bridges {
		if !unobstructed(e[0], e[1]) {
			return false, nil
		}
	}
	return true, ctx.Err()
}

func insideCycles(ctx context.Context, points []PlanePoint, paths [][]int, p PlanePoint) (bool, error) {
	for i, path := range paths {
		inside := false
		for j, a := range path {
			if j%256 == 0 {
				if err := ctx.Err(); err != nil {
					return false, err
				}
			}
			b := path[(j+1)%len(path)]
			u, v := points[a], points[b]
			if onSegment(u, v, p) {
				return false, nil
			}
			if (u.Y.Cmp(p.Y) > 0) != (v.Y.Cmp(p.Y) > 0) {
				s := orient(u, v, p)
				if v.Y.Cmp(u.Y) > 0 && s > 0 || v.Y.Cmp(u.Y) < 0 && s < 0 {
					inside = !inside
				}
			}
		}
		if i == 0 && !inside || i > 0 && inside {
			return false, nil
		}
	}
	return true, ctx.Err()
}

func auditFaceTriangles(ctx context.Context, points []PlanePoint, paths [][]int, tris [][3]int) error {
	type edge struct{ a, b int }
	counts := map[edge][2]int{}
	boundary := map[edge]int{}
	for _, path := range paths {
		for i, a := range path {
			b := path[(i+1)%len(path)]
			boundary[edge{a, b}]++
		}
	}
	area := new(big.Rat)
	for _, tri := range tris {
		if err := ctx.Err(); err != nil {
			return err
		}
		a, b, c := points[tri[0]], points[tri[1]], points[tri[2]]
		if orient(a, b, c) <= 0 {
			return fmt.Errorf("%w: reversed face triangle", decaderr.ErrUnsupported)
		}
		area.Add(area, new(big.Rat).Sub(new(big.Rat).Mul(new(big.Rat).Sub(b.X, a.X), new(big.Rat).Sub(c.Y, a.Y)), new(big.Rat).Mul(new(big.Rat).Sub(b.Y, a.Y), new(big.Rat).Sub(c.X, a.X))))
		for i, a := range tri {
			b := tri[(i+1)%3]
			key := edge{a, b}
			dir := 0
			if a > b {
				key = edge{b, a}
				dir = 1
			}
			n := counts[key]
			n[dir]++
			counts[key] = n
		}
	}
	want := new(big.Rat)
	for _, path := range paths {
		for i, a := range path {
			p, q := points[a], points[path[(i+1)%len(path)]]
			want.Add(want, new(big.Rat).Sub(new(big.Rat).Mul(p.X, q.Y), new(big.Rat).Mul(p.Y, q.X)))
		}
	}
	if area.Cmp(want) != 0 {
		return fmt.Errorf("%w: face triangle area", decaderr.ErrUnsupported)
	}
	for key, n := range counts {
		forward, reverse := boundary[edge{key.a, key.b}], boundary[edge{key.b, key.a}]
		if n[0]-forward != n[1]-reverse || n[0]+n[1] != 2-forward-reverse {
			return fmt.Errorf("%w: face triangle edge pairing", decaderr.ErrUnsupported)
		}
	}
	for e := range boundary {
		key := edge{min(e.a, e.b), max(e.a, e.b)}
		if _, ok := counts[key]; !ok {
			return fmt.Errorf("%w: missing face boundary edge", decaderr.ErrUnsupported)
		}
	}
	for i, t := range tris {
		if err := ctx.Err(); err != nil {
			return err
		}
		for j, u := range tris[i+1:] {
			if j%256 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			for j, a := range t {
				b := t[(j+1)%3]
				for k, c := range u {
					d := u[(k+1)%3]
					if a == c && b == d || a == d && b == c {
						continue
					}
					if segmentsMeet(points[a], points[b], points[c], points[d]) && a != c && a != d && b != c && b != d {
						return fmt.Errorf("%w: crossing face triangles", decaderr.ErrUnsupported)
					}
					for _, v := range []int{c, d} {
						if v != a && v != b && onSegment(points[a], points[b], points[v]) {
							return fmt.Errorf("%w: nonconforming face triangle edge", decaderr.ErrUnsupported)
						}
					}
					for _, v := range []int{a, b} {
						if v != c && v != d && onSegment(points[c], points[d], points[v]) {
							return fmt.Errorf("%w: nonconforming face triangle edge", decaderr.ErrUnsupported)
						}
					}
				}
			}
			for _, pair := range [][2][3]int{{t, u}, {u, t}} {
				for _, v := range pair[0] {
					if v == pair[1][0] || v == pair[1][1] || v == pair[1][2] {
						continue
					}
					p := points[v]
					if orient(points[pair[1][0]], points[pair[1][1]], p) > 0 && orient(points[pair[1][1]], points[pair[1][2]], p) > 0 && orient(points[pair[1][2]], points[pair[1][0]], p) > 0 {
						return fmt.Errorf("%w: overlapping face triangles", decaderr.ErrUnsupported)
					}
				}
			}
		}
	}
	return ctx.Err()
}
