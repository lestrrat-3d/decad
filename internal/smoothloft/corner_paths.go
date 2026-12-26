package smoothloft

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// pair is an exact vector in the plane of the sections.
type pair struct{ x, y *big.Rat }

func (p pair) add(q pair) pair           { return pair{add(p.x, q.x), add(p.y, q.y)} }
func (p pair) sub(q pair) pair           { return pair{sub(p.x, q.x), sub(p.y, q.y)} }
func (p pair) scale(k *big.Rat) pair     { return pair{mul(k, p.x), mul(k, p.y)} }
func (p pair) cross(q pair) *big.Rat     { return sub(mul(p.x, q.y), mul(p.y, q.x)) }
func (p pair) dot(q pair) *big.Rat       { return add(mul(p.x, q.x), mul(p.y, q.y)) }
func (p pair) long() *big.Rat            { return add(abs(p.x), abs(p.y)) } // bounds the length
func pairOf(p sectionrecord.Point2) pair { return pair{rf(p.U), rf(p.V)} }

// cornerPath is the quadratic start + b*t + a*t² through one corner's three recorded places at t = 0, 1/2 and 1.
type cornerPath struct{ start, b, a pair }

func newCornerPath(p0, p1, p2 pair) cornerPath {
	a := p2.sub(p1.scale(rint(2))).add(p0).scale(rint(2))
	return cornerPath{start: p0, b: p2.sub(p0).sub(a), a: a}
}

func (c cornerPath) at(t *big.Rat) pair { return c.start.add(c.b.add(c.a.scale(t)).scale(t)) }

// controls are the path's Bernstein points. The path, its chords and every point between them lie in their hull.
func (c cornerPath) controls() [3]pair {
	middle := c.start.add(c.b.scale(big.NewRat(1, 2)))
	return [3]pair{c.start, middle, c.start.add(c.b).add(c.a)}
}

func (c cornerPath) sub(d cornerPath) cornerPath {
	return cornerPath{start: c.start.sub(d.start), b: c.b.sub(d.b), a: c.a.sub(d.a)}
}

// turnsForward proves cross(p(t), q(t)) > 0 on [0, 1] by the five Bernstein coefficients of that quartic.
func turnsForward(p, q cornerPath) bool {
	pc, qc := p.controls(), q.controls()
	choose := [3]*big.Rat{rint(1), rint(2), rint(1)}
	var sum [5]*big.Rat
	for i := range sum {
		sum[i] = new(big.Rat)
	}
	for i := range pc {
		for j := range qc {
			sum[i+j].Add(sum[i+j], mul(mul(choose[i], choose[j]), pc[i].cross(qc[j])))
		}
	}
	for _, c := range sum { // a positive factor of each coefficient is left out
		if c.Sign() <= 0 {
			return false
		}
	}
	return true
}

// alignWalk turns the recorded walk of points so that its corners lie nearest to those of base. The start corner of a loop
// carries no meaning, and a wrong one would twist the loft. An equal distance keeps the recorded start.
func alignWalk(base, points []sectionrecord.Point2) []sectionrecord.Point2 {
	n := len(base)
	best, shift := (*big.Rat)(nil), 0
	for k := range n {
		// The squared distances differ only by this product.
		near := new(big.Rat)
		for j, p := range base {
			near.Add(near, pairOf(p).dot(pairOf(points[(j+k)%n])))
		}
		if best == nil || near.Cmp(best) > 0 {
			best, shift = near, k
		}
	}
	return append(append([]sectionrecord.Point2(nil), points[shift:]...), points[:shift]...)
}

// cornerSize is sizeOf a loft over corner paths.
func cornerSize(paths []cornerPath, height *big.Rat) loftSize {
	curves := make([][3][2]float64, len(paths))
	for i, p := range paths {
		for k, v := range [...]pair{p.start, p.b, p.a} {
			curves[i][k][0], _ = v.x.Float64()
			curves[i][k][1], _ = v.y.Float64()
		}
	}
	z, _ := height.Float64()
	ring := make([][2]float64, len(paths))
	return sizeOf(z, func(t float64) [][2]float64 {
		for i, c := range curves {
			for k := range 2 {
				ring[i][k] = c[0][k] + t*(c[1][k]+t*c[2][k])
			}
		}
		return ring
	})
}

// buildCornerPaths lofts three line loops of equal corner count, each corner on its own quadratic path. Every section must
// go once around the common origin with a strictly growing angle, so it is a simple loop.
func buildCornerPaths(ctx context.Context, points [3][]sectionrecord.Point2,
	planes [3]sectionrecord.PlaneRecord, levels sectionLevels) (Build, error) {
	count := len(points[0])
	points[1] = alignWalk(points[0], points[1])
	points[2] = alignWalk(points[1], points[2])
	paths := make([]cornerPath, count)
	for j := range paths {
		paths[j] = newCornerPath(pairOf(points[0][j]), pairOf(points[1][j]), pairOf(points[2][j]))
	}
	for j, p := range paths {
		if err := ctx.Err(); err != nil {
			return Build{}, err
		}
		if !turnsForward(p, paths[(j+1)%count]) {
			return Build{}, fmt.Errorf("%w: a section between the three drawn ones is not proven to be a simple loop around the common origin",
				decaderr.ErrUnsupported)
		}
	}
	height := levels.height()
	bands, gaps, admitted, err := chooseBands(16, cornerSize(paths, height), func(bands int) (wallBounds, error) {
		return cornerPathGaps(ctx, paths, levels.lowHeight(), height, bands)
	})
	if err != nil {
		return Build{}, err
	}
	if !admitted {
		return Build{}, fmt.Errorf("%w: three-section loft exceeds its 0.05 mm mesh bound within 128 bands", decaderr.ErrUnsupported)
	}
	var rounding stationRounding
	verts, tris, sources, err := ringMesh(ctx, points[0], points[2], planes[0].Origin, levels, bands, func(t *big.Rat) []pair {
		ring := make([]pair, count)
		for j, p := range paths {
			ring[j] = p.at(t)
		}
		return ring
	}, &rounding)
	if err != nil {
		return Build{}, err
	}
	mesh, volume, area, diameter := rounding.charge(len(tris), gaps.mesh, gaps.volume, gaps.area, diameterBound(farthest(paths), height))
	result := Build{Vertices: verts, Triangles: tris, Sources: sources, EdgeCount: count,
		MeshBound: proofbound.RatFloatUp(mesh), VolSymDiff: proofbound.RatFloatUp(volume),
		AreaSlack: proofbound.RatFloatUp(area), Diameter: proofbound.RatFloatUp(diameter),
		BordersInSlack: true, Held: heldAudit(verts, tris)}
	for _, v := range [...]float64{result.MeshBound, result.VolSymDiff, result.AreaSlack, result.Diameter} {
		if math.IsNaN(v) || math.IsInf(v, 0) {
			return Build{}, fmt.Errorf("%w: three-section loft proof exceeds float64", decaderr.ErrUnsupported)
		}
	}
	return result, nil
}

// cornerPathGaps bounds what separates the denoted walls from the flat triangles of so many bands
// (agent-docs/loft-sections-design.md §3.2). low is the height with the smallest section step. Where an edge turns too
// far in one band, the mesh bound lies above every admitted one.
func cornerPathGaps(ctx context.Context, paths []cornerPath, low, height *big.Rat, bands int) (wallBounds, error) {
	n := rint(int64(bands))
	n2 := mul(n, n)
	step := div(height, n)
	rings := make([][]pair, bands+1)
	for i := range rings {
		if err := ctx.Err(); err != nil {
			return wallBounds{}, err
		}
		t := big.NewRat(int64(i), int64(bands))
		rings[i] = make([]pair, len(paths))
		for j, p := range paths {
			rings[i][j] = p.at(t)
		}
	}
	g := wallBounds{new(big.Rat), new(big.Rat), new(big.Rat)}
	tooFar := wallBounds{mesh: rint(1), volume: rint(0), area: rint(0)}
	// The band charges are floats and sum cheaply. g.area carries one long denominator per edge, and adding each charge to it
	// costs most of a build of many edges.
	strips := new(big.Rat)
	for j, p := range paths {
		if err := ctx.Err(); err != nil {
			return wallBounds{}, err
		}
		next := (j + 1) % len(paths)
		q := paths[next]
		edge := q.sub(p)

		// The curved wall against the ruled wall between the same rings.
		bow := div(maxRat(p.a.long(), q.a.long()), mul(rint(4), n2))
		wide, sweepP, sweepQ := new(big.Rat), new(big.Rat), new(big.Rat)
		for _, c := range edge.controls() {
			wide = maxRat(wide, c.long())
			sweepP, sweepQ = maxRat(sweepP, abs(p.a.cross(c))), maxRat(sweepQ, abs(q.a.cross(c)))
		}
		sweep := add(div(add(sweepP, sweepQ), rint(2)), div(abs(p.a.cross(q.a)), mul(rint(8), n2)))
		g.volume.Add(g.volume, div(mul(height, sweep), mul(rint(6), n2)))
		speed := new(big.Rat)
		for _, c := range [...]cornerPath{p, q} {
			speed = maxRat(speed, maxRat(c.b.long(), c.b.add(c.a.scale(rint(2))).long()))
		}
		curved := add(
			div(mul(edge.a.long(), add(height, speed)), mul(rint(6), n2)),
			div(mul(wide, maxRat(p.a.long(), q.a.long())), mul(rint(2), n)))
		if flat, ok := flatWallGap(p, q, low, height, bands); ok && flat.Cmp(curved) < 0 {
			curved = flat
		}
		g.area.Add(g.area, curved)

		// The ruled wall against the two triangles of each band.
		twist := new(big.Rat)
		for i := range bands {
			a, b, c, d := rings[i][j], rings[i][next], rings[i+1][j], rings[i+1][next]
			low, high := b.sub(a), d.sub(c)
			ratio, _ := div(low.dot(high), low.dot(low)).Float64() // any positive ratio is sound, this one is near the best
			if !(ratio > 0) || math.IsInf(ratio, 0) {
				return tooFar, nil
			}
			lambda := rf(ratio)
			off := high.sub(low.scale(lambda)).long()
			if off.Sign() == 0 {
				continue
			}
			least := lambda
			if least.Cmp(rint(1)) > 0 {
				least = rint(1)
			}
			twist = maxRat(twist, div(off, mul(rint(4), least)))
			g.volume.Add(g.volume, div(mul(step, abs(low.cross(high))), rint(12)))
			across := maxRat(low.long(), high.long())
			up := add(step, maxRat(c.sub(a).long(), d.sub(b).long()))
			diagonal := add(step, d.sub(a).long())
			// off/2 * (|E|+|F|+|AC|+|BD|+2|AD|+2off) for the triangles, off/2*(across+up)+off² for the ruled wall.
			around := add(mul(big.NewRat(3, 2), add(across, up)), add(diagonal, mul(rint(2), off)))
			charge := proofbound.RatFloatUp(mul(off, around))
			if math.IsInf(charge, 0) {
				return tooFar, nil
			}
			strips.Add(strips, rf(charge))
		}
		g.mesh = maxRat(g.mesh, add(bow, twist))
		if g.mesh.Cmp(big.NewRat(1, 20)) > 0 {
			return tooFar, nil
		}
	}
	g.area.Add(g.area, strips)
	return g, nil
}
