package saddlecanal

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

func (s ExteriorShellSpec) refineChart(ctx context.Context, m *exteriorShellBuilder, left, right float64) error {
	seam := s.Chart.WallOrigins[0].X
	accumulated := 0.0
	for _, span := range [][3]float64{{left, seam, s.WallStep[0]}, {seam, right, s.WallStep[1]}} {
		divisions := math.Ceil((span[1] - span[0]) / span[2])
		if !(divisions >= 1 && divisions <= 1024) {
			return exteriorShellRefusal()
		}
		n := int(divisions)
		for i := 1; i < n; i++ {
			if err := ctx.Err(); err != nil {
				return err
			}
			x := span[0] + (span[1]-span[0])*float64(i)/float64(n)
			moved := m.splitWallX(s, x)
			accumulated = proofbound.AbsSumUpper(accumulated, moved)
		}
	}
	m.seamCharge, m.wallStretch = accumulated, 1
	for i, t := range m.triangles {
		if !m.wall[i] {
			continue
		}
		facet := [3]r3.Vec{m.vertices[t[0]], m.vertices[t[1]], m.vertices[t[2]]}
		bound, err := s.Chart.BoundWallFacet(facet)
		if err != nil {
			return err
		}
		m.wallDeparture = max(m.wallDeparture, bound.Departure)
		m.wallStretch = max(m.wallStretch, bound.Stretch)
	}
	return nil
}

func (m *exteriorShellBuilder) checkLocalBox(pipeBound float64) error {
	lo, hi := m.localLo, m.localHi
	margin := math.Inf(1)
	for i, t := range m.triangles {
		pipe := m.owners[i] < 0
		if !pipe && (i >= len(m.wall) || !m.wall[i]) {
			continue
		}
		for _, v := range t {
			p := m.vertices[v]
			if p.X < lo.X || p.X > hi.X || p.Y < lo.Y || p.Y > hi.Y || p.Z < lo.Z || p.Z > hi.Z {
				return fmt.Errorf("local facet %d exceeds the source replacement box", i)
			}
			if pipe {
				b := intervaljet.Point
				margin = min(margin, b(p.X).Sub(b(lo.X)).Lo, b(hi.X).Sub(b(p.X)).Lo, b(p.Y).Sub(b(lo.Y)).Lo)
			}
		}
	}
	if !(margin > proofbound.AbsSumUpper(pipeBound, m.seamCharge)) {
		return fmt.Errorf("nominal pipe cannot prove clearance to the other box faces")
	}
	return nil
}

func (m *exteriorShellBuilder) splitWallX(s ExteriorShellSpec, x float64) float64 {
	old, wall, owners := m.triangles, m.wall, m.owners
	m.triangles, m.wall, m.owners = nil, nil, nil
	shared := 0.0
	onWall := map[[2]int]int{}
	for i, t := range old {
		if !wall[i] {
			continue
		}
		for j, a := range t {
			b := t[(j+1)%3]
			onWall[[2]int{min(a, b), max(a, b)}]++
		}
	}
	sharedEdges := make(map[[2]int]struct{})
	for i, t := range old {
		if owners[i] >= 0 {
			continue
		}
		for j, a := range t {
			b := t[(j+1)%3]
			key := [2]int{min(a, b), max(a, b)}
			if onWall[key] == 1 {
				sharedEdges[key] = struct{}{}
			}
		}
	}
	crossings := map[[2]int]int{}
	cross := func(i, j int) int {
		k := [2]int{min(i, j), max(i, j)}
		if id, ok := crossings[k]; ok {
			return id
		}
		a, b := m.vertices[k[0]], m.vertices[k[1]]
		p := a.Add(b.Sub(a).Scale((x - a.X) / (b.X - a.X)))
		p.X = x
		if count := onWall[k]; count > 0 {
			chart := 1
			if x < s.Chart.WallOrigins[0].X {
				chart = 0
			}
			o, r := s.Chart.WallOrigins[chart], s.Chart.WallRadii[chart]
			d := x - o.X
			p.Y = o.Y + math.Sqrt(r*r-d*d)
			if _, ok := sharedEdges[k]; ok {
				shared = max(shared, exteriorSubdivisionDeparture(a, b, p))
			}
		}
		id := m.point(p)
		crossings[k] = id
		return id
	}
	for i, t := range old {
		m.face = owners[i]
		if !wall[i] {
			cut := false
			for j, a := range t {
				b := t[(j+1)%3]
				ax, bx := m.vertices[a].X, m.vertices[b].X
				if _, boundary := onWall[[2]int{min(a, b), max(a, b)}]; !boundary ||
					!((ax < x && bx > x) || (ax > x && bx < x)) {
					continue
				}
				c := t[(j+2)%3]
				p := cross(a, b)
				m.tri(a, p, c)
				m.tri(p, b, c)
				m.wall = append(m.wall, false, false)
				cut = true
				break
			}
			if !cut {
				m.tri(t[0], t[1], t[2])
				m.wall = append(m.wall, false)
			}
			continue
		}
		a, b, c := m.vertices[t[0]].X, m.vertices[t[1]].X, m.vertices[t[2]].X
		if min(a, b, c) >= x || max(a, b, c) <= x {
			m.tri(t[0], t[1], t[2])
			m.wall = append(m.wall, wall[i])
			continue
		}
		for _, sign := range []float64{-1, 1} {
			var kept []int
			for j, k := range t {
				h := t[(j+1)%3]
				a, b := m.vertices[k].X, m.vertices[h].X
				if (a-x)*sign >= 0 {
					kept = append(kept, k)
				}
				if (a < x && b > x) || (a > x && b < x) {
					kept = append(kept, cross(k, h))
				}
			}
			for j := 1; j+1 < len(kept); j++ {
				m.tri(kept[0], kept[j], kept[j+1])
				m.wall = append(m.wall, wall[i])
			}
		}
	}
	return shared
}

func exteriorSubdivisionDeparture(a, b, p r3.Vec) float64 {
	r := proofarith.FloatRat
	t := new(big.Rat).Quo(new(big.Rat).Sub(r(p.X), r(a.X)), new(big.Rat).Sub(r(b.X), r(a.X)))
	sum := new(big.Rat)
	left, right, held := [2]float64{a.Y, a.Z}, [2]float64{b.Y, b.Z}, [2]float64{p.Y, p.Z}
	for i := range left {
		v := new(big.Rat).Sub(r(right[i]), r(left[i]))
		v.Mul(v, t).Add(v, r(left[i])).Sub(v, r(held[i])).Abs(v)
		sum.Add(sum, v)
	}
	return proofbound.RatFloatUp(sum)
}
