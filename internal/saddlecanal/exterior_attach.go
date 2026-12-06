package saddlecanal

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

type armSectionStation struct {
	foot, front, back int
	source            int
}

func (s ExteriorShellSpec) attachArm(m *exteriorShellBuilder, ring [][]int, splits map[[2]int]int) error {
	var stations []armSectionStation
	newStation := func(foot, source int) {
		p := m.vertices[foot]
		front, back := foot, -1
		if p.Y != s.Caps.Front {
			p.Y = s.Caps.Front
			front = m.point(p)
		}
		if p.Z >= s.Caps.Top {
			p.Y = s.Back
			back = m.point(p)
		}
		stations = append(stations, armSectionStation{foot, front, back, source})
	}
	for i, row := range ring {
		a := row[len(row)-1]
		next := ring[(i+1)%len(ring)]
		b := next[len(next)-1]
		sourceFace := s.ArmWall[i/(len(ring)/4)]
		newStation(a, sourceFace)
		if k, ok := splits[[2]int{min(a, b), max(a, b)}]; ok {
			newStation(k, sourceFace)
		}
	}
	front := make([]int, 0, len(stations))
	var topStations []int
	for i, a := range stations {
		m.face = a.source
		front = append(front, a.front)
		if m.vertices[a.front].Z == s.Caps.Top {
			topStations = append(topStations, i)
		}
		b := stations[(i+1)%len(stations)]
		var loop []int
		if a.back >= 0 && b.back >= 0 {
			loop = append(loop, a.back)
			if m.vertices[a.front].Z == s.Caps.Top {
				loop = append(loop, a.foot)
			}
			loop = append(loop, a.front, b.front)
			if m.vertices[b.front].Z == s.Caps.Top {
				loop = append(loop, b.foot)
			}
			loop = append(loop, b.back)
		} else {
			loop = append(loop, a.foot, a.front, b.front, b.foot)
		}
		m.fan(loop, false)
	}
	if len(topStations) != 2 {
		return fmt.Errorf("arm back cap has %d exit stations", len(topStations))
	}
	start, end := topStations[0], topStations[1]
	if stations[(start+1)%len(stations)].back < 0 {
		start, end = end, start
	}
	var back []int
	for i := start; ; i = (i + 1) % len(stations) {
		if stations[i].back < 0 {
			return fmt.Errorf("arm back cap run leaves top slab prematurely")
		}
		back = append(back, stations[i].back)
		if i == end {
			break
		}
	}
	reverseExteriorIDs(front)
	m.face = s.ArmCap[0]
	m.fan(front, true)
	m.face = s.ArmCap[1]
	m.fan(back, true)
	return nil
}

func (s ExteriorShellSpec) attachBase(ctx context.Context, m *exteriorShellBuilder, ring [][]int,
	splits map[[2]int]int) error {
	foot, err := m.footRun(ring, splits, s.Caps.Top)
	if err != nil {
		return err
	}
	if m.vertices[foot[0]].X > m.vertices[foot[len(foot)-1]].X {
		reverseExteriorIDs(foot)
	} else {
		for i := range m.triangles {
			m.triangles[i][1], m.triangles[i][2] = m.triangles[i][2], m.triangles[i][1]
		}
	}
	wall, minX, maxX := 0, math.Inf(1), math.Inf(-1)
	for i, id := range foot {
		p := m.vertices[id]
		minX, maxX = min(minX, p.X), max(maxX, p.X)
		if p.Z == s.Caps.Bottom {
			wall = i
		}
	}
	if wall == 0 || wall == len(foot)-1 {
		return fmt.Errorf("the base foot does not divide at its bottom contact")
	}
	outline := s.BaseRim
	left, right := -1, -1
	for i, station := range outline {
		p := station.Position
		if p.Y <= s.Back || p.Y > s.Caps.Front {
			continue
		}
		if p.X < minX && (left < 0 || p.X > outline[left].Position.X) {
			left = i
		}
		if p.X > maxX && (right < 0 || p.X < outline[right].Position.X) {
			right = i
		}
	}
	if left < 0 || right < 0 {
		return fmt.Errorf("front wall source has no generator outside the blend")
	}
	for i := right; i != left; i = (i + 1) % len(outline) {
		a, b := outline[i], outline[(i+1)%len(outline)]
		if a.Wall != s.BaseWall[0] && a.Wall != s.BaseWall[1] ||
			min(a.Position.Y, b.Position.Y) <= s.Back || max(a.Position.Y, b.Position.Y) > s.Caps.Front {
			return exteriorShellRefusal()
		}
	}
	m.localLo = r3.Vec{X: outline[left].Position.X, Y: s.Back, Z: s.Caps.Bottom}
	m.localHi = r3.Vec{X: outline[right].Position.X, Y: s.Caps.Front, Z: s.Caps.Top}
	base, top := make([]int, len(outline)), make([]int, len(outline))
	for i, station := range outline {
		p := station.Position
		base[i] = m.point(p)
		p.Z = s.Caps.Top
		top[i] = m.point(p)
	}
	for i := left; i != right; i = (i + 1) % len(outline) {
		j := (i + 1) % len(outline)
		m.face = outline[i].Wall
		m.tri(base[i], base[j], top[j])
		m.tri(base[i], top[j], top[i])
	}
	for i := (right + 1) % len(outline); i != left; i = (i + 1) % len(outline) {
		p := outline[i].Position
		if p.X >= outline[right].Position.X || p.X <= outline[left].Position.X || p.Y <= s.Back {
			return fmt.Errorf("front wall generator run leaves its chart")
		}
	}
	leftWall := append([]int(nil), foot[:wall+1]...)
	rightWall := append([]int(nil), foot[wall:]...)
	leftWall = append(leftWall, base[left], top[left])
	rightWall = append(rightWall, top[right], base[right])
	m.wall = make([]bool, len(m.triangles))
	for i, patch := range [][]int{leftWall, rightWall} {
		m.face = s.BaseWall[i]
		t, err := exteriorChartTriangles(ctx, m.vertices, patch, true)
		if err != nil {
			return fmt.Errorf("front wall chart %d: %w", i, err)
		}
		m.add(t)
		for range t {
			m.wall = append(m.wall, true)
		}
	}
	if err := s.refineChart(ctx, m, outline[left].Position.X, outline[right].Position.X); err != nil {
		return err
	}
	boundary, _, err := m.boundary()
	if err != nil {
		return err
	}
	for i, level := range [2]float64{s.Caps.Bottom, s.Caps.Top} {
		m.face = s.BaseCap[i]
		start := -1
		n := 0
		for a, b := range boundary {
			if m.vertices[a].Z == level && m.vertices[b].Z == level {
				if start == -1 || a < start {
					start = a
				}
				n++
			}
		}
		if start < 0 {
			return fmt.Errorf("base cap at %g has no boundary", level)
		}
		loop := []int{start}
		for i := boundary[start]; i != start; i = boundary[i] {
			if len(loop) >= n || m.vertices[i].Z != level {
				return fmt.Errorf("open cap walk at %g", level)
			}
			loop = append(loop, i)
		}
		if len(loop) != n {
			return fmt.Errorf("base cap %g contains more than one boundary", level)
		}
		reverseExteriorIDs(loop)
		original := make([]sectionrecord.Point2, len(outline))
		capLoop := make([]sectionrecord.Point2, len(loop))
		for i, st := range outline {
			original[i] = sectionrecord.Point2{U: st.Position.X, V: st.Position.Y}
		}
		if level == s.Caps.Bottom {
			slices.Reverse(original)
		}
		for i, id := range loop {
			p := m.vertices[id]
			capLoop[i] = sectionrecord.Point2{U: p.X, V: p.Y}
		}
		lo := sectionrecord.Point2{U: m.localLo.X, V: m.localLo.Y}
		hi := sectionrecord.Point2{U: m.localHi.X, V: m.localHi.Y}
		if err := ProveExteriorCapOutsideWindow(original, capLoop, lo, hi); err != nil {
			return fmt.Errorf("cap %g: %w", level, err)
		}
		t, err := exteriorChartTriangles(ctx, m.vertices, loop, false)
		if err != nil {
			return fmt.Errorf("cap %g: %w", level, err)
		}
		m.add(t)
	}
	return nil
}

func exteriorChartTriangles(ctx context.Context, vertices []r3.Vec, loop []int, wall bool) ([][3]int, error) {
	points := make([]meshbool.Xp2, len(loop))
	order := make([]int, len(loop))
	for k, i := range loop {
		p := vertices[i]
		v := p.Y
		if wall {
			v = p.Z
		}
		points[k] = meshbool.NewXP2(proofarith.FloatRat(p.X), proofarith.FloatRat(v))
		order[k] = k
	}
	budget := proofbound.NewWorkBudget(ctx)
	orientation, err := meshbool.PolyArea2Sign(budget, points)
	if err != nil {
		return nil, err
	}
	if orientation == 0 {
		return nil, exteriorShellRefusal()
	}
	if orientation < 0 {
		slices.Reverse(order)
	}
	tris, err := meshbool.EarClipX(budget, points, order)
	if err != nil {
		return nil, err
	}
	for i, t := range tris {
		tris[i] = [3]int{loop[t[0]], loop[t[1]], loop[t[2]]}
		if orientation < 0 {
			tris[i][1], tris[i][2] = tris[i][2], tris[i][1]
		}
	}
	return tris, nil
}
