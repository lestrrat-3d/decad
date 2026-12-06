package saddlecanal

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ExteriorOutlinePoint holds one station of the certified base rim and the
// label of the source wall extending to its next station.
type ExteriorOutlinePoint struct {
	Position r3.Vec
	Wall     int
}

// ExteriorShellSpec gives the source patch labels and chart geometry for an
// exterior collar. BaseRim starts on the lower plane, ordered along the edge
// directions of the extruded walls. The labels are nonnegative. The blend
// uses label -1. Plane positions and source labels come from the two prisms.
type ExteriorShellSpec struct {
	Chart                     ExteriorCollar
	Caps                      ExteriorCollarCaps
	Back                      float64
	BaseRim                   []ExteriorOutlinePoint
	BaseWall, BaseCap, ArmCap [2]int
	ArmWall                   [4]int
	WallStep                  [2]float64
}

// ExteriorShell holds the assembled mesh and source label of each facet.
// LocalWall identifies its rebuilt facets on the two base-wall graphs.
type ExteriorShell struct {
	Vertices                                              []r3.Vec
	Triangles                                             [][3]int
	Labels                                                []int
	LocalWall                                             []bool
	WindowLo, WindowHi                                    r3.Vec
	SeamMovement, ArmMovement, WallDeparture, WallStretch float64
}

type exteriorShellBuilder struct {
	vertices                               []r3.Vec
	triangles                              [][3]int
	wall                                   []bool
	owners                                 []int
	face                                   int
	localLo, localHi                       r3.Vec
	seamCharge, wallDeparture, wallStretch float64
	armCharge                              float64
}

// AssembleExteriorShell attaches a clipped pipe to the two prism rims. The
// caller supplies the proven samples, clipped pipe and two-sided pipeBound,
// including the source and clipping allowance. It must bind the source
// walks, transfer the returned charges and audit the held shell.
func (s ExteriorShellSpec) AssembleExteriorShell(ctx context.Context, samples ExteriorSamples,
	patch ExteriorOpenPatch, pipeBound float64,
) (ExteriorShell, error) {
	const maxBaseRim = 8192
	if len(s.BaseRim) < 3 || len(s.BaseRim) > maxBaseRim || !samples.Grid().valid() {
		return ExteriorShell{}, exteriorShellRefusal()
	}
	m := exteriorShellBuilder{vertices: slices.Clone(patch.Vertices), face: -1}
	m.add(patch.Triangles)
	ring := make([][]int, len(samples.Points)/(samples.Rows+1))
	for i := range ring {
		ring[i] = make([]int, samples.Rows+1)
		for j := range ring[i] {
			ring[i][j] = i*(samples.Rows+1) + j
		}
	}
	if err := s.attachArm(&m, ring, patch.ClipVertices); err != nil {
		return ExteriorShell{}, err
	}
	if err := s.attachBase(ctx, &m, ring, patch.ClipVertices); err != nil {
		return ExteriorShell{}, err
	}
	if err := m.checkLocalBox(pipeBound); err != nil {
		return ExteriorShell{}, err
	}
	m.weldExact()
	m.compact()
	_, edges, err := m.boundary()
	if err != nil || edges != 0 {
		return ExteriorShell{}, exteriorShellRefusal()
	}
	return ExteriorShell{
		Vertices: m.vertices, Triangles: m.triangles, Labels: m.owners, LocalWall: m.wall,
		WindowLo: m.localLo, WindowHi: m.localHi, SeamMovement: m.seamCharge,
		ArmMovement: m.armCharge, WallDeparture: m.wallDeparture, WallStretch: m.wallStretch,
	}, nil
}

func exteriorShellRefusal() error {
	return fmt.Errorf("%w: exterior collar has no closed held shell", decaderr.ErrUnsupported)
}

func (m *exteriorShellBuilder) point(p r3.Vec) int {
	id := len(m.vertices)
	m.vertices = append(m.vertices, p)
	return id
}

func (m *exteriorShellBuilder) tri(a, b, c int) {
	m.triangles = append(m.triangles, [3]int{a, b, c})
	m.owners = append(m.owners, m.face)
}

func (m *exteriorShellBuilder) add(tris [][3]int) {
	for _, t := range tris {
		m.tri(t[0], t[1], t[2])
	}
}
func (m *exteriorShellBuilder) boundary() (map[int]int, int, error) {
	twins := map[[2]int]int{}
	for _, t := range m.triangles {
		for i, a := range t {
			b := t[(i+1)%3]
			key := [2]int{a, b}
			twins[key]++
			if twins[key] != 1 {
				return nil, 0, fmt.Errorf("duplicate directed edge at %d %d", a, b)
			}
		}
	}
	next := map[int]int{}
	n := 0
	for key := range twins {
		a, b := key[0], key[1]
		if _, ok := twins[[2]int{b, a}]; ok {
			continue
		}
		if _, ok := next[a]; ok {
			return nil, 0, fmt.Errorf("more than one boundary edge leaves %d", a)
		}
		next[a] = b
		n++
	}
	return next, n, nil
}

func (m *exteriorShellBuilder) fan(polygon []int, planarCap bool) {
	loop := make([]int, 0, len(polygon))
	for i, id := range polygon {
		if id != polygon[(i+1)%len(polygon)] {
			loop = append(loop, id)
		}
	}
	if len(loop) == 3 {
		m.tri(loop[0], loop[1], loop[2])
		return
	}
	var sum [3]big.Rat
	for _, id := range loop {
		p := m.vertices[id]
		for i, x := range [3]float64{p.X, p.Y, p.Z} {
			sum[i].Add(&sum[i], proofarith.FloatRat(x))
		}
	}
	n := big.NewRat(int64(len(loop)), 1)
	var value [3]float64
	var delta float64
	for i := range sum {
		coordinate := sum[i].Quo(&sum[i], n)
		value[i], _ = coordinate.Float64()
		gap := new(big.Rat).Sub(coordinate, proofarith.FloatRat(value[i]))
		delta = proofbound.AbsSumUpper(delta, proofbound.RatFloatUp(gap.Abs(gap)))
	}
	center := r3.Vec{X: value[0], Y: value[1], Z: value[2]}
	if planarCap {
		center.Y = m.vertices[loop[0]].Y
	}
	m.armCharge = max(m.armCharge, delta)
	c := m.point(center)
	for i, a := range loop {
		m.tri(c, a, loop[(i+1)%len(loop)])
	}
}

func (m *exteriorShellBuilder) footRun(ring [][]int, splits map[[2]int]int, level float64) ([]int, error) {
	foot := map[int]struct{}{}
	for i, row := range ring {
		a, b := row[0], ring[(i+1)%len(ring)][0]
		foot[a] = struct{}{}
		if k, ok := splits[[2]int{min(a, b), max(a, b)}]; ok {
			foot[k] = struct{}{}
		}
	}
	boundary, _, err := m.boundary()
	if err != nil {
		return nil, err
	}
	for a, b := range boundary {
		if m.vertices[a].Z != level {
			continue
		}
		if _, ok := foot[a]; !ok {
			continue
		}
		if _, ok := foot[b]; !ok {
			continue
		}
		run := []int{a}
		for i := b; ; i = boundary[i] {
			if _, ok := foot[i]; !ok || len(run) > len(foot) {
				return nil, fmt.Errorf("the base foot run is open")
			}
			run = append(run, i)
			if m.vertices[i].Z == level {
				return run, nil
			}
		}
	}
	return nil, fmt.Errorf("the base foot has no starting corner")
}

func reverseExteriorIDs(ids []int) {
	for i, j := 0, len(ids)-1; i < j; i, j = i+1, j-1 {
		ids[i], ids[j] = ids[j], ids[i]
	}
}

func (m *exteriorShellBuilder) compact() {
	used := make([]bool, len(m.vertices))
	for _, t := range m.triangles {
		for _, i := range t {
			used[i] = true
		}
	}
	next := make([]int, len(used))
	var vertices []r3.Vec
	for i, p := range m.vertices {
		if used[i] {
			next[i] = len(vertices)
			vertices = append(vertices, p)
		}
	}
	for i, t := range m.triangles {
		for j, k := range t {
			m.triangles[i][j] = next[k]
		}
	}
	m.vertices = vertices
}

func (m *exteriorShellBuilder) weldExact() {
	seen := map[r3.Vec]int{}
	index := make([]int, len(m.vertices))
	for i, p := range m.vertices {
		if old, ok := seen[p]; ok {
			index[i] = old
			continue
		}
		seen[p], index[i] = i, i
	}
	kept, owners := m.triangles[:0], m.owners[:0]
	walls := make([]bool, 0, len(m.triangles))
	for i, t := range m.triangles {
		a, b, c := index[t[0]], index[t[1]], index[t[2]]
		if a != b && a != c && b != c {
			kept = append(kept, [3]int{a, b, c})
			owners = append(owners, m.owners[i])
			walls = append(walls, i < len(m.wall) && m.wall[i])
		}
	}
	m.triangles = kept
	m.owners, m.wall = owners, walls
}
