package freeform

import (
	"context"
	"fmt"
	"math/big"
	"math/bits"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// PolarPatchGrid sets the dyadic levels for the shared angle, the cap radius,
// and the wall height.
type PolarPatchGrid struct {
	Angular, Radial, Axial int
}

// PolarPatchMesh holds the outward faces of one certified polar solid.
// Bound is a two-sided displacement to the denoted shell in millimetres.
type PolarPatchMesh struct {
	Vertices  []r3.Vec
	Triangles [][3]int
	Bound     float64
}

// TessellatePolarPatches authenticates four positively ordered polar cap
// charts, their ruled walls and the planar bottom. It returns a certified mesh
// at that grid or refuses the whole grid. work must be the shared counter.
func TessellatePolarPatches(
	ctx context.Context, work *FreeformWork, caps, walls [4]RationalPatch,
	grid PolarPatchGrid, chord float64, maxTriangles int,
) (PolarPatchMesh, error) {
	if err := ctx.Err(); err != nil {
		return PolarPatchMesh{}, err
	}
	if proofbound.IsNonFinite(chord) {
		return PolarPatchMesh{}, decaderr.ErrNotFinite
	}
	if chord <= 0 || maxTriangles <= 0 || work == nil || work.WorkLimit() > SpanWorkCeiling ||
		work.Spent > work.WorkLimit() {
		return PolarPatchMesh{}, fmt.Errorf("%w: invalid polar mesh allowances", decaderr.ErrDegenerate)
	}
	const charts = 4
	maxDepth := bits.Len(uint(MaxChordsPerWalk)) - 1
	for _, depth := range [3]int{grid.Angular, grid.Radial, grid.Axial} {
		if depth < 0 || depth > maxDepth {
			return PolarPatchMesh{}, fmt.Errorf("%w: invalid polar grid depth", decaderr.ErrDegenerate)
		}
	}
	angular, radial, axial := charts<<grid.Angular, 1<<grid.Radial, 1<<grid.Axial
	if angular > MaxChordsPerWalk {
		return PolarPatchMesh{}, fmt.Errorf("%w: polar rim exceeds chord limit", decaderr.ErrUnsupported)
	}
	triangles := 2 * uint64(angular) * uint64(radial+axial)
	if triangles > uint64(maxTriangles) {
		return PolarPatchMesh{}, fmt.Errorf("%w: polar grid exceeds %d triangles", decaderr.ErrUnsupported, maxTriangles)
	}
	if err := checkPolarPatches(ctx, work, caps, walls); err != nil {
		return PolarPatchMesh{}, err
	}
	if err := work.Step(CostMul(12, triangles)); err != nil {
		return PolarPatchMesh{}, err
	}
	builder := polarMeshBuilder{angular: angular, radial: radial, axial: axial, target: chord}
	if err := builder.startMesh(caps[0].control(0, 0), walls[0].control(0, 0), int(triangles)); err != nil {
		return PolarPatchMesh{}, err
	}
	for i, patch := range caps {
		if err := builder.addChart(ctx, work, patch, grid.Angular, grid.Radial, i, false); err != nil {
			return PolarPatchMesh{}, fmt.Errorf("polar cap %d: %w", i, err)
		}
	}
	if err := builder.appendWallsAndBottom(ctx, work, walls, grid); err != nil {
		return PolarPatchMesh{}, err
	}
	return builder.result, nil
}

func polarCenters(pole, bottom *integerControl) (r3.Vec, r3.Vec, float64, error) {
	polePoint, err := roundedControl(pole)
	if err != nil {
		return r3.Vec{}, r3.Vec{}, 0, err
	}
	floor, err := roundedControl(bottom)
	if err != nil {
		return r3.Vec{}, r3.Vec{}, 0, err
	}
	center := r3.NewVec(polePoint.X, polePoint.Y, floor.Z)
	var sum, delta big.Rat
	for axis, value := range [3]float64{center.X, center.Y, center.Z} {
		point := pole
		if axis == 2 {
			point = bottom
		}
		delta.SetFrac(&point[axis], &point[3])
		delta.Sub(&delta, new(big.Rat).SetFloat64(value))
		sum.Add(&sum, delta.Mul(&delta, &delta))
	}
	bound, ok := proofbound.IntervalSqrt(proofbound.Interval(&sum, &sum))
	if !ok {
		return r3.Vec{}, r3.Vec{}, 0, fmt.Errorf("%w: nonfinite polar bottom center bound", decaderr.ErrUnsupported)
	}
	return polePoint, center, proofbound.RatFloatUp(bound.Hi), nil
}

type polarMeshBuilder struct {
	result                 PolarPatchMesh
	target                 float64
	angular, radial, axial int
	capVertices            []int
	wallVertices           []int
}

func (m *polarMeshBuilder) startMesh(pole, bottom *integerControl, triangles int) error {
	polePoint, bottomPoint, bottomBound, err := polarCenters(pole, bottom)
	if err != nil {
		return err
	}
	if polePoint.Z <= bottomPoint.Z || bottomBound > m.target {
		return fmt.Errorf("%w: rounded polar pole or bottom exceeds its allowance", decaderr.ErrUnsupported)
	}
	m.result = PolarPatchMesh{
		Vertices: make([]r3.Vec, 2, triangles/2+2), Triangles: make([][3]int, 0, triangles),
		Bound: bottomBound,
	}
	m.result.Vertices[0], m.result.Vertices[1] = polePoint, bottomPoint
	m.capVertices = make([]int, m.angular*m.radial)
	m.wallVertices = make([]int, m.angular*m.axial)
	return nil
}

func (m *polarMeshBuilder) appendWallsAndBottom(
	ctx context.Context, work *FreeformWork, walls [4]RationalPatch, grid PolarPatchGrid,
) error {
	if err := m.checkRim(ctx); err != nil {
		return err
	}
	for i, wall := range walls {
		if err := m.addChart(ctx, work, wall, grid.Angular, grid.Axial, i, true); err != nil {
			return fmt.Errorf("polar wall %d: %w", i, err)
		}
	}
	for u := range m.angular {
		a, b := m.wallAt(u, 0), m.wallAt((u+1)%m.angular, 0)
		m.result.Triangles = append(m.result.Triangles, [3]int{1, b, a})
	}
	return nil
}

type polarCell struct {
	u, v           int
	uDepth, vDepth int
	wall           bool
}

func (m *polarMeshBuilder) addChart(
	ctx context.Context, work *FreeformWork, patch RationalPatch, uDepth, vDepth, quarter int, wall bool,
) error {
	enclosure, err := enclosePolarPatch(ctx, work, patch)
	if err != nil {
		return err
	}
	return m.walkChart(ctx, work, enclosure, polarCell{u: quarter << uDepth, uDepth: uDepth, vDepth: vDepth, wall: wall})
}

func (m *polarMeshBuilder) walkChart(
	ctx context.Context, work *FreeformWork, patch polarIntervalPatch, cell polarCell,
) error {
	if cell.uDepth == 0 && cell.vDepth == 0 {
		return m.certifyCell(ctx, work, patch, cell)
	}
	alongU := cell.uDepth > 0
	left, right, err := patch.split(ctx, work, alongU)
	if err != nil {
		return err
	}
	next := cell
	if alongU {
		cell.uDepth--
		next.uDepth = cell.uDepth
		next.u += 1 << cell.uDepth
	} else {
		cell.vDepth--
		next.vDepth = cell.vDepth
		next.v += 1 << cell.vDepth
	}
	if err := m.walkChart(ctx, work, left, cell); err != nil {
		return err
	}
	return m.walkChart(ctx, work, right, next)
}

func (m *polarMeshBuilder) capAt(u, v int) int {
	return m.capVertices[u*m.radial+v-1] - 1
}

func (m *polarMeshBuilder) wallAt(u, v int) int {
	return m.wallVertices[u*m.axial+v] - 1
}

func (m *polarMeshBuilder) capCorner(patch polarIntervalPatch, u, v, a, b int) (int, error) {
	if v == 0 {
		return 0, nil
	}
	station := &m.capVertices[u*m.radial+v-1]
	if *station != 0 {
		return *station - 1, nil
	}
	point, err := patch.roundedCorner(a, b)
	if err != nil {
		return 0, err
	}
	if point.Z <= m.result.Vertices[1].Z {
		return 0, fmt.Errorf("%w: rounded cap reaches the bottom", decaderr.ErrUnsupported)
	}
	return m.addVertex(station, point), nil
}

func (m *polarMeshBuilder) wallCorner(u, v int) (int, error) {
	rim := m.capAt(u, m.radial)
	if v == m.axial {
		return rim, nil
	}
	station := &m.wallVertices[u*m.axial+v]
	if *station != 0 {
		return *station - 1, nil
	}
	point := m.result.Vertices[rim]
	fraction := float64(v) / float64(m.axial)
	point.Z = fraction*point.Z + (1-fraction)*m.result.Vertices[1].Z
	if proofbound.IsNonFinite(point.Z) {
		return 0, fmt.Errorf("%w: wall station exceeds the coordinate range", decaderr.ErrUnsupported)
	}
	return m.addVertex(station, point), nil
}

func (m *polarMeshBuilder) addVertex(station *int, point r3.Vec) int {
	m.result.Vertices = append(m.result.Vertices, point)
	*station = len(m.result.Vertices)
	return *station - 1
}

func (m *polarMeshBuilder) certifyCell(
	ctx context.Context, work *FreeformWork, patch polarIntervalPatch, cell polarCell,
) error {
	if err := work.Step(200); err != nil {
		return err
	}
	var indices [4]int
	var corners [4]r3.Vec
	for i := range corners {
		a, b := i%2, i/2
		u, v := (cell.u+a)%m.angular, cell.v+b
		var err error
		if cell.wall {
			indices[i], err = m.wallCorner(u, v)
		} else {
			indices[i], err = m.capCorner(patch, u, v, a, b)
		}
		if err != nil {
			return err
		}
		corners[i] = m.result.Vertices[indices[i]]
	}
	bound, err := patch.chordBound(ctx, work, corners)
	if err != nil {
		return err
	}
	if !(bound <= m.target) {
		return fmt.Errorf("%w: polar cell (%d,%d) needs %.9g mm", decaderr.ErrUnsupported, cell.u, cell.v, bound)
	}
	m.result.Bound = max(m.result.Bound, bound)
	if cell.wall {
		if corners[0].Z >= corners[2].Z || corners[1].Z >= corners[3].Z {
			return fmt.Errorf("%w: rounded wall cell has no positive height", decaderr.ErrUnsupported)
		}
		m.result.Triangles = append(m.result.Triangles,
			[3]int{indices[0], indices[1], indices[3]}, [3]int{indices[0], indices[3], indices[2]})
		return nil
	}
	if cell.v > 0 {
		if err := m.capTriangle(indices[0], indices[3], indices[1]); err != nil {
			return err
		}
	}
	return m.capTriangle(indices[0], indices[2], indices[3])
}

func (m *polarMeshBuilder) capTriangle(a, b, c int) error {
	origin := proof.DyVec(m.result.Vertices[a])
	ab := proof.DvSub(proof.DyVec(m.result.Vertices[b]), origin)
	ac := proof.DvSub(proof.DyVec(m.result.Vertices[c]), origin)
	if projectedSign(ab, ac) <= 0 {
		return fmt.Errorf("%w: rounded cap triangle has nonpositive projected area", decaderr.ErrUnsupported)
	}
	m.result.Triangles = append(m.result.Triangles, [3]int{a, b, c})
	return nil
}

func projectedSign(a, b proof.DyV3) int {
	return proof.DvCross(a, b)[2].Sign()
}

// The rounded rim's four angular sectors must still make one turn. Within
// each sector the directions of all intermediate vertices strictly increase.
func (m *polarMeshBuilder) checkRim(ctx context.Context) error {
	origin := proof.DyVec(m.result.Vertices[0])
	ray := func(i int) proof.DyV3 {
		point := m.result.Vertices[m.capAt(i%m.angular, m.radial)]
		return proof.DvSub(proof.DyVec(r3.NewVec(point.X, point.Y, m.result.Vertices[0].Z)), origin)
	}
	stations := m.angular / 4
	for i := range 4 {
		if err := ctx.Err(); err != nil {
			return err
		}
		begin := i * stations
		first, end := ray(begin), ray(begin+stations)
		if projectedSign(first, end) <= 0 {
			return fmt.Errorf("%w: rounded rim sector is not positive", decaderr.ErrUnsupported)
		}
		previous := first
		for j := 1; j < stations; j++ {
			point := ray(begin + j)
			if projectedSign(previous, point) <= 0 || projectedSign(point, end) <= 0 {
				return fmt.Errorf("%w: rounded rim directions leave their sector order", decaderr.ErrUnsupported)
			}
			previous = point
		}
	}
	return nil
}
