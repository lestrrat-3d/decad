package spherecylcut

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/meshbody"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// tessellateLocal certifies one dyadic mesh in the source cylinder's frame.
func (r Record) tessellateLocal(ctx context.Context, work *freeform.FreeformWork, chord float64,
	grid freeform.PolarPatchGrid, maxTriangles int,
) (freeform.PolarPatchMesh, error) {
	budget := intervaljet.Down(chord - r.bound)
	if budget <= 0 {
		return freeform.PolarPatchMesh{}, fmt.Errorf("%w: chord is below the spherical fit floor", decaderr.ErrUnsupported)
	}
	mesh, err := freeform.TessellatePolarPatches(ctx, work, r.charts.caps, r.charts.walls, grid, budget, maxTriangles)
	if err != nil {
		return freeform.PolarPatchMesh{}, err
	}
	mesh.Bound = intervaljet.Up(mesh.Bound + r.bound)
	if mesh.Bound > chord {
		return freeform.PolarPatchMesh{}, fmt.Errorf("%w: mesh exceeds the spherical graph chord", decaderr.ErrUnsupported)
	}
	return mesh, nil
}

const maxMeshTriangles = 10_000

// Mesh holds a checked native shell in world coordinates, with its surface
// area and occupied-volume allowances in square and cubic millimetres.
type Mesh struct {
	freeform.PolarPatchMesh
	AreaSlack, VolSymDiff float64
}

// Tessellate returns a closed native mesh matching the denoted graph.
func (r Record) Tessellate(ctx context.Context, chord float64) (Mesh, error) {
	if err := ctx.Err(); err != nil {
		return Mesh{}, err
	}
	if r.mesh.Bound > 0 && chord >= r.mesh.Bound {
		mesh := r.mesh
		mesh.Vertices = slices.Clone(mesh.Vertices)
		mesh.Triangles = slices.Clone(mesh.Triangles)
		return mesh, nil
	}
	work := &freeform.FreeformWork{Limit: freeform.SpanWorkCeiling}
	grid := freeform.PolarPatchGrid{Angular: 4, Radial: 4, Axial: 2}
	mesh, err := r.tessellateLocal(ctx, work, chord, grid, maxMeshTriangles)
	if err != nil {
		return Mesh{}, err
	}
	return r.meshInSourceFrame(ctx, mesh)
}

func (r Record) meshInSourceFrame(ctx context.Context, mesh freeform.PolarPatchMesh) (Mesh, error) {
	world := make([]r3.Vec, len(mesh.Vertices))
	for i, p := range mesh.Vertices {
		if err := ctx.Err(); err != nil {
			return Mesh{}, err
		}
		point := [3]*big.Rat{polynomial.MustRatOf(p.X), polynomial.MustRatOf(p.Y), polynomial.MustRatOf(p.Z)}
		held, ok := exactPoint(r.source.point(point))
		if !ok {
			// An exact signed permutation and translation preserve the
			// projected embedding certified in the source chart.
			return Mesh{}, errGraphCoordinates
		}
		world[i] = held
	}
	audit, err := meshbody.Analyze(ctx, world, mesh.Triangles)
	if err != nil {
		return Mesh{}, err
	}
	if !audit.Closed() || audit.DegenerateTriangles != 0 || audit.Shells != 1 || audit.SignedVolume.Sign() <= 0 {
		return Mesh{}, fmt.Errorf("%w: spherical graph mesh lost its closed outward shell", decaderr.ErrBooleanFailed)
	}
	var trueArea intervaljet.Interval
	for _, r := range r.FaceAreas() {
		trueArea = trueArea.Add(intervaljet.Point(r.Value).Add(intervaljet.Interval{Lo: -r.Bound, Hi: r.Bound}))
	}
	facetArea := intervaljet.Interval{
		Lo: proofbound.RatFloatDown(audit.AreaLow), Hi: proofbound.RatFloatUp(audit.AreaHigh),
	}
	areaSlack := trueArea.Sub(facetArea).Abs()
	volumeGap, err := r.occupiedVolumeBound(mesh.Bound)
	if err != nil || proofbound.IsNonFinite(areaSlack) {
		return Mesh{}, errGraphMeasurement
	}
	mesh.Vertices = world
	return Mesh{PolarPatchMesh: mesh, AreaSlack: areaSlack, VolSymDiff: volumeGap}, nil
}

// The disk boundary and mesh rim pair within delta in the horizontal plane.
// Their symmetric difference is inside the annulus r ± delta because the
// matched rim has winding one about every point of the inner disk. Above the
// common projection the cap pair moves vertically at most delta*(1+L), using
// the source graph's Lipschitz bound L. Outside the common projection the
// whole column is charged at the maximum height including cap displacement.
func (r Record) occupiedVolumeBound(delta float64) (float64, error) {
	g := r.source.intervals()
	if delta <= 0 || delta >= g.radius.Lo || g.radical.Lo <= 0 {
		return 0, errGraphMeasurement
	}
	root, ok := g.radical.Sqrt()
	if !ok {
		return 0, errGraphMeasurement
	}
	offset, ok := g.x.Sq().Add(g.y.Sq()).Sqrt()
	if !ok {
		return 0, errGraphMeasurement
	}
	lipschitz, ok := g.radius.Add(offset).Div(root)
	if !ok {
		return 0, errGraphMeasurement
	}
	pi := encloseRat(proofbound.PiUpper)
	d := intervaljet.Point(delta)
	fullArea := pi.Mul(g.radius.Add(d).Sq())
	inside := fullArea.Mul(d).Mul(intervaljet.Point(1).Add(lipschitz))
	annulus := pi.Mul(g.radius).Mul(d).Mul(intervaljet.Point(4))
	height := g.z.Sub(g.floor).Add(d)
	measured := inside.Add(annulus.Mul(height))
	if !measured.FiniteOrdered() || measured.Hi <= 0 {
		return 0, errGraphMeasurement
	}
	return measured.Hi, nil
}
