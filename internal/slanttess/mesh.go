// Package slanttess chords a body with a slanted end into a mesh over topology nodes
// (agent-docs/orthogonal-design.md B22).
package slanttess

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/decad/internal/slantprism"
	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// Build meshes b, the body p's own build made. Both caps share one triangulation of the chorded section, and each corner of
// the slanted cap lies over its corner of the flat one, so with a positive height at every corner the walls and the caps
// close without crossing.
//
// The end stretches a length of the section by at most √(1 + slope²), and the placement stretches every length by at most
// 1 + its defect. So the section is chorded finer by both factors, and a wall's gap and a cap's trim carry them. Areas and
// volumes are bounded in section coordinates first and then carried through the placement's map.
func Build(ctx context.Context, b *topo.Body, p slantprism.Payload, chord float64, verifyAll bool) (*topo.Mesh, error) {
	pp := p.Prism
	lifter := p.Lifter()
	placed, err := slantend.MapOf(pp.Frame, pp.Xform)
	if err != nil {
		return nil, err
	}
	stretch := proofbound.AbsSumUpper(1, lifter.Steep) // above √(1 + slope²)
	reach := proofbound.ProductUpper(stretch, proofbound.AbsSumUpper(1, placed.Charge.Stretch))
	budget := freeform.DownRound(freeform.DownRound(chord / reach))
	height := p.Height()

	byRole := map[string]*topo.Face{}
	for _, f := range topobuild.Faces(b) {
		for _, o := range f.Origins {
			byRole[o.Role] = f
		}
	}
	faceOf := func(role string) (*topo.Face, error) {
		if f, ok := byRole[role]; ok {
			return f, nil
		}
		return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, role)
	}
	capStart, err := faceOf(provenance.RoleCapStart)
	if err != nil {
		return nil, err
	}
	capEnd, err := faceOf(provenance.RoleCapEnd)
	if err != nil {
		return nil, err
	}

	work := freeform.NewFreeformWork()
	pw := pp.Walks
	if pw.Reusable(pp.Profile) {
		if err := pw.Charge(work); err != nil {
			return nil, err
		}
	} else {
		pw = nil
	}
	station := stationbound.ChordStationBoundFunc(ctx)
	var loops []tessellation.PrismLoop[*topo.Face]
	slack := 0.0
	for li, loop := range p.Loops() {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		cl, err := tessellation.ChordObserved(ctx, loop, budget, height, work, pw, li, func(w survey2d.SideWalk) (*topo.Face, error) {
			return faceOf(fmt.Sprintf("side(%d,%d)", li, w.Segs[0]))
		}, station, nil, 0, nil)
		if err != nil {
			return nil, err
		}
		for j := range cl.SagOf {
			cl.SagOf[j] = proofbound.ProductUpper(reach, cl.SagOf[j])
		}
		// Over one chord the wall's mean height is that of the arc's middle, which lies within the sagitta of the chord's.
		slack = proofbound.AbsSumUpper(slack, cl.WallSlack, cl.CapSlack, proofbound.ProductUpper(stretch, cl.CapSlack),
			proofbound.ProductUpper(proofbound.ProductUpper(lifter.Steep, cl.MaxSag), cl.PerimeterUpper))
		loops = append(loops, tessellation.PrismLoop[*topo.Face]{Samples: cl.Samples, FaceOf: cl.FaceOf, SagOf: cl.SagOf,
			BoundOf: cl.BoundOf, MaxSag: cl.MaxSag, SegmentArea: cl.SegmentArea, Walks: cl.Walks, PerimeterUpper: cl.PerimeterUpper})
	}
	t := tessellation.PrismWalls(loops, false, 0)
	if err := tessellation.PrismCaps(ctx, &t, false, capStart, capEnd, 0, 0, tessellation.RequireLoopClearance, triangulation.Triangulate); err != nil {
		return nil, err
	}
	for _, f := range []*topo.Face{capStart, capEnd} {
		t.FaceTrim[f] = proofbound.ProductUpper(reach, t.CapTrim)
	}

	mesh := &topo.Mesh{Vertices: make([]r3.Vec, 0, 2*len(t.Points)), Triangles: t.Triangles, Source: t.Sources}
	store := make([]float64, 0, 2*len(t.Points))
	up := p.Up()
	least := height
	steps := proofbound.NewWorkBudget(ctx)
	for j, at := range t.Points {
		if err := steps.Step(); err != nil {
			return nil, err
		}
		off := proofbound.WalkEndBoundAllow(t.Bounds[j])
		flat, flatBound, err := lifter.Flat(at.U, at.V, off)
		if err != nil {
			return nil, err
		}
		slanted, slantedBound, err := lifter.End(at.U, at.V, off)
		if err != nil {
			return nil, err
		}
		level, _, _ := up.At(at.U, at.V)
		least = min(least, level)
		if p.Below {
			flat, slanted, flatBound, slantedBound = slanted, flat, slantedBound, flatBound
		}
		mesh.Vertices = append(mesh.Vertices, flat, slanted)
		store = append(store, flatBound, slantedBound)
	}
	if mesh.CoordBound, err = tessellation.StoreMax(store); err != nil {
		return nil, err
	}
	if !(least > proofbound.ProductUpper(4, mesh.CoordBound)) {
		return nil, fmt.Errorf(`%w: the slanted end comes within rounding of the sketch plane`, decaderr.ErrUnsupported)
	}
	if pp.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	if err := topobuild.RequireClosedMesh(mesh); err != nil {
		return nil, err
	}
	bounds, err := tessellation.FaceBounds(mesh.Triangles, mesh.Source, t.FaceTrim, t.FaceAxial, store, 0)
	if err != nil {
		return nil, err
	}
	for face, bound := range bounds {
		topobuild.SetFaceBound(mesh, face, bound)
	}
	mesh.SetPlanarRecord(tessellation.PlanarFacetRecord(mesh.Vertices, mesh.Triangles, mesh.Source, tessellation.OnPlane, t.FaceTrim, t.FaceAxial, store, 0))
	// The placement can stretch the mesh and the body differently, so each owes the charge on its own area. The mesh's is at
	// most the body's and the slack.
	area := proofbound.AbsSumUpper(b.Area.Value.Base(), b.Area.Bound.Base())
	slack = proofbound.AbsSumUpper(slack, proofbound.ProductUpper(placed.Charge.Stretch, proofbound.AbsSumUpper(area, area, slack)))
	mesh.AreaSlack = slack
	if !verifyAll {
		return mesh, nil
	}
	mesh.AreaSlack = proofbound.AbsSumUpper(slack, tessellation.StoreAreaAllow(mesh.Vertices, mesh.Triangles, store))
	// Over the chorded section the mesh and the body end on one plane, up to the bounds of the corners. Beside it lie the
	// segments between chords and arcs, over at most the greatest height, which the placement scales by |det L|.
	mesh.VolSymDiff, err = tessellation.SymDiff([]float64{
		proofbound.ProductUpper(proofbound.AbsSumUpper(1, placed.Charge.Volume), proofbound.ProductUpper(height, t.SegmentArea)),
		proofbound.SweptVolumeAllow(mesh.CoordBound, proofbound.PerturbedAreaUpper(mesh.Vertices, mesh.Triangles, mesh.CoordBound)),
	})
	if err != nil {
		return nil, err
	}
	mesh.SymDiffOK = true
	return mesh, nil
}
