package breprecord

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// TryAllEdgeChamfer accepts the complete straight-edge set of an exact
// axis-aligned box with any number of circular bores through it along one box
// axis, or with none: a straight prism with a rectangular section and whole
// circle holes, or a record that reads as such a box. Other bodies keep their
// existing route and its refusal.
func TryAllEdgeChamfer(ctx context.Context, env topo.Env, source *topo.Body,
	edges []*topo.Edge, distance, distanceDelta float64, asymmetric bool) (*topo.Body, bool, error) {
	if len(edges) != 12 || asymmetric {
		return nil, false, nil
	}
	switch pl := source.Payload.(type) {
	case prismrecord.Payload:
		if pl.SectionDelta != 0 || pl.Z0Delta != 0 || pl.Z1Delta != 0 || len(pl.BlendSegs) != 0 || pl.SurfaceResult {
			return nil, false, nil
		}
	case Payload:
		if pl.Xform != r3.Identity() || pl.SectionDelta() != 0 || pl.AxialDelta() != 0 ||
			len(pl.LoopBands) != 0 || pl.BossShell != nil || pl.PocketShell != nil {
			return nil, false, nil
		}
	default:
		return nil, false, nil
	}
	var p AllEdgeChamferPayload
	p.Xform = r3.Identity()
	p.D = distance
	p.Box = [3][2]float64{{source.Bounds.Min.X, source.Bounds.Max.X},
		{source.Bounds.Min.Y, source.Bounds.Max.Y}, {source.Bounds.Min.Z, source.Bounds.Max.Z}}
	if source.Bounds.Bound.Base() != 0 || !p.AdmitBox() {
		return nil, false, nil
	}
	selected := map[*topo.Edge]struct{}{}
	for _, e := range edges {
		if _, dup := selected[e]; dup || !p.OuterBoxEdge(e) {
			return nil, false, nil
		}
		selected[e] = struct{}{}
	}
	// Six box planes, and one wall per bore. A box plane's inner loops are
	// one-edge rims, and each wall read below must own two of them.
	var seen [3][2]bool
	var walls []*topo.Face
	planeRims := map[*topo.Edge]struct{}{}
	p.BoreAxis = -1
	for _, f := range topobuild.Faces(source) {
		switch surface := f.Surface.(type) {
		case surfacegeom.Plane:
			axis, side, ok := p.BoxPlane(f, surface)
			if !ok || seen[axis][side] {
				return nil, false, nil
			}
			seen[axis][side] = true
			if len(f.Loops) > 1 {
				if p.BoreAxis >= 0 && p.BoreAxis != axis {
					return nil, false, nil
				}
				p.BoreAxis = axis
				for _, loop := range f.Loops[1:] {
					if len(loop.CoEdges) != 1 {
						return nil, false, nil
					}
					if _, dup := planeRims[loop.CoEdges[0].Edge]; dup {
						return nil, false, nil
					}
					planeRims[loop.CoEdges[0].Edge] = struct{}{}
				}
			}
		case surfacegeom.Cylinder:
			walls = append(walls, f)
		default:
			return nil, false, nil
		}
	}
	for axis := range seen {
		if !seen[axis][0] || !seen[axis][1] {
			return nil, false, nil
		}
	}
	if len(walls) == 0 {
		p.BoreAxis = 0
	}
	if len(planeRims) != 2*len(walls) {
		return nil, false, nil
	}
	for _, wall := range walls {
		bore, ok := p.readBore(wall, planeRims)
		if !ok {
			return nil, false, nil
		}
		p.Bores = append(p.Bores, bore)
	}
	if distanceDelta != 0 {
		return nil, true, fmt.Errorf(`%w: the all-edge chamfer needs an exact millimetre setback`, decaderr.ErrUnsupported)
	}
	if !p.ExactCoordinates() {
		return nil, true, fmt.Errorf(`%w: an all-edge chamfer corner is not exactly representable`, decaderr.ErrUnsupported)
	}
	if !p.BoresClear() {
		return nil, true, fmt.Errorf(`%w: the bore reaches the all-edge chamfer`, decaderr.ErrUnsupported)
	}
	body, err := BuildAllEdgeChamfer(ctx, env, p)
	return body, true, err
}

// readBore reads one bore from its wall: an inward-facing whole cylinder
// along the bore axis whose two rims are exact whole circles, one on each box
// plane across that axis and each an inner loop of that plane.
func (p AllEdgeChamferPayload) readBore(wall *topo.Face, planeRims map[*topo.Edge]struct{}) (AllEdgeBore, bool) {
	surface, ok := wall.Surface.(surfacegeom.Cylinder)
	along := p.BorePoint(1, 0, 0)
	if !ok || !wall.Reversed || len(wall.Loops) != 2 || surface.Axis != along && surface.Axis != along.Scale(-1) {
		return AllEdgeBore{}, false
	}
	b, c := p.boreAxes()
	coords := func(v r3.Vec) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }
	origin := coords(surface.Origin)
	bore := AllEdgeBore{Center: [2]float64{origin[b], origin[c]}, Radius: surface.Radius.Base()}
	var rims [2]bool
	for _, loop := range wall.Loops {
		if len(loop.CoEdges) != 1 {
			return AllEdgeBore{}, false
		}
		edge := loop.CoEdges[0].Edge
		circle, ok := edge.Curve.(surfacegeom.Circle3)
		if !ok || !edge.CurveBounded || edge.CurveBound != 0 || circle.Radius.Base() != bore.Radius ||
			circle.Axis != along && circle.Axis != along.Scale(-1) {
			return AllEdgeBore{}, false
		}
		side := -1
		for s := range 2 {
			if circle.Center == p.BorePoint(p.Box[p.BoreAxis][s], bore.Center[0], bore.Center[1]) {
				side = s
			}
		}
		if side < 0 || rims[side] {
			return AllEdgeBore{}, false
		}
		if _, onPlane := planeRims[edge]; !onPlane {
			return AllEdgeBore{}, false
		}
		rims[side] = true
	}
	return bore, true
}
