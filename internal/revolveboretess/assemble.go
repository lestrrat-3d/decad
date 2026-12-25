package revolveboretess

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessaudit"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Assemble joins two certified source meshes through their shared cap rims.
// For the virtual projected meshes, the monotone host meridian and strict
// whole-tool radial clearance keep their side surfaces apart. The admitted
// equal axis points and exact levels give the same two cap planes. Radial
// clearance reduced by both mesh and projection bounds keeps the bore inside
// each host cap. Loop clearance checks their separation, so each triangulated
// annulus is the regularized difference of the two projected caps. The
// source and result audits prove their vertex homotopies remain embedded;
// the projection allowances below bound the geometry moved along those paths.
// Without proofs the audits check the facets' areas alone, and the mesh states
// neither its embedding nor its volume proof.
func Assemble(ctx context.Context, body *topo.Body, p revolvebore.Payload, src Sources, proofs bool) (*topo.Mesh, error) {
	if proofs && (!src.Host.SymDiffOK || !src.Tool.SymDiffOK) {
		return nil, fmt.Errorf("%w: bore source meshes lack volume proofs", decaderr.ErrUnsupported)
	}
	radius := proofarith.FloatRat(p.Candidate.Meridian.MinRadius)
	hostBound, toolBound := proofarith.FloatRat(src.Host.Bound), proofarith.FloatRat(src.Tool.Bound)
	if radius == nil || hostBound == nil || toolBound == nil {
		return nil, fmt.Errorf("%w: bore source mesh clearance is not finite", decaderr.ErrUnsupported)
	}
	hostProjection, toolProjection := proofarith.FloatRat(src.HostProjection), proofarith.FloatRat(src.ToolProjection)
	if hostProjection == nil || toolProjection == nil {
		return nil, fmt.Errorf("%w: bore cap projection is not finite", decaderr.ErrUnsupported)
	}
	linear, err := massmoment.PlaneMap(p.Candidate.Tool.Frame, p.Candidate.Tool.Xform)
	if err != nil {
		return nil, err
	}
	charge, err := massmoment.MapChargeOf(linear)
	if err != nil {
		return nil, err
	}
	localRadius, ok := radiusAfterWorldAllowance(radius, charge.Stretch, hostBound, toolBound, hostProjection, toolProjection)
	if !ok {
		return nil, fmt.Errorf("%w: bore frame has no positive length lower bound", decaderr.ErrUnsupported)
	}
	if localRadius.Sign() <= 0 || !revolvebore.InsideRadius(p.Candidate.Tool.Profile.Outer, proofbound.RatFloatDown(localRadius)) {
		return nil, fmt.Errorf("%w: bore source meshes lack strict radial clearance", decaderr.ErrUnsupported)
	}
	if src.HostProjection > 0 {
		if err := auditMesh(ctx, src.Host, proofbound.AbsSumUpper(src.Host.CoordBound, src.HostProjection), proofs, flatCaps{}); err != nil {
			return nil, err
		}
	}
	if src.ToolProjection > 0 {
		if err := auditMesh(ctx, src.Tool, proofbound.AbsSumUpper(src.Tool.CoordBound, src.ToolProjection), proofs, flatCaps{}); err != nil {
			return nil, err
		}
	}
	byRole := make(map[string]*topo.Face)
	for _, face := range topobuild.Faces(body) {
		for _, origin := range face.Origins {
			if origin.Producer == body.Origin.Producer {
				byRole[origin.Role] = face
			}
		}
	}
	mesh := &topo.Mesh{Vertices: append(slices.Clone(src.Host.Vertices), src.Tool.Vertices...)}
	toolOffset := len(src.Host.Vertices)
	faceRole := func(face *topo.Face) string {
		for _, origin := range face.Origins {
			if origin.Producer == body.Origin.Producer {
				return origin.Role
			}
		}
		return ""
	}
	for i, tri := range src.Host.Triangles {
		face := src.Host.Source[i]
		if face == src.HostCaps[0] || face == src.HostCaps[1] {
			continue
		}
		result := byRole[faceRole(face)]
		if result == nil {
			return nil, fmt.Errorf("%w: bore host face role is missing", decaderr.ErrUnsupported)
		}
		topobuild.AddTriangle(mesh, tri, result)
		topobuild.SetFaceBound(mesh, result, src.Host.FaceBound[face])
	}
	for i, tri := range src.Tool.Triangles {
		face := src.Tool.Source[i]
		if face == src.ToolCaps[0] || face == src.ToolCaps[1] {
			continue
		}
		var segment int
		if _, err := fmt.Sscanf(faceRole(face), "side(0,%d)", &segment); err != nil {
			return nil, fmt.Errorf("%w: bore tool face role is missing", decaderr.ErrUnsupported)
		}
		role := fmt.Sprintf("side(1,%d)", len(p.Candidate.OriginalTool.Profile.Outer.Segments)-1-segment)
		result := byRole[role]
		if result == nil {
			return nil, fmt.Errorf("%w: bore wall face role is missing", decaderr.ErrUnsupported)
		}
		tri = [3]int{tri[0] + toolOffset, tri[2] + toolOffset, tri[1] + toolOffset}
		topobuild.AddTriangle(mesh, tri, result)
		topobuild.SetFaceBound(mesh, result, src.Tool.FaceBound[face])
	}
	axis := src.ProjectionAxis
	caps := flatCaps{plane: newCapPlane(sweepNormal(p.Candidate.Tool), axis)}
	for end := range 2 {
		sheet := capSheet{axis: axis}
		sheet.add(mesh, src.HostRims[end], 0, proofbound.AbsSumUpper(src.Host.Bound, src.HostProjection))
		sheet.add(mesh, src.ToolRims[end], toolOffset, proofbound.AbsSumUpper(src.Tool.Bound, src.ToolProjection))
		capFace := byRole[fmt.Sprintf("side(0,%d)", []int{p.Candidate.Meridian.LowCapSegment, p.Candidate.Meridian.HighCapSegment}[end])]
		if capFace == nil {
			return nil, fmt.Errorf("%w: bore cap face role is missing", decaderr.ErrUnsupported)
		}
		if err := sheet.fill(ctx, mesh, capFace); err != nil {
			return nil, err
		}
		caps.faces = append(caps.faces, capFace)
		topobuild.SetFaceBound(mesh, capFace, math.Max(
			proofbound.AbsSumUpper(src.Host.FaceBound[src.HostCaps[end]], src.HostProjection),
			proofbound.AbsSumUpper(src.Tool.FaceBound[src.ToolCaps[end]], src.ToolProjection)))
	}
	return finish(ctx, mesh, []movedPart{{src.Host, src.HostProjection}, {src.Tool, src.ToolProjection}}, caps, proofs)
}

// movedPart is a source mesh and how far its cap vertices move onto the shared cap plane.
type movedPart struct {
	mesh *topo.Mesh
	move float64
}

// finish checks the assembled mesh as a closed boundary and gives it the bounds of its sources. Without proofs it states
// no area slack and no volume bound.
func finish(ctx context.Context, mesh *topo.Mesh, parts []movedPart, caps flatCaps, proofs bool) (*topo.Mesh, error) {
	compactVertices(mesh)
	if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
		return nil, err
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return nil, err
	}
	most := 0.0
	for _, p := range parts {
		mesh.CoordBound = math.Max(mesh.CoordBound, proofbound.AbsSumUpper(p.mesh.CoordBound, p.move))
		most = math.Max(most, p.move)
	}
	if err := auditMesh(ctx, mesh, mesh.CoordBound, proofs, caps); err != nil {
		return nil, err
	}
	if tessellation.OrientationSign(mesh.Vertices, mesh.Triangles, mesh.Vertices[0]) <= 0 {
		return nil, fmt.Errorf("%w: assembled mesh orientation is not positive", decaderr.ErrUnsupported)
	}
	if !proofs {
		return mesh, nil
	}
	mesh.AreaSlack = revolvemesh.CoordinateAreaAllow(mesh.Vertices, mesh.Triangles, mesh.CoordBound)
	mesh.VolSymDiff = projectionVolume(mesh, most)
	for _, p := range parts {
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, p.mesh.AreaSlack,
			revolvemesh.CoordinateAreaAllow(p.mesh.Vertices, p.mesh.Triangles, p.move))
		mesh.VolSymDiff = proofbound.AbsSumUpper(mesh.VolSymDiff, p.mesh.VolSymDiff, projectionVolume(p.mesh, p.move))
	}
	if proofbound.IsNonFinite(mesh.AreaSlack) || proofbound.IsNonFinite(mesh.VolSymDiff) {
		return nil, fmt.Errorf("%w: assembled mesh has no finite proof", decaderr.ErrUnsupported)
	}
	mesh.SymDiffOK = true
	return mesh, nil
}

// The map's Gram defect bounds its minimum length factor below by 1-stretch.
// Divide a world displacement by that factor before comparing local radii.
func radiusAfterWorldAllowance(radius *big.Rat, stretch float64, allowances ...*big.Rat) (*big.Rat, bool) {
	s := proofarith.FloatRat(stretch)
	if s == nil || s.Sign() < 0 || s.Cmp(big.NewRat(1, 1)) >= 0 {
		return nil, false
	}
	worldGap := new(big.Rat)
	for _, allow := range allowances {
		if allow == nil || allow.Sign() < 0 {
			return nil, false
		}
		worldGap.Add(worldGap, allow)
	}
	localGap := new(big.Rat).Quo(worldGap, new(big.Rat).Sub(big.NewRat(1, 1), s))
	return new(big.Rat).Sub(radius, localGap), true
}

// flatCaps names the planar faces of a mesh that capClear may prove as a whole.
type flatCaps struct {
	plane capPlane
	faces []*topo.Face
}

// auditMesh checks that every facet keeps its area under a displacement by
// delta and, with contacts, that the facets meet only where they share corners.
// A face capClear proves leaves the check of single pairs.
func auditMesh(ctx context.Context, mesh *topo.Mesh, delta float64, contacts bool, caps flatCaps) error {
	if err := revolvemesh.CheckRevolveFacetAreas(proofbound.NewWorkBudget(ctx), mesh.Vertices, mesh.Triangles, delta); err != nil || !contacts {
		return err
	}
	// The held check may run after the caller has changed the mesh.
	held := &topo.Mesh{Vertices: slices.Clone(mesh.Vertices), Triangles: slices.Clone(mesh.Triangles), Source: slices.Clone(mesh.Source)}
	return tessaudit.Leave(ctx, func(ctx context.Context) error {
		proved := make(map[*topo.Face]bool)
		for _, face := range caps.faces {
			ok, err := capClear(ctx, held, face, caps.plane, delta)
			if err != nil {
				return err
			}
			proved[face] = ok
		}
		var rest [][3]int
		for i, tri := range held.Triangles {
			if !proved[held.Source[i]] {
				rest = append(rest, tri)
			}
		}
		facets, err := revolvemesh.PrepareRevolveFacetAudit(proofbound.NewWorkBudget(ctx), held.Vertices, rest, delta)
		if err != nil {
			return err
		}
		_, err = facets.Audit(proofbound.NewWorkBudget(ctx), 0)
		return err
	})
}

func projectionVolume(mesh *topo.Mesh, delta float64) float64 {
	if delta == 0 {
		return 0
	}
	return proofbound.SweptVolumeAllow(delta, proofbound.PerturbedAreaUpper(mesh.Vertices, mesh.Triangles, delta))
}

func project(v r3.Vec, axis int) sectionrecord.Point2 {
	switch axis {
	case 0:
		return sectionrecord.Point2{U: v.Y, V: v.Z}
	case 1:
		return sectionrecord.Point2{U: v.X, V: v.Z}
	default:
		return sectionrecord.Point2{U: v.X, V: v.Y}
	}
}

// exactLoopSign is the sign of the area a loop runs round. Rounded numbers answer where they can.
func exactLoopSign(pts []sectionrecord.Point2, loop []int) int {
	if turn := loopTurn(pts, loop); turn != 0 {
		return int(turn)
	}
	sum := new(big.Rat)
	for i, index := range loop {
		a, b := pts[index], pts[loop[(i+1)%len(loop)]]
		ax, ay, bx, by := proofarith.FloatRat(a.U), proofarith.FloatRat(a.V), proofarith.FloatRat(b.U), proofarith.FloatRat(b.V)
		if ax == nil || ay == nil || bx == nil || by == nil {
			return 0
		}
		sum.Add(sum, new(big.Rat).Sub(new(big.Rat).Mul(ax, by), new(big.Rat).Mul(ay, bx)))
	}
	return sum.Sign()
}

func compactVertices(mesh *topo.Mesh) {
	remap := make(map[int]int)
	vertices := make([]r3.Vec, 0, len(mesh.Vertices))
	for i, tri := range mesh.Triangles {
		for j, old := range tri {
			index, ok := remap[old]
			if !ok {
				index = len(vertices)
				remap[old] = index
				vertices = append(vertices, mesh.Vertices[old])
			}
			mesh.Triangles[i][j] = index
		}
	}
	mesh.Vertices = vertices
}
