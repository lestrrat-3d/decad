package revolveboretess

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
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
	if p.Candidate.Through != nil {
		radius = proofarith.FloatRat(p.Candidate.Through.Margin)
	}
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
	if through := p.Candidate.Through; through != nil {
		// localRadius is radius less the meshes' allowances: what is left of the proven margin keeps them apart.
		if localRadius.Sign() <= 0 {
			return nil, fmt.Errorf("%w: bore source meshes lack clearance from the other faces", decaderr.ErrUnsupported)
		}
	} else if localRadius.Sign() <= 0 || !revolvebore.InsideRadius(p.Candidate.Tool.Profile.Outer, proofbound.RatFloatDown(localRadius)) {
		return nil, fmt.Errorf("%w: bore source meshes lack strict radial clearance", decaderr.ErrUnsupported)
	}
	if src.HostProjection > 0 {
		if err := auditMesh(ctx, src.Host, proofbound.AbsSumUpper(src.Host.CoordBound, src.HostProjection), proofs, nil, nil); err != nil {
			return nil, err
		}
	}
	if src.ToolProjection > 0 {
		if err := auditMesh(ctx, src.Tool, proofbound.AbsSumUpper(src.Tool.CoordBound, src.ToolProjection), proofs, nil, nil); err != nil {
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
	hostEnd := len(mesh.Triangles)
	for i, tri := range src.Tool.Triangles {
		face := src.Tool.Source[i]
		if face == src.ToolCaps[0] || face == src.ToolCaps[1] {
			continue
		}
		var segment int
		if _, err := fmt.Sscanf(faceRole(face), "side(0,%d)", &segment); err != nil {
			return nil, fmt.Errorf("%w: bore tool face role is missing", decaderr.ErrUnsupported)
		}
		role := p.Candidate.WallRole(segment)
		result := byRole[role]
		if result == nil {
			return nil, fmt.Errorf("%w: bore wall face role is missing", decaderr.ErrUnsupported)
		}
		tri = [3]int{tri[0] + toolOffset, tri[2] + toolOffset, tri[1] + toolOffset}
		topobuild.AddTriangle(mesh, tri, result)
		topobuild.SetFaceBound(mesh, result, src.Tool.FaceBound[face])
	}
	parts := []movedPart{
		{mesh: src.Host, move: src.HostProjection, end: hostEnd},
		{mesh: src.Tool, move: src.ToolProjection, end: len(mesh.Triangles)},
	}
	bossOffset := len(mesh.Vertices)
	if src.Boss != nil {
		part, err := addBoss(ctx, mesh, p, src, byRole, faceRole, radius, proofs)
		if err != nil {
			return nil, err
		}
		parts = append(parts, part)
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
		bound := math.Max(
			proofbound.AbsSumUpper(src.Host.FaceBound[src.HostCaps[end]], src.HostProjection),
			proofbound.AbsSumUpper(src.Tool.FaceBound[src.ToolCaps[end]], src.ToolProjection))
		if src.Boss != nil && end == src.BossEnd {
			sheet.add(mesh, src.BossRim, bossOffset, proofbound.AbsSumUpper(src.Boss.Bound, src.BossProjection))
			bound = math.Max(bound, proofbound.AbsSumUpper(src.Boss.FaceBound[src.BossFoot], src.BossProjection))
		}
		if err := sheet.fill(ctx, mesh, capFace); err != nil {
			return nil, err
		}
		caps.faces = append(caps.faces, capFace)
		topobuild.SetFaceBound(mesh, capFace, bound)
	}
	mesh, err = finish(ctx, mesh, parts, []flatCaps{caps}, proofs)
	// A bore past both ends answers later operations off its record, which this mesh alone stands for.
	if err != nil || !proofs || !p.Candidate.Overrun {
		return mesh, err
	}
	return mesh, locate(ctx, mesh, parts)
}

// addBoss adds the post's faces other than its foot, whose rim the caller sews into the end the post stands on.
func addBoss(ctx context.Context, mesh *topo.Mesh, p revolvebore.Payload, src Sources, byRole map[string]*topo.Face,
	faceRole func(*topo.Face) string, radius *big.Rat, proofs bool) (movedPart, error) {
	if proofs && !src.Boss.SymDiffOK {
		return movedPart{}, fmt.Errorf("%w: bore source meshes lack volume proofs", decaderr.ErrUnsupported)
	}
	linear, err := massmoment.PlaneMap(p.Boss.Tool.Frame, p.Boss.Tool.Xform)
	if err != nil {
		return movedPart{}, err
	}
	charge, err := massmoment.MapChargeOf(linear)
	if err != nil {
		return movedPart{}, err
	}
	bound, projection := proofarith.FloatRat(src.Boss.Bound), proofarith.FloatRat(src.BossProjection)
	if bound == nil || projection == nil {
		return movedPart{}, fmt.Errorf("%w: boss source mesh clearance is not finite", decaderr.ErrUnsupported)
	}
	local, ok := radiusAfterWorldAllowance(radius, charge.Stretch, proofarith.FloatRat(src.Host.Bound), bound,
		proofarith.FloatRat(src.HostProjection), projection)
	if !ok || local.Sign() <= 0 || !revolvebore.InsideRadius(p.Boss.Tool.Profile.Outer, proofbound.RatFloatDown(local)) {
		return movedPart{}, fmt.Errorf("%w: bore source meshes lack strict radial clearance", decaderr.ErrUnsupported)
	}
	if src.BossProjection > 0 {
		if err := auditMesh(ctx, src.Boss, proofbound.AbsSumUpper(src.Boss.CoordBound, src.BossProjection), proofs, nil, nil); err != nil {
			return movedPart{}, err
		}
	}
	offset := len(mesh.Vertices)
	mesh.Vertices = append(mesh.Vertices, src.Boss.Vertices...)
	far := "capStart"
	if p.Boss.High {
		far = "capEnd"
	}
	for i, tri := range src.Boss.Triangles {
		face := src.Boss.Source[i]
		if face == src.BossFoot {
			continue
		}
		role := "side(2,0)"
		if faceRole(face) != "side(0,0)" {
			role = far
		}
		result := byRole[role]
		if result == nil {
			return movedPart{}, fmt.Errorf("%w: boss face role is missing", decaderr.ErrUnsupported)
		}
		topobuild.AddTriangle(mesh, [3]int{tri[0] + offset, tri[1] + offset, tri[2] + offset}, result)
		topobuild.SetFaceBound(mesh, result, src.Boss.FaceBound[face])
	}
	return movedPart{mesh: src.Boss, move: src.BossProjection, end: len(mesh.Triangles)}, nil
}

// movedPart is a source mesh and how far its cap vertices move onto the shared cap plane. The assembled mesh holds the
// part's kept triangles from the end of the part before it up to its own end, and the caps' triangles after all parts.
type movedPart struct {
	mesh *topo.Mesh
	move float64
	end  int
	// proved says that the mesh came with the proof that its facets meet only where they share corners, for its CoordBound.
	// A turned part's mesh with proofs does (revolvetess.TessellateRevolve). A part that moves is checked in sew.
	proved bool
}

// shift is how far any vertex of the part lies from its place on the assembled body.
func (p movedPart) shift() float64 { return proofbound.AbsSumUpper(p.mesh.CoordBound, p.move) }

// off is how far the part's face lies from its place on the assembled body.
func (p movedPart) off(face *topo.Face) float64 {
	return proofbound.AbsSumUpper(p.mesh.FaceBound[face], p.move)
}

// finish checks the assembled mesh as a closed boundary and gives it the bounds of its sources. Without proofs it states
// no area slack and no volume bound.
func finish(ctx context.Context, mesh *topo.Mesh, parts []movedPart, caps []flatCaps, proofs bool) (*topo.Mesh, error) {
	compactVertices(mesh)
	if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
		return nil, err
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return nil, err
	}
	most := 0.0
	for _, p := range parts {
		mesh.CoordBound = math.Max(mesh.CoordBound, p.shift())
		most = math.Max(most, p.move)
	}
	if err := auditMesh(ctx, mesh, mesh.CoordBound, proofs, caps, parts); err != nil {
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

// flatCaps names the parallel planar faces of a mesh that capClear may prove as a whole.
type flatCaps struct {
	plane capPlane
	faces []*topo.Face
}

// auditMesh checks that every facet keeps its area under a displacement by
// delta and, with contacts, that the facets meet only where they share corners.
// A face capClear proves leaves the check of single pairs, and so do the facets unchecked leaves out. A source mesh has
// no parts; it is closed, so one point that sees all its facets proves it.
func auditMesh(ctx context.Context, mesh *topo.Mesh, delta float64, contacts bool, caps []flatCaps, parts []movedPart) error {
	if err := revolvemesh.CheckRevolveFacetAreas(proofbound.NewWorkBudget(ctx), mesh.Vertices, mesh.Triangles, delta); err != nil || !contacts {
		return err
	}
	// The held check may run after the caller has changed the mesh.
	held := &topo.Mesh{Vertices: slices.Clone(mesh.Vertices), Triangles: slices.Clone(mesh.Triangles), Source: slices.Clone(mesh.Source)}
	return tessaudit.Leave(ctx, func(ctx context.Context) error {
		proved := make(map[*topo.Face]bool)
		for _, flat := range caps {
			for _, face := range flat.faces {
				ok, err := capClear(ctx, held, face, flat.plane, delta)
				if err != nil {
					return err
				}
				proved[face] = ok
			}
		}
		return auditFacets(ctx, held.Vertices, unchecked(held, proved, parts, delta), delta, len(parts) == 0, 3)
	})
}

// unchecked lists the facets whose pairs are still open. It leaves out the facets of a proved face. It also leaves out a
// facet f of a part that has a proof of its own, where the part's shift is at least delta and f's box lies more than twice
// delta from the box of every open facet of the other parts and the caps.
//
// No pair that could meet is lost. For a facet g beside such an f there are three cases:
//   - g is on a proved face, and capClear proved that face against every other facet.
//   - g is of the same part. The part's closed mesh holds both facets with the same corners, and its proof covers the whole
//     shift: its own where it has not moved, and sew's where it has.
//   - g is of another part or an open cap, so f's box clears its box. Each corner moves by delta at most, so more than twice
//     delta on one axis keeps the two apart.
func unchecked(mesh *topo.Mesh, proved map[*topo.Face]bool, parts []movedPart, delta float64) [][3]int {
	at := 0
	facets, boxes := make([][3]int, 0, len(mesh.Triangles)), make([][2]r3.Vec, 0, len(mesh.Triangles))
	all := make([][2]r3.Vec, len(parts)+1)
	starts := make([]int, len(parts)+2) // where the open facets of each part begin, the caps' last
	for i, tri := range mesh.Triangles {
		for at < len(parts) && i >= parts[at].end {
			at++
			starts[at] = len(facets)
		}
		if proved[mesh.Source[i]] {
			continue
		}
		box := meshbool.TriBox(mesh.Vertices, tri)
		if len(facets) == starts[at] {
			all[at] = box
		}
		all[at] = joinBox(all[at], box)
		facets, boxes = append(facets, tri), append(boxes, box)
	}
	for at++; at < len(starts); at++ {
		starts[at] = len(facets)
	}
	margin := proofbound.ProductUpper(2, delta)
	near := func(a, b [2]r3.Vec) bool { return !revolvemesh.BoxGapExceeds(a, b, margin) }
	open, left := facets[:0], maxFacetBoxTests
	var others [][2]r3.Vec // the boxes of the other groups' facets near the part
	var nearby []int       // the part's facets near the common box of others, by their place in it
	for own := range all {
		mine, first := facets[starts[own]:starts[own+1]], starts[own]
		if own == len(parts) || !((parts[own].proved || parts[own].move > 0) && parts[own].shift() >= delta) {
			open = append(open, mine...)
			continue
		}
		others, nearby = others[:0], nearby[:0]
		var common [2]r3.Vec
		for g := 0; g < len(all) && left > 0; g++ {
			theirs := boxes[starts[g]:starts[g+1]]
			if left--; g == own || len(theirs) == 0 || !near(all[own], all[g]) {
				continue
			}
			if left -= len(theirs); left <= 0 {
				break
			}
			for _, b := range theirs {
				if !near(all[own], b) {
					continue
				}
				if len(others) == 0 {
					common = b
				}
				common, others = joinBox(common, b), append(others, b)
			}
		}
		// Only a facet near the common box of others can be near one of them.
		if len(others) > 0 && left > len(mine) {
			left -= len(mine)
			for i := range mine {
				if near(boxes[first+i], common) {
					nearby = append(nearby, i)
				}
			}
			if len(nearby) > 0 && len(others) > left/len(nearby) {
				left = 0
			} else {
				left -= len(others) * len(nearby)
			}
		} else if len(others) > 0 {
			left = 0
		}
		if left <= 0 {
			// The rest is read more coarsely: a part that has not moved stays open, and one box stands for a group.
			left = 0
			if parts[own].move == 0 {
				open = append(open, mine...)
				continue
			}
			others, nearby = others[:0], nearby[:0]
			for g := range all {
				if g != own && starts[g] < starts[g+1] {
					others = append(others, all[g])
				}
			}
			for i := range mine {
				nearby = append(nearby, i)
			}
		}
		// open shares the storage of facets and never passes the facet that is read.
		for _, i := range nearby {
			if slices.ContainsFunc(others, func(b [2]r3.Vec) bool { return near(boxes[first+i], b) }) {
				open = append(open, mine[i])
			}
		}
	}
	return open
}

// maxFacetBoxTests is the most boxes and pairs of boxes unchecked reads for a mesh before it goes on more coarsely.
const maxFacetBoxTests = 1 << 22

// joinBox is the least box around a and b.
func joinBox(a, b [2]r3.Vec) [2]r3.Vec {
	return [2]r3.Vec{
		{X: min(a[0].X, b[0].X), Y: min(a[0].Y, b[0].Y), Z: min(a[0].Z, b[0].Z)},
		{X: max(a[1].X, b[1].X), Y: max(a[1].Y, b[1].Y), Z: max(a[1].Z, b[1].Z)},
	}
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
