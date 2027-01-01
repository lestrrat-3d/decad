package revolveboretess

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// AssemblePocket joins the Revolve's mesh and the pocket prism's (agent-docs/coplanar-contact-design.md §29.15). The
// hole's rim on the end moves down to the floor, the prism's walls join turned inward, and the end and the floor are
// triangulated between their rims. The result is the Revolve less the prism, so both sources' volume proofs hold for it
// together. finish audits every pair of facets, as no source mesh covers the trimmed Revolve.
func AssemblePocket(ctx context.Context, body *topo.Body, p revolvebore.Payload, src Sources, proofs bool) (*topo.Mesh, error) {
	if proofs && (!src.Host.SymDiffOK || !src.Tool.SymDiffOK) {
		return nil, fmt.Errorf("%w: pocket source meshes lack volume proofs", decaderr.ErrUnsupported)
	}
	c := p.Candidate
	pk, tool := c.Pocket, c.Tool
	missing := fmt.Errorf("%w: a pocket source face is missing", decaderr.ErrUnsupported)
	byRole := make(map[string]*topo.Face)
	for _, face := range topobuild.Faces(body) {
		for _, origin := range face.Origins {
			if origin.Producer == body.Origin.Producer {
				byRole[origin.Role] = face
			}
		}
	}
	faceRole := func(face *topo.Face) string {
		for _, origin := range face.Origins {
			if origin.Producer == body.Origin.Producer {
				return origin.Role
			}
		}
		return ""
	}
	endRole, wallRole := fmt.Sprintf("side(0,%d)", pk.End), fmt.Sprintf("side(0,%d)", pk.Wall)
	var hostEnd, hostWall, toolFloor, toolMouth *topo.Face
	for _, face := range src.Host.Source {
		switch faceRole(face) {
		case endRole:
			hostEnd = face
		case wallRole:
			hostWall = face
		}
	}
	floorRole, mouthRole := "capStart", "capEnd"
	if pk.FloorHigh {
		floorRole, mouthRole = mouthRole, floorRole
	}
	for _, face := range src.Tool.Source {
		switch faceRole(face) {
		case floorRole:
			toolFloor = face
		case mouthRole:
			toolMouth = face
		}
	}
	end, floor := byRole[endRole], byRole["capStart"]
	if hostEnd == nil || hostWall == nil || toolFloor == nil || toolMouth == nil || end == nil || floor == nil {
		return nil, missing
	}
	rims, err := capRims(src.Host, hostEnd)
	if err != nil {
		return nil, err
	}
	wallRims, err := capRims(src.Host, hostWall)
	if err != nil {
		return nil, err
	}
	if len(rims) != 2 || len(wallRims) != 2 {
		return nil, missing
	}
	floorRim, err := capRim(src.Tool, toolFloor)
	if err != nil {
		return nil, err
	}
	mouthRim, err := capRim(src.Tool, toolMouth)
	if err != nil {
		return nil, err
	}
	// The hole's rim on the end is the one the hole's wall has too.
	onWall := make(map[int]bool)
	for _, rim := range wallRims {
		for _, v := range rim {
			onWall[v] = true
		}
	}
	outer, inner := rims[0], rims[1]
	if onWall[outer[0]] {
		outer, inner = inner, outer
	}
	if onWall[outer[0]] || !onWall[inner[0]] {
		return nil, missing
	}
	// A wall with a ring of corners between its two rims could not be cut short by moving one of them.
	for i, tri := range src.Host.Triangles {
		if src.Host.Source[i] == hostWall && slices.ContainsFunc(tri[:], func(v int) bool { return !onWall[v] }) {
			return nil, fmt.Errorf("%w: the hole's wall is meshed in more than one band", decaderr.ErrUnsupported)
		}
	}

	floorLevel, mouthLevel := pk.Levels(tool)
	mesh := &topo.Mesh{Vertices: append(slices.Clone(src.Host.Vertices), src.Tool.Vertices...)}
	drop := sweepNormal(tool).Scale(floorLevel - mouthLevel)
	exact := revolvebore.PocketDrop(tool, floorLevel-mouthLevel)
	// move is how far any vertex lies from its place on the body, past its source's own bound.
	move := 0.0
	for _, v := range inner {
		at := mesh.Vertices[v]
		got := at.Add(drop)
		miss := proofarith.DvSub(proofarith.DyVec(got), proofarith.DvAdd(proofarith.DyVec(at), exact))
		move = math.Max(move, proofarith.DvNormUp(miss, 0))
		mesh.Vertices[v] = got
	}
	offset := len(src.Host.Vertices)
	projection, axis := 0.0, -1
	for _, sheet := range []struct {
		level float64
		rim   []int
		shift int
	}{{mouthLevel, outer, 0}, {mouthLevel, mouthRim, offset}, {floorLevel, floorRim, offset}, {floorLevel, inner, 0}} {
		held := make([]r3.Vec, len(sheet.rim))
		for i, v := range sheet.rim {
			held[i] = mesh.Vertices[v+sheet.shift]
		}
		bound, along, ok := capProjectionBound(tool, sheet.level, held)
		if !ok || axis >= 0 && along != axis {
			return nil, fmt.Errorf("%w: pocket cap projection is not bounded", decaderr.ErrUnsupported)
		}
		projection, axis = math.Max(projection, bound), along
	}
	move = proofbound.AbsSumUpper(move, projection)

	for i, tri := range src.Host.Triangles {
		face := src.Host.Source[i]
		if face == hostEnd {
			continue
		}
		result := byRole[faceRole(face)]
		if result == nil {
			return nil, missing
		}
		topobuild.AddTriangle(mesh, tri, result)
		topobuild.SetFaceBound(mesh, result, proofbound.AbsSumUpper(src.Host.FaceBound[face], move))
	}
	hostCount := len(mesh.Triangles)
	for i, tri := range src.Tool.Triangles {
		face := src.Tool.Source[i]
		if face == toolFloor || face == toolMouth {
			continue
		}
		var segment int
		if _, err := fmt.Sscanf(faceRole(face), "side(0,%d)", &segment); err != nil {
			return nil, missing
		}
		result := byRole[fmt.Sprintf("side(1,%d)", len(tool.Profile.Outer.Segments)-1-segment)]
		if result == nil {
			return nil, missing
		}
		topobuild.AddTriangle(mesh, [3]int{tri[0] + offset, tri[2] + offset, tri[1] + offset}, result)
		topobuild.SetFaceBound(mesh, result, proofbound.AbsSumUpper(src.Tool.FaceBound[face], move))
	}
	parts := []movedPart{{mesh: src.Host, end: hostCount}, {mesh: src.Tool, end: len(mesh.Triangles)}}
	hostBound := proofbound.AbsSumUpper(src.Host.Bound, move)
	toolBound := proofbound.AbsSumUpper(src.Tool.Bound, move)
	mesh.CoordBound = proofbound.AbsSumUpper(math.Max(src.Host.CoordBound, src.Tool.CoordBound), move)

	sheet := capSheet{axis: axis}
	sheet.add(mesh, outer, 0, hostBound)
	sheet.add(mesh, mouthRim, offset, toolBound)
	if err := sheet.fill(ctx, mesh, end); err != nil {
		return nil, err
	}
	// The floor faces the mouth, so it runs against the prism's own cap.
	back := slices.Clone(floorRim)
	slices.Reverse(back)
	sheet = capSheet{axis: axis}
	sheet.add(mesh, back, offset, toolBound)
	sheet.add(mesh, inner, 0, hostBound)
	if err := sheet.fill(ctx, mesh, floor); err != nil {
		return nil, err
	}
	topobuild.SetFaceBound(mesh, end, proofbound.AbsSumUpper(math.Max(src.Host.FaceBound[hostEnd],
		src.Tool.FaceBound[toolMouth]), move))
	// The floor is bounded on one side by the hole's chords, which lie as far from its circle as the hole's wall does.
	topobuild.SetFaceBound(mesh, floor, proofbound.AbsSumUpper(math.Max(src.Tool.FaceBound[toolFloor],
		src.Host.FaceBound[hostWall]), move))
	mesh, err = finish(ctx, mesh, parts, []flatCaps{{plane: newCapPlane(sweepNormal(tool), axis),
		faces: []*topo.Face{end, floor}}}, proofs)
	if err != nil || !proofs || move == 0 {
		return mesh, err
	}
	mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
		revolvemesh.CoordinateAreaAllow(mesh.Vertices, mesh.Triangles, move))
	mesh.VolSymDiff = proofbound.AbsSumUpper(mesh.VolSymDiff, projectionVolume(mesh, move))
	if proofbound.IsNonFinite(mesh.AreaSlack) || proofbound.IsNonFinite(mesh.VolSymDiff) {
		return nil, fmt.Errorf("%w: assembled mesh has no finite proof", decaderr.ErrUnsupported)
	}
	return mesh, nil
}
