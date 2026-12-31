package revolveboretess

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolvetess"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Sources carries the two closed source meshes and their shared-plane rims.
// Its faces are temporary and must be remapped before publishing a mesh.
type Sources struct {
	Host, Tool                     *topo.Mesh
	HostCaps, ToolCaps             [2]*topo.Face
	HostRims, ToolRims             [2][]int
	HostProjection, ToolProjection float64
	ProjectionAxis                 int
	// Boss is the mesh of the part of a post past the end it stands on, and nil without one. BossFoot is its cap on
	// that end, BossRim that cap's rim and BossEnd the index of the end, 0 the Low one.
	Boss           *topo.Mesh
	BossFoot       *topo.Face
	BossRim        []int
	BossEnd        int
	BossProjection float64
}

// sourceLevel is the level a turned source is meshed at. Its volume proof goes into the result's, so a result with
// proofs needs all of it.
func sourceLevel(proofs bool) revolvetess.Level {
	if proofs {
		return revolvetess.VerifyAll
	}
	return revolvetess.VerifyNone
}

// BuildSources meshes both source records and bounds their cap-plane projections. Without proofs the source meshes carry
// no contact check and no volume proof.
func BuildSources(ctx context.Context, body *topo.Body, payload revolvebore.Payload, chord float64, proofs bool) (Sources, error) {
	var result Sources
	c := payload.Candidate
	if payload.MeshChord > 0 {
		chord = math.Min(chord, payload.MeshChord)
	}
	env := topo.Env{Doc: &topo.Document{}, Ref: body.Origin.Producer, Alloc: ScratchAlloc{}}
	host, err := revolveplan.Build(ctx, env, c.Revolve, freeform.NewFreeformWork())
	if err != nil {
		return result, err
	}
	tool, err := prismrecord.Build(ctx, env, c.OriginalTool, freeform.NewFreeformWork())
	if err != nil {
		return result, err
	}
	result.Host, err = revolvetess.TessellateRevolve(ctx, host, c.Revolve, chord, sourceLevel(proofs))
	if err != nil {
		return result, err
	}
	result.Tool, err = prismtess.Build(ctx, tool, c.OriginalTool,
		func(loop, seg int) string { return fmt.Sprintf("side(%d,%d)", loop, seg) }, chord, proofs, nil, 0)
	if err != nil {
		return result, err
	}
	if c.Pocket != nil { // AssemblePocket reads its rims off the two meshes
		return result, nil
	}
	hostFaces, toolFaces := topobuild.FacesByRole(host), topobuild.FacesByRole(tool)
	result.HostCaps = [2]*topo.Face{hostFaces[fmt.Sprintf("side(0,%d)", c.Meridian.LowCapSegment)],
		hostFaces[fmt.Sprintf("side(0,%d)", c.Meridian.HighCapSegment)]}
	result.ToolCaps = [2]*topo.Face{toolFaces["capStart"], toolFaces["capEnd"]}
	if c.ToolReversed {
		result.ToolCaps[0], result.ToolCaps[1] = result.ToolCaps[1], result.ToolCaps[0]
	}
	levels := [2]float64{c.Meridian.Low, c.Meridian.High}
	if c.Through != nil {
		levels = c.Through.Levels
	}
	for i, level := range levels {
		if result.HostCaps[i] == nil || result.ToolCaps[i] == nil {
			return Sources{}, fmt.Errorf("%w: bore source cap is missing", decaderr.ErrUnsupported)
		}
		result.HostRims[i], err = capRim(result.Host, result.HostCaps[i])
		if err != nil {
			return Sources{}, err
		}
		result.ToolRims[i], err = capRim(result.Tool, result.ToolCaps[i])
		if err != nil {
			return Sources{}, err
		}
		hostProjection, axis, ok := capProjectionBound(c.Tool, level, capPoints(result.Host, result.HostCaps[i]))
		if !ok {
			return Sources{}, fmt.Errorf("%w: bore host cap projection is not bounded", decaderr.ErrUnsupported)
		}
		toolProjection, toolAxis, ok := capProjectionBound(c.Tool, level, capPoints(result.Tool, result.ToolCaps[i]))
		if !ok {
			return Sources{}, fmt.Errorf("%w: bore tool cap projection is not bounded", decaderr.ErrUnsupported)
		}
		if axis != toolAxis || i > 0 && axis != result.ProjectionAxis {
			return Sources{}, fmt.Errorf("%w: bore cap projection axes differ", decaderr.ErrUnsupported)
		}
		result.ProjectionAxis = axis
		result.HostProjection = math.Max(result.HostProjection, hostProjection)
		result.ToolProjection = math.Max(result.ToolProjection, toolProjection)
	}
	if payload.Boss != nil {
		if err := result.addBoss(ctx, env, *payload.Boss, c.Meridian, chord, proofs); err != nil {
			return Sources{}, err
		}
	}
	return result, nil
}

// addBoss meshes the post of a bored Revolve and bounds its foot's projection onto the end it stands on.
func (s *Sources) addBoss(ctx context.Context, env topo.Env, boss revolvebore.Boss, mer revolvebore.Meridian,
	chord float64, proofs bool) error {
	post, err := prismrecord.Build(ctx, env, boss.Tool, freeform.NewFreeformWork())
	if err != nil {
		return err
	}
	s.Boss, err = prismtess.Build(ctx, post, boss.Tool,
		func(loop, seg int) string { return fmt.Sprintf("side(%d,%d)", loop, seg) }, chord, proofs, nil, 0)
	if err != nil {
		return err
	}
	level, foot := mer.Low, "capEnd"
	if boss.High {
		level, foot, s.BossEnd = mer.High, "capStart", 1
	}
	s.BossFoot = topobuild.FacesByRole(post)[foot]
	if s.BossFoot == nil {
		return fmt.Errorf("%w: boss source cap is missing", decaderr.ErrUnsupported)
	}
	if s.BossRim, err = capRim(s.Boss, s.BossFoot); err != nil {
		return err
	}
	bound, axis, ok := capProjectionBound(boss.Tool, level, capPoints(s.Boss, s.BossFoot))
	if !ok || axis != s.ProjectionAxis {
		return fmt.Errorf("%w: boss cap projection is not bounded", decaderr.ErrUnsupported)
	}
	s.BossProjection = bound
	return nil
}

func capPoints(mesh *topo.Mesh, face *topo.Face) []r3.Vec {
	var points []r3.Vec
	for i, tri := range mesh.Triangles {
		if mesh.Source[i] != face {
			continue
		}
		for _, vertex := range tri {
			points = append(points, mesh.Vertices[vertex])
		}
	}
	return points
}

// ScratchAlloc allocates temporary source nodes that never reach a public handle.
type ScratchAlloc struct{}

func (ScratchAlloc) NewBody() *topo.Body           { return &topo.Body{} }
func (ScratchAlloc) NewLump() *topo.Lump           { return &topo.Lump{} }
func (ScratchAlloc) NewFaceShell() *topo.FaceShell { return &topo.FaceShell{} }
func (ScratchAlloc) NewFace() *topo.Face           { return &topo.Face{} }
func (ScratchAlloc) NewLoop() *topo.Loop           { return &topo.Loop{} }
func (ScratchAlloc) NewEdge() *topo.Edge           { return &topo.Edge{} }
func (ScratchAlloc) NewVertex() *topo.Vertex       { return &topo.Vertex{} }
