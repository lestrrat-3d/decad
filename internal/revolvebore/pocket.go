package revolvebore

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// PocketBore is the part of a pocket's prism that the hole had emptied. ok is false where the candidate is no pocket.
func (c Candidate) PocketBore() (prismrecord.Payload, bool) {
	if c.Pocket == nil {
		return prismrecord.Payload{}, false
	}
	return c.Pocket.bore(c.Tool), true
}

// Levels returns the prism's own levels of the pocket's floor and of its mouth.
func (p Pocket) Levels(cut prismrecord.Payload) (floor, mouth float64) {
	if p.FloorHigh {
		return cut.Z1, cut.Z0
	}
	return cut.Z0, cut.Z1
}

// PocketDrop is the exact vector along the placed prism's sweep that runs by levels.
func PocketDrop(tool prismrecord.Payload, by float64) proofarith.DyV3 {
	moved := proofarith.DyVec(tool.Xform.Translation())
	turned := func(v r3.Vec) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(tool.Xform, proofarith.DyVec(v)), moved)
	}
	return proofarith.DvScale(proofarith.DvCross(turned(tool.Frame.U()), turned(tool.Frame.V())), proofarith.DyOfFinite(by))
}

// buildPocket builds the Revolve, trims the hole's wall back to the floor, and sews the pocket's walls and floor into the
// end it enters. Volume and centroid are the Revolve's less the prism's, plus the part of the prism the hole had emptied.
func buildPocket(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	c := p.Candidate
	pk := c.Pocket
	body, err := revolveplan.Build(ctx, env, c.Revolve, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	faces := resultFacesByRole(body)
	for role, origins := range c.TargetOrigins {
		if face := faces[role]; face != nil {
			for _, o := range origins {
				if !slices.Contains(face.Origins, o) {
					face.Origins = append(face.Origins, o)
				}
			}
		}
	}
	if err := turnBlendRims(c.Revolve, faces); err != nil {
		return nil, err
	}
	end, wall := faces[fmt.Sprintf("side(0,%d)", pk.End)], faces[fmt.Sprintf("side(0,%d)", pk.Wall)]
	if end == nil || wall == nil {
		return nil, fmt.Errorf("%w: the pocket's end or wall has no face of its own", decaderr.ErrUnsupported)
	}
	// The rim the end shares with the hole's wall.
	var rim *topo.Edge
	endAt, rimForward := -1, false
	for i, loop := range end.Loops {
		if len(loop.CoEdges) == 1 && slices.Contains(loop.CoEdges[0].Edge.Faces, wall) {
			rim, endAt, rimForward = loop.CoEdges[0].Edge, i, loop.CoEdges[0].Forward
		}
	}
	if rim == nil || rim.Start != rim.End {
		return nil, fmt.Errorf("%w: the hole has no round rim on the pocket's end", decaderr.ErrUnsupported)
	}
	circle, ok := rim.Curve.(surfacegeom.Circle3)
	if !ok {
		return nil, fmt.Errorf("%w: the hole's rim is not a circle", decaderr.ErrUnsupported)
	}

	tool := c.Tool
	floorLevel, mouthLevel := pk.Levels(tool)
	// The levels differ by an exact float, so only the normal's and the sums' rounding remain to charge.
	drop := tool.Dir(0, 0, 1).Scale(floorLevel - mouthLevel)
	exact := PocketDrop(tool, floorLevel-mouthLevel)
	lowered := func(at r3.Vec) (r3.Vec, float64) {
		got := at.Add(drop)
		miss := proofarith.DvSub(proofarith.DyVec(got), proofarith.DvAdd(proofarith.DyVec(at), exact))
		return got, proofarith.DvNormUp(miss, 0)
	}

	v := *rim.Start
	at, moved := lowered(v.Position)
	v.Position, v.Denot, v.Note = at, nil, nil
	v.Bound = units.Millimeters(proofbound.AbsSumUpper(v.Bound.Base(), moved))
	seam := topobuild.NewVertex(env.Alloc, v)
	low := *rim
	center, shifted := lowered(circle.Center)
	circle.Center = center
	low.Curve, low.Start, low.End, low.Denot, low.Faces = circle, seam, seam, nil, []*topo.Face{wall}
	if low.CurveBounded {
		low.CurveBound = proofbound.AbsSumUpper(low.CurveBound, moved, shifted)
	}
	lowRim := topobuild.NewEdge(env.Alloc, low)
	for _, loop := range wall.Loops {
		for i := range loop.CoEdges {
			if loop.CoEdges[i].Edge == rim {
				loop.CoEdges[i].Edge = lowRim
			}
		}
	}
	end.Loops = slices.Delete(end.Loops, endAt, endAt+1)

	// The pocket's walls are the prism's, walked as a hole's.
	hole, err := offset2d.ReverseLoopRecordContext(ctx, tool.Profile.Outer)
	if err != nil {
		return nil, err
	}
	normal := tool.Dir(0, 0, 1)
	lowLevel := env.Doc.MintLevel(ctx, tool.Point(0, 0, tool.Z0), normal)
	highLevel := env.Doc.MintLevel(ctx, tool.Point(0, 0, tool.Z1), normal)
	walls, bottom, top, _, err := prismrecord.BuildLoopSidesAs(ctx, env, body, tool, c.wallLoop(), true,
		hole, freeform.NewFreeformWork(), nil, lowLevel, highLevel, true)
	if err != nil {
		return nil, err
	}
	for _, face := range walls {
		var names []provenance.Ref
		for _, origin := range face.Origins {
			var loop, segment int
			if _, err := fmt.Sscanf(origin.Role, "side(%d,%d)", &loop, &segment); err != nil {
				return nil, fmt.Errorf("%w: a pocket wall has no segment name", decaderr.ErrUnsupported)
			}
			names = append(names, c.ToolOrigins[fmt.Sprintf("side(0,%d)", len(hole.Segments)-1-segment)]...)
		}
		face.Origins = append(face.Origins, names...)
	}
	// A wall's rim at the low level is walked backwards by the face beside it, and its rim at the high level forwards.
	turned := slices.Clone(bottom)
	slices.Reverse(turned)
	for i := range turned {
		turned[i].Forward = !turned[i].Forward
	}
	floorUse, mouthUse, floorRole := turned, top, provenance.RoleCapStart
	if pk.FloorHigh {
		floorUse, mouthUse, floorRole = top, turned, provenance.RoleCapEnd
	}

	// The floor is the prism's cap less the hole.
	toolBody, err := prismrecord.Build(ctx, env, tool, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	toolCap := topobuild.FacesByRole(toolBody)[floorRole]
	boreBody, err := prismrecord.Build(ctx, env, pk.bore(tool), freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	boreCap := topobuild.FacesByRole(boreBody)[floorRole]
	ring := proofbound.BoundedSub(proofbound.MeasuredScalar(toolCap.Area, toolCap.AreaBound),
		proofbound.MeasuredScalar(boreCap.Area, boreCap.AreaBound))

	plane, ok := end.Surface.(surfacegeom.Plane)
	if !ok {
		return nil, fmt.Errorf("%w: the pocket's end is not planar", decaderr.ErrUnsupported)
	}
	origin, _ := lowered(plane.Frame.Origin())
	frame, err := r3.NewFrame(origin, plane.Frame.U(), plane.Frame.V())
	if err != nil {
		return nil, err
	}
	names := []provenance.Ref{{Producer: body.Origin.Producer, Role: provenance.RoleCapStart}}
	names = append(names, c.ToolOrigins[floorRole]...)
	floor := topobuild.NewFace(env.Alloc, topo.Face{
		Area: ring.Value, AreaBound: ring.Bound, Surface: surfacegeom.Plane{Frame: frame}, Origins: names, Body: end.Body,
	})
	floor.Loops = []*topo.Loop{
		topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: floorUse}),
		topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: []topo.CoEdge{{Edge: lowRim, Forward: rimForward}}}),
	}
	lowRim.Faces = append(lowRim.Faces, floor)
	sewn := map[*topo.Edge]struct{}{}
	for _, use := range floorUse {
		use.Edge.Faces = append(use.Edge.Faces, floor)
		sewn[use.Edge] = struct{}{}
	}
	end.Loops = append(end.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: mouthUse}))
	for _, use := range mouthUse {
		use.Edge.Convex = true
		use.Edge.Faces = append(use.Edge.Faces, end)
		sewn[use.Edge] = struct{}{}
	}

	endArea := proofbound.BoundedSub(proofbound.MeasuredScalar(end.Area, end.AreaBound), ring)
	end.Area, end.AreaBound = endArea.Value, endArea.Bound
	depth := pk.Top - pk.Floor
	enclosure := proofbound.IntervalMul(proofbound.TwoPiInterval(), proofbound.IntervalMul(
		proofbound.PointInterval(proofarith.FloatRat(pk.Radius)), proofbound.PointInterval(
			proofarith.FloatRat(depth))))
	lost := 2 * math.Pi * pk.Radius * depth
	wallArea := proofbound.BoundedSub(proofbound.MeasuredScalar(wall.Area, wall.AreaBound),
		proofbound.MeasuredScalar(lost, proofbound.IntervalFloatError(enclosure, lost)))
	wall.Area, wall.AreaBound = wallArea.Value, wallArea.Bound

	shell := body.Lumps[0].Shells[0]
	shell.Faces = append(shell.Faces, walls...)
	shell.Faces = append(shell.Faces, floor)
	if err := compositesweep.AuditBoundary(ctx, body, sewn); err != nil {
		return nil, err
	}
	shell.Open = false
	if err := Combine(body, []*topo.Body{toolBody}, []*topo.Body{boreBody}); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}

// turnBlendRims states the convexity of a junction fillet's two rims by the turn of its own arc, as a prism states an
// arc's rim. The rims are tangent joins, where the Revolve's junction turn is rounding alone, and the ordinary Cut's mesh
// reads them by the arc.
func turnBlendRims(rp revolveplan.Payload, faces map[string]*topo.Face) error {
	if len(rp.BlendSegs) == 0 {
		return nil
	}
	work := freeform.NewFreeformWork()
	for segment := range rp.BlendSegs[0] {
		face := faces[fmt.Sprintf("side(0,%d)", segment)]
		if face == nil {
			continue
		}
		walk, err := boundarywalk.WalkOf(rp.Profile.Outer.Segments[segment], work)
		if err != nil {
			return err
		}
		if !walk.IsCircular() {
			continue
		}
		for _, loop := range face.Loops {
			for _, use := range loop.CoEdges {
				use.Edge.Convex = walk.Th1 >= walk.Th0
			}
		}
	}
	return nil
}
