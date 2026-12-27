package brepmodify

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breploop"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tangentchain"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Route E (brep-modify §5) authenticates public edge and reference-face
// handles here. breprecord reads and rewrites the selected BRep record.

type brepEdgeRoute struct {
	*breprecord.EdgeRoute
	call Request
}

func newBrepEdgeRoute(bp breprecord.Payload, topo *breprecord.Topology,
	call Request, budget *proofbound.WorkBudget) *brepEdgeRoute {
	r := &brepEdgeRoute{EdgeRoute: breprecord.NewEdgeRoute(bp, topo,
		call.Op, fmt.Sprint(call.Sel), modifyselect.EdgesContext(call.Edges), call.Blend.Kind,
		budget), call: call}
	r.TangentNote = r.tangentJunctionNote
	return r
}

// tangentJunctionNote names the condition behind SB7's curved third face
// when the selected edge ends at a proven tangent junction whose continuation
// is not selected: the exact route cannot round a tangent chain edge by edge,
// and TangentChain selects the whole chain. The junction must be proven
// (clearance.DegYes); an undecided or non-tangent junction returns "" and
// leaves the curved-face reason unchanged.
func (r *brepEdgeRoute) tangentJunctionNote(eb *breprecord.EdgeBlend, v [3]float64) string {
	e := r.call.Edges[eb.Ordinal]
	at := r.BP.RefView().Point(v[0], v[1], v[2])
	selected := map[*topo.Edge]struct{}{}
	for _, s := range r.call.Edges {
		selected[s] = struct{}{}
	}
	for _, end := range []*topo.Vertex{e.Start, e.End} {
		if end == nil || at.Sub(end.Position).Len() > 1e-6 {
			continue
		}
		for _, f := range e.Faces {
			for _, l := range f.Loops {
				for _, ce := range l.CoEdges {
					c := ce.Edge
					if _, ok := selected[c]; ok || c == e {
						continue
					}
					if tangentchain.Continues(e, c, end) == clearance.DegYes {
						return fmt.Sprintf(`the selected edge ends at the tangent junction %s whose continuation is not selected; TangentChain selects the whole chain`,
							selectorquery.RenderVec(end.Position))
					}
				}
			}
		}
	}
	return ""
}

// BlendEdges commits the route E record after its edge and face gates.
func BlendEdges(ctx context.Context, env topo.Env, bp breprecord.Payload, call Request) (*topo.Body, error) {
	r, blends, err := prepareBrepEdgeBlends(ctx, bp, call, false, nil)
	if err != nil {
		return nil, err
	}
	for _, blend := range blends {
		if err := r.RequireBlendMaterialWedge(blend); err != nil {
			return nil, err
		}
	}
	out, err := r.Rewrite(blends)
	if err != nil {
		return nil, err
	}
	// A face the rewrite's audits do not read can still cross a blend in space.
	if fi, met := breploop.EdgeBlendsMeet(r.BP, r.Topo, blends); met {
		return nil, &breploop.BlendClearanceError{Err: fmt.Errorf(
			`%w: the face %s lies beside or below the %s (modify-design §4.3a); selector %s matched [%s]`,
			decaderr.ErrUnsupported, r.BP.Faces[fi].Role, call.Blend.Kind, call.Sel, modifyselect.EdgesContext(call.Edges))}
	}
	for i, blend := range blends {
		// Rewrite appends one swept face per blend.
		out.Faces[len(out.Faces)-len(blends)+i].Rounded = r.cornerRounding(blend)
	}

	// Stage 6: the closure. The body build pairs every edge of the rewritten
	// record again; an edge that does not pair refuses there.
	body, err := breprecord.Build(ctx, env, out)
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, ctxErr
		}
		return nil, fmt.Errorf(`%w; the %s's rewritten brep record (brep-modify §5.3 step 7); selector %s matched [%s]`,
			err, call.Blend.Kind, call.Sel, modifyselect.EdgesContext(call.Edges))
	}
	if body.Volume.Value.Base() <= 0 {
		return nil, fmt.Errorf(`%w: the %s's rewritten brep record encloses no volume (brep-modify §5.3 step 7); selector %s matched [%s]`,
			decaderr.ErrDegenerate, call.Blend.Kind, call.Sel, modifyselect.EdgesContext(call.Edges))
	}
	return body, nil
}

// cornerRounding is the Face.Rounded of eb's blend face: blendRounding on the one loop of the first end face that holds
// the corner, in that face's frame.
func (r *brepEdgeRoute) cornerRounding(eb *breprecord.EdgeBlend) *prismrecord.Rounding {
	end, blend := eb.End[0], eb.Blend[0]
	face, corners := r.BP.Faces[end.Face], r.Loops[end.Face][end.Loop]
	loop := face.Region.Outer
	if end.Loop > 0 {
		loop = face.Region.Holes[end.Loop-1]
	}
	receiver := prismrecord.Payload{Profile: momentinput.Profile{Outer: loop}, SectionDelta: face.Delta,
		Rounded: prismrecord.JoinRounding(face.Frame, r.BP.Xform, boolupstream.RoundingOf(r.BP))}
	size, sizeDelta := r.call.Blend.Size, r.call.Blend.SizeDelta
	return prismrecord.NewRounding(func() *prismrecord.RoundingTable {
		loops, blendAt := []survey2d.CornerLoop{corners}, []map[int]*offset2d.Blend{{end.Corner: blend}}
		profile, _, err := offset2d.RewriteProfileBudget(nil, receiver.Profile, loops, blendAt)
		if err != nil {
			return receiver.Rounded.Restated()
		}
		return blendRounding(receiver, nil, 0, loops, blendAt, profile, size, sizeDelta, nil).Table()
	})
}

// prepareBrepEdgeBlends runs route E's gates in Table SB order. It also
// allows shared vertices where the later partial-route builder closes them.
func prepareBrepEdgeBlends(ctx context.Context, bp breprecord.Payload, call Request, shared bool,
	terminals map[[3]float64]bool) (*brepEdgeRoute, []*breprecord.EdgeBlend, error) {
	btopo, err := breprecord.TopologyContext(ctx, bp)
	if err != nil {
		return nil, nil, err
	}
	r := newBrepEdgeRoute(bp, btopo, call, proofbound.NewWorkBudget(ctx))
	r.Terminals = terminals

	// Stage 2c: each edge is a straight line along one reference axis (EB1),
	// and no two share a vertex (EB7).
	blends := make([]*breprecord.EdgeBlend, len(call.Edges))
	for ei, e := range call.Edges {
		eb, err := r.admitEdge(ei, e)
		if err != nil {
			return nil, nil, err
		}
		blends[ei] = eb
	}
	if !shared {
		vertexOf := map[[3]float64]*breprecord.EdgeBlend{}
		for _, eb := range blends {
			for _, v := range eb.V {
				if other, ok := vertexOf[v]; ok {
					return nil, nil, r.Refuse(eb, "SB5", fmt.Sprintf(`it shares the vertex at (%s) with %s; a vertex blend is not supported`,
						r.Render(v), other.Context))
				}
				vertexOf[v] = eb
			}
		}
	}

	// Stage 3: the edge topology, gate by gate over every edge.
	incident := r.Incidence()
	for _, eb := range blends {
		if err := r.RequireThreeEdges(eb, incident); err != nil {
			return nil, nil, err
		}
	}
	// The restatement passes (§5.2) collect every wall the call needs as a
	// plane, end faces first (SB7), then rim-adjacent walls (SB8); a wall one
	// edge needs as an end face and another beside it is one plane for both.
	restated := map[int]breprecord.EdgeRestated{}
	for _, eb := range blends {
		if err := r.FindEndFaces(eb, incident, restated); err != nil {
			return nil, nil, err
		}
	}
	for _, eb := range blends {
		if err := r.RestateRims(eb, restated); err != nil {
			return nil, nil, err
		}
	}
	if len(restated) > 0 {
		oldView := r.BP.RefView()
		next, err := r.WithRestated(ctx, restated)
		if err != nil {
			return nil, nil, err
		}
		r = &brepEdgeRoute{EdgeRoute: next, call: call}
		// The restated record keeps every face index and every edge, but
		// numbers its uses afresh. Restating face zero can also change the
		// reference frame and reverse the edge's axis order, so preserve each
		// end face by its physical vertex when matching the edge again.
		newView := r.BP.RefView()
		for ei, eb := range blends {
			again, err := r.admitEdge(eb.Ordinal, call.Edges[eb.Ordinal])
			if err != nil {
				return nil, nil, err
			}
			oldFirst := oldView.Point(eb.V[0][0], eb.V[0][1], eb.V[0][2])
			newFirst := newView.Point(again.V[0][0], again.V[0][1], again.V[0][2])
			newLast := newView.Point(again.V[1][0], again.V[1][1], again.V[1][2])
			switch {
			case oldFirst.Sub(newFirst).Len() <= 1e-6:
				again.End = eb.End
			case oldFirst.Sub(newLast).Len() <= 1e-6:
				again.End = [2]breprecord.EdgeEnd{eb.End[1], eb.End[0]}
			default:
				return nil, nil, r.Refuse(again, "SB8", `restating its walls moved an end vertex`)
			}
			blends[ei] = again
		}
	}
	for _, eb := range blends {
		if err := r.ClassifySides(eb); err != nil {
			return nil, nil, err
		}
	}
	for _, eb := range blends {
		if err := r.RequireNaturalFaces(eb); err != nil {
			return nil, nil, err
		}
	}
	for _, eb := range blends {
		if err := r.LocateCorners(eb); err != nil {
			return nil, nil, err
		}
	}

	// Stage 4: the construction's own gates per edge — S4 and S5 in G0, then
	// the recomputation in G1 and SB9.
	for _, eb := range blends {
		if err := r.computeBlends(eb); err != nil {
			return nil, nil, err
		}
	}
	return r, blends, nil
}

// admitEdge authenticates one public edge against the record at EB1/SB4.
func (r *brepEdgeRoute) admitEdge(ordinal int, e *topo.Edge) (*breprecord.EdgeBlend, error) {
	eb := &breprecord.EdgeBlend{Ordinal: ordinal, Context: modifyselect.EdgeContext(ordinal, e)}
	switch e.Curve.(type) {
	case surfacegeom.Line3:
	case surfacegeom.Circle3, surfacegeom.Arc3:
		return nil, r.Refuse(eb, "SB4", `the edge is a circle or an arc (a hole rim or a boss root), and a cone or torus band is not a face this record holds`)
	default:
		return nil, r.Refuse(eb, "SB4", fmt.Sprintf(`the edge is a %T, not a straight line`, r.call.CurveName(e.Curve)))
	}
	if e.Start == nil || e.End == nil {
		return nil, r.Refuse(eb, "SB4", `the edge has no vertices`)
	}
	refView := r.BP.RefView()
	const tol = 1e-6
	found := -1
	for ei, pair := range r.Topo.Edges {
		if err := survey2d.WallBudgetStep(r.Budget); err != nil {
			return nil, err
		}
		owner := r.Topo.Uses[pair[0]]
		if owner.Key.Circular {
			continue
		}
		p := refView.Point(owner.DirFrom[0], owner.DirFrom[1], owner.DirFrom[2])
		q := refView.Point(owner.DirTo[0], owner.DirTo[1], owner.DirTo[2])
		if !brepgeom.MatchEndpoints(e.Start.Position, e.End.Position, p, q, tol) {
			continue
		}
		if found >= 0 {
			return nil, r.Refuse(eb, "SB6", `the edge matches more than one edge of the receiver's face record`)
		}
		found = ei
	}
	if found < 0 {
		return nil, r.Refuse(eb, "SB6", `the edge matches no whole edge of the receiver's face record`)
	}
	eb.Pair = r.Topo.Edges[found]
	owner := r.Topo.Uses[eb.Pair[0]]
	a, b := owner.DirFrom, owner.DirTo
	axis := -1
	for i := range 3 {
		if a[i] == b[i] {
			continue
		}
		if axis >= 0 {
			return nil, r.Refuse(eb, "SB4", `the edge is an oblique line, not one along a reference axis`)
		}
		axis = i
	}
	if axis < 0 {
		return nil, r.Refuse(eb, "SB4", `the edge has no length`)
	}
	if a[axis] > b[axis] {
		a, b = b, a
	}
	eb.Axis, eb.V = axis, [2][3]float64{a, b}
	for k, v := range eb.V {
		eb.Terminal[k] = r.Terminals == nil || r.Terminals[v]
	}
	eb.Adj = [2]int{owner.Face, r.Topo.Uses[eb.Pair[1]].Face}
	return eb, nil
}

// refuseAsymmetricReference reports an SX16 reference-face mismatch.
func (r *brepEdgeRoute) refuseAsymmetricReference(eb *breprecord.EdgeBlend, reason string) error {
	return fmt.Errorf(`%w: %s (modify-reach SX16); selector %s, %s`, decaderr.ErrUnsupported,
		reason, r.call.Sel, eb.Context)
}

// asymmetricReferenceSide maps the resolved public face to one of the two
// record faces beside the edge. Restatement can change wall(i) to face(i),
// but it keeps i, so the record index is the shared identity across it.
func (r *brepEdgeRoute) asymmetricReferenceSide(eb *breprecord.EdgeBlend) (int, error) {
	ref := r.call.Asym.Refs[r.call.Edges[eb.Ordinal]]
	if ref == nil {
		return -1, r.refuseAsymmetricReference(eb, `the asymmetric reference has no face for this edge`)
	}
	selected := -1
	for j, index := range eb.Adj {
		if !breprecord.MatchRecordFace(r.call.Asym.Body, ref, r.call.Asym.RecordRoles, index) {
			continue
		}
		if selected >= 0 && selected != j {
			return -1, r.refuseAsymmetricReference(eb, `the asymmetric reference names both adjacent record faces`)
		}
		selected = j
	}
	if selected < 0 {
		return -1, r.refuseAsymmetricReference(eb, `the asymmetric reference has no adjacent record face identity`)
	}
	return selected, nil
}

// computeBlends is brep-modify §5.3 steps 1 and 2: the corner blend in G0
// (S4, S5), then the same blend recomputed in G1 (S4, S5), whose centre and
// two feet, mapped into G0's frame, must equal G0's bit for bit (SB9).
func (r *brepEdgeRoute) computeBlends(eb *breprecord.EdgeBlend) error {
	referenceSide := -1
	if r.call.Asym != nil {
		var err error
		referenceSide, err = r.asymmetricReferenceSide(eb)
		if err != nil {
			return err
		}
	}
	for k := range eb.End {
		if !eb.Terminal[k] {
			continue
		}
		if err := survey2d.WallBudgetStep(r.Budget); err != nil {
			return err
		}
		end := eb.End[k]
		loops, err := r.CornerLoops(end.Face)
		if err != nil {
			return err
		}
		var cb *offset2d.Blend
		switch {
		case referenceSide < 0 && r.call.Blend.AtCorner != nil:
			// Every end face reads its corner with the walk beside Adj[0]
			// arriving, so G0 and G1 compute images of one blend (SB9).
			cb, err = r.call.Blend.AtCorner(loops[end.Loop], end.Corner, end.Arriving != 0)
		case referenceSide < 0:
			cb, err = r.call.Blend.Corner(loops[end.Loop], end.Loop, end.Corner, r.call.Edges[eb.Ordinal])
		default:
			dA, dB := r.call.Asym.Other, r.call.Asym.D
			if end.Arriving == referenceSide {
				dA, dB = dB, dA
			}
			cb, err = offset2d.Chamfer(loops[end.Loop].Walks, end.Corner, dA, dB, sectionaudit.Tolerance)
		}
		if err != nil {
			return fmt.Errorf(`%w; selector %s, %s at brep face %s's corner (%s)`, err, r.call.Sel,
				eb.Context, r.BP.Faces[end.Face].Role, r.Render(eb.V[k]))
		}
		eb.Blend[k] = cb
	}
	if !eb.Terminal[0] || !eb.Terminal[1] {
		return nil
	}
	g0, g1 := eb.End[0].Face, eb.End[1].Face
	m, ok := brepgeom.NewMap2(r.Topo.Embeds[g1], r.Topo.Embeds[g0])
	if !ok {
		return r.Refuse(eb, "SB9", `the two end faces do not lie across one axis`)
	}
	for j := range 2 {
		f0, _ := breprecord.FootOf(eb.End[0], eb.Blend[0], j)
		f1, _ := breprecord.FootOf(eb.End[1], eb.Blend[1], j)
		u, v := m.Point(f1.U, f1.V)
		if u != f0.U || v != f0.V {
			return r.Refuse(eb, "SB9", fmt.Sprintf(`the blend's foot on brep face %s computed in the two end faces disagrees: (%s, %s) against (%s, %s) in brep face %s's frame`,
				r.BP.Faces[eb.Adj[j]].Role, selectorquery.RenderCoord(f0.U), selectorquery.RenderCoord(f0.V), selectorquery.RenderCoord(u), selectorquery.RenderCoord(v), r.BP.Faces[g0].Role))
		}
	}
	mapped, err := brepgeom.MapSegment(m, eb.Blend[1].Connector)
	if err != nil {
		return r.Refuse(eb, "SB9", err.Error())
	}
	c0, arc0 := eb.Blend[0].Connector.(sectionrecord.ArcSeg)
	c1, arc1 := mapped.(sectionrecord.ArcSeg)
	if arc0 != arc1 || (arc0 && c0.Center != c1.Center) {
		return r.Refuse(eb, "SB9", `the blend's centre computed in the two end faces disagrees`)
	}
	return nil
}
