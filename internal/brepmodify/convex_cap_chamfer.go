package brepmodify

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capedge"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

const (
	// convexBevelLimit is the most bevels one convex cap chamfer holds.
	convexBevelLimit = 64
	// convexEdgeTol is the distance in millimetres within which a selected edge is read as one of the source
	// prism's own cap edges. It identifies the edge and admits no geometry: the result is rebuilt from the source.
	convexEdgeTol = 1e-6
	// convexWallParallel is the least |cos| between a selected edge's wall normal and a source wall's.
	convexWallParallel = 1 - 1e-9
	// convexScaleFloor is the fraction of the section's diagonal below which a setback is refused (CX2).
	convexScaleFloor = 1e-9
)

// convexSeg is one source cap edge read for the route: its lifted ends, and the outward normals of the cap and of
// the wall beside it at the edge's midpoint.
type convexSeg struct {
	a, b       r3.Vec
	mid        r3.Vec
	capN, wall r3.Vec
}

// convexSource is the straight prism a convex cap chamfer is cut from. prior holds the bevels an earlier call
// already recorded. segs[0] are the start cap's edges and segs[1] the end cap's, in ConvexVertices walk order.
type convexSource struct {
	body  *topo.Body
	pp    prismrecord.Payload
	verts []sectionrecord.Point2
	prior []facetedrecord.ConvexChamferBevel
	segs  [2][]convexSeg
	diag  float64
}

// convexSourceOf reads the straight prism a convex cap chamfer of body is cut from (N2 to N4): body itself when it is
// a prism, with an asymmetric chamfer or allowSymmetricPrism, or the source of body's live record. It reports false
// for any other receiver.
func convexSourceOf(body *topo.Body, allowSymmetricPrism bool, asym *Asymmetric) (convexSource, bool) {
	var src convexSource
	switch p := body.Payload.(type) {
	case prismrecord.Payload:
		if asym == nil && !allowSymmetricPrism {
			return convexSource{}, false
		}
		src.body, src.pp = body, p
	case facetedrecord.Payload:
		rec := p.LiveConvexChamfer()
		if rec == nil || rec.Source == nil {
			return convexSource{}, false
		}
		pp, ok := rec.Source.Payload.(prismrecord.Payload)
		if !ok {
			return convexSource{}, false
		}
		src.body, src.pp, src.prior = rec.Source, pp, rec.Bevels
	default:
		return convexSource{}, false
	}
	pp := src.pp
	if pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 || pp.SurfaceResult || len(pp.Profile.Holes) != 0 ||
		pp.Z0 == pp.Z1 {
		return convexSource{}, false
	}
	verts, ok := capedge.ConvexVertices(pp.Profile)
	if !ok {
		return convexSource{}, false
	}
	src.verts = verts
	lo, hi := verts[0], verts[0]
	for _, v := range verts {
		lo = sectionrecord.Point2{U: min(lo.U, v.U), V: min(lo.V, v.V)}
		hi = sectionrecord.Point2{U: max(hi.U, v.U), V: max(hi.V, v.V)}
	}
	src.diag = math.Hypot(hi.U-lo.U, hi.V-lo.V)
	caps := CapsOf(src.body)
	for c, face := range [2]*topo.Face{caps.Start, caps.End} {
		if face == nil {
			return convexSource{}, false
		}
		level := pp.Z0
		if c == 1 {
			level = pp.Z1
		}
		src.segs[c] = make([]convexSeg, len(verts))
		for j, v := range verts {
			w := verts[(j+1)%len(verts)]
			seg, ok := readConvexSeg(face, pp.Point(v.U, v.V, level), pp.Point(w.U, w.V, level))
			if !ok {
				return convexSource{}, false
			}
			src.segs[c][j] = seg
		}
	}
	return src, true
}

// readConvexSeg reads the one edge of the cap face whose ends are a and b (N4).
func readConvexSeg(capFace *topo.Face, a, b r3.Vec) (convexSeg, bool) {
	var edge *topo.Edge
	for _, loop := range capFace.Loops {
		for _, e := range topobuild.LoopEdges(loop) {
			if e.Start == nil || e.End == nil ||
				!brepgeom.MatchEndpoints(e.Start.Position, e.End.Position, a, b, convexEdgeTol) {
				continue
			}
			if edge != nil {
				return convexSeg{}, false
			}
			edge = e
		}
	}
	if edge == nil || len(edge.Faces) != 2 {
		return convexSeg{}, false
	}
	wall := edge.Faces[0]
	if wall == capFace {
		wall = edge.Faces[1]
	}
	if wall == capFace {
		return convexSeg{}, false
	}
	mid := a.Add(b).Scale(0.5)
	capN, err := topobuild.NormalAt(capFace, mid)
	if err != nil {
		return convexSeg{}, false
	}
	wallN, err := topobuild.NormalAt(wall, mid)
	if err != nil {
		return convexSeg{}, false
	}
	return convexSeg{a: a, b: b, mid: mid, capN: capN.Value, wall: wallN.Value}, true
}

// convexBevelsOf identifies every selected edge as one cap edge of the source (N5) and gives it its pair of setbacks
// (N7): an equal chamfer takes (d, d), an asymmetric edge whose reference is its cap face takes (D, Other), and any
// other takes (Other, D). It reports false when an edge is not identified exactly once.
func convexBevelsOf(src convexSource, edges []*topo.Edge, d float64, asym *Asymmetric) ([]facetedrecord.ConvexChamferBevel, bool) {
	startRole := provenance.Ref{Producer: src.body.Origin.Producer, Role: provenance.RoleCapStart}
	endRole := provenance.Ref{Producer: src.body.Origin.Producer, Role: provenance.RoleCapEnd}
	out := make([]facetedrecord.ConvexChamferBevel, 0, len(edges))
	for _, e := range edges {
		if _, line := e.Curve.(surfacegeom.Line3); !line || len(e.Faces) != 2 || e.Start == nil || e.End == nil {
			return nil, false
		}
		var capFace, wall *topo.Face
		end := false
		for i, f := range e.Faces {
			isStart, isEnd := slices.Contains(f.Origins, startRole), slices.Contains(f.Origins, endRole)
			if isStart == isEnd {
				continue
			}
			if capFace != nil {
				return nil, false
			}
			capFace, wall, end = f, e.Faces[1-i], isEnd
		}
		if capFace == nil {
			return nil, false
		}
		plane, ok := wall.Surface.(surfacegeom.Plane)
		if !ok {
			return nil, false
		}
		level := 0
		if end {
			level = 1
		}
		seg := -1
		for j, s := range src.segs[level] {
			if math.Abs(plane.Frame.N().Dot(s.wall)) < convexWallParallel*plane.Frame.N().Len()*s.wall.Len() ||
				!convexOnSegment(s, e.Start.Position) || !convexOnSegment(s, e.End.Position) {
				continue
			}
			if seg >= 0 {
				return nil, false
			}
			seg = j
		}
		if seg < 0 || slices.ContainsFunc(out, func(b facetedrecord.ConvexChamferBevel) bool {
			return b.End == end && b.Seg == seg
		}) {
			return nil, false
		}
		dc, ds := d, d
		if asym != nil {
			ref := asym.Refs[e]
			if ref == nil {
				return nil, false
			}
			dc, ds = asym.Other, asym.D
			if ref == capFace {
				dc, ds = asym.D, asym.Other
			}
		}
		out = append(out, facetedrecord.ConvexChamferBevel{End: end, Seg: seg, Dc: dc, Ds: ds})
	}
	return out, len(out) > 0
}

// convexOnSegment reports whether p lies within convexEdgeTol of the line through the segment and its length.
func convexOnSegment(s convexSeg, p r3.Vec) bool {
	along := s.b.Sub(s.a)
	length := along.Len()
	if !(length > 0) {
		return false
	}
	dir := along.Scale(1 / length)
	rel := p.Sub(s.a)
	t := rel.Dot(dir)
	return t >= -convexEdgeTol && t <= length+convexEdgeTol && rel.Sub(dir.Scale(t)).Len() <= convexEdgeTol
}

// ConvexCapChamfer chamfers cap edges of a straight prism whose section is one strictly convex loop of
// lines, or remaining cap edges of a body this route or PartialLoopChamfer built from one, as the prism
// less one wedge tool per bevel (agent-docs/modify-design.md Part R §8.3.3). It reports false, with no
// error, for a receiver or selection it does not recognise.
func ConvexCapChamfer(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, edges []*topo.Edge,
	d, dDelta float64, asym *Asymmetric) (Result, bool, error) {
	if hooks.MeshSolid == nil || hooks.Boolean == nil || !body.Solid || !(d > 0) || dDelta != 0 || len(edges) == 0 ||
		(asym != nil && (asym.DDelta != 0 || asym.OtherDelta != 0)) {
		return Result{}, false, nil
	}
	src, ok := convexSourceOf(body, false, asym)
	if !ok {
		return Result{}, false, nil
	}
	fresh, ok := convexBevelsOf(src, edges, d, asym)
	if !ok {
		return Result{}, false, nil
	}
	// A whole loop of the prism itself stays with capblend (N6).
	if src.body == body && (countCap(fresh, false) == len(src.verts) || countCap(fresh, true) == len(src.verts)) {
		return Result{}, false, nil
	}

	merged, err := convexMerge(src, fresh)
	if err != nil {
		return Result{}, true, err
	}
	var (
		used     int
		warnings opdiagnostic.CompositeSummaries
	)
	next := func() topo.Env {
		step := topo.Env{Doc: env.Doc, Ref: env.Ref + provenance.Producer(used), Alloc: env.Alloc}
		used++
		return step
	}
	out := src.body
	for _, b := range merged {
		level := 0
		if b.End {
			level = 1
		}
		s := src.segs[level][b.Seg]
		frame, err := r3.NewFrame(s.mid, s.wall, s.capN)
		if err != nil {
			return Result{}, true, fmt.Errorf("%w: the convex cap chamfer's frame for section edge %d: %v",
				decaderr.ErrUnsupported, b.Seg, err)
		}
		span := src.diag + float64(5*max(b.Dc, b.Ds))
		verts, tris := capedge.BevelToolMesh(frame, b.Dc, b.Ds, span)
		tool, err := hooks.MeshSolid(ctx, next(), verts, tris, 0, MeshRims{})
		if err != nil {
			return Result{}, true, fmt.Errorf("%w: the convex cap chamfer's tool for section edge %d: %v",
				decaderr.ErrUnsupported, b.Seg, err)
		}
		if out, err = hooks.Boolean(allowCoarse(ctx, out), meshbool.OpCut, next(), out, tool); err != nil {
			return Result{}, true, err
		}
		warnings.Add(out.OperationWarnings, 0)
	}
	if out.Volume.Value.Base() >= body.Volume.Value.Base() {
		return Result{}, true, fmt.Errorf("%w: the convex cap chamfer removed no material", decaderr.ErrUnsupported)
	}
	out.OperationWarnings = warnings.Records()
	attachConvexRecord(out, src.body, merged)
	return Result{Body: out, Span: used}, true, ctx.Err()
}

// attachConvexRecord binds the record of a convex cap chamfer to out's held mesh. out is fresh and uncommitted. A
// result that is not faceted carries none.
func attachConvexRecord(out, source *topo.Body, bevels []facetedrecord.ConvexChamferBevel) {
	fp, ok := out.Payload.(facetedrecord.Payload)
	if !ok {
		return
	}
	fp.ConvexChamfer = &facetedrecord.ConvexChamferRecord{
		Source: source,
		Bevels: slices.Clone(bevels),
		Mesh:   occupancy.Bind(fp.Verts, fp.Tris),
	}
	out.Payload = fp
}

// attachPartialConvexRecord gives the result of a symmetric partial chamfer of a prism the convex cap chamfer's
// record, when the prism's section is one strictly convex loop of lines and every selected edge is one of its cap
// edges, with dc = ds = d. A bevel set that the route's own gates would refuse rebuilds nowhere, so it gets no record.
func attachPartialConvexRecord(out, body *topo.Body, edges []*topo.Edge, d float64) {
	src, ok := convexSourceOf(body, true, nil)
	if !ok {
		return
	}
	bevels, ok := convexBevelsOf(src, edges, d, nil)
	if !ok || len(bevels) != len(edges) {
		return
	}
	merged, err := convexMerge(src, bevels)
	if err != nil {
		return
	}
	attachConvexRecord(out, src.body, merged)
}

func countCap(bevels []facetedrecord.ConvexChamferBevel, end bool) int {
	n := 0
	for _, b := range bevels {
		if b.End == end {
			n++
		}
	}
	return n
}

// convexMerge joins the record's bevels with the new ones, sorted by cap (start first) and segment, and runs
// Table CX's gates over the result (CX1, CX7, CX2, CX3, then CX4 to CX6 per cap).
func convexMerge(src convexSource, fresh []facetedrecord.ConvexChamferBevel) ([]facetedrecord.ConvexChamferBevel, error) {
	for _, b := range fresh {
		if slices.ContainsFunc(src.prior, func(o facetedrecord.ConvexChamferBevel) bool {
			return o.End == b.End && o.Seg == b.Seg
		}) {
			return nil, fmt.Errorf("%w: section edge %d of the %s cap is already chamfered (modify-reach §8.3.3)",
				decaderr.ErrUnsupported, b.Seg, capName(b.End))
		}
	}
	merged := append(slices.Clone(src.prior), fresh...)
	if len(merged) > convexBevelLimit {
		return nil, fmt.Errorf("%w: a convex cap chamfer takes at most %d bevels; this one holds %d (modify-reach §8.3.3)",
			decaderr.ErrUnsupported, convexBevelLimit, len(merged))
	}
	floor := convexScaleFloor * src.diag
	for _, b := range merged {
		for _, v := range [2]float64{b.Dc, b.Ds} {
			if !(v > floor) {
				return nil, fmt.Errorf("%w: a chamfer setback of %.6g mm is under 1e-9 of the %.6g mm section (modify-reach SX13)",
					decaderr.ErrUnsupported, v, src.diag)
			}
		}
	}
	slices.SortFunc(merged, func(a, b facetedrecord.ConvexChamferBevel) int {
		if a.End != b.End {
			if !a.End {
				return -1
			}
			return 1
		}
		return a.Seg - b.Seg
	})
	var reach [2]float64
	for _, b := range merged {
		c := 0
		if b.End {
			c = 1
		}
		reach[c] = max(reach[c], b.Ds)
	}
	if sweep := math.Abs(src.pp.Z1 - src.pp.Z0); reach[0]+reach[1] >= sweep {
		return nil, fmt.Errorf("%w: the chamfer bands reach %.6g mm along the %.6g mm sweep (modify-reach SX7)",
			decaderr.ErrUnsupported, reach[0]+reach[1], sweep)
	}
	for c := range 2 {
		dc, ds := make([]float64, len(src.verts)), make([]float64, len(src.verts))
		has := false
		for _, b := range merged {
			if b.End == (c == 1) {
				dc[b.Seg], ds[b.Seg], has = b.Dc, b.Ds, true
			}
		}
		if !has {
			continue
		}
		if err := capedge.CheckBevels(src.verts, dc, ds); err != nil {
			return nil, err
		}
	}
	return merged, nil
}

func capName(end bool) string {
	if end {
		return "end"
	}
	return "start"
}
