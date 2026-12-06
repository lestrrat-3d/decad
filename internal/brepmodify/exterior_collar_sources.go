package brepmodify

import (
	"context"
	"fmt"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

type exteriorOperand struct {
	node  *topo.Body
	prism prismrecord.Payload
	faces []*topo.Face
	walls map[*topo.Face]int
	caps  [2]*topo.Face
	side  int
}

type exteriorSources struct {
	base, arm exteriorOperand
	baseWalls [2]*topo.Face
	armWalls  [4]*topo.Face
	armLoop   sectionrecord.LoopRecord
}

func readExteriorSources(ctx context.Context, body *topo.Body, edges []*topo.Edge,
	record *facetedrecord.PrismUnionFilletRecord,
) (exteriorSources, bool, error) {
	// The upper cap cuts both straight arm spans, and the selected walk
	// connects them across the near semicircle.
	if len(edges) < 3 || len(edges) > 128 {
		return exteriorSources{}, false, nil
	}
	a, aOK := record.First.Payload.(prismrecord.Payload)
	b, bOK := record.Second.Payload.(prismrecord.Payload)
	if !aOK || !bOK {
		return exteriorSources{}, false, nil
	}
	operands := [2]*topo.Body{record.First, record.Second}
	baseSide := 0
	if a.Frame.V() == (r3.Vec{Z: 1}) {
		a, b, baseSide = b, a, 1
	}
	if a.Frame.V() != (r3.Vec{Y: 1}) || b.Frame.V() != (r3.Vec{Z: 1}) ||
		len(b.Profile.Outer.Segments) != 4 {
		return exteriorSources{}, false, nil
	}
	if !completeExteriorSelection(body, edges, operands, baseSide) ||
		!exactExteriorPrism(a) || !exactExteriorPrism(b) {
		return exteriorSources{}, false, nil
	}
	base, baseOK := readExteriorOperand(operands[baseSide], a, baseSide)
	arm, armOK := readExteriorOperand(operands[1-baseSide], b, 1-baseSide)
	if !baseOK || !armOK {
		return exteriorSources{}, false, nil
	}
	s := exteriorSources{base: base, arm: arm}
	if !s.readArmWalks() || !s.readExteriorSelection(body, edges) {
		return exteriorSources{}, false, nil
	}
	budget := proofbound.NewStrictReplayBudget()
	for _, op := range [2]exteriorOperand{base, arm} {
		p := op.prism
		ok, err := op.node.ReplayPrismBuildPayload(ctx, p.Frame, p.Xform, p.Z0, p.Z1, p.Z0Delta, p.Z1Delta,
			p.SectionDelta, p.Z0Denoted, p.Z1Denoted, []sectionrecord.AnalyticProfileView{p.Profile.AnalyticSealView()}, budget)
		if !ok || err != nil {
			return exteriorSources{}, true, exteriorSourceError(err)
		}
		for _, f := range op.faces {
			ok, err = op.node.ReplayPrismBuiltFace(ctx, f, budget)
			if !ok || err != nil {
				return exteriorSources{}, true, exteriorSourceError(err)
			}
		}
	}
	return s, true, nil
}

// completeExteriorSelection checks the retained tags and source identities
// before replay or allocation. Each seam edge is inspected from the base side.
func completeExteriorSelection(body *topo.Body, selected []*topo.Edge, operands [2]*topo.Body, base int) bool {
	isSide := func(f *topo.Face, operand int) bool {
		r := f.Source
		return r != nil && !r.Blend && r.Operand == operand && r.Producer == operands[operand].Origin.Producer &&
			slices.ContainsFunc(f.Origins, func(ref provenance.Ref) bool { return strings.HasPrefix(ref.Role, "side(0,") })
	}
	isBase := func(f *topo.Face) bool {
		_, cylinder := f.Surface.(surfacegeom.Cylinder)
		return cylinder && isSide(f, base)
	}
	for _, edge := range selected {
		if len(edge.Faces) != 2 {
			return false
		}
		a, b := edge.Faces[0], edge.Faces[1]
		if (!isBase(a) || !isSide(b, 1-base)) && (!isBase(b) || !isSide(a, 1-base)) {
			return false
		}
	}
	for _, lump := range body.Lumps {
		for _, shell := range lump.Shells {
			for _, f := range shell.Faces {
				if !isBase(f) {
					continue
				}
				for _, loop := range f.Loops {
					for _, use := range loop.CoEdges {
						for _, neighbor := range use.Edge.Faces {
							if isSide(neighbor, 1-base) && !slices.Contains(selected, use.Edge) {
								return false
							}
						}
					}
				}
			}
		}
	}
	return true
}

func exactExteriorPrism(p prismrecord.Payload) bool {
	if p.Xform != r3.Identity() || p.Frame.U() != (r3.Vec{X: 1}) ||
		p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 ||
		len(p.Profile.Holes) != 0 || !(p.Z0 < p.Z1) {
		return false
	}
	z0, z1 := p.DenotedZ0(), p.DenotedZ1()
	if z0 == nil || z1 == nil || z0.Cmp(proofarith.FloatRat(p.Z0)) != 0 || z1.Cmp(proofarith.FloatRat(p.Z1)) != 0 {
		return false
	}
	return true
}

func readExteriorOperand(body *topo.Body, p prismrecord.Payload, side int) (exteriorOperand, bool) {
	faces := topobuild.Faces(body)
	roles := topobuild.FacesByRole(body)
	out := exteriorOperand{node: body, prism: p, faces: faces, side: side,
		walls: make(map[*topo.Face]int), caps: [2]*topo.Face{roles[provenance.RoleCapStart], roles[provenance.RoleCapEnd]}}
	if len(faces) != len(p.Profile.Outer.Segments)+2 || out.caps[0] == nil || out.caps[1] == nil {
		return exteriorOperand{}, false
	}
	for i := range p.Profile.Outer.Segments {
		f := roles[fmt.Sprintf("side(0,%d)", i)]
		if f == nil {
			return exteriorOperand{}, false
		}
		out.walls[f] = i
	}
	return out, true
}

func (op exteriorOperand) source(f *topo.Face) *topo.Face {
	r := f.Source
	if r == nil || r.Blend || r.Producer != op.node.Origin.Producer ||
		r.Operand != op.side || r.Ordinal < 0 || r.Ordinal >= len(op.faces) {
		return nil
	}
	return op.faces[r.Ordinal]
}

func (s *exteriorSources) readArmWalks() bool {
	var near int
	var nearZ float64
	circles := 0
	for i, w := range s.arm.prism.Profile.Outer.Segments {
		if a, ok := w.(sectionrecord.ArcSeg); ok {
			if circles == 0 || a.Center.V < nearZ {
				near, nearZ = i, a.Center.V
			}
			circles++
		}
	}
	if circles != 2 {
		return false
	}
	for f, i := range s.arm.walls {
		s.armWalls[(i-near+3+4)%4] = f
	}
	for i, f := range s.armWalls {
		segment := s.arm.prism.Profile.Outer.Segments[s.arm.walls[f]]
		switch segment.(type) {
		case sectionrecord.LineSeg:
			if i%2 != 0 {
				return false
			}
		case sectionrecord.ArcSeg:
			if i%2 == 0 {
				return false
			}
		default:
			return false
		}
		s.armLoop.Segments = append(s.armLoop.Segments, segment)
	}
	return true
}

func (s *exteriorSources) readExteriorSelection(body *topo.Body, edges []*topo.Edge) bool {
	selected := make(map[*topo.Edge]struct{}, len(edges))
	baseFaces := make(map[*topo.Face]struct{})
	adj := make(map[*topo.Vertex][]*topo.Edge)
	for _, e := range edges {
		base := s.exteriorBaseWall(e)
		if base == nil || e.Start == e.End || e.Convex {
			return false
		}
		baseFaces[base] = struct{}{}
		selected[e] = struct{}{}
		adj[e.Start], adj[e.End] = append(adj[e.Start], e), append(adj[e.End], e)
	}
	if len(selected) != len(edges) || len(baseFaces) != 2 {
		return false
	}
	for _, e := range topobuild.Edges(body) {
		if s.exteriorBaseWall(e) == nil {
			continue
		}
		if _, ok := selected[e]; !ok {
			return false
		}
	}
	ends := make(map[*topo.Vertex]struct{}, 2)
	var start *topo.Vertex
	for v, members := range adj {
		switch len(members) {
		case 1:
			ends[v] = struct{}{}
			start = v
		case 2:
		default:
			return false
		}
	}
	if len(ends) != 2 || !s.exteriorSelectionEnds(body, ends) {
		return false
	}
	var previous *topo.Edge
	for range edges {
		var next *topo.Edge
		for _, e := range adj[start] {
			if e != previous {
				next = e
			}
		}
		if next == nil {
			return false
		}
		previous = next
		if next.Start == start {
			start = next.End
		} else {
			start = next.Start
		}
	}
	for f := range baseFaces {
		arc, ok := s.base.prism.Profile.Outer.Segments[s.base.walls[f]].(sectionrecord.ArcSeg)
		if !ok {
			return false
		}
		i := 0
		if arc.End.V > arc.Start.V {
			i = 1
		}
		s.baseWalls[i] = f
	}
	return s.baseWalls[0] != nil && s.baseWalls[1] != nil
}

func (s exteriorSources) exteriorBaseWall(e *topo.Edge) *topo.Face {
	if len(e.Faces) != 2 {
		return nil
	}
	for i, f := range e.Faces {
		base, arm := s.base.source(f), s.arm.source(e.Faces[1-i])
		j, baseOK := s.base.walls[base]
		_, armOK := s.arm.walls[arm]
		if !baseOK || !armOK {
			continue
		}
		if _, ok := s.base.prism.Profile.Outer.Segments[j].(sectionrecord.ArcSeg); ok {
			return base
		}
	}
	return nil
}

func (s exteriorSources) exteriorSelectionEnds(body *topo.Body, ends map[*topo.Vertex]struct{}) bool {
	for _, e := range topobuild.Edges(body) {
		for _, f := range e.Faces {
			plane, ok := f.Surface.(surfacegeom.Plane)
			if ok && plane.Frame.N() == (r3.Vec{Z: 1}) && s.base.source(f) == s.base.caps[1] {
				delete(ends, e.Start)
				delete(ends, e.End)
			}
		}
	}
	return len(ends) == 0
}

func exteriorSourceError(err error) error {
	if err != nil {
		return err
	}
	return fmt.Errorf("%w: exterior collar has no sealed prism sources", decaderr.ErrUnsupported)
}
