package stepbrep

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
)

// Entity names the topology walk and Classify compare against.
const (
	entityCircle       = "CIRCLE"
	entityLine         = "LINE"
	entityDirection    = "DIRECTION"
	entityClosedShell  = "CLOSED_SHELL"
	entityEdgeLoop     = "EDGE_LOOP"
	entityFaceBound    = "FACE_BOUND"
	entityVertexPoint  = "VERTEX_POINT"
	entityPolyLoop     = "POLY_LOOP"
	entityVertexLoop   = "VERTEX_LOOP"
	entityOrientedEdge = "ORIENTED_EDGE"

	entityCylindricalSurface = "CYLINDRICAL_SURFACE"
	entityConicalSurface     = "CONICAL_SURFACE"
	entitySphericalSurface   = "SPHERICAL_SURFACE"
	entityToroidalSurface    = "TOROIDAL_SURFACE"

	entityAxis2Placement3D = "AXIS2_PLACEMENT_3D"
)

// SurfaceKind is the surface a received face lies on.
type SurfaceKind int

const (
	SurfacePlane SurfaceKind = iota
	SurfaceCylinder
	SurfaceCone
	SurfaceSphere
	SurfaceTorus
)

// surfaceKinds maps the STEP surface entities the reader reads to their kinds.
var surfaceKinds = map[string]SurfaceKind{
	"PLANE":                  SurfacePlane,
	entityCylindricalSurface: SurfaceCylinder,
	entityConicalSurface:     SurfaceCone,
	entitySphericalSurface:   SurfaceSphere,
	entityToroidalSurface:    SurfaceTorus,
}

// FaceRecord is one received face.
type FaceRecord struct {
	Entity  int         // ADVANCED_FACE / FACE_SURFACE entity id
	Kind    SurfaceKind // the surface the face lies on
	Flipped bool        // shell orientation applied by the reader
	Group   int         // label group; -1 when labels are not honoured
}

// EdgeRecord is one received edge.
type EdgeRecord struct {
	Entity int   // EDGE_CURVE entity id
	Circle bool  // false for LINE and HYPERBOLA
	Faces  []int // positions in Topology.Faces of the faces whose loops use it, walk order, each once
	Seam   bool  // both oriented uses are in one face
}

// Topology is the faces and edges of a model in the reader's walk order
// (agent-docs/format-io-design.md "Received faces and edges").
type Topology struct {
	Faces   []FaceRecord // walk order: items by entity id, shells, faces in list order (as Read)
	Edges   []EdgeRecord // first-use order in that walk
	Labeled bool         // face labels were honoured
	// scale and exactScale are the file's length unit in millimetres, as a float and exactly, and positions maps
	// each EDGE_CURVE entity id to its position in Edges, all read once by ReadTopology so that Classify, FaceArea
	// and EdgeLength do work in proportion to one face or edge.
	scale      float64
	exactScale *big.Rat
	positions  map[int]int
}

// geometry returns the topology's length scale and edge positions, reading them from the model when t was not
// built by ReadTopology.
func (t Topology) geometry(m *stepread.Model) (float64, map[int]int, error) {
	if t.positions != nil {
		return t.scale, t.positions, nil
	}
	scale, err := LengthScale(m)
	if err != nil {
		return 0, nil, err
	}
	positions := make(map[int]int, len(t.Edges))
	for i, e := range t.Edges {
		positions[e.Entity] = i
	}
	return scale, positions, nil
}

// exactLengthScale is the topology's exact length scale, read from the model when t was not built by ReadTopology.
func (t Topology) exactLengthScale(m *stepread.Model) (*big.Rat, error) {
	if t.exactScale != nil {
		return t.exactScale, nil
	}
	return lengthScaleRat(m)
}

// ReadTopology walks the model's faces and edges in the order ReadWithLimits reads them. maxFaces bounds len(Faces);
// callers pass the triangle ceiling. An assembly is decaderr.ErrUnsupported, as is a face on a surface the reader
// does not read or an edge on a curve other than a LINE or a CIRCLE. An unresolved reference, an entity of the wrong
// type and a model with no solid or surface model are ErrMalformed, and more than maxFaces faces is ErrTooLarge. The
// loop shapes of a face are Classify's to decide. The faces of a labelled decad faceted solid carry their label groups
// (applyLabels); every other face's Group is -1.
func ReadTopology(ctx context.Context, m *stepread.Model, maxFaces int) (Topology, error) {
	if ctx == nil || m == nil || maxFaces <= 0 {
		return Topology{}, fmt.Errorf("%w: invalid model or face limit", decaderr.ErrDegenerate)
	}
	if name := AssemblyEntity(m); name != "" {
		return Topology{}, fmt.Errorf("%w: the file places its shapes as an assembly (%s)", decaderr.ErrUnsupported, name)
	}
	var items []int
	for _, id := range sortedIDs(m) {
		if isItem(m.Entities[id].Name) {
			items = append(items, id)
		}
	}
	return ReadItemTopology(ctx, m, items, maxFaces, facetedSolid(m))
}

// ReadItemTopology walks only the ordered items and applies labels when the
// owning product is a decad faceted solid.
func ReadItemTopology(ctx context.Context, m *stepread.Model, items []int, maxFaces int, faceted bool) (Topology, error) {
	if ctx == nil || m == nil || maxFaces <= 0 {
		return Topology{}, fmt.Errorf("%w: invalid model or face limit", decaderr.ErrDegenerate)
	}
	scale, err := ReadModelScale(m)
	if err != nil {
		return Topology{}, err
	}
	return ReadItemTopologyScaled(ctx, m, scale, items, maxFaces, faceted)
}

// ReadItemTopologyScaled is ReadItemTopology with scale already read from m by ReadModelScale. The zero ModelScale
// is decaderr.ErrDegenerate.
func ReadItemTopologyScaled(ctx context.Context, m *stepread.Model, scale ModelScale, items []int, maxFaces int, faceted bool) (Topology, error) {
	if ctx == nil || m == nil || maxFaces <= 0 {
		return Topology{}, fmt.Errorf("%w: invalid model or face limit", decaderr.ErrDegenerate)
	}
	if scale.exact == nil {
		return Topology{}, fmt.Errorf("%w: no model scale was read", decaderr.ErrDegenerate)
	}
	w := &topologyWalk{m: m, maxFaces: maxFaces, facetWork: maxFaces, edges: map[int]int{}, scale: scale.mm}
	for _, id := range items {
		if !isItem(m.Entities[id].Name) {
			return Topology{}, fmt.Errorf("%w: #%d is not a solid or surface model", ErrMalformed, id)
		}
		w.items++
		if err := w.item(ctx, id); err != nil {
			return Topology{}, err
		}
	}
	if w.items == 0 {
		return Topology{}, fmt.Errorf("%w: the model holds no solid or surface model", ErrMalformed)
	}
	for i := range w.t.Faces {
		w.t.Faces[i].Group = -1
	}
	applyItemLabels(m, &w.t, faceted)
	w.t.scale, w.t.exactScale, w.t.positions = scale.mm, scale.exact, w.edges
	return w.t, nil
}

// topologyWalk is ReadTopology's state: the topology so far and each EDGE_CURVE's position in it.
type topologyWalk struct {
	m         *stepread.Model
	maxFaces  int
	facetWork int
	items     int
	t         Topology
	edges     map[int]int
	scale     float64
}

func (w *topologyWalk) entity(v stepread.Value, name string) (stepread.Entity, error) {
	ref, ok := v.(stepread.Ref)
	if !ok {
		return stepread.Entity{}, fmt.Errorf("%w: a %s is not a reference", ErrMalformed, name)
	}
	e, ok := w.m.Entities[int(ref)]
	if !ok {
		return stepread.Entity{}, fmt.Errorf("%w: %s #%d is not defined", ErrMalformed, name, ref)
	}
	return e, nil
}

// item walks the shells of one solid or surface model, as reader.item does.
func (w *topologyWalk) item(ctx context.Context, id int) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	e := w.m.Entities[id]
	switch e.Name {
	case "SHELL_BASED_SURFACE_MODEL":
		if len(e.Params) < 2 {
			return fmt.Errorf("%w: #%d has no shells", ErrMalformed, id)
		}
		shells, ok := e.Params[1].(stepread.List)
		if !ok || len(shells) == 0 {
			return fmt.Errorf("%w: #%d has no shells", ErrMalformed, id)
		}
		for _, shell := range shells {
			if err := w.shell(ctx, shell, false); err != nil {
				return err
			}
		}
		return nil
	case entityFacetedBrep:
		return walkFacetedShell(w.m, e, &w.facetWork, w.face)
	case "MANIFOLD_SOLID_BREP":
		if len(e.Params) < 2 {
			return fmt.Errorf("%w: #%d has no shell", ErrMalformed, id)
		}
		return w.shell(ctx, e.Params[1], false)
	default: // BREP_WITH_VOIDS
		if len(e.Params) < 3 {
			return fmt.Errorf("%w: #%d has no shells", ErrMalformed, id)
		}
		if err := w.shell(ctx, e.Params[1], false); err != nil {
			return err
		}
		voids, _ := e.Params[2].(stepread.List)
		for _, v := range voids {
			if err := w.shell(ctx, v, false); err != nil {
				return err
			}
		}
		return nil
	}
}

// shell walks the faces of a closed or open shell, or of the closed shell an oriented one names, as reader.shell
// does.
func (w *topologyWalk) shell(ctx context.Context, v stepread.Value, flipped bool) error {
	e, err := w.entity(v, "shell")
	if err != nil {
		return err
	}
	switch e.Name {
	case "ORIENTED_CLOSED_SHELL":
		if len(e.Params) < 4 {
			return fmt.Errorf("%w: #%d is not an oriented closed shell", ErrMalformed, e.ID)
		}
		if ref, ok := e.Params[2].(stepread.Ref); ok && w.m.Entities[int(ref)].Name == "ORIENTED_CLOSED_SHELL" {
			return fmt.Errorf("%w: oriented closed shell #%d orients another oriented closed shell", ErrMalformed, e.ID)
		}
		orientation, _ := e.Params[3].(stepread.Enum)
		return w.shell(ctx, e.Params[2], flipped != (orientation == "F"))
	case entityClosedShell, "OPEN_SHELL":
		if len(e.Params) < 2 {
			return fmt.Errorf("%w: #%d has no faces", ErrMalformed, e.ID)
		}
		faces, _ := e.Params[1].(stepread.List)
		for _, f := range faces {
			if err := w.face(f, flipped); err != nil {
				return err
			}
		}
		if e.Name == entityClosedShell {
			r := &reader{m: w.m, scale: w.scale}
			return r.checkSphereRimWalks(ctx, faces)
		}
		return nil
	default:
		return fmt.Errorf("%w: #%d is a %s, not a shell", ErrMalformed, e.ID, e.Name)
	}
}

// face records one face and the edges its loops use.
func (w *topologyWalk) face(v stepread.Value, flipped bool) error {
	f, err := w.entity(v, "face")
	if err != nil {
		return err
	}
	if (f.Name != "ADVANCED_FACE" && f.Name != "FACE_SURFACE") || len(f.Params) < 4 {
		return fmt.Errorf("%w: #%d is not an ADVANCED_FACE", ErrMalformed, f.ID)
	}
	surface, err := w.entity(f.Params[2], "surface")
	if err != nil {
		return err
	}
	kind, ok := surfaceKinds[surface.Name]
	if !ok {
		return fmt.Errorf("%w: a face lies on a %s, which is not a surface the reader reads", decaderr.ErrUnsupported, nameOf(surface))
	}
	if len(surface.Params) < 2 {
		return fmt.Errorf("%w: #%d has no placement", ErrMalformed, surface.ID)
	}
	if err := w.placement(surface.Params[1]); err != nil {
		return err
	}
	if len(w.t.Faces) >= w.maxFaces {
		return fmt.Errorf("%w: more than %d faces", ErrTooLarge, w.maxFaces)
	}
	position := len(w.t.Faces)
	w.t.Faces = append(w.t.Faces, FaceRecord{Entity: f.ID, Kind: kind, Flipped: flipped})
	bounds, _ := f.Params[1].(stepread.List)
	if len(bounds) == 0 {
		return fmt.Errorf("%w: face #%d has no bound", ErrMalformed, f.ID)
	}
	uses := map[int]int{}
	var order []int
	for _, bv := range bounds {
		bound, err := w.entity(bv, "bound")
		if err != nil {
			return err
		}
		if (bound.Name != faceOuterBound && bound.Name != entityFaceBound) || len(bound.Params) < 3 {
			return fmt.Errorf("%w: #%d is not a face bound", ErrMalformed, bound.ID)
		}
		loop, err := w.entity(bound.Params[1], "loop")
		if err != nil {
			return err
		}
		switch loop.Name {
		case entityPolyLoop:
			if len(loop.Params) < 2 {
				return fmt.Errorf("%w: %s #%d lists nothing", ErrMalformed, loop.Name, loop.ID)
			}
			points, _ := loop.Params[1].(stepread.List)
			for _, p := range points {
				if err := w.point(p); err != nil {
					return err
				}
			}
			continue
		case entityVertexLoop:
			if len(loop.Params) < 2 {
				return fmt.Errorf("%w: #%d has no vertex", ErrMalformed, loop.ID)
			}
			if err := w.vertex(loop.Params[1]); err != nil {
				return err
			}
			continue
		case entityEdgeLoop:
		default:
			return fmt.Errorf("%w: #%d is a %s, not a loop", ErrMalformed, loop.ID, loop.Name)
		}
		if len(loop.Params) < 2 {
			return fmt.Errorf("%w: %s #%d lists nothing", ErrMalformed, loop.Name, loop.ID)
		}
		refs, _ := loop.Params[1].(stepread.List)
		for _, ev := range refs {
			edge, err := w.orientedEdge(ev)
			if err != nil {
				return err
			}
			if uses[edge] == 0 {
				order = append(order, edge)
			}
			uses[edge]++
		}
	}
	for _, edge := range order {
		record := &w.t.Edges[edge]
		record.Faces = append(record.Faces, position)
		if uses[edge] > 1 {
			record.Seam = true
		}
	}
	return nil
}

// orientedEdge checks an ORIENTED_EDGE and its EDGE_CURVE, records the edge on first use and returns its position in
// Topology.Edges.
func (w *topologyWalk) orientedEdge(v stepread.Value) (int, error) {
	oe, err := w.entity(v, "oriented edge")
	if err != nil {
		return 0, err
	}
	if oe.Name != entityOrientedEdge || len(oe.Params) < 5 {
		return 0, fmt.Errorf("%w: #%d is not an ORIENTED_EDGE", ErrMalformed, oe.ID)
	}
	edge, err := w.entity(oe.Params[3], "edge")
	if err != nil {
		return 0, err
	}
	if position, ok := w.edges[edge.ID]; ok {
		return position, nil
	}
	if edge.Name != "EDGE_CURVE" || len(edge.Params) < 5 {
		return 0, fmt.Errorf("%w: #%d is not an EDGE_CURVE", ErrMalformed, edge.ID)
	}
	for _, vv := range edge.Params[1:3] {
		if err := w.vertex(vv); err != nil {
			return 0, err
		}
	}
	curve, err := edgeCurve(w.m, edge.Params[3])
	if err != nil {
		return 0, err
	}
	if curve.Name != entityLine && curve.Name != entityCircle && curve.Name != entityHyperbola {
		return 0, fmt.Errorf("%w: an edge is a %s, and only lines, circles and hyperbolas are read", decaderr.ErrUnsupported, nameOf(curve))
	}
	if len(curve.Params) < 3 {
		return 0, fmt.Errorf("%w: #%d is not a %s", ErrMalformed, curve.ID, curve.Name)
	}
	if curve.Name != entityLine {
		if err := w.placement(curve.Params[1]); err != nil {
			return 0, err
		}
	} else if err := w.point(curve.Params[1]); err != nil {
		return 0, err
	}
	position := len(w.t.Edges)
	w.t.Edges = append(w.t.Edges, EdgeRecord{Entity: edge.ID, Circle: curve.Name == entityCircle})
	w.edges[edge.ID] = position
	return position, nil
}

// FaceEdges returns the edges t.Faces[face]'s loops use, as positions in t.Edges: bounds in list order, each bound's
// edges in walk order (reversed for a FACE_BOUND whose orientation is .F.), each edge once.
func FaceEdges(m *stepread.Model, t Topology, face int) ([]int, error) {
	if m == nil || face < 0 || face >= len(t.Faces) {
		return nil, fmt.Errorf("%w: no such face", decaderr.ErrDegenerate)
	}
	_, positions, err := t.geometry(m)
	if err != nil {
		return nil, err
	}
	w := &topologyWalk{m: m}
	f := m.Entities[t.Faces[face].Entity]
	bounds, _ := f.Params[1].(stepread.List)
	seen := map[int]struct{}{}
	var out []int
	for _, bv := range bounds {
		bound, err := w.entity(bv, "bound")
		if err != nil {
			return nil, err
		}
		loop, err := w.entity(bound.Params[1], "loop")
		if err != nil {
			return nil, err
		}
		if loop.Name != entityEdgeLoop {
			continue
		}
		refs, _ := loop.Params[1].(stepread.List)
		var edges []int
		for _, ev := range refs {
			oe, err := w.entity(ev, "oriented edge")
			if err != nil {
				return nil, err
			}
			ref, _ := oe.Params[3].(stepread.Ref)
			position, ok := positions[int(ref)]
			if !ok {
				return nil, fmt.Errorf("%w: edge #%d is not in the topology", ErrMalformed, ref)
			}
			edges = append(edges, position)
		}
		if orientation, _ := bound.Params[2].(stepread.Enum); orientation == "F" {
			slices.Reverse(edges)
		}
		for _, e := range edges {
			if _, dup := seen[e]; !dup {
				seen[e] = struct{}{}
				out = append(out, e)
			}
		}
	}
	return out, nil
}

// point checks that v names a CARTESIAN_POINT.
func (w *topologyWalk) point(v stepread.Value) error {
	e, err := w.entity(v, "point")
	if err != nil {
		return err
	}
	if e.Name != "CARTESIAN_POINT" || len(e.Params) < 2 {
		return fmt.Errorf("%w: #%d is not a CARTESIAN_POINT", ErrMalformed, e.ID)
	}
	return nil
}

// vertex checks that v names a VERTEX_POINT of a CARTESIAN_POINT.
func (w *topologyWalk) vertex(v stepread.Value) error {
	e, err := w.entity(v, "vertex")
	if err != nil {
		return err
	}
	if e.Name != entityVertexPoint || len(e.Params) < 2 {
		return fmt.Errorf("%w: #%d is not a VERTEX_POINT", ErrMalformed, e.ID)
	}
	return w.point(e.Params[1])
}

// placement checks that v names an AXIS2_PLACEMENT_3D located at a CARTESIAN_POINT.
func (w *topologyWalk) placement(v stepread.Value) error {
	e, err := w.entity(v, "placement")
	if err != nil {
		return err
	}
	if e.Name != entityAxis2Placement3D || len(e.Params) < 2 {
		return fmt.Errorf("%w: #%d is not an AXIS2_PLACEMENT_3D", ErrMalformed, e.ID)
	}
	return w.point(e.Params[1])
}

// ReadWithTopology is ReadWithLimits plus FaceOf and EdgeVertices for t, which ReadTopology returned for m. Vertices
// and Triangles are identical to ReadWithLimits's, and so are its errors. A walk whose faces do not match t, or an
// edge point the mesh does not hold, is ErrMalformed.
func ReadWithTopology(ctx context.Context, m *stepread.Model, t Topology, limit int, maxBytes int64, chord float64) (Mesh, error) {
	r, err := readModel(ctx, m, limit, maxBytes, chord, true)
	if err != nil {
		return Mesh{}, err
	}
	return topologyMesh(r, t)
}

// ReadItemsWithTopology tessellates the selected items with their topology.
func ReadItemsWithTopology(ctx context.Context, m *stepread.Model, items []int, t Topology, limit int, maxBytes int64, chord float64) (Mesh, error) {
	r, err := readItems(ctx, m, t.scale, items, limit, maxBytes, chord, true)
	if err != nil {
		return Mesh{}, err
	}
	return topologyMesh(r, t)
}

func topologyMesh(r *reader, t Topology) (Mesh, error) {
	if r.faces != len(t.Faces) {
		return Mesh{}, fmt.Errorf("%w: the model walks %d faces, and its topology lists %d", ErrMalformed, r.faces, len(t.Faces))
	}
	chains := make([][]int, len(t.Edges))
	for k, edge := range t.Edges {
		if r.seams[edge.Entity] {
			continue
		}
		s, ok := r.samples[edge.Entity]
		if !ok {
			return Mesh{}, fmt.Errorf("%w: edge #%d was not sampled", ErrMalformed, edge.Entity)
		}
		chain := make([]int, len(s.points))
		for i, p := range s.points {
			index, ok := r.index[[3]float64{p.X + 0, p.Y + 0, p.Z + 0}]
			if !ok {
				return Mesh{}, fmt.Errorf("%w: a point of edge #%d is not a mesh vertex", ErrMalformed, edge.Entity)
			}
			chain[i] = index
		}
		chains[k] = chain
	}
	return Mesh{Vertices: r.vertices, Triangles: r.tris, FaceOf: r.faceOf, EdgeVertices: chains}, nil
}
