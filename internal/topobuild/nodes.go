package topobuild

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// The New helpers allocate a node through alloc and fill it from v, keeping
// the Owner the allocator set: a builder writes a node literal the way root
// writes a handle literal, and the node stays the one its handle holds. Body
// has no such helper: its node holds locks, so a builder sets its fields.

// NewFace allocates a face node holding v.
func NewFace(alloc topo.Alloc, v topo.Face) *topo.Face {
	n := alloc.NewFace()
	v.Owner = n.Owner
	*n = v
	return n
}

// NewLoop allocates a loop node holding v.
func NewLoop(alloc topo.Alloc, v topo.Loop) *topo.Loop {
	n := alloc.NewLoop()
	v.Owner = n.Owner
	*n = v
	return n
}

// NewEdge allocates an edge node holding v.
func NewEdge(alloc topo.Alloc, v topo.Edge) *topo.Edge {
	n := alloc.NewEdge()
	v.Owner = n.Owner
	*n = v
	return n
}

// NewVertex allocates a vertex node holding v.
func NewVertex(alloc topo.Alloc, v topo.Vertex) *topo.Vertex {
	n := alloc.NewVertex()
	v.Owner = n.Owner
	*n = v
	return n
}

// Faces returns the nodes of b's faces across all shells, in the order root
// Body.Faces returns their handles, or nil for a body with none.
func Faces(b *topo.Body) []*topo.Face {
	var out []*topo.Face
	for _, l := range b.Lumps {
		for _, s := range l.Shells {
			out = append(out, s.Faces...)
		}
	}
	return out
}

// OperandBodies returns the distinct bodies faces were read from, in
// first-seen order, skipping a face that holds no body.
func OperandBodies(faces []*topo.Face) []*topo.Body {
	seen := map[*topo.Body]struct{}{}
	var bodies []*topo.Body
	for _, f := range faces {
		if f.Body == nil {
			continue
		}
		if _, ok := seen[f.Body]; ok {
			continue
		}
		seen[f.Body] = struct{}{}
		bodies = append(bodies, f.Body)
	}
	return bodies
}

// Edges returns the nodes of n's edges, each once, in the order root
// Body.Edges returns their handles: first seen walking lumps, shells, faces,
// loops and their uses.
func Edges(n *topo.Body) []*topo.Edge {
	seen := map[*topo.Edge]struct{}{}
	var out []*topo.Edge
	for _, l := range n.Lumps {
		for _, s := range l.Shells {
			for _, f := range s.Faces {
				for _, lp := range f.Loops {
					for _, ce := range lp.CoEdges {
						if _, ok := seen[ce.Edge]; ok {
							continue
						}
						seen[ce.Edge] = struct{}{}
						out = append(out, ce.Edge)
					}
				}
			}
		}
	}
	return out
}

// Vertices returns the nodes of n's vertices, each once, in the order root
// Body.Vertices returns their handles: each edge of Edges in turn, its start
// before its end, skipping a nil endpoint.
func Vertices(n *topo.Body) []*topo.Vertex {
	seen := map[*topo.Vertex]struct{}{}
	var out []*topo.Vertex
	for _, e := range Edges(n) {
		for _, v := range [2]*topo.Vertex{e.Start, e.End} {
			if v == nil {
				continue
			}
			if _, ok := seen[v]; ok {
				continue
			}
			seen[v] = struct{}{}
			out = append(out, v)
		}
	}
	return out
}

// CoEdgeStart returns the node of the vertex where the use n starts, or nil
// for a use with no edge: root CoEdge.Start's answer, as a node.
func CoEdgeStart(n topo.CoEdge) *topo.Vertex {
	if n.Edge == nil {
		return nil
	}
	if n.Forward {
		return n.Edge.Start
	}
	return n.Edge.End
}

// CoEdgeEnd returns the node of the vertex where the use n ends, or nil for a
// use with no edge: root CoEdge.End's answer, as a node.
func CoEdgeEnd(n topo.CoEdge) *topo.Vertex {
	if n.Edge == nil {
		return nil
	}
	if n.Forward {
		return n.Edge.End
	}
	return n.Edge.Start
}

// FaceCount is the number of faces Faces lists. It reads the shells alone.
func FaceCount(b *topo.Body) uint64 {
	n := 0
	for _, l := range b.ReadLumps() {
		for _, s := range l.Shells {
			n += len(s.Faces)
		}
	}
	return uint64(n)
}

// FacesWithin is Faces for a caller with a budget: it reserves the list and charges a step a face before it makes one.
func FacesWithin(budget *proofbound.WorkBudget, b *topo.Body) ([]*topo.Face, error) {
	n := FaceCount(b)
	if err := budget.Reserve(n); err != nil {
		return nil, err
	}
	if err := budget.SpendWork(n); err != nil {
		return nil, err
	}
	return Faces(b), nil
}

// UsesOf is the number of edge uses in the loops of f. It reads the loops alone.
func UsesOf(f *topo.Face) uint64 {
	n := len(f.Loops)
	for _, l := range f.Loops {
		n += len(l.CoEdges)
	}
	return uint64(n)
}

// OriginsWithin charges budget for every origin of faces, once for each index over them that the caller is about to make.
func OriginsWithin(budget *proofbound.WorkBudget, faces []*topo.Face, indexes uint64) error {
	if err := budget.Reserve(indexes * uint64(len(faces))); err != nil {
		return err
	}
	for _, f := range faces {
		if err := budget.SpendWork(indexes * uint64(1+len(f.Origins))); err != nil {
			return err
		}
	}
	return nil
}

// FacesByOrigins finds faces by their whole list of origins. It is keyed by the first origin and compares the rest.
type FacesByOrigins map[provenance.Ref][]*topo.Face

// NewFacesByOrigins indexes faces.
func NewFacesByOrigins(faces []*topo.Face) FacesByOrigins {
	at := make(FacesByOrigins, len(faces))
	for _, f := range faces {
		first := firstOrigin(f.Origins)
		at[first] = append(at[first], f)
	}
	return at
}

// Take removes and returns the one face with these origins in this order. It returns nil where there is none, or more
// than one.
func (at FacesByOrigins) Take(origins []provenance.Ref) *topo.Face { return at.TakeWhere(origins, nil) }

// TakeWhere is Take among the faces keep accepts. A nil keep accepts every face.
func (at FacesByOrigins) TakeWhere(origins []provenance.Ref, keep func(*topo.Face) bool) *topo.Face {
	first, found := firstOrigin(origins), -1
	faces := at[first]
	for i, f := range faces {
		if !SameOrigins(f.Origins, origins) || keep != nil && !keep(f) {
			continue
		}
		if found >= 0 {
			return nil
		}
		found = i
	}
	if found < 0 {
		return nil
	}
	f := faces[found]
	at[first] = append(faces[:found:found], faces[found+1:]...)
	return f
}

// SameOrigins reports whether a and b list the same origins in the same order.
func SameOrigins(a, b []provenance.Ref) bool {
	if len(a) != len(b) {
		return false
	}
	for i, o := range a {
		if o != b[i] {
			return false
		}
	}
	return true
}

func firstOrigin(origins []provenance.Ref) provenance.Ref {
	if len(origins) == 0 {
		return provenance.Ref{}
	}
	return origins[0]
}

// FacesByRole selects the last face carrying each role from b's own step,
// walking the faces in Faces order.
func FacesByRole(b *topo.Body) map[string]*topo.Face {
	faces := Faces(b)
	faceRoles := make([][]string, len(faces))
	for i, f := range faces {
		for _, o := range f.Origins {
			if o.Producer == b.Origin.Producer {
				faceRoles[i] = append(faceRoles[i], o.Role)
			}
		}
	}
	roles := make(map[string]*topo.Face)
	for role, i := range selectorquery.RoleIndex(faceRoles) {
		roles[role] = faces[i]
	}
	return roles
}

// LoopEdges is the edge of every coedge of l, in order.
func LoopEdges(l *topo.Loop) []*topo.Edge {
	out := make([]*topo.Edge, len(l.CoEdges))
	for i, ce := range l.CoEdges {
		out[i] = ce.Edge
	}
	return out
}

// OpenFace allocates old's successor on body with the one loop of each of discs as a further hole. The discs lie in old and
// apart. Each edge that had old or a disc as its face has the new one instead, and the new face walks a disc's rim against
// the wall that shares it. turned says that the caller turns those walls over afterwards.
// The face is a new one, so it carries no token of an untouched face, and the caller names it.
func OpenFace(alloc topo.Alloc, body *topo.Body, old *topo.Face, discs []*topo.Face, turned bool) *topo.Face {
	cover := NewFace(alloc, topo.Face{AxialDelta: old.AxialDelta, HasAxialDelta: old.HasAxialDelta,
		NormalBound: old.NormalBound, Surface: old.Surface, CapRecord: old.CapRecord, Body: body, Loops: slices.Clone(old.Loops)})
	take := func(loop *topo.Loop, from *topo.Face) {
		for _, use := range loop.CoEdges {
			for i, f := range use.Edge.Faces {
				if f == from {
					use.Edge.Faces[i] = cover
				}
			}
		}
	}
	for _, loop := range old.Loops {
		take(loop, old)
	}
	area := proofbound.MeasuredScalar(old.Area, old.AreaBound)
	for _, disc := range discs {
		area = proofbound.BoundedSub(area, proofbound.MeasuredScalar(disc.Area, disc.AreaBound))
		rim := disc.Loops[0].CoEdges
		cover.Loops = append(cover.Loops, NewLoop(alloc, topo.Loop{CoEdges: LoftLoopCoedges(rim, walkedAlike(rim[0], disc) != turned)}))
		take(disc.Loops[0], disc)
	}
	cover.Area, cover.AreaBound = area.Value, area.Bound
	return cover
}

// walkedAlike reports whether a face other than face walks use's edge the same way as use does. The two caps of a prism or
// a partial Revolve both walk their section's order, so one of them runs along with its walls.
func walkedAlike(use topo.CoEdge, face *topo.Face) bool {
	for _, other := range use.Edge.Faces {
		if other == face {
			continue
		}
		for _, loop := range other.Loops {
			for _, ce := range loop.CoEdges {
				if ce.Edge == use.Edge {
					return ce.Forward == use.Forward
				}
			}
		}
	}
	return false
}
