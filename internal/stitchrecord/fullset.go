package stitchrecord

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// facesOf is topobuild.Faces with one step of budget for each face it lists.
func facesOf(budget *proofbound.WorkBudget, body *topo.Body) ([]*topo.Face, error) {
	var out []*topo.Face
	for _, lump := range body.Lumps {
		for _, shell := range lump.Shells {
			for _, f := range shell.Faces {
				if err := budget.Step(); err != nil {
					return nil, err
				}
				out = append(out, f)
			}
		}
	}
	return out, nil
}

// weldsExactly reports whether plan moved no corner to weld it. Each class read is one step of budget.
func weldsExactly(budget *proofbound.WorkBudget, plan *Plan) (bool, error) {
	for _, merged := range plan.Merged {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if merged != 0 {
			return false, nil
		}
	}
	return true, nil
}

// carryProvenance gives built[index[i]] the provenance of pieces[i], with one step of budget for each entry.
func carryProvenance(budget *proofbound.WorkBudget, built []*topo.Face, index []int, pieces []*topo.Face) error {
	for i, piece := range pieces {
		f := built[index[i]]
		var err error
		if f.Origins, err = cloneRefs(budget, piece.Origins); err != nil {
			return err
		}
		if f.Upstream, err = cloneRefs(budget, piece.Upstream); err != nil {
			return err
		}
	}
	return nil
}

// cloneRefs is slices.Clone with one step of budget for each entry.
func cloneRefs(budget *proofbound.WorkBudget, refs []provenance.Ref) ([]provenance.Ref, error) {
	if len(refs) == 0 {
		return slices.Clone(refs), nil
	}
	out := make([]provenance.Ref, 0, len(refs))
	for _, ref := range refs {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		out = append(out, ref)
	}
	return out, nil
}

// FullSet is a Stitch operand set that holds every face of one Loft.
type FullSet struct {
	source  *topo.Body
	payload loftrecord.Payload
	// index[i] is the source face, in topobuild.Faces order, that operand face i is.
	index []int
}

// FindFullSet reports whether faces are every face of one Loft, each once: every operand is Unstitch's own unmoved
// copy of a face of that body (or a Copy of one), and plan welds exactly the edges the body shares between two faces,
// merging no corner. Any piece that moved, or went through another operation, makes the set not full.
func FindFullSet(budget *proofbound.WorkBudget, faces []*topo.Face, plan *Plan) (FullSet, bool, error) {
	return matchFullSet(budget, faces, plan, false)
}

// matchFullSet also checks an inset prism's unchanged class coordinates and
// radii. Only a Loft caller can use the returned FullSet for a rebuild.
func matchFullSet(budget *proofbound.WorkBudget, faces []*topo.Face, plan *Plan, inset bool) (FullSet, bool, error) {
	if len(faces) == 0 {
		return FullSet{}, false, budget.Err()
	}
	if exact, err := weldsExactly(budget, plan); err != nil || !exact {
		return FullSet{}, false, err
	}
	full := FullSet{index: make([]int, len(faces))}
	// unnamed holds the source faces no operand has named yet.
	unnamed := map[*topo.Face]int{}
	classVertex := map[int]*topo.Vertex{}
	vertexClass := map[*topo.Vertex]int{}
	pieceEdges := map[*topo.Edge][]*topo.Edge{}
	var sourceEdges []*topo.Edge
	for i, f := range faces {
		if f.Body == nil {
			return FullSet{}, false, nil
		}
		up, ok := f.Body.Payload.(UnstitchPayload)
		if !ok || up.Xform != r3.Identity() || up.Face == nil || up.Face.Body == nil {
			return FullSet{}, false, nil
		}
		if full.source == nil {
			full.source = up.Face.Body
			if inset {
				pp, ok := full.source.Payload.(prismrecord.Payload)
				if !ok || !full.source.Solid {
					return FullSet{}, false, nil
				}
				if width, err := pp.InsetSampleBound(budget); err != nil || !(width > 0) {
					return FullSet{}, false, err
				}
			} else if full.payload, ok = full.source.Payload.(loftrecord.Payload); !ok {
				return FullSet{}, false, nil
			}
			sourceFaces, err := facesOf(budget, full.source)
			if err != nil {
				return FullSet{}, false, err
			}
			if len(sourceFaces) != len(faces) {
				return FullSet{}, false, nil
			}
			for k, s := range sourceFaces {
				if err := budget.Step(); err != nil {
					return FullSet{}, false, err
				}
				unnamed[s] = k
			}
		}
		k, ok := unnamed[up.Face]
		if !ok || up.Face.Body != full.source || len(f.Loops) != len(up.Face.Loops) {
			return FullSet{}, false, nil
		}
		if inset && (f.InsetPlane != up.Face.InsetPlane || f.NormalBound != up.Face.NormalBound ||
			f.NormalBound != 0 && !f.InsetPlane || !straightPlane(f)) {
			return FullSet{}, false, nil
		}
		delete(unnamed, up.Face)
		full.index[i] = k
		for j, loop := range f.Loops {
			if err := budget.Step(); err != nil {
				return FullSet{}, false, err
			}
			from := up.Face.Loops[j]
			if loop.Outer != from.Outer || len(loop.CoEdges) != len(from.CoEdges) {
				return FullSet{}, false, nil
			}
			// Unstitch copies a walk in its own order and direction.
			for m, use := range loop.CoEdges {
				if err := budget.Step(); err != nil {
					return FullSet{}, false, err
				}
				at := m
				back := inset && slices.Contains(up.Against, j)
				if back && m > 0 {
					at = len(from.CoEdges) - m
				}
				original := from.CoEdges[at]
				if back {
					original.Forward = !original.Forward
				}
				if use.Forward != original.Forward {
					return FullSet{}, false, nil
				}
				ends := [2][2]*topo.Vertex{
					{topobuild.CoEdgeStart(use), topobuild.CoEdgeStart(original)},
					{topobuild.CoEdgeEnd(use), topobuild.CoEdgeEnd(original)},
				}
				for _, end := range ends {
					class, ok := plan.Table.Classes[end[0]]
					if !ok {
						return FullSet{}, false, nil
					}
					if inset && (plan.Table.Vertices[class] != end[1].Position ||
						!(plan.Table.Bounds[class] >= end[1].Bound.Base())) {
						return FullSet{}, false, nil
					}
					if v, seen := classVertex[class]; seen && v != end[1] {
						return FullSet{}, false, nil
					}
					if c, seen := vertexClass[end[1]]; seen && c != class {
						return FullSet{}, false, nil
					}
					classVertex[class], vertexClass[end[1]] = end[1], class
				}
				if _, seen := pieceEdges[original.Edge]; !seen {
					sourceEdges = append(sourceEdges, original.Edge)
				}
				pieceEdges[original.Edge] = append(pieceEdges[original.Edge], use.Edge)
			}
		}
	}
	taken := map[int]bool{}
	for _, edge := range sourceEdges {
		if err := budget.Step(); err != nil {
			return FullSet{}, false, err
		}
		own := pieceEdges[edge]
		group, welded := plan.Group[own[0]]
		switch len(own) {
		case 1:
			if welded {
				return FullSet{}, false, nil
			}
		case 2:
			other, ok := plan.Group[own[1]]
			if !welded || !ok || group != other || taken[group] {
				return FullSet{}, false, nil
			}
			taken[group] = true
		default:
			return FullSet{}, false, nil
		}
	}
	return full, true, nil
}

// Rebuild returns the source Loft built again at its own placement under env, as Copy builds it, with each face's
// provenance taken from the operand face that names it. faces are the set FindFullSet accepted.
func (full FullSet) Rebuild(ctx context.Context, budget *proofbound.WorkBudget, env topo.Env,
	faces []*topo.Face) (*topo.Body, error) {
	body, err := full.payload.Placed(ctx, env, full.payload.Xform)
	if err != nil {
		return nil, err
	}
	built, err := facesOf(budget, body)
	if err != nil {
		return nil, err
	}
	source, err := facesOf(budget, full.source)
	if err != nil {
		return nil, err
	}
	if err := sameFaces(budget, built, source); err != nil {
		return nil, err
	}
	if err := carryProvenance(budget, built, full.index, faces); err != nil {
		return nil, err
	}
	return body, nil
}

// sameFaces refuses unless built and source hold the same faces in the same order: each with the same role, walking
// edges whose two ends agree bit for bit, and sharing edges and corner nodes the same way, so two corners at one
// position cannot stand for each other.
func sameFaces(budget *proofbound.WorkBudget, built, source []*topo.Face) error {
	mismatch := fmt.Errorf(`%w: Stitch cannot rebuild the Loft its operands were taken from`, decaderr.ErrUnsupported)
	if len(built) != len(source) {
		return mismatch
	}
	edgeSource, sourceEdge := map[*topo.Edge]*topo.Edge{}, map[*topo.Edge]*topo.Edge{}
	vertexSource, sourceVertex := map[*topo.Vertex]*topo.Vertex{}, map[*topo.Vertex]*topo.Vertex{}
	for k, a := range built {
		b := source[k]
		if len(a.Origins) == 0 || len(b.Origins) == 0 || a.Origins[0].Role != b.Origins[0].Role ||
			len(a.Loops) != len(b.Loops) {
			return mismatch
		}
		for j, loop := range a.Loops {
			if err := budget.Step(); err != nil {
				return err
			}
			other := b.Loops[j]
			if loop.Outer != other.Outer || len(loop.CoEdges) != len(other.CoEdges) {
				return mismatch
			}
			for m, use := range loop.CoEdges {
				if err := budget.Step(); err != nil {
					return err
				}
				original := other.CoEdges[m]
				if use.Forward != original.Forward {
					return mismatch
				}
				for _, end := range [2][2]*topo.Vertex{
					{topobuild.CoEdgeStart(use), topobuild.CoEdgeStart(original)},
					{topobuild.CoEdgeEnd(use), topobuild.CoEdgeEnd(original)},
				} {
					if !sameBits(end[0].Position, end[1].Position) {
						return mismatch
					}
					if v, seen := vertexSource[end[0]]; seen && v != end[1] {
						return mismatch
					}
					if v, seen := sourceVertex[end[1]]; seen && v != end[0] {
						return mismatch
					}
					vertexSource[end[0]], sourceVertex[end[1]] = end[1], end[0]
				}
				if e, seen := edgeSource[use.Edge]; seen && e != original.Edge {
					return mismatch
				}
				if e, seen := sourceEdge[original.Edge]; seen && e != use.Edge {
					return mismatch
				}
				edgeSource[use.Edge], sourceEdge[original.Edge] = original.Edge, use.Edge
			}
		}
	}
	return nil
}

// sameBits reports whether a and b are the same three floats, a signed zero apart from an unsigned one.
func sameBits(a, b r3.Vec) bool {
	return math.Float64bits(a.X) == math.Float64bits(b.X) && math.Float64bits(a.Y) == math.Float64bits(b.Y) &&
		math.Float64bits(a.Z) == math.Float64bits(b.Z)
}
