package breprecord

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// holdMeshChord sets MeshChord on a record with joined faces on a round wall,
// and leaves a set one.
//
// The body's box is a union's operands' box, so the mesh Boolean of the pair
// chords the round operand at c, the box's diameter times ChordFactor, or
// coarser, and that mesh's bound is at least the sagitta bound s that
// ChordCount returns for the operand's stations at c. s is under c by any
// amount where the fewest three chords already meet c. The chord here is s/2,
// so that the rounding charged after chording keeps every bound under s. It is
// stored, since a moved body's box is another one and the mesh Boolean's mesh
// moves with its body.
func (bp *Payload) holdMeshChord(body *topo.Body) error {
	if bp.MeshChord != 0 {
		return nil
	}
	for _, f := range bp.Faces {
		circle, ok := f.Wall.(sectionrecord.CircleSeg)
		if f.Joined == 0 || !ok {
			continue
		}
		walk := survey2d.SegmentWalk{Radius: circle.Radius.Base(), Th1: 2 * math.Pi, Closed: true}
		c := body.Bounds.Max.Sub(body.Bounds.Min).Len() * meshbool.ChordFactor
		_, sagitta, err := tessellation.ChordCount(walk, c, tessellation.ChordWalkMin(walk))
		if err != nil {
			return err
		}
		bp.MeshChord = sagitta / 2
		return nil
	}
	return nil
}

// joinFaces returns the faces the body publishes: faces, with the swept faces of
// one Face.Joined number that share edges made one face. faces stays indexed by
// the record's faces, and every member of a joined face holds that face.
//
// The joined face keeps the first member's surface, every member's origins, the
// summed area and the widest normal record. An edge two members share goes. A
// loop with no such edge stays as it is, and the edges left of the other loops
// chain into inner loops.
func joinFaces(alloc topo.Alloc, bp Payload, faces []*topo.Face) []*topo.Face {
	if !slices.ContainsFunc(bp.Faces, func(f Face) bool { return f.Joined != 0 }) {
		return faces
	}
	uses := map[*topo.Edge][]int{}
	for fi, f := range bp.Faces {
		if f.Joined == 0 || f.Planar() {
			continue
		}
		for _, l := range faces[fi].Loops {
			for _, ce := range l.CoEdges {
				uses[ce.Edge] = append(uses[ce.Edge], fi)
			}
		}
	}
	// head[fi] is the first record face of the group that holds fi.
	head := make([]int, len(faces))
	for i := range head {
		head[i] = i
	}
	find := func(i int) int {
		for head[i] != i {
			i = head[i]
		}
		return i
	}
	shared := map[*topo.Edge]struct{}{}
	for edge, of := range uses {
		if len(of) != 2 || of[0] == of[1] || bp.Faces[of[0]].Joined != bp.Faces[of[1]].Joined {
			continue
		}
		shared[edge] = struct{}{}
		a, b := find(of[0]), find(of[1])
		head[max(a, b)] = min(a, b)
	}
	members := map[int][]int{}
	for fi := range faces {
		members[find(fi)] = append(members[find(fi)], fi)
	}
	var out []*topo.Face
	for fi := range faces {
		of := members[fi]
		if len(of) < 2 {
			if len(of) == 1 {
				out = append(out, faces[fi])
			}
			continue
		}
		joined := joinedFace(alloc, faces, of, shared)
		for _, i := range of {
			faces[i] = joined
		}
		out = append(out, joined)
	}
	return out
}

func joinedFace(alloc topo.Alloc, faces []*topo.Face, of []int, shared map[*topo.Edge]struct{}) *topo.Face {
	face := *faces[of[0]]
	face.Origins, face.Loops = nil, nil
	area := proofbound.MeasuredScalar(0, 0)
	var records []topo.NormalRecord
	var open []topo.CoEdge
	for _, i := range of {
		f := faces[i]
		face.Origins = append(face.Origins, f.Origins...)
		area = proofbound.BoundedAdd(area, proofbound.MeasuredScalar(f.Area, f.AreaBound))
		records = append(records, f.NormalRecord.Record())
		for _, l := range f.Loops {
			if !slices.ContainsFunc(l.CoEdges, func(ce topo.CoEdge) bool {
				_, ok := shared[ce.Edge]
				return ok
			}) {
				face.Loops = append(face.Loops, l)
				continue
			}
			for _, ce := range l.CoEdges {
				if _, ok := shared[ce.Edge]; !ok {
					open = append(open, ce)
				}
			}
		}
	}
	face.Area, face.AreaBound = area.Value, area.Bound
	face.NormalRecord = topo.RefNormalRecord(topo.WidestNormalRecord(records))
	for len(open) != 0 {
		loop := topobuild.NewLoop(alloc, topo.Loop{CoEdges: []topo.CoEdge{open[0]}})
		open = open[1:]
		for {
			at := topobuild.CoEdgeEnd(loop.CoEdges[len(loop.CoEdges)-1])
			next := slices.IndexFunc(open, func(ce topo.CoEdge) bool { return topobuild.CoEdgeStart(ce) == at })
			if next < 0 {
				break
			}
			loop.CoEdges = append(loop.CoEdges, open[next])
			open = slices.Delete(open, next, next+1)
		}
		face.Loops = append(face.Loops, loop)
	}
	return topobuild.NewFace(alloc, face)
}
