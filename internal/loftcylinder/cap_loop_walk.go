package loftcylinder

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// ChamferSelectsOuterLoops checks that edges are exactly the two complete
// outer cap loops of the current body, walked on the audited rings outer.
// Split cap roles, repeated edges, and any bore or side edge refuse; ownership
// is checked by the caller's selector resolution.
func ChamferSelectsOuterLoops(body *topo.Body, start, end provenance.Ref,
	edges []*topo.Edge, verts []r3.Vec, outer [2][]int) error {
	sharp, err := ChamferSelectsCapLoops(body, start, end, edges, verts, outer)
	if err == nil && (sharp[0] || sharp[1]) {
		return fmt.Errorf("%w: loft/cylinder chamfer needs both complete outer cap loops", decaderr.ErrUnsupported)
	}
	return err
}

// ChamferSelectsCapLoops is ChamferSelectsOuterLoops for one complete outer
// cap loop or both. It reports the caps the selection leaves sharp.
func ChamferSelectsCapLoops(body *topo.Body, start, end provenance.Ref,
	edges []*topo.Edge, verts []r3.Vec, outer [2][]int) ([2]bool, error) {
	var none [2]bool
	var caps [2]*topo.Face
	for _, face := range topobuild.Faces(body) {
		for _, origin := range face.Origins {
			if origin == start {
				if caps[0] != nil {
					return none, fmt.Errorf("%w: loft/cylinder start cap is split", decaderr.ErrUnsupported)
				}
				caps[0] = face
			}
			if origin == end {
				if caps[1] != nil {
					return none, fmt.Errorf("%w: loft/cylinder end cap is split", decaderr.ErrUnsupported)
				}
				caps[1] = face
			}
		}
	}
	if caps[0] == nil || caps[1] == nil {
		return none, fmt.Errorf("%w: loft/cylinder result has no current cap faces", decaderr.ErrUnsupported)
	}
	selected := make(map[*topo.Edge]struct{}, len(edges))
	for _, edge := range edges {
		selected[edge] = struct{}{}
	}
	if len(selected) != len(edges) {
		return none, fmt.Errorf("%w: loft/cylinder chamfer repeats an edge", decaderr.ErrUnsupported)
	}
	var sharp [2]bool
	for endCap, face := range caps {
		if len(face.Loops) == 0 || !ChamferCapWalk(face.Loops[0], verts, outer[endCap], endCap == 0) {
			return none, fmt.Errorf("%w: loft/cylinder cap %d has no outer loop", decaderr.ErrUnsupported, endCap)
		}
		taken := 0
		for _, ce := range face.Loops[0].CoEdges {
			if _, yes := selected[ce.Edge]; yes {
				delete(selected, ce.Edge)
				taken++
			}
		}
		if taken != 0 && taken != len(face.Loops[0].CoEdges) {
			return none, fmt.Errorf("%w: loft/cylinder chamfer needs both complete outer cap loops", decaderr.ErrUnsupported)
		}
		sharp[endCap] = taken == 0
	}
	if len(selected) != 0 {
		return none, fmt.Errorf("%w: loft/cylinder chamfer selection includes a bore or side edge", decaderr.ErrUnsupported)
	}
	if sharp[0] && sharp[1] {
		return none, fmt.Errorf("%w: loft/cylinder chamfer selects no cap loop", decaderr.ErrUnsupported)
	}
	return sharp, nil
}

// ChamferCapWalk checks that public coedges partition the audited ring once
// in the cap's walk direction. The cap audit proves the mesh boundary is
// exactly ring; public edges may coalesce adjacent segments.
func ChamferCapWalk(loop *topo.Loop, verts []r3.Vec, ring []int, bottom bool) bool {
	if loop == nil || !loop.Outer || len(loop.CoEdges) < 3 || len(loop.CoEdges) > len(ring) {
		return false
	}
	index := make(map[r3.Vec]int, len(ring))
	for i, vertex := range ring {
		if vertex < 0 || vertex >= len(verts) {
			return false
		}
		if _, duplicate := index[verts[vertex]]; duplicate {
			return false
		}
		index[verts[vertex]] = i
	}
	covered := 0
	for i, use := range loop.CoEdges {
		if use.Edge == nil {
			return false
		}
		start, end := use.Edge.Start, use.Edge.End
		if !use.Forward {
			start, end = end, start
		}
		if start == nil || end == nil {
			return false
		}
		next := loop.CoEdges[(i+1)%len(loop.CoEdges)]
		nextStart := next.Edge.Start
		if !next.Forward {
			nextStart = next.Edge.End
		}
		if end.Position != nextStart.Position {
			return false
		}
		a, okA := index[start.Position]
		b, okB := index[end.Position]
		if !okA || !okB {
			return false
		}
		steps := (b - a + len(ring)) % len(ring)
		if bottom {
			steps = (a - b + len(ring)) % len(ring)
		}
		if steps == 0 {
			return false
		}
		covered += steps
		if covered > len(ring) {
			return false
		}
	}
	return covered == len(ring)
}
