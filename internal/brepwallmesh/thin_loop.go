package brepwallmesh

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
)

// CountFloors returns the smallest chord count, by face, of each circular wall
// whose own count would leave a planar loop of two edges without a polygon
// (agent-docs/prism-boolean-design.md Part G §4.4). Two short arcs can each
// meet the chord budget with one chord, and the loop then has two samples; its
// arcs take two chords. The two arcs of a crescent bulge the same way, so at
// unequal counts the outer arc's chords can fall inside the inner arc's; they
// take one count unless they part at their corner by more than an outer chord
// turns. A wall in fixed keeps the samples its caller imposes.
func CountFloors(bp breprecord.Payload, btopo *breprecord.Topology, chord float64, fixed func(face int) bool) (map[int]int, error) {
	type pair struct {
		faces    [2]int // -1 for a straight edge
		crescent bool
	}
	var pairs []pair
	counts := map[int]int{}
	for fi, f := range bp.Faces {
		if !f.Planar() {
			continue
		}
		loops := map[int][]int{}
		for _, ui := range btopo.FaceUses[fi] {
			loops[btopo.Uses[ui].Loop] = append(loops[btopo.Uses[ui].Loop], ui)
		}
		for loop := range btopo.Planar[fi] {
			uses := loops[loop]
			if len(uses) != 2 {
				continue
			}
			p, ok := pair{}, true
			for i, ui := range uses {
				ei := btopo.EdgeOf[ui]
				if ei < 0 {
					ok = false
					break
				}
				p.faces[i] = rimWall(btopo, ei)
				if p.faces[i] >= 0 && fixed(p.faces[i]) {
					ok = false
					break
				}
			}
			if !ok || p.faces[0] < 0 && p.faces[1] < 0 {
				continue
			}
			for _, wall := range p.faces {
				if _, seen := counts[wall]; seen || wall < 0 {
					continue
				}
				w := btopo.Walls[wall]
				n, _, err := tessellation.ChordCount(w, chord, tessellation.ChordWalkMin(w))
				if err != nil {
					return nil, err
				}
				counts[wall] = n
			}
			walks := btopo.Planar[fi][loop]
			p.crescent = p.faces[0] >= 0 && p.faces[1] >= 0 && len(walks) == 2 &&
				(walks[0].Th1 > walks[0].Th0) != (walks[1].Th1 > walks[1].Th0)
			pairs = append(pairs, p)
		}
	}
	// Two loops can share a wall, so one loop's floor can unsettle another's.
	// Counts only rise, and never above the largest of them or two.
	floors := map[int]int{}
	raise := func(wall, n int) bool {
		if wall < 0 || counts[wall] >= n {
			return false
		}
		counts[wall], floors[wall] = n, n
		return true
	}
	for changed := true; changed; {
		changed = false
		for _, p := range pairs {
			floor := 0
			if countOf(counts, p.faces[0])+countOf(counts, p.faces[1]) < 3 {
				floor = 2
			}
			if p.crescent && arcsStayClose(btopo.Walls, counts, p.faces) {
				floor = max(floor, counts[p.faces[0]], counts[p.faces[1]])
			}
			for _, wall := range p.faces {
				if raise(wall, floor) {
					changed = true
				}
			}
		}
	}
	return floors, nil
}

func countOf(counts map[int]int, wall int) int {
	if wall < 0 {
		return 1
	}
	return counts[wall]
}

// arcsStayClose reports whether a crescent's arcs part at their shared corners
// by no more than one chord of the outer arc turns there. The arcs share their
// ends and side, so half the difference of their turns is the corner angle,
// and half a chord's turn is the angle that chord makes with its arc.
func arcsStayClose(walls map[int]survey2d.SegmentWalk, counts map[int]int, faces [2]int) bool {
	turn := func(wall int) float64 { return math.Abs(walls[wall].Th1 - walls[wall].Th0) }
	outer, inner := faces[0], faces[1]
	if turn(inner) > turn(outer) {
		outer, inner = inner, outer
	}
	return turn(outer)-turn(inner) <= turn(outer)/float64(counts[outer])
}

// rimWall is the swept face whose rim is edge ei, or -1 for a straight edge.
func rimWall(btopo *breprecord.Topology, ei int) int {
	for _, ui := range btopo.Edges[ei] {
		u := btopo.Uses[ui]
		if _, swept := btopo.Walls[u.Face]; swept && brepgeom.IsRim(u.Part) {
			return u.Face
		}
	}
	return -1
}
