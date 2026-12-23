package booleaneval

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// growOffWalls opens a Cut whose tool is flush with opposite faces of the target, such as both caps of a plate, while
// it also touches a wall between them. No translation opens both caps, and growth alone pierces the wall along the
// touch. Each piece is grown until its flush faces pass their slack (shrinkNeed), and moved across those faces'
// normals off every wall it touches (touchedWalls), clear of the wall's slack. It returns refusal when no piece
// touches such a wall, the walls ask for opposite moves, or no step within the reach gives another outcome
// (agent-docs/gap-tolerance-design.md §5.2 item 5).
func growOffWalls(ctx context.Context, refusal *meshbool.TouchContactError, mb *topo.Mesh,
	target func() (*topo.Mesh, error), pc pieces, attempt func(map[int]pieceShift) (Evaluation, error)) (Evaluation, error) {
	reach := gaptol.Reach(ctx)
	least := shrinkNeed(mb, pc, refusal.Contacts)
	if refusal.What != meshbool.TouchCoplanar || least > reach {
		return Evaluation{}, refusal
	}
	ma, err := target()
	if err != nil {
		return Evaluation{}, err
	}
	flush := groupContacts(pc, nil, refusal.Contacts)
	walls, err := touchedWalls(ctx, ma, mb, pc, flush)
	if err != nil {
		return Evaluation{}, err
	}
	if len(walls) == 0 {
		return Evaluation{}, refusal
	}
	tried := 0.0
	for _, step := range shiftSteps {
		if err := ctx.Err(); err != nil {
			return Evaluation{}, err
		}
		grow := math.Max(step*reach, least)
		if grow == tried {
			continue
		}
		tried = grow
		shifts := make(map[int]pieceShift, len(flush))
		for c := range flush {
			move, ok := offWalls(walls[c], grow)
			if !ok || move.Len()+grow > reach {
				return Evaluation{}, refusal
			}
			shifts[c] = pieceShift{Move: snapShift(move), Grow: grow}
		}
		ev, err := attempt(shifts)
		if errors.Is(err, errShiftDeclined) {
			continue
		}
		if _, ok := errors.AsType[*meshbool.TouchContactError](err); ok {
			continue
		}
		return ev, err
	}
	return Evaluation{}, refusal
}

// touchedWall is a wall of the target a tool piece touches: Away is the unit direction that takes the tool off it, and
// Slack the chord error of the two faces with shiftMargin.
type touchedWall struct {
	Away  r3.Vec
	Slack float64
}

// wallAcross is the largest component a wall's normal may have along a flush face's. Moving off a wall by the few
// thousandths of a millimetre the reach allows then moves the flush face by far less than its growth does.
const wallAcross = 1e-9

// touchedWalls finds, for each piece of mb a flush contact names, the facets of ma it touches at a vertex without
// crossing them. The held vertex of a tangent circle is rounded, so it can miss the wall it touches and leave the exact
// predicates no contact to report. A vertex therefore touches a facet when it lies within the two faces' chord error of
// it, no facet round the vertex passes the facet's plane by more than that error on one side, and one of them leaves
// it past the error on the other. A facet of a curved face may stay within the error, being the chord over the touch;
// a flat face that stays there lies along the wall, which is a flush face and no touch. The answer only chooses the direction of a move whose whole length the result's bounds carry, so it proves
// nothing and needs no exact arithmetic. Only walls square to every flush face of the piece are returned.
func touchedWalls(ctx context.Context, ma, mb *topo.Mesh, pc pieces, flush map[int][]meshbool.TouchContact) (map[int][]touchedWall, error) {
	normalOf := func(m *topo.Mesh, t [3]int) (r3.Vec, bool) {
		a := m.Vertices[t[0]]
		return m.Vertices[t[1]].Sub(a).Cross(m.Vertices[t[2]].Sub(a)).Normalize()
	}
	square := func(n r3.Vec, contacts []meshbool.TouchContact) bool {
		for _, c := range contacts {
			if math.Abs(n.Dot(c.NormalA)) > wallAcross {
				return false
			}
		}
		return true
	}
	// round holds the facets of mb at each vertex, less the ones on a flush plane.
	round := make([][]int, len(mb.Vertices))
	bound := make([]float64, len(mb.Vertices))
	for f, t := range mb.Triangles {
		n, ok := normalOf(mb, t)
		if !ok || !square(n, flush[pc.Facet(f)]) {
			continue
		}
		for _, v := range t {
			round[v] = append(round[v], f)
			bound[v] = math.Max(bound[v], mb.FaceBound[mb.Source[f]])
		}
	}
	out := map[int][]touchedWall{}
	for i, t := range ma.Triangles {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		n, ok := normalOf(ma, t)
		if !ok {
			continue
		}
		a, b, c := ma.Vertices[t[0]], ma.Vertices[t[1]], ma.Vertices[t[2]]
		for v, p := range mb.Vertices {
			if len(round[v]) == 0 {
				continue
			}
			slack := shiftMargin * (ma.FaceBound[ma.Source[i]] + bound[v])
			if math.Abs(p.Sub(a).Dot(n)) > slack || !overTriangle(p, a, b, c, n, slack) {
				continue
			}
			piece := pc.Vertex(v)
			contacts, named := flush[piece]
			if !named || !square(n, contacts) {
				continue
			}
			inside, outside, leaves := true, true, false
			for _, f := range round[v] {
				low, high := 0.0, 0.0
				for _, w := range mb.Triangles[f] {
					d := mb.Vertices[w].Sub(a).Dot(n)
					low, high = math.Min(low, d), math.Max(high, d)
				}
				inside, outside = inside && high <= slack, outside && low >= -slack
				if low < -slack || high > slack {
					leaves = true
				} else if _, flat := mb.Source[f].Surface.(surfacegeom.Plane); flat {
					inside, outside = false, false
				}
			}
			switch {
			case !leaves:
			case inside:
				out[piece] = append(out[piece], touchedWall{Away: n.Scale(-1), Slack: slack})
			case outside:
				out[piece] = append(out[piece], touchedWall{Away: n, Slack: slack})
			}
		}
	}
	return out, nil
}

// overTriangle reports whether p, projected along the unit normal n, lies in the triangle abc grown by slack.
func overTriangle(p, a, b, c, n r3.Vec, slack float64) bool {
	for _, e := range [3][2]r3.Vec{{a, b}, {b, c}, {c, a}} {
		in, ok := n.Cross(e[1].Sub(e[0])).Normalize()
		if !ok || p.Sub(e[0]).Dot(in) < -slack {
			return false
		}
	}
	return true
}

// offWalls is the move that takes a piece grown by grow off every wall by more than the wall's slack. A piece that
// touches no wall does not move.
func offWalls(walls []touchedWall, grow float64) (r3.Vec, bool) {
	if len(walls) == 0 {
		return r3.Vec{}, true
	}
	var pull r3.Vec
	for _, w := range walls {
		pull = pull.Add(w.Away)
	}
	u, ok := pull.Normalize()
	if !ok {
		return r3.Vec{}, false
	}
	need := 0.0
	for _, w := range walls {
		along := u.Dot(w.Away)
		if along < shiftSignMargin {
			return r3.Vec{}, false
		}
		need = math.Max(need, (w.Slack+grow)/along)
	}
	return u.Scale(need), true
}
