package booleaneval

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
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

// growthGuard declines a shift of a Cut that grows a piece into stock the unmoved piece does not reach, such as a leg
// under the plate a through tool is flush with, or a wall the move off another wall runs into
// (agent-docs/gap-tolerance-design.md §5.2 item 5).
type growthGuard struct {
	contacts []meshbool.TouchContact
	mb       *topo.Mesh
	pc       pieces
	target   func() (*topo.Mesh, error)
	ma       *topo.Mesh
	declined bool
}

// mesh is the target's mesh, built once.
func (g *growthGuard) mesh() (*topo.Mesh, error) {
	if g.ma != nil {
		return g.ma, nil
	}
	ma, err := g.target()
	if err != nil {
		return nil, err
	}
	g.ma = ma
	return ma, nil
}

// check returns errShiftDeclined when a grown piece comes within the chord error of a target facet that the piece
// shrunk by the same length does not meet, or encloses a target facet that the shrunk piece does not. The shrunk piece
// still meets every facet the piece cuts through, and none it only touches. The facets on the piece's own flush faces
// do not count: the growth is there to pass them.
func (g *growthGuard) check(ctx context.Context, shifts map[int]pieceShift) error {
	for piece, sh := range shifts {
		if sh.Grow == 0 {
			continue
		}
		ma, err := g.mesh()
		if err != nil {
			return err
		}
		if err := g.checkPiece(ctx, ma, piece, sh); err != nil {
			return err
		}
	}
	return nil
}

func (g *growthGuard) checkPiece(ctx context.Context, ma *topo.Mesh, piece int, sh pieceShift) error {
	var flush []meshbool.TouchContact
	for _, c := range g.contacts {
		if !c.Decisive && len(c.FacetsB) > 0 && g.pc.Facet(c.FacetsB[0]) == piece {
			flush = append(flush, c)
		}
	}
	onFlush := func(t [3]r3.Vec) bool {
		n, ok := t[1].Sub(t[0]).Cross(t[2].Sub(t[0])).Normalize()
		if !ok {
			return false
		}
		for _, c := range flush {
			at := g.mb.Vertices[g.mb.Triangles[c.FacetsB[0]][0]]
			if n.Sub(c.NormalA).Len() <= wallAcross && math.Abs(t[0].Sub(at).Dot(n)) <= c.Slack {
				return true
			}
		}
		return false
	}
	grown := scaledPiece(g.mb, g.pc, piece, sh.Move, sh.Grow)
	shrunk := scaledPiece(g.mb, g.pc, piece, r3.Vec{}, -sh.Grow)
	var facets []int
	boxes := make([][2]r3.Vec, len(g.mb.Triangles))
	for f, t := range g.mb.Triangles {
		if g.pc.Facet(f) == piece {
			facets = append(facets, f)
			boxes[f] = widened(meshbool.TriBox(grown, t), g.mb.FaceBound[g.mb.Source[f]])
		}
	}
	outer, inner := meshbool.NewParityMesh(grown, g.mb.Triangles), meshbool.NewParityMesh(shrunk, g.mb.Triangles)
	for i, t := range ma.Triangles {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		stock := corners(ma.Vertices, t)
		if onFlush(stock) {
			continue
		}
		bound := ma.FaceBound[ma.Source[i]]
		box := widened(meshbool.TriBox(ma.Vertices, t), bound)
		crossed := false
		for _, f := range facets {
			if !meshbool.BoxesOverlap(box, boxes[f]) {
				continue
			}
			after := corners(grown, g.mb.Triangles[f])
			slack := bound + g.mb.FaceBound[g.mb.Source[f]]
			if !meets(after, stock) && meshbool.TriTriDistanceExceeds(after, stock, slack) {
				continue
			}
			crossed = true
			if !meets(corners(shrunk, g.mb.Triangles[f]), stock) {
				g.declined = true
				return errShiftDeclined
			}
		}
		if crossed {
			continue
		}
		// The facet is clear of the grown boundary, so one corner places all of it, such as a detached island.
		at := proof.XptOf(stock[0])
		in, on, err := meshbool.MeshParityPreparedContext(ctx, at, outer, facets)
		if err != nil {
			return err
		}
		if !in && !on {
			continue
		}
		in, on, err = meshbool.MeshParityPreparedContext(ctx, at, inner, facets)
		if err != nil {
			return err
		}
		if !in && !on {
			g.declined = true
			return errShiftDeclined
		}
	}
	return nil
}

// scaledPiece is mb's vertices with those of piece moved by move and scaled about their mean so that the farthest moves
// by grow, as boolshift.PieceShift states.
func scaledPiece(mb *topo.Mesh, pc pieces, piece int, move r3.Vec, grow float64) []r3.Vec {
	var sum r3.Vec
	n := 0
	for i, v := range mb.Vertices {
		if pc.Vertex(i) == piece {
			sum, n = sum.Add(v), n+1
		}
	}
	centre := sum.Scale(1 / float64(n))
	radius := 0.0
	for i, v := range mb.Vertices {
		if pc.Vertex(i) == piece {
			radius = math.Max(radius, v.Sub(centre).Len())
		}
	}
	out := make([]r3.Vec, len(mb.Vertices))
	for i, v := range mb.Vertices {
		out[i] = v
		if pc.Vertex(i) == piece {
			out[i] = v.Add(move).Add(v.Sub(centre).Scale(grow / radius))
		}
	}
	return out
}

func corners(verts []r3.Vec, t [3]int) [3]r3.Vec {
	return [3]r3.Vec{verts[t[0]], verts[t[1]], verts[t[2]]}
}

// meets reports whether two closed triangles share a point. A pair the exact classification refuses counts as sharing one.
func meets(a, b [3]r3.Vec) bool {
	lift := func(t [3]r3.Vec) ([3]proof.Xpt, proof.Xpt) {
		x := [3]proof.Xpt{proof.XptOf(t[0]), proof.XptOf(t[1]), proof.XptOf(t[2])}
		return x, proof.XtriangleNormal(x[0], x[1], x[2])
	}
	xa, na := lift(a)
	xb, nb := lift(b)
	c, err := meshbool.TriTriClassify(a, b, xa, xb, na, nb)
	return err != nil || c.Kind != meshbool.ContactNone
}

// widened is box grown by gap on every side.
func widened(box [2]r3.Vec, gap float64) [2]r3.Vec {
	d := r3.Vec{X: gap, Y: gap, Z: gap}
	return [2]r3.Vec{box[0].Sub(d), box[1].Add(d)}
}
