package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// recordShifts is attempt that also stores, in used, the move of each call that built a result.
func recordShifts(attempt func(map[int]pieceShift) (Evaluation, error),
	used *map[int]pieceShift) func(map[int]pieceShift) (Evaluation, error) {
	return func(shifts map[int]pieceShift) (Evaluation, error) {
		ev, err := attempt(shifts)
		if err == nil {
			*used = shifts
		}
		return ev, err
	}
}

// tightenCut returns ev, a Cut that the move used built, or the Cut the reversed move builds when that one is tighter
// (agent-docs/gap-tolerance-design.md §5.2). A Decisive contact moves the tool out of the target. Where the target
// turns away from a flat tool face along a curve, as a rounded corner does, that move crosses the curve at almost no
// angle, and the rim's bound grows far past the move. The reversed move is built only for a result held coarser than
// the gap tolerance, and only where it can help the worst vertex (stillGrazes). Only a result tighter in every bound
// replaces ev. target meshes the first operand and mb is the second's mesh.
func tightenCut(reach float64, touch *meshbool.TouchContactError, ev Evaluation, pc pieces, used map[int]pieceShift,
	target func() (*topo.Mesh, error), mb *topo.Mesh, attempt func(map[int]pieceShift) (Evaluation, error)) Evaluation {
	if !(worstVertexBound(ev) > reach) {
		return ev
	}
	reversed, ok := reverseDecisive(touch, pc, used)
	if !ok {
		return ev
	}
	ma, err := target()
	if err != nil || stillGrazes(ma, mb, reach, worstVertex(ev), touch, pc, reversed) {
		return ev
	}
	other, err := attempt(reversed)
	if err != nil || !tighterResult(other, ev) {
		return ev
	}
	return other
}

// stillGrazes reports whether, after the move moved, the plane of a Decisive contact facet of mb still cuts through a
// facet of ma that lies within reach of at, at an angle shallow enough to hold the rim coarser than reach. The second
// build cannot then tighten the bound of the vertex at. It only declines a build, so a false answer costs time alone.
func stillGrazes(ma, mb *topo.Mesh, reach float64, at r3.Vec, touch *meshbool.TouchContactError, pc pieces,
	moved map[int]pieceShift) bool {
	seen := map[int]bool{}
	for _, c := range touch.Contacts {
		if !c.Decisive || c.Slack > 0 || c.NormalA == (r3.Vec{}) {
			continue
		}
		for _, j := range c.FacetsB {
			if seen[j] {
				continue
			}
			seen[j] = true
			move := moved[pc.Facet(j)].Move
			onPlane := mb.Vertices[mb.Triangles[j][0]].Add(move)
			slack := mb.FaceBound[mb.Source[j]] + move.Len()
			for i, t := range ma.Triangles {
				box := meshbool.TriBox(ma.Vertices, t)
				if at.X < box[0].X-reach || at.X > box[1].X+reach || at.Y < box[0].Y-reach || at.Y > box[1].Y+reach ||
					at.Z < box[0].Z-reach || at.Z > box[1].Z+reach {
					continue
				}
				a, b, d := ma.Vertices[t[0]], ma.Vertices[t[1]], ma.Vertices[t[2]]
				n, ok := b.Sub(a).Cross(d.Sub(a)).Normalize()
				if !ok {
					continue
				}
				// A facet parallel to the plane, or one the plane crosses steeply, holds no rim coarser than reach.
				sin := n.Cross(c.NormalA).Len()
				if sin < parallelSin || ma.FaceBound[ma.Source[i]]+slack <= reach*sin {
					continue
				}
				x, y, z := a.Sub(onPlane).Dot(c.NormalA), b.Sub(onPlane).Dot(c.NormalA), d.Sub(onPlane).Dot(c.NormalA)
				if math.Min(x, math.Min(y, z)) < 0 && math.Max(x, math.Max(y, z)) > 0 {
					return true
				}
			}
		}
	}
	return false
}

// parallelSin is the sine under which stillGrazes reads a facet as parallel to a contact plane.
const parallelSin = 1e-9

// worstVertex is the position of the vertex of ev's mesh that carries its largest bound.
func worstVertex(ev Evaluation) r3.Vec {
	worst, at := 0.0, r3.Vec{}
	for i, bound := range ev.Payload.VertexBound {
		if bound > worst {
			worst, at = bound, ev.Payload.Verts[i]
		}
	}
	return at
}

// tighterResult reports whether a has a smaller largest vertex bound than b, and no wider volume bound (volumeNoWider),
// area slack or bare surface list.
func tighterResult(a, b Evaluation) bool {
	return worstVertexBound(a) < worstVertexBound(b) && volumeNoWider(a, b) &&
		a.Payload.AreaSlack <= b.Payload.AreaSlack && len(a.bare) <= len(b.bare)
}

// volumeNoWider reports whether the volume bound of a is no wider than that of b, or passes it by no more than the
// rounding charge of either (Evaluation.volumeRounding). Two builds of one Cut differ that much in rounding alone, and
// neither knows the volume more finely. a keeps its own bound, which stays proven.
func volumeNoWider(a, b Evaluation) bool {
	return a.VolumeBound-b.VolumeBound <= max(a.volumeRounding, b.volumeRounding)
}

// reverseDecisive is used with each translation reflected in the plane of every Decisive contact without slack that it
// moves its piece outward through. It reports false when nothing changes, or when a piece was grown.
func reverseDecisive(touch *meshbool.TouchContactError, pc pieces, used map[int]pieceShift) (map[int]pieceShift, bool) {
	byPiece := groupContacts(pc, nil, touch.Contacts)
	out := make(map[int]pieceShift, len(used))
	changed := false
	for c, sh := range used {
		if sh.Grow != 0 {
			return nil, false
		}
		v := sh.Move
		for _, contact := range byPiece[c] {
			if !contact.Decisive || contact.Slack > 0 || contact.NormalA == (r3.Vec{}) {
				continue
			}
			if along := v.Dot(contact.NormalA); along > 0 {
				v = snapShift(v.Sub(contact.NormalA.Scale(2 * along)))
				changed = true
			}
		}
		out[c] = pieceShift{Move: v}
	}
	return out, changed
}
