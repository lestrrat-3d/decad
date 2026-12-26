// Package keptmesh holds what the meshers share to give a moved body the mesh of its source (agent-docs/tessellation-design.md
// §1.1). A placement changes a record's Xform alone, and a mesh vertex is an unplaced point carried through it. So the moved
// mesh has the vertices and the triangles a fresh one has, bit for bit, and only the proofs that read placed vertices need an
// argument.
//
// The argument is one length, Move.Shift. Both meshes are rounded images of the same unplaced points under two maps that are
// rigid but for their stretch. Carried back by a rigid motion, each vertex of the moved mesh lies within Shift of the source's.
package keptmesh

import (
	"context"
	"math"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

const (
	// roomReach is the translation in millimetres that the facet checks of a first mesh leave room for.
	roomReach = 1024
	// sumDelta is the displacement Edges is read at. ShiftMax keeps every displacement it is used for far smaller.
	sumDelta = 0x1p-20
	// ShiftMax is the largest displacement of the vertices, shift and rounding together, that Edges answers for.
	ShiftMax = sumDelta / 4
)

// Round bounds the rounding of one vertex, whose unplaced coordinates are at most coordMax, under a placement whose
// translation is at most reach along each axis.
func Round(coordMax, reach float64) float64 { return proofbound.RigidRoundAllow(coordMax, reach) }

// RoomFor is the displacement the facet checks of a first mesh are tried at, so that they answer for a move of up to
// roomReach as well. coord is the displacement the mesh itself has.
func RoomFor(coord, coordMax float64, xform r3.Transform) float64 {
	round := Round(coordMax, math.Max(roomReach, proofbound.VecMaxAbs(xform.Translation())))
	return proofbound.AbsSumUpper(coord, round, round, proofbound.ProductUpper(0x1p-45, proofbound.Radius3D(coordMax)))
}

// Move is how far a mesh of one record under the placement to lies from its mesh under the placement from.
type Move struct {
	// Round bounds the rounding of each vertex under to, 0 for no placement at all.
	Round float64
	// Shift bounds the distance of each vertex from the source's, up to a rigid motion and also up to L (Stretch).
	Shift float64
	// Size bounds how far an unplaced vertex lies from the origin.
	Size float64
	// Stretch bounds how far the linear map L from the source's body to the moved one is from a rigid motion: L scales a length
	// by at most 1 + Stretch and an area by a factor within 2·Stretch of 1.
	Stretch float64
}

// Length bounds a length of the source's body after the move.
func (m Move) Length(l float64) float64 {
	return proofbound.AbsSumUpper(l, proofbound.ProductUpper(m.Stretch, l))
}

// SymDiff bounds the volume between the moved mesh and the moved body, where volume bounds it for the source and swept is what
// the vertices' shift sweeps. L carries the source's mesh and body along together, which scales the volume between them by
// |det L| ≤ (1 + Stretch)³ ≤ 1 + 8·Stretch.
func (m Move) SymDiff(volume, swept float64) float64 {
	return proofbound.AbsSumUpper(volume, proofbound.ProductUpper(8, proofbound.ProductUpper(m.Stretch, volume)), swept)
}

// AreaSlack bounds the difference between the areas of the moved mesh and the moved body, where slack bounds it for the source
// and e is of the source's mesh. L changes the mesh's area A and the body's, at most A + slack, by at most 2·Stretch of each. A
// is at most e·(Size/2 + ShiftMax).
func (m Move) AreaSlack(slack float64, e Edges) float64 {
	area := proofbound.ProductUpper(float64(e), proofbound.AbsSumUpper(m.Size, proofbound.ProductUpper(2, ShiftMax)))
	return proofbound.AbsSumUpper(slack, e.AreaMoved(m.Shift),
		proofbound.ProductUpper(proofbound.ProductUpper(2, m.Stretch), proofbound.AbsSumUpper(area, slack)))
}

// MoveOf states the move from one placement to another. fromRound bounds the rounding of each vertex under from. It is false
// where a placement is not finite.
func MoveOf(from, to r3.Transform, fromRound, coordMax float64) (Move, bool) {
	out := Move{Size: proofbound.Radius3D(coordMax)}
	if to != r3.Identity() {
		out.Round = Round(coordMax, proofbound.VecMaxAbs(to.Translation()))
	}
	a, ok0 := stretch(from)
	b, ok1 := stretch(to)
	// L = to·from⁻¹ has |L|² ≤ (1 + b)/(1 − a) ≤ 1 + 2(a + b), as a ≤ 1/2. The same holds for its inverse.
	out.Stretch = proofbound.AbsSumUpper(a, b)
	out.Shift = proofbound.AbsSumUpper(out.Length(fromRound), out.Round, proofbound.ProductUpper(out.Stretch, out.Size))
	return out, ok0 && ok1 && out.Stretch <= 1 && !proofbound.IsNonFinite(out.Shift)
}

// stretch bounds how far the linear part of a placement is from a rigid motion.
func stretch(xform r3.Transform) (float64, bool) {
	linear, err := massmoment.PlacementRotation(xform)
	if err != nil {
		return 0, false
	}
	charge, err := massmoment.MapChargeOf(linear)
	return charge.Stretch, err == nil
}

// Edges is at least the sum of |u| + |v| + 2·sumDelta over the facets of a mesh with the unplaced vertices verts, where u and v
// are two edges of the facet. A facet whose corners move by delta changes its area by at most delta·(|u| + |v|) + 2·delta², and
// an edge of a placed mesh is longer by at most twice ShiftMax. So AreaMoved covers the sum for every delta up to ShiftMax.
type Edges float64

// EdgesOf reads the sum.
func EdgesOf(verts []r3.Vec, tris [][3]int) Edges {
	return Edges(proofbound.UpRound(revolvemesh.CoordinateAreaAllow(verts, tris, sumDelta) / sumDelta))
}

// AreaMoved bounds how far the area moves when every vertex of a placed mesh moves by up to delta.
func (e Edges) AreaMoved(delta float64) float64 { return proofbound.ProductUpper(delta, float64(e)) }

// Swept bounds the volume that a move of every vertex by up to delta sweeps, in a mesh whose vertices lie within size of a
// point. An edge is at most 2·size long, so a facet's area is at most size/2 of the lengths of two of its edges, and the bound
// doubles that for the way between.
func (e Edges) Swept(delta, size float64) float64 {
	return proofbound.ProductUpper(delta, proofbound.ProductUpper(float64(e), size))
}

// Room is the displacement of the vertices up to which a mesh's facets are proven to keep their area and, once Check has
// passed, to stay apart.
type Room struct {
	Area  float64
	Check *topo.HeldCheck // nil where the level asks for none
	// Admits reports whether the work ceiling of Check's audit admits the mesh under the placement to, whose coordinates are off
	// by at most coord. The boxes the audit scans turn with the mesh, so each placement answers for itself. False where that is
	// not shown: a fresh mesh then decides. It is nil where Check is, and reads only data nothing writes later.
	Admits  func(ctx context.Context, to r3.Transform, coord float64) (bool, error)
	contact atomic.Uint64
}

// HoldApart gives r its Check. audit proves the facets apart at one displacement. The check tries it at r.Area first and at
// coord, the mesh's own displacement, where that is refused. audit MUST read only data nothing writes later.
func (r *Room) HoldApart(coord float64, audit func(ctx context.Context, delta float64) error) {
	r.Check = topo.NewHeldCheck(func(ctx context.Context) error {
		delta := r.Area
		err := audit(ctx, delta)
		if err != nil && delta > coord && ctx.Err() == nil {
			delta = coord
			err = audit(ctx, delta)
		}
		if err == nil {
			r.contact.Store(math.Float64bits(delta))
		}
		return err
	})
}

// Apart runs r's check where nothing has, and reports whether it passed at need or more. An error is ctx's.
func (r *Room) Apart(ctx context.Context, need float64) (bool, error) {
	if r.Check == nil {
		return false, ctx.Err()
	}
	err := r.Check.Run(ctx)
	return err == nil && need <= math.Float64frombits(r.contact.Load()), ctx.Err()
}
