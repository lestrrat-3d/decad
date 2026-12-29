package threadpart

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Moved is the stack that denotes the same solid as part, the mesh Union of a round rod and a head that was moved onto
// the rod's far end along its axis (§4, rule 1), with wall, a face of part, as the wall to thread. The faces have part's
// names. It returns nil where part is no such Union or its faces do not pair with the stack's.
func Moved(ctx context.Context, work *proofbound.WorkBudget, env topo.Env, part *topo.Body, wall *topo.Face) (*Bore, error) {
	fp, ok := part.Payload.(facetedrecord.Payload)
	// A part that was placed or rewritten after the Union has no record left.
	if !ok || fp.PrismUnionFillet == nil || fp.Xform != r3.Identity() || len(part.OperationWarnings) != 0 {
		return nil, nil //nolint:nilnil // no such Union
	}
	a, b := fp.PrismUnionFillet.First, fp.PrismUnionFillet.Second
	rod, head, ok := rodAndHead(a, b)
	if !ok {
		rod, head, ok = rodAndHead(b, a)
		a, b = b, a
	}
	if !ok {
		return nil, nil //nolint:nilnil // no rod under a head
	}
	// The stand-in and the two operands are built again, and their faces and names listed. The stacked Union pays the
	// budget that ctx carries for its own steps.
	sides := uint64(len(head.Profile.Outer.Segments))
	if err := work.Reserve(64 * (sides + 3)); err != nil {
		return nil, err
	}
	if err := work.SpendWork(64 * (sides + 3)); err != nil {
		return nil, err
	}
	payload, ok, err := prismboolean.TryStackedUnion(ctx, rod, head)
	if err != nil || !ok {
		return nil, err
	}
	sp, ok := payload.(stackedrecord.Payload)
	if !ok || len(sp.Slabs) != 2 || !holds(sp.Slabs[0], 1) || !holds(sp.Slabs[1], len(head.Profile.Outer.Segments)) {
		return nil, nil //nolint:nilnil // the head does not hold the rod's circle
	}
	stand, err := prismboolean.AnalyticBody(ctx, env, sp)
	if err != nil {
		return nil, err
	}
	// The operands are built again where the stack's faces can lie inside theirs, each under its own producer.
	var operands [2]*topo.Body
	for i, pp := range [2]prismrecord.Payload{rod, head} {
		own := env
		own.Ref = [2]*topo.Body{a, b}[i].Origin.Producer
		if operands[i], err = prismrecord.Build(ctx, own, pp, freeform.NewFreeformWork()); err != nil {
			return nil, err
		}
	}
	n := topobuild.FaceCount(part)
	if topobuild.FaceCount(stand) != n {
		return nil, nil //nolint:nilnil // the faces do not pair
	}
	// The face lists of the stand-in, of part and of the operands, the names and the matched set hold one entry a face.
	m := topobuild.FaceCount(operands[0]) + topobuild.FaceCount(operands[1])
	if err := work.Reserve(4*n + m); err != nil {
		return nil, err
	}
	faces, mesh := topobuild.Faces(stand), topobuild.Faces(part)
	if len(faces) != int(n) || len(mesh) != int(n) {
		return nil, nil //nolint:nilnil // the faces do not pair
	}
	// The attribution compares each face of the stand-in with each operand face, and reads the outlines of both at most
	// attributionReads times for that pair. It is charged before it runs.
	read := coedges(faces)
	ops := coedges(topobuild.Faces(operands[0])) + coedges(topobuild.Faces(operands[1]))
	if err := work.SpendWork(attributionReads * (m*read + n*ops)); err != nil {
		return nil, err
	}
	if err := boolupstream.Attach(ctx, meshbool.OpUnion, stand, operands[0], operands[1]); err != nil {
		return nil, err
	}
	out := &Bore{Part: stand, Names: make([][]provenance.Ref, len(faces)), Length: sp.Slabs[1].Z1 - sp.Slabs[0].Z0}
	used := make(map[*topo.Face]struct{}, len(mesh))
	for i, f := range faces {
		at := -1
		for j, g := range mesh {
			if err := work.Step(); err != nil {
				return nil, err
			}
			if len(g.Origins) != 0 && f.HasOrigin(g.Origins[0]) {
				at = j
				break
			}
		}
		if at < 0 {
			return nil, nil //nolint:nilnil // the faces do not pair
		}
		if _, ok := used[mesh[at]]; ok {
			return nil, nil //nolint:nilnil // the faces do not pair
		}
		used[mesh[at]] = struct{}{}
		// The stack's face takes the Union face's names in place of those the attribution gave it.
		f.Upstream = mesh[at].Upstream
		if out.Names[i] = mesh[at].Origins; mesh[at] == wall {
			out.Wall = f
		}
	}
	if out.Wall == nil {
		return nil, nil //nolint:nilnil // the faces do not pair
	}
	return out, nil
}

// attributionReads bounds how often the attribution reads one face's outline against one other face
// (boolupstream.Attach: the box and middle of a face, its reach in six directions and three more).
const attributionReads = 8

// coedges counts the sides of every loop of faces.
func coedges(faces []*topo.Face) uint64 {
	n := 0
	for _, f := range faces {
		for _, l := range f.Loops {
			n += len(l.CoEdges)
		}
	}
	return uint64(n)
}

// holds reports whether slab is one region without holes, bounded by an outline of segments sides.
func holds(slab stackedrecord.Slab, segments int) bool {
	return len(slab.Regions) == 1 && len(slab.Regions[0].Holes) == 0 && len(slab.Regions[0].Outer.Segments) == segments
}

// rodAndHead reads a and b as a whole round rod and a head that starts at the rod's far level, and returns the head's
// record in the rod's frame and placement. The two placements differ by a translation along the axis alone, and every
// level of the head stays one float after the exact shift, so the record denotes the head itself.
func rodAndHead(a, b *topo.Body) (prismrecord.Payload, prismrecord.Payload, bool) {
	rod, aok := plain(a)
	head, bok := plain(b)
	none := prismrecord.Payload{}
	if !aok || !bok || rod.Xform == head.Xform || len(rod.Profile.Holes) != 0 || len(head.Profile.Holes) != 0 ||
		len(rod.Profile.Outer.Segments) != 1 {
		return none, none, false
	}
	if c, ok := rod.Profile.Outer.Segments[0].(sectionrecord.CircleSeg); !ok || c.TStart != 0 || c.TEnd != 1 {
		return none, none, false
	}
	shared := prismplacement.SharedAxisOf(rod.PlacementOperand(), head.PlacementOperand())
	if !shared.OK {
		return none, none, false
	}
	var z [2]float64
	for i, level := range [2]float64{head.Z0, head.Z1} {
		sum := new(big.Rat).SetFloat64(level)
		if sum == nil {
			return none, none, false
		}
		exact := false
		if z[i], exact = sum.Add(sum, shared.Shift).Float64(); !exact {
			return none, none, false
		}
	}
	if z[0] != rod.Z1 || z[1] <= z[0] {
		return none, none, false
	}
	head.Frame, head.Xform, head.Z0, head.Z1 = rod.Frame, rod.Xform, z[0], z[1]
	head.Z0Denoted, head.Z1Denoted = prismplacement.LevelDenotation{}, prismplacement.LevelDenotation{}
	return rod, head, true
}
