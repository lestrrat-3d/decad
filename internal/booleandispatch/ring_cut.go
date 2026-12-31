package booleandispatch

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// ringCut is a Cut of a prism by a tube that runs through it (agent-docs/prism-boolean-design.md Part L §4 "A tube
// through a prism"). The tube's section is one circle with one circular hole, so the Cut is two solids: a less the outer
// disk, and the part of a inside the hole. Both are exact prisms, kept in one record of solids that are apart. Ordinary
// leaves the pair to the mesh path, which is also the shape that a later operation reads.
func ringCut(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if op != meshbool.OpCut || !hooks.Inset || hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil || MeshOnly(ctx) {
		return nil, false, nil
	}
	target, ok := a.Payload.(prismrecord.Payload)
	if !ok {
		return nil, false, nil
	}
	tool, ok := b.Payload.(prismrecord.Payload)
	if !ok || !revolveseat.ExactPrism(tool) || tool.Frame != target.Frame || tool.Xform != target.Xform ||
		!covers(tool, target) {
		return nil, false, nil
	}
	disk, hole, gap, ok := ringDisks(tool.Profile)
	if !ok || !(gap > gaptol.Reach(ctx)) || !namesApart(a) || !namesApart(b) {
		return nil, false, nil
	}
	scratch := env
	scratch.Alloc = revolveboretess.ScratchAlloc{}
	pieces := make([]*topo.Body, 2)
	for i, piece := range []struct {
		op      meshbool.OperationKind
		section momentinput.Profile
	}{{meshbool.OpCut, disk}, {meshbool.OpIntersect, hole}} {
		with := tool
		with.Profile, with.Walks, with.Carriers, with.BlendCarriers = piece.section, nil, nil, nil
		body, ok, err := prismPair(ctx, piece.op, scratch, prismrecord.OwnedPayload(a), with, hooks)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, false, ctxErr
		}
		if err != nil || !ok {
			return nil, false, nil //nolint:nilerr // the mesh path takes the pair, and reports what it refuses
		}
		if _, prism := body.Payload.(prismrecord.Payload); !prism {
			return nil, false, nil
		}
		// The record keeps each solid's face names, so they are attached before it is made.
		if err := boolupstream.Attach(ctx, op, body, a, b); err != nil {
			return nil, false, err
		}
		pieces[i] = body
	}
	if !disksInside(target.Profile, pieces[0].Payload, pieces[1].Payload) {
		return nil, false, nil
	}
	body, ok, err := apartrecord.Join(ctx, env, pieces, gap)
	if err != nil || !ok {
		return nil, false, err
	}
	*hooks.Partial = true
	return body, true, nil
}

// disksInside reports that both disks lie inside the target's section, clear of its walls: the first solid is the target
// with one more hole, and the second is one whole circle. A tube that crosses a wall clips a disk, and the faces of the
// record and of the mesh Boolean then do not pair one to one.
func disksInside(target momentinput.Profile, main, island topo.Payload) bool {
	m, okMain := main.(prismrecord.Payload)
	i, okIsland := island.(prismrecord.Payload)
	if !okMain || !okIsland || len(m.Profile.Holes) != len(target.Holes)+1 ||
		len(m.Profile.Outer.Segments) != len(target.Outer.Segments) ||
		len(i.Profile.Holes) != 0 || len(i.Profile.Outer.Segments) != 1 {
		return false
	}
	c, ok := i.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	return ok && math.Abs(c.TEnd-c.TStart) == 1
}

// namesApart reports that no two faces of b share a name, so each face of a result can be told by the names it takes
// from b (cutshape.Pair).
func namesApart(b *topo.Body) bool {
	seen := map[provenance.Ref]bool{}
	for _, f := range topobuild.Faces(b) {
		for _, ref := range f.AllOrigins() {
			if seen[ref] {
				return false
			}
			seen[ref] = true
		}
	}
	return true
}

// covers reports that the tool's levels hold the target's between them. Both are on one frame and placement.
func covers(tool, target prismrecord.Payload) bool {
	z0, z1 := target.DenotedZ0(), target.DenotedZ1()
	return z0 != nil && z1 != nil && tool.DenotedZ0().Cmp(z0) <= 0 && tool.DenotedZ1().Cmp(z1) >= 0
}

// ringDisks are the two disks of a section that is one whole circle with one whole circular hole: the outer circle's and
// the hole's. gap is a proven distance between a point outside the first and one inside the second.
func ringDisks(p momentinput.Profile) (disk, hole momentinput.Profile, gap float64, ok bool) {
	if len(p.Holes) != 1 || len(p.Outer.Segments) != 1 || len(p.Holes[0].Segments) != 1 {
		return disk, hole, 0, false
	}
	outer, okOuter := p.Outer.Segments[0].(sectionrecord.CircleSeg)
	inner, okInner := p.Holes[0].Segments[0].(sectionrecord.CircleSeg)
	if !okOuter || !okInner || !outer.CCW || outer.TStart != 0 || outer.TEnd != 1 ||
		inner.CCW || inner.TStart != 1 || inner.TEnd != 0 {
		return disk, hole, 0, false
	}
	// The distance of the centers is at most the sum of its two legs.
	off := proofbound.AbsSumUpper(math.Nextafter(math.Abs(outer.Center.U-inner.Center.U), math.Inf(1)),
		math.Nextafter(math.Abs(outer.Center.V-inner.Center.V), math.Inf(1)))
	gap = math.Nextafter(outer.Radius.Base()-proofbound.AbsSumUpper(inner.Radius.Base(), off), math.Inf(-1))
	inner.CCW, inner.TStart, inner.TEnd = true, 0, 1
	disk = momentinput.Profile{Outer: p.Outer}
	hole = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{inner}}}
	return disk, hole, gap, true
}
