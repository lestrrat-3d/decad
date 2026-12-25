package surfacetrim

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/patchchain"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// CutFunc removes block from target and returns the uncommitted result, whose
// faces are minted under ref. An empty result is ErrDegenerate.
type CutFunc func(ctx context.Context, target, block *topo.Body, ref provenance.Producer) (*topo.Body, error)

// planeMargin is how far, relative to the largest coordinate read, the
// target's bounds box is grown before its section by the sheet's plane is read.
//
// readPlane inverts the sheet's placement M and frame F by their transposes. r3
// admits axes whose lengths and dot products are 1e-9 off, so MᵀM and FᵀF are
// each within 4.01e-9 of the identity, the squares of those offsets included.
// R is the largest coordinate or bound read, so a point of the box grown by its
// bound has coordinates of at most 2R. It is then about 3√3·R at most from the
// placement's translation and 4√3·R from the frame's origin, and its reading is
// off by at most 7√3·4.01e-9·R, below 4.9e-8·R with room for the margin's own
// share. Dropping a doubled corner costs margin/2 more. 2⁻²³·R exceeds both
// together by 1e-8·R, far above the rounding of the coordinates.
const planeMargin = 0x1p-23

// splitPlane is Split's arm for a PatchProfile sheet that lies at any angle to
// a solid target (agent-docs/surface-intersection-design.md §3.6). Each piece
// is the target less one private block that has the sheet's plane as a face and
// holds the whole target on that side. Both blocks carry the sheet's own frame
// and placement, so both pieces end on one plane. handled is false for any
// other pair. The piece behind the sheet's normal comes first. used is the
// number of producers the pieces and the blocks take.
func splitPlane(ctx context.Context, budget *proofbound.WorkBudget, env topo.Env,
	target, tool *topo.Body, cut CutFunc) (_ []*topo.Body, used provenance.Producer, handled bool, _ error) {
	sheet, ok := tool.Payload.(patchchain.Payload)
	if !ok || target.Kind != topo.BodySolid || !target.Solid {
		return nil, 0, false, nil
	}
	view := sheet.Prism()
	reading, err := readPlane(target, view)
	if err != nil {
		return nil, 0, true, err
	}
	section := view
	section.Profile = momentinput.Profile{Outer: closedLines(reading.section)}
	section.Walks = nil
	covers, err := prismcells.SheetCovers(ctx, budget, prismcells.SurfaceOperandOf(view), prismcells.SurfaceOperandOf(section))
	if err != nil {
		return nil, 0, true, err
	}
	if !covers {
		return nil, 0, true, fmt.Errorf(
			`%w: Split by a plane needs a sheet with no hole that reaches past the section of the target's bounding box on every side`,
			decaderr.ErrUnsupported)
	}
	block := section
	block.Profile = momentinput.Profile{Outer: closedLines(reading.block)}
	ahead, behind := block, block
	ahead.Z1, behind.Z0 = reading.height, -reading.height
	pieces := make([]*topo.Body, 2)
	for i, removed := range [2]prismrecord.Payload{ahead, behind} {
		if err := budget.Step(); err != nil {
			return nil, 0, true, err
		}
		n := provenance.Producer(i)
		body, err := prismrecord.Build(ctx, topo.Env{Doc: env.Doc, Ref: env.Ref + 2 + n, Alloc: env.Alloc}, removed, freeform.NewFreeformWork())
		if err != nil {
			return nil, 0, true, err
		}
		if pieces[i], err = cut(ctx, target, body, env.Ref+n); err != nil {
			return nil, 0, true, err
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, 0, true, err
	}
	return pieces, 4, true, nil
}

// planeReading is the target's bounds box read in a sheet's own coordinates.
type planeReading struct {
	section []sectionrecord.Point2 // the plane's section of the grown box, counter-clockwise
	block   []sectionrecord.Point2 // a rectangle that holds the whole box, seen along the normal
	height  float64                // more than the box reaches on either side of the plane
}

// readPlane reads target's bounds box in the coordinates of sheet. A plane that
// misses the box is ErrDegenerate.
func readPlane(target *topo.Body, sheet prismrecord.Payload) (planeReading, error) {
	box, bound := target.Bounds, target.Bounds.Bound.Base()
	inverse, err := sheet.Xform.Inverse()
	if err != nil {
		return planeReading{}, fmt.Errorf(`%w: the split sheet's placement has no inverse`, decaderr.ErrUnsupported)
	}
	local := func(v r3.Vec) r3.Vec { return sheet.Frame.ToLocal(inverse.Apply(v)) }
	reach := bound
	for _, v := range []r3.Vec{box.Min, box.Max, sheet.Frame.Origin(), sheet.Xform.Translation(), local(box.Min), local(box.Max)} {
		reach = max(reach, math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
	}
	margin := reach * planeMargin
	grow := bound + margin
	if proofbound.IsNonFinite(reach) || !(margin > 0) {
		return planeReading{}, fmt.Errorf(`%w: the split target's bounds are not finite`, decaderr.ErrUnsupported)
	}
	ends := [2]r3.Vec{box.Min.Sub(r3.Vec{X: grow, Y: grow, Z: grow}), box.Max.Add(r3.Vec{X: grow, Y: grow, Z: grow})}
	var corners [8]r3.Vec
	lo, hi := r3.Vec{X: math.Inf(1), Y: math.Inf(1), Z: math.Inf(1)}, r3.Vec{X: math.Inf(-1), Y: math.Inf(-1), Z: math.Inf(-1)}
	for i := range corners {
		c := local(r3.Vec{X: ends[i&1].X, Y: ends[i>>1&1].Y, Z: ends[i>>2&1].Z})
		corners[i] = c
		lo = r3.Vec{X: min(lo.X, c.X), Y: min(lo.Y, c.Y), Z: min(lo.Z, c.Z)}
		hi = r3.Vec{X: max(hi.X, c.X), Y: max(hi.Y, c.Y), Z: max(hi.Z, c.Z)}
	}
	if !(lo.Z < 0 && hi.Z > 0) {
		return planeReading{}, fmt.Errorf(`%w: the tool separates no part of the target`, decaderr.ErrDegenerate)
	}
	var points []sectionrecord.Point2
	for i, a := range corners {
		for _, bit := range [3]int{1, 2, 4} {
			b := corners[i|bit]
			if i&bit != 0 || (a.Z < 0) == (b.Z < 0) {
				continue
			}
			p := a.Add(b.Sub(a).Scale(a.Z / (a.Z - b.Z)))
			at := sectionrecord.Point2{U: p.X, V: p.Y}
			// The plane may pass through a corner, which two box edges then report. Dropping one of two points this
			// close moves the outline by less than the box was grown.
			if !slices.ContainsFunc(points, func(q sectionrecord.Point2) bool { return math.Hypot(q.U-at.U, q.V-at.V) <= margin/2 }) {
				points = append(points, at)
			}
		}
	}
	if len(points) < 3 {
		return planeReading{}, fmt.Errorf(`%w: the split plane only grazes the target's bounding box`, decaderr.ErrUnsupported)
	}
	// The section of a box is convex, so the angle about its middle orders its corners.
	var mid sectionrecord.Point2
	for _, p := range points {
		mid.U += p.U / float64(len(points))
		mid.V += p.V / float64(len(points))
	}
	slices.SortFunc(points, func(p, q sectionrecord.Point2) int {
		return cmp.Compare(math.Atan2(p.V-mid.V, p.U-mid.U), math.Atan2(q.V-mid.V, q.U-mid.U))
	})
	// Whole numbers keep the blocks' own coordinates short. The pad keeps every other face of a block off the target.
	pad := 1 + hi.Sub(lo).Len()/8
	u0, v0, u1, v1 := math.Floor(lo.X-pad), math.Floor(lo.Y-pad), math.Ceil(hi.X+pad), math.Ceil(hi.Y+pad)
	return planeReading{
		section: points,
		block:   []sectionrecord.Point2{{U: u0, V: v0}, {U: u1, V: v0}, {U: u1, V: v1}, {U: u0, V: v1}},
		height:  math.Ceil(max(-lo.Z, hi.Z) + pad),
	}, nil
}

// closedLines is the loop of whole lines through points in order.
func closedLines(points []sectionrecord.Point2) sectionrecord.LoopRecord {
	loop := sectionrecord.LoopRecord{Segments: make([]sectionrecord.CurveSegment, len(points))}
	for i, p := range points {
		loop.Segments[i] = sectionrecord.LineSeg{Start: p, End: points[(i+1)%len(points)], TEnd: 1}
	}
	return loop
}
