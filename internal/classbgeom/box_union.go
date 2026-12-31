package classbgeom

import (
	"cmp"
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// CornerUnion unites X with a rectangular prism Y that overlaps it at a corner or along an edge
// (agent-docs/prism-boolean-design.md Part G §3 "Corner union"). The result is X's faces outside Y's box and Y's faces
// outside X's material. Y may have holes, each proven outside X. It tries the operands both ways. ok=false is a miss,
// and only cancellation is an error.
func CornerUnion(ctx context.Context, a, b topo.Payload, placement r3.Transform) (topo.Payload, bool, error) {
	for _, pair := range [][2]topo.Payload{{a, b}, {b, a}} {
		// flush admits a wall plane the tool shares with a face apart from it, such as two ears on one plate.
		cp, ok, err := admitPair(ctx, pair[0], pair[1], placement, 0, lifts{holed: true, flush: true})
		if err != nil {
			return nil, false, err
		}
		if !ok || cp.slanted || cp.flush[0] || cp.flush[1] {
			continue
		}
		out, err := cornerUnion(ctx, cp)
		if err == nil {
			return out, true, nil
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, false, ctxErr
		}
	}
	return nil, false, nil
}

func cornerUnion(ctx context.Context, cp Pair) (breprecord.Payload, error) {
	if cp.y.Z0Delta != 0 || cp.y.Z1Delta != 0 {
		return breprecord.Payload{}, errCBMiss
	}
	if outside, err := holesOutside(cp); err != nil || !outside {
		return breprecord.Payload{}, errCBMiss
	}
	b, err := newBoxCut(ctx, cp)
	if err != nil {
		return breprecord.Payload{}, err
	}
	b.union = true
	out, err := b.trimTarget(ctx, cp)
	if err != nil {
		return breprecord.Payload{}, err
	}
	if err := b.trimTool(ctx, cp, &out); err != nil {
		return breprecord.Payload{}, err
	}
	out.AssignRoles()
	return out, nil
}

// holesOutside proves every hole of the tool outside X. A hole's swept box that meets no face box of X lies wholly
// inside X's material or wholly outside it, and it lies outside where it also reaches beyond the box of X's faces.
func holesOutside(cp Pair) (bool, error) {
	var faces []Box3
	for _, f := range cp.faces {
		box, err := f.box()
		if err != nil {
			return false, err
		}
		faces = append(faces, box)
	}
	for _, hole := range cp.tool.Profile.Holes {
		tool := cp.tool
		tool.Profile = momentinput.Profile{Outer: hole}
		tube, err := tool.tube()
		if err != nil {
			return false, err
		}
		if slices.ContainsFunc(faces, func(f Box3) bool { return !f.Apart(tube) }) {
			return false, nil
		}
		// Apart from every face box along some axis, and beyond all of them along one.
		beyond := false
		for axis := range 3 {
			below, above := true, true
			for _, f := range faces {
				below = below && tube.Lo[axis].Cmp(f.Lo[axis]) < 0
				above = above && tube.Hi[axis].Cmp(f.Hi[axis]) > 0
			}
			beyond = beyond || below || above
		}
		if !beyond {
			return false, nil
		}
	}
	return true, nil
}

// trimTool appends the tool's faces less the parts inside X, which b.traces bound on each box face.
func (b *boxCut) trimTool(ctx context.Context, cp Pair, out *breprecord.Payload) error {
	view, err := breprecord.OfPrism(cp.y)
	if err != nil {
		return errCBMiss
	}
	embeds, err := breprecord.Embeds(append([]breprecord.Face{cp.x.Faces[0]}, view.Faces...))
	if err != nil {
		return errCBMiss
	}
	for i, f := range view.Faces {
		if err := ctx.Err(); err != nil {
			return err
		}
		e := embeds[i+1]
		record := FaceRecord{Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1, Outward: f.Outward,
			Axis: e.Axis, Sign: e.Sign}
		side, d, slab, ok := b.side(record)
		if !ok || len(b.traces[side]) == 0 {
			out.Faces = append(out.Faces, f) // a hole's wall, or a box face that X does not reach
			continue
		}
		face, err := RestateSlabFace(b.budget, SlabFaceInput{Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1,
			Sweep: f.Sweep, Normal: f.Frame.N()}, e, [3]int{(d + 1) % 3, (d + 2) % 3, d}, [3]float64{1, 1, 1}, slab)
		if err != nil {
			return err
		}
		loops, err := b.remainder(side)
		if err != nil {
			return err
		}
		if len(loops) != 1 && len(face.Region.Holes) != 0 {
			return errCBMiss // which piece holds each hole is not decided here
		}
		for _, loop := range loops {
			region := momentinput.Profile{Outer: loop, Holes: face.Region.Holes}
			if err := prismcells.AuditMergeSection(b.budget, prismrecord.Payload{Profile: region}, region); err != nil {
				return err
			}
			next := breprecord.Face{Frame: b.frames[d], Region: &region, Outward: face.Outward,
				Z0: slab.Level, Z1: slab.Level, Sweep: face.Sweep}
			if f.Region != nil && e.Sign[2] < 0 {
				if next, err = b.against(next, d); err != nil {
					return err
				}
			}
			out.Faces = append(out.Faces, next)
		}
	}
	return nil
}

// against restates a cap in box frame d on the frame whose normal runs the other way. A cap keeps the sense of its
// source's sweep, because a rim of a straight wall reads its convexity from the way the cap's loop walks it
// (brepgeom.Convex).
func (b *boxCut) against(f breprecord.Face, d int) (breprecord.Face, error) {
	frame, err := r3.NewFrame(b.frames[d].Origin(), b.frames[d].V(), b.frames[d].U())
	if err != nil {
		return breprecord.Face{}, errCBMiss
	}
	side := -1
	if f.Outward {
		side = 1
	}
	own := brepgeom.Embed{Axis: [3]int{0, 1, 2}, Sign: [3]float64{1, 1, 1}}
	turned, err := RestateSlabFace(b.budget, SlabFaceInput{Region: f.Region, Z0: f.Z0, Z1: f.Z1}, own,
		[3]int{1, 0, 2}, [3]float64{1, 1, -1}, Slab{Level: f.Z0, Outward: side})
	if err != nil {
		return breprecord.Face{}, err
	}
	return breprecord.Face{Frame: frame, Region: &turned.Region, Outward: turned.Outward,
		Z0: turned.Level, Z1: turned.Level}, nil
}

// remainder is the outlines of a box face outside X: the face's four sides, split where X's patch ends on them, with
// the patch's own outline, less every segment the two share. The patch is one disk that reaches the sides (toolFace),
// so each outline left is a disk of its own. Points where two outlines would touch miss.
func (b *boxCut) remainder(side int) ([]sectionrecord.LoopRecord, error) {
	if _, err := b.toolFace(side, b.traces[side]); err != nil {
		return nil, err
	}
	d := side / 2
	u, v := (d+1)%3, (d+2)%3
	corner := func(a, z float64) boxPoint {
		var p boxPoint
		p[u], p[v], p[d] = a, z, b.box.Lo[d]
		if side%2 == 1 {
			p[d] = b.box.Hi[d]
		}
		return p
	}
	lo, hi := b.box.Lo, b.box.Hi
	corners := [4]boxPoint{corner(lo[u], lo[v]), corner(hi[u], lo[v]), corner(hi[u], hi[v]), corner(lo[u], hi[v])}
	edges := map[boxSpan]bool{}
	toggle := func(a, z boxPoint) {
		if slices.Compare(z[:], a[:]) < 0 {
			a, z = z, a
		}
		key := boxSpan{a, z}
		if edges[key] {
			delete(edges, key)
			return
		}
		edges[key] = true
	}
	for i, a := range corners {
		z := corners[(i+1)%4]
		along, across := u, v
		if i%2 == 1 {
			along, across = v, u
		}
		points := []boxPoint{a, z}
		for _, span := range b.traces[side] {
			for _, p := range [2]boxPoint{span.a, span.b} {
				if p[across] == a[across] {
					points = append(points, p)
				}
			}
		}
		slices.SortFunc(points, func(p, q boxPoint) int { return cmp.Compare(p[along], q[along]) })
		points = slices.Compact(points)
		for j := 1; j < len(points); j++ {
			toggle(points[j-1], points[j])
		}
	}
	for _, span := range b.traces[side] {
		if err := b.budget.Step(); err != nil {
			return nil, err
		}
		toggle(span.a, span.b)
	}
	return b.outlines(edges, u, v)
}

// outlines chains edges into loops, in the order of their least points.
func (b *boxCut) outlines(edges map[boxSpan]bool, u, v int) ([]sectionrecord.LoopRecord, error) {
	adjacent := map[boxPoint][]boxPoint{}
	var starts []boxPoint
	for e := range edges {
		adjacent[e.a] = append(adjacent[e.a], e.b)
		adjacent[e.b] = append(adjacent[e.b], e.a)
		starts = append(starts, e.a, e.b)
	}
	for _, next := range adjacent {
		if len(next) != 2 {
			return nil, errCBMiss
		}
		slices.SortFunc(next, func(p, q boxPoint) int { return slices.Compare(p[:], q[:]) })
	}
	slices.SortFunc(starts, func(p, q boxPoint) int { return slices.Compare(p[:], q[:]) })
	var loops []sectionrecord.LoopRecord
	for _, start := range starts {
		if _, open := adjacent[start]; !open {
			continue
		}
		var points []sectionrecord.Point2
		prev, p := start, start
		for {
			if err := b.budget.Step(); err != nil {
				return nil, err
			}
			next := adjacent[p]
			delete(adjacent, p)
			points = append(points, sectionrecord.Point2{U: p[u], V: p[v]})
			if next[0] != prev || p == start && prev == start {
				prev, p = p, next[0]
			} else {
				prev, p = p, next[1]
			}
			if p == start {
				break
			}
		}
		loops = append(loops, counterclockwise(points))
	}
	return loops, nil
}

// side is the box face a flat tool face lies on: its index in traces, its axis and its slab. A hole's wall lies on none.
func (b *boxCut) side(f FaceRecord) (int, int, Slab, bool) {
	for d := range 3 {
		slab, ok := Across(AcrossFace{Planar: f.Region != nil, Wall: f.Wall, Z0: f.Z0, Outward: f.Outward,
			Axis: f.Axis, Sign: f.Sign}, d)
		if !ok {
			continue
		}
		switch slab.Level {
		case b.box.Lo[d]:
			return 2 * d, d, slab, true
		case b.box.Hi[d]:
			return 2*d + 1, d, slab, true
		}
	}
	return 0, 0, Slab{}, false
}

// clearHoles takes out of region the holes whose box is strictly apart from the rectangle [lo, hi]: the rectangle's
// cut cannot reach them, and sketch cannot tell which side of an operand a loop lies on that the operand never touches.
func clearHoles(region momentinput.Profile, loU, hiU, loV, hiV float64) (momentinput.Profile, []sectionrecord.LoopRecord, error) {
	rat := proofarith.FloatRat
	rect := Box2{Lo: [2]*big.Rat{rat(loU), rat(loV)}, Hi: [2]*big.Rat{rat(hiU), rat(hiV)}}
	out := momentinput.Profile{Outer: region.Outer}
	var kept []sectionrecord.LoopRecord
	for _, hole := range region.Holes {
		apart := true
		for _, seg := range hole.Segments {
			box, err := SegmentBox(seg)
			if err != nil {
				return momentinput.Profile{}, nil, err
			}
			apart = apart && (box.Hi[0].Cmp(rect.Lo[0]) < 0 || box.Lo[0].Cmp(rect.Hi[0]) > 0 ||
				box.Hi[1].Cmp(rect.Lo[1]) < 0 || box.Lo[1].Cmp(rect.Hi[1]) > 0)
		}
		if apart {
			kept = append(kept, hole)
		} else {
			out.Holes = append(out.Holes, hole)
		}
	}
	return out, kept, nil
}
