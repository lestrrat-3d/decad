package classbgeom

import (
	"cmp"
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// The box crossing reach uses the same exact triple on both sides of every
// cut edge (prism-boolean-design Part G §3, Box crossing a BRep edge).
type boxPoint = [3]float64
type boxSpan struct{ a, b boxPoint }

type boxCut struct {
	budget *proofbound.WorkBudget
	box    prismplacement.Box
	frames [3]r3.Frame       // normal d, horizontal d+1, vertical d+2, cyclically
	traces [6][]boxSpan      // low and high faces for each axis
	exits  map[boxPoint]bool // crossing a box edge in increasing order leaves X
	union  bool              // the corner union, which needs no box corner inside X
}

func crossBox(ctx context.Context, cp Pair) (breprecord.Payload, error) {
	b, err := newBoxCut(ctx, cp)
	if err != nil {
		return breprecord.Payload{}, err
	}
	out, err := b.trimTarget(ctx, cp)
	if err != nil {
		return breprecord.Payload{}, err
	}
	for side, edges := range b.traces {
		if len(edges) == 0 {
			continue
		}
		face, err := b.toolFace(side, edges)
		if err != nil {
			return breprecord.Payload{}, err
		}
		out.Faces = append(out.Faces, face)
	}
	out.AssignRoles()
	return out, nil
}

func newBoxCut(ctx context.Context, cp Pair) (*boxCut, error) {
	// The corner union proves a tool's holes clear of the target, so the box is the outer rectangle's.
	outer := cp.y
	outer.Profile.Holes = nil
	box, ok := outer.ExactBoxInFrame(cp.ref)
	if !ok || len(cp.x.LoopBands) != 0 || cp.x.InsetRim || cp.x.CarrierCharge != 0 {
		return nil, errCBMiss
	}
	b := &boxCut{budget: proofbound.NewWorkBudget(ctx), box: box, exits: make(map[boxPoint]bool)}
	axes := [3]r3.Vec{cp.ref.U(), cp.ref.V(), cp.ref.N()}
	for d := range 3 {
		u, v := axes[(d+1)%3], axes[(d+2)%3]
		frame, err := r3.NewFrame(cp.ref.Origin(), u, v)
		if err != nil || frame.U() != u || frame.V() != v || frame.N() != axes[d] {
			return nil, errCBMiss
		}
		b.frames[d] = frame
	}
	return b, nil
}

// trimTarget returns the target's faces outside the tool's box, and records in b.traces the edges that bound the
// target's material on each box face.
func (b *boxCut) trimTarget(ctx context.Context, cp Pair) (breprecord.Payload, error) {
	tube, err := cp.tool.tube()
	if err != nil {
		return breprecord.Payload{}, err
	}
	out := breprecord.Payload{Xform: cp.x.Xform}
	for i, f := range cp.x.Faces {
		if err := b.budget.Step(); err != nil {
			return breprecord.Payload{}, err
		}
		if f.Z0Delta != 0 || f.Z1Delta != 0 {
			return breprecord.Payload{}, errCBMiss
		}
		bounds, err := cp.faces[i].box()
		if err != nil {
			return breprecord.Payload{}, err
		}
		if bounds.Apart(tube) {
			out.Faces = append(out.Faces, f)
			continue
		}
		if err := b.trim(ctx, cp, i, &out); err != nil {
			return breprecord.Payload{}, err
		}
	}
	if err := b.closeEdges(); err != nil {
		return breprecord.Payload{}, err
	}
	return out, nil
}

// trim cuts one finite target face. A wall can be restated as a rectangle
// only when it has no side splits and lies on a coordinate plane.
func (b *boxCut) trim(ctx context.Context, cp Pair, i int, out *breprecord.Payload) error {
	f, r := cp.x.Faces[i], cp.faces[i]
	if len(f.Side0)+len(f.Side1) != 0 || !AxisAligned(r.loops()) {
		return errCBMiss
	}
	for d := range 3 {
		slab, ok := Across(AcrossFace{Planar: f.Planar(), Wall: f.Wall, Z0: f.Z0, Outward: f.Outward, Axis: r.Axis, Sign: r.Sign}, d)
		if !ok {
			continue
		}
		if slab.Level <= b.box.Lo[d] || slab.Level >= b.box.Hi[d] {
			return errCBMiss
		}
		u, v := (d+1)%3, (d+2)%3
		face, err := RestateSlabFace(b.budget, SlabFaceInput{Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1,
			Sweep: f.Sweep, Normal: f.Frame.N()}, cp.embeds[i], [3]int{u, v, d}, [3]float64{1, 1, 1}, slab)
		if err != nil {
			return err
		}
		lo, hi := b.box.Lo, b.box.Hi
		tool := momentinput.Profile{Outer: rectLoop([]sectionrecord.Point2{
			{U: lo[u], V: lo[v]}, {U: hi[u], V: lo[v]}, {U: hi[u], V: hi[v]}, {U: lo[u], V: hi[v]},
		})}
		var holes []sectionrecord.LoopRecord
		if b.union {
			if face.Region, holes, err = clearHoles(face.Region, lo[u], hi[u], lo[v], hi[v]); err != nil {
				return err
			}
		}
		regions, err := b.cutRegions(ctx, face.Region, tool)
		if err != nil {
			return err
		}
		if len(holes) != 0 {
			if len(regions) != 1 {
				return errCBMiss // which piece holds each hole is not decided here
			}
			regions[0].Holes = append(regions[0].Holes, holes...)
		}
		for _, region := range regions {
			if err := b.collect(region, d, slab); err != nil {
				return err
			}
			next := breprecord.Face{Frame: b.frames[d], Region: &region, Outward: face.Outward,
				Z0: slab.Level, Z1: slab.Level, Sweep: face.Sweep}
			if b.union && f.Planar() && f.Sweep == (r3.Vec{}) && r.Sign[2] < 0 {
				if next, err = b.against(next, d); err != nil {
					return err
				}
			}
			out.Faces = append(out.Faces, next)
		}
		return nil
	}
	return errCBMiss
}

func (b *boxCut) cutRegions(ctx context.Context, target, tool momentinput.Profile) ([]momentinput.Profile, error) {
	if err := prismcells.RequireRegionsWithinCap(b.budget, target, tool); err != nil {
		return nil, err
	}
	scene, cells, tags, delta, err := prismcells.CutCells(ctx, b.budget, target, tool, &prismcells.Reexpression{Identity: true})
	if err != nil {
		return nil, err
	}
	if delta.A != 0 || delta.B != 0 {
		return nil, errCBMiss
	}
	inX, inY, ok, err := prismcells.Classify(b.budget, tags, cells)
	if err != nil {
		return nil, err
	}
	if !ok {
		return nil, errCBMiss
	}
	for i := range inX {
		inX[i] = inX[i] && !inY[i]
	}
	merged, ok, err := prismcells.MergeRegionsExact(ctx, b.budget, scene, cells, inX)
	if err != nil {
		return nil, err
	}
	if !ok || merged.CutDelta != 0 || merged.CurvedCut {
		return nil, errCBMiss
	}
	return merged.Regions, nil
}

// collect reads the actual retained edges. No input edge can lie on a tool
// plane: the adjacent planar face would have failed B8. A curved wall whose
// box reaches the tool is excluded by trim.
func (b *boxCut) collect(region momentinput.Profile, d int, slab Slab) error {
	u, v := (d+1)%3, (d+2)%3
	point := func(p sectionrecord.Point2) boxPoint {
		var q boxPoint
		q[u], q[v], q[d] = p.U, p.V, slab.Level
		return q
	}
	for _, loop := range append([]sectionrecord.LoopRecord{region.Outer}, region.Holes...) {
		for _, seg := range loop.Segments {
			if err := b.budget.Step(); err != nil {
				return err
			}
			line, ok := seg.(sectionrecord.LineSeg)
			if !ok {
				continue
			}
			if !((line.TStart == 0 && line.TEnd == 1) || (line.TStart == 1 && line.TEnd == 0)) {
				return errCBMiss
			}
			a, z := point(line.Start), point(line.End)
			for _, k := range []int{u, v} {
				if a[k] != z[k] {
					continue
				}
				side := 2 * k
				if a[k] == b.box.Hi[k] {
					side++
				} else if a[k] != b.box.Lo[k] {
					continue
				}
				along := 3 - k - d
				if b.union && (max(a[along], z[along]) < b.box.Lo[along] || min(a[along], z[along]) > b.box.Hi[along]) {
					continue // an earlier union's notch in the same plane, clear of this box
				}
				for _, p := range []boxPoint{a, z} {
					if p[along] < b.box.Lo[along] || p[along] > b.box.Hi[along] {
						return errCBMiss
					}
					if p[along] == b.box.Lo[along] || p[along] == b.box.Hi[along] {
						exit := slab.Outward > 0
						if old, seen := b.exits[p]; seen && old != exit {
							return errCBMiss
						}
						b.exits[p] = exit
					}
				}
				b.traces[side] = append(b.traces[side], boxSpan{a, z})
			}
		}
	}
	return nil
}

// closeEdges walks all twelve box edges. B8 excludes contact at a corner
// and crossing a target edge, so each hit crosses one target face. Uncut
// edges transfer the known inside state to their other endpoint.
func (b *boxCut) closeEdges() error {
	type edge struct {
		lo, hi boxPoint
		a, z   int
	}
	var pending []edge
	inside := map[boxPoint]bool{}
	set := func(p boxPoint, in bool) bool {
		if old, seen := inside[p]; seen {
			return old == in
		}
		inside[p] = in
		return true
	}
	bounds := [2]boxPoint{b.box.Lo, b.box.Hi}
	add := func(a, z int, p, q boxPoint) {
		span := boxSpan{p, q}
		b.traces[a] = append(b.traces[a], span)
		b.traces[z] = append(b.traces[z], span)
	}
	for d := range 3 {
		u, v := (d+1)%3, (d+2)%3
		for i := range 2 {
			for j := range 2 {
				lo := b.box.Lo
				lo[u], lo[v] = bounds[i][u], bounds[j][v]
				hi := lo
				hi[d] = b.box.Hi[d]
				a, z := 2*u+i, 2*v+j
				var hits []boxPoint
				for p := range b.exits {
					if err := b.budget.Step(); err != nil {
						return err
					}
					if p[u] == lo[u] && p[v] == lo[v] {
						hits = append(hits, p)
					}
				}
				if len(hits) == 0 {
					pending = append(pending, edge{lo, hi, a, z})
					continue
				}
				slices.SortFunc(hits, func(p, q boxPoint) int { return cmp.Compare(p[d], q[d]) })
				start, in := lo, b.exits[hits[0]]
				if !set(lo, in) {
					return errCBMiss
				}
				for _, p := range hits {
					if in != b.exits[p] {
						return errCBMiss
					}
					if in {
						add(a, z, start, p)
					}
					start, in = p, !in
				}
				if !set(hi, in) {
					return errCBMiss
				}
				if in {
					add(a, z, start, hi)
				}
			}
		}
	}
	for len(pending) > 0 {
		n := len(pending)
		rest := pending[:0]
		for _, e := range pending {
			in, known := inside[e.lo]
			if !known {
				in, known = inside[e.hi]
			}
			if !known {
				rest = append(rest, e)
				continue
			}
			if !set(e.lo, in) || !set(e.hi, in) {
				return errCBMiss
			}
			if in {
				add(e.a, e.z, e.lo, e.hi)
			}
		}
		if len(rest) == n {
			return errCBMiss
		}
		pending = rest
	}
	// A slot with every corner outside can pass right through the target.
	// Its subsequent cap chamfer keeps the tighter bound of the ordinary cut.
	if b.union {
		return nil
	}
	for _, in := range inside {
		if in {
			return nil
		}
	}
	return errCBMiss
}

// toolFace chains one disk by exact triples. A second cycle could enclose
// a hole, so it misses. At least one edge must lie on the box perimeter.
func (b *boxCut) toolFace(side int, edges []boxSpan) (breprecord.Face, error) {
	d := side / 2
	u, v := (d+1)%3, (d+2)%3
	adjacent := map[boxPoint][]boxPoint{}
	perimeter := false
	for _, e := range edges {
		if err := b.budget.Step(); err != nil {
			return breprecord.Face{}, err
		}
		adjacent[e.a] = append(adjacent[e.a], e.b)
		adjacent[e.b] = append(adjacent[e.b], e.a)
		for _, k := range []int{u, v} {
			if e.a[k] == e.b[k] && (e.a[k] == b.box.Lo[k] || e.a[k] == b.box.Hi[k]) {
				perimeter = true
			}
		}
	}
	if !perimeter {
		return breprecord.Face{}, errCBMiss
	}
	start := edges[0].a
	prev, p := edges[0].b, start
	var points []sectionrecord.Point2
	for range edges {
		if err := b.budget.Step(); err != nil {
			return breprecord.Face{}, err
		}
		next := adjacent[p]
		if len(next) != 2 {
			return breprecord.Face{}, errCBMiss
		}
		delete(adjacent, p)
		points = append(points, sectionrecord.Point2{U: p[u], V: p[v]})
		if next[0] == prev {
			prev, p = p, next[1]
		} else {
			prev, p = p, next[0]
		}
	}
	if p != start || len(points) < 4 {
		return breprecord.Face{}, errCBMiss
	}
	region := momentinput.Profile{Outer: counterclockwise(points)}
	if err := prismcells.AuditMergeSection(b.budget, prismrecord.Payload{Profile: region}, region); err != nil {
		return breprecord.Face{}, err
	}
	return breprecord.Face{Frame: b.frames[d], Region: &region, Z0: start[d], Z1: start[d], Outward: side%2 == 0}, nil
}

// counterclockwise is the loop through a rectilinear walk's points, wound counterclockwise.
func counterclockwise(points []sectionrecord.Point2) sectionrecord.LoopRecord {
	// At the bottom left corner the counterclockwise walk goes right.
	first := 0
	for i, q := range points {
		a := points[first]
		if q.V < a.V || q.V == a.V && q.U < a.U {
			first = i
		}
	}
	if points[(first+1)%len(points)].U <= points[first].U {
		slices.Reverse(points)
	}
	var loop sectionrecord.LoopRecord
	for i, a := range points {
		loop.Segments = append(loop.Segments, sectionrecord.LineSeg{Start: a, End: points[(i+1)%len(points)], TEnd: 1})
	}
	return loop
}
