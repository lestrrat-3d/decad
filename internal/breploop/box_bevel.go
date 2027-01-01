package breploop

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// BevelBox reads a chamfer selection that holds all twelve outer edges of a
// box (agent-docs/modify-design.md Part G §4.3d). The box is the extent of the
// record, and each of its twelve edges must be one selected edge of the record
// at its full length. It returns the record with those edges bevelled and the
// ordinals of the other selected edges. matched is false, with no error, where
// the selection does not hold such a box; an error with matched true refuses
// a box whose corners a float cannot hold.
func (s Selection) BevelBox(ctx context.Context) (breprecord.Payload, []int, bool, error) {
	return s.bevel(ctx, true)
}

// BevelBoxEdges is BevelBox for a selection that holds only outer edges of
// such a box, and not all twelve (agent-docs/modify-design.md Part G §4.3e).
func (s Selection) BevelBoxEdges(ctx context.Context) (breprecord.Payload, bool, error) {
	out, _, matched, err := s.bevel(ctx, false)
	return out, matched, err
}

func (s Selection) bevel(ctx context.Context, full bool) (breprecord.Payload, []int, bool, error) {
	none := breprecord.Payload{}
	bp, btopo := s.State.Payload, s.State.Topology
	if bp.BossShell != nil || bp.PocketShell != nil || bp.BoxBevel != nil || bp.InsetRim || bp.SectionDelta() != 0 || bp.AxialDelta() != 0 {
		return none, nil, false, nil
	}
	box := emptyBox()
	for _, u := range btopo.Uses {
		include(&box, u.DirFrom)
		include(&box, u.DirTo)
	}
	selected := map[brepgeom.EdgeKey]int{}
	for i := range s.Len() {
		if ei := s.Match(i); ei >= 0 {
			selected[btopo.Uses[btopo.Edges[ei][0]].Key] = i
		}
	}
	held := map[brepgeom.EdgeKey]int{}
	for ei, pair := range btopo.Edges {
		held[btopo.Uses[pair[0]].Key] = ei
	}
	outer := map[int]bool{}
	touched := map[int]int{}
	var bevelled [][2][3]float64
	for _, ends := range boxEdges(box) {
		key := brepgeom.LineKey(ends[0], ends[1])
		ei, found := held[key]
		i, picked := selected[key]
		if !found || (full && !picked) {
			return none, nil, false, nil
		}
		if picked {
			outer[i] = true
			bevelled = append(bevelled, ends)
		}
		for _, ui := range btopo.Edges[ei] {
			touched[btopo.Uses[ui].Face]++
		}
	}
	if !full && (len(outer) == 0 || len(outer) != s.Len() || len(outer) == 12) {
		return none, nil, false, nil
	}
	var sides, walls []int
	for fi, n := range touched {
		if n != 4 {
			return none, nil, false, nil
		}
		sides = append(sides, fi)
		if !bp.Faces[fi].Planar() {
			walls = append(walls, fi)
		}
	}
	if len(sides) != 6 {
		return none, nil, false, nil
	}
	slices.Sort(sides)
	slices.Sort(walls)
	reference := bp.Faces[0].Frame
	out, err := breprecord.RestateWalls(ctx, bp, walls)
	if err != nil {
		return none, nil, false, ctx.Err()
	}
	bevel, ok := bevelOf(out, sides, s.State.Setback.Dc, reference)
	if !ok || !bevel.Fits() {
		return none, nil, false, nil
	}
	if full {
		bevel.Edges = breprecord.AllEdges()
	} else if !markEdges(&bevel, reference, out.Faces[0].Frame, bevelled) {
		return none, nil, false, nil
	}
	if s.State.Setback.DcDelta != 0 {
		return none, nil, true, fmt.Errorf(`%w: the chamfer of a box's outer edges needs an exact millimetre setback`, decaderr.ErrUnsupported)
	}
	if !bevel.Exact() {
		return none, nil, true, fmt.Errorf(`%w: a corner of the chamfer of a box's outer edges is not exactly representable`, decaderr.ErrUnsupported)
	}
	if err := insetSides(&out, bevel); err != nil {
		return none, nil, true, err
	}
	out.BoxBevel = &bevel
	var rest []int
	for i := range s.Len() {
		if !outer[i] {
			rest = append(rest, s.Ordinals[i])
		}
	}
	return out, rest, true, nil
}

// markEdges marks the box edges with the given ends, which are stated in the
// coordinates of from, on bevel, whose box is stated in those of to. Restating
// a wall as a plane may turn the record's reference frame.
func markEdges(bevel *breprecord.BoxBevel, from, to r3.Frame, edges [][2][3]float64) bool {
	embeds, err := brepgeom.Embeds([]r3.Frame{to, from}, decaderr.ErrUnsupported)
	if err != nil {
		return false
	}
	e := embeds[1]
	for _, ends := range edges {
		p, q := e.Canon(ends[0][0], ends[0][1], ends[0][2]), e.Canon(ends[1][0], ends[1][1], ends[1][2])
		axis := -1
		var side [3]int
		for k := range 3 {
			switch {
			case p[k] != q[k]:
				axis = k
			case p[k] == bevel.Box[k][1]:
				side[k] = 1
			case p[k] != bevel.Box[k][0]:
				return false
			}
		}
		if axis < 0 {
			return false
		}
		bevel.Edges[axis][side[(axis+1)%3]][side[(axis+2)%3]] = true
	}
	return true
}

func emptyBox() [3][2]float64 {
	inf := math.Inf(1)
	return [3][2]float64{{inf, -inf}, {inf, -inf}, {inf, -inf}}
}

func include(box *[3][2]float64, p [3]float64) {
	for k, x := range p {
		box[k][0], box[k][1] = min(box[k][0], x), max(box[k][1], x)
	}
}

func boxEdges(box [3][2]float64) [][2][3]float64 {
	out := make([][2][3]float64, 0, 12)
	for axis := range 3 {
		b, c := (axis+1)%3, (axis+2)%3
		for sides := range 4 {
			var p, q [3]float64
			p[axis], q[axis] = box[axis][0], box[axis][1]
			p[b], p[c] = box[b][sides&1], box[c][sides>>1]
			q[b], q[c] = p[b], p[c]
			out = append(out, [2][3]float64{p, q})
		}
	}
	return out
}

// bevelOf reads the box from its six side faces, whose corners it states in
// the reference frame of bp itself. ok is false where a side's outline is not
// four lines between the box's own corners.
func bevelOf(bp breprecord.Payload, sides []int, d float64, reference r3.Frame) (breprecord.BoxBevel, bool) {
	embeds, err := breprecord.Embeds(bp.Faces)
	if err != nil {
		return breprecord.BoxBevel{}, false // a record with no common frame holds no box
	}
	out := breprecord.BoxBevel{Box: emptyBox(), D: d, Named: named(bp, reference)}
	corners := map[int][][3]float64{}
	for _, fi := range sides {
		f := bp.Faces[fi]
		if len(f.Region.Outer.Segments) != 4 {
			return out, false
		}
		for _, seg := range f.Region.Outer.Segments {
			line, ok := seg.(sectionrecord.LineSeg)
			if !ok {
				return out, false
			}
			for _, p := range [2]sectionrecord.Point2{line.Start, line.End} {
				c := embeds[fi].Canon(p.U, p.V, f.Z0)
				corners[fi] = append(corners[fi], c)
				include(&out.Box, c)
			}
		}
	}
	found := 0
	for _, fi := range sides {
		for _, c := range corners[fi] {
			for k, x := range c {
				if x != out.Box[k][0] && x != out.Box[k][1] {
					return out, false
				}
			}
		}
		axis := embeds[fi].Axis[2]
		side := 0
		if corners[fi][0][axis] == out.Box[axis][1] {
			side = 1
		}
		out.Faces[axis][side] = fi
		found |= 1 << (2*axis + side)
	}
	return out, found == 1<<6-1
}

// named gives each reference axis of bp the axis its bevels are named by: a
// world axis where the placed box lies along the world axes, and otherwise an
// axis of the receiver's own reference frame.
func named(bp breprecord.Payload, reference r3.Frame) [3]int {
	own := bp.Faces[0].Frame
	axes := [3]r3.Vec{own.U(), own.V(), own.N()}
	along := func(directions, targets [3]r3.Vec) ([3]int, bool) {
		var out [3]int
		for k, d := range directions {
			for j, t := range targets {
				switch d {
				case t:
					out[k] = j + 1
				case t.Scale(-1):
					out[k] = -(j + 1)
				}
			}
			if out[k] == 0 {
				return out, false
			}
		}
		return out, true
	}
	world := [3]r3.Vec{r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0), r3.NewVec(0, 0, 1)}
	placed := axes
	for k := range placed {
		placed[k] = bp.Xform.ApplyDir(placed[k])
	}
	if out, ok := along(placed, world); ok {
		return out
	}
	if out, ok := along(axes, [3]r3.Vec{reference.U(), reference.V(), reference.N()}); ok {
		return out
	}
	return [3]int{1, 2, 3}
}

// insetSides gives each side the outline the bevels leave it. Its corners are
// exact by bevel.Exact.
func insetSides(bp *breprecord.Payload, bevel breprecord.BoxBevel) error {
	if !bevel.Full() {
		return cutSides(bp, bevel)
	}
	embeds, err := breprecord.Embeds(bp.Faces)
	if err != nil {
		return err
	}
	for _, pair := range bevel.Faces {
		for _, fi := range pair {
			f := &bp.Faces[fi]
			e := embeds[fi]
			move := func(p sectionrecord.Point2) sectionrecord.Point2 {
				c := e.Canon(p.U, p.V, f.Z0)
				for i := range 2 {
					k := e.Axis[i]
					if c[k] == bevel.Box[k][0] {
						c[k] += bevel.D
					} else {
						c[k] -= bevel.D
					}
				}
				local := e.Local(c)
				return sectionrecord.Point2{U: local[0], V: local[1]}
			}
			region := momentinput.Profile{Holes: f.Region.Holes}
			for _, seg := range f.Region.Outer.Segments {
				line := seg.(sectionrecord.LineSeg) //nolint:forcetypeassert // bevelOf admitted four lines
				line.Start, line.End = move(line.Start), move(line.End)
				region.Outer.Segments = append(region.Outer.Segments, line)
			}
			f.Region = &region
		}
	}
	return nil
}

// cutSides rebuilds each side's outer loop from bevel.Outline, walked the way
// the receiver's loop is.
func cutSides(bp *breprecord.Payload, bevel breprecord.BoxBevel) error {
	embeds, err := breprecord.Embeds(bp.Faces)
	if err != nil {
		return err
	}
	for axis, pair := range bevel.Faces {
		for side, fi := range pair {
			f := &bp.Faces[fi]
			local := func(c [3]float64) sectionrecord.Point2 {
				p := embeds[fi].Local(c)
				return sectionrecord.Point2{U: p[0], V: p[1]}
			}
			var points []sectionrecord.Point2
			for _, s := range bevel.Outline(axis, side) {
				points = append(points, local(s.From))
			}
			var old []sectionrecord.Point2
			for _, seg := range f.Region.Outer.Segments {
				line := seg.(sectionrecord.LineSeg) //nolint:forcetypeassert // bevelOf admitted four lines
				if line.TStart > line.TEnd {
					old = append(old, line.End)
				} else {
					old = append(old, line.Start)
				}
			}
			if counterclockwise(points) != counterclockwise(old) {
				slices.Reverse(points)
			}
			region := momentinput.Profile{Holes: f.Region.Holes}
			for i, p := range points {
				region.Outer.Segments = append(region.Outer.Segments, sectionrecord.LineSeg{Start: p, End: points[(i+1)%len(points)], TEnd: 1})
			}
			f.Region = &region
		}
	}
	return nil
}

// counterclockwise is the walk direction of a convex polygon. It compares one
// turn's two products, which is exact for the axis and 45 degree sides here.
func counterclockwise(points []sectionrecord.Point2) bool {
	a, b, c := points[0], points[1], points[2]
	return (b.U-a.U)*(c.V-b.V) > (b.V-a.V)*(c.U-b.U)
}
