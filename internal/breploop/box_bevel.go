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
	outer := map[int]bool{}
	touched := map[int]int{}
	for _, key := range boxEdges(box) {
		i, ok := selected[key]
		if !ok {
			return none, nil, false, nil
		}
		outer[i] = true
		for _, ui := range btopo.Edges[s.Match(i)] {
			touched[btopo.Uses[ui].Face]++
		}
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
	bevel, ok, err := bevelOf(out, sides, s.State.Setback.Dc, reference)
	if err != nil || !ok || !bevel.Fits() {
		return none, nil, false, err
	}
	if s.State.Setback.DcDelta != 0 {
		return none, nil, true, fmt.Errorf(`%w: the chamfer of a box's twelve outer edges needs an exact millimetre setback`, decaderr.ErrUnsupported)
	}
	if !bevel.Exact() {
		return none, nil, true, fmt.Errorf(`%w: a corner of the chamfer of a box's twelve outer edges is not exactly representable`, decaderr.ErrUnsupported)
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

func emptyBox() [3][2]float64 {
	inf := math.Inf(1)
	return [3][2]float64{{inf, -inf}, {inf, -inf}, {inf, -inf}}
}

func include(box *[3][2]float64, p [3]float64) {
	for k, x := range p {
		box[k][0], box[k][1] = min(box[k][0], x), max(box[k][1], x)
	}
}

func boxEdges(box [3][2]float64) []brepgeom.EdgeKey {
	out := make([]brepgeom.EdgeKey, 0, 12)
	for axis := range 3 {
		b, c := (axis+1)%3, (axis+2)%3
		for sides := range 4 {
			var p, q [3]float64
			p[axis], q[axis] = box[axis][0], box[axis][1]
			p[b], p[c] = box[b][sides&1], box[c][sides>>1]
			q[b], q[c] = p[b], p[c]
			out = append(out, brepgeom.LineKey(p, q))
		}
	}
	return out
}

// bevelOf reads the box from its six side faces, whose corners it states in
// the reference frame of bp itself. ok is false where a side's outline is not
// four lines between the box's own corners.
func bevelOf(bp breprecord.Payload, sides []int, d float64, reference r3.Frame) (breprecord.BoxBevel, bool, error) {
	embeds, err := breprecord.Embeds(bp.Faces)
	if err != nil {
		return breprecord.BoxBevel{}, false, nil //nolint:nilerr // a record with no common frame holds no box
	}
	out := breprecord.BoxBevel{Box: emptyBox(), D: d, Named: named(bp, reference)}
	corners := map[int][][3]float64{}
	for _, fi := range sides {
		f := bp.Faces[fi]
		if len(f.Region.Outer.Segments) != 4 {
			return out, false, nil
		}
		for _, seg := range f.Region.Outer.Segments {
			line, ok := seg.(sectionrecord.LineSeg)
			if !ok {
				return out, false, nil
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
					return out, false, nil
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
	return out, found == 1<<6-1, nil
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

// insetSides moves each side's outline in by the setback. The four corners
// are exact by bevel.Exact.
func insetSides(bp *breprecord.Payload, bevel breprecord.BoxBevel) error {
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
