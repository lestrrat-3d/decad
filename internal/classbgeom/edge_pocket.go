package classbgeom

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// PocketTarget tries the coordinate origin for the late Cut described in
// prism-boolean-design Part G §3, Flanked pockets open across an edge.
// A profile corner may be exact here even if subtracting the plate's Z
// origin would round it. The plate itself must move without any rounding.
func PocketTarget(ctx context.Context, bp breprecord.Payload) (breprecord.Payload, bool) {
	if len(bp.Faces) == 0 || bp.Xform != r3.Identity() || bp.InsetRim || bp.CarrierCharge != 0 ||
		len(bp.LoopBands) != 0 || bp.BoxBevel != nil || bp.BossShell != nil || bp.PocketShell != nil {
		return breprecord.Payload{}, false
	}
	ref := bp.Faces[0].Frame
	if ref.U() != (r3.Vec{X: 1}) || ref.V() != (r3.Vec{Y: 1}) || ref.Origin().X != 0 || ref.Origin().Y != 0 {
		return breprecord.Payload{}, false
	}
	budget := proofbound.NewWorkBudget(ctx)
	out := breprecord.Payload{Xform: bp.Xform}
	for _, f := range bp.Faces {
		if budget.Step() != nil || f.Frame.Origin() != ref.Origin() || f.Delta != 0 || f.Z0Delta != 0 || f.Z1Delta != 0 ||
			f.WallLine != nil || f.Rounded != nil || f.Blend != "" || f.InsetWall || f.HasRimCuts() || f.CarrierDelta != 0 {
			return breprecord.Payload{}, false
		}
		g, err := r3.NewFrame(r3.Vec{}, f.Frame.U(), f.Frame.V())
		if err != nil || g.U() != f.Frame.U() || g.V() != f.Frame.V() || g.N() != f.Frame.N() {
			return breprecord.Payload{}, false
		}
		// A circular wall keeps its original XY carrier and rim coordinates.
		horizontal := g.U().Z == 0 && g.V().Z == 0
		if f.WallCarrier.Radius != 0 && !horizontal {
			return breprecord.Payload{}, false
		}
		loops := (FaceRecord{Wall: f.Wall, Region: f.Region}).loops()
		for _, loop := range loops {
			for _, seg := range loop.Segments {
				if budget.Step() != nil {
					return breprecord.Payload{}, false
				}
				if _, line := seg.(sectionrecord.LineSeg); !line {
					if _, arc := seg.(sectionrecord.ArcSeg); !arc || !horizontal {
						return breprecord.Payload{}, false
					}
				}
			}
		}
		moved, lo, hi, ok := ShiftedRecord(g, f.Frame, g, loops, f.Z0, f.Z1)
		if !ok {
			return breprecord.Payload{}, false
		}
		if f.Planar() {
			f.Region = &momentinput.Profile{Outer: moved[0], Holes: moved[1:]}
		} else {
			f.Wall = moved[0].Segments[0]
		}
		for _, side := range []*[]brepgeom.Split{&f.Side0, &f.Side1} {
			*side = slices.Clone(*side)
			for j, p := range *side {
				if p.ZDelta != 0 || budget.Step() != nil {
					return breprecord.Payload{}, false
				}
				_, v, _, exact := ShiftedRecord(g, f.Frame, g, nil, p.Z, p.Z)
				if !exact {
					return breprecord.Payload{}, false
				}
				(*side)[j].Z = v
			}
		}
		f.Frame, f.Z0, f.Z1 = g, lo, hi
		out.Faces = append(out.Faces, f)
	}
	return out, true
}

type pocketTooth struct {
	path []sectionrecord.Point2
	box  Box3
}

type pocketPatch struct {
	slab  SlabFace
	frame r3.Frame
}

type pocketCut struct {
	budget  *proofbound.WorkBudget
	faces   []Box3
	patches map[int]*pocketPatch
	bottom  float64
}

// EdgePockets cuts separated openings from the same lower front edge.
// The original pair remains available when a face or the body fails to build.
func EdgePockets(ctx context.Context, x breprecord.Payload, y prismrecord.Payload) (breprecord.Payload, bool) {
	cp, ok, err := admitPair(ctx, x, y, x.Xform, 0, lifts{byCircle: true, slantedTool: true})
	if err != nil || !ok || cp.axis != [3]int{1, 2, 0} || cp.sign != [3]float64{1, 1, 1} ||
		!cp.slanted || cp.y.Z0Delta != 0 || cp.y.Z1Delta != 0 || cp.y.Z0 >= cp.y.Z1 {
		return breprecord.Payload{}, false
	}
	c := pocketCut{budget: proofbound.NewWorkBudget(ctx), patches: make(map[int]*pocketPatch)}
	// The back joining the teeth must miss the entire solid. A local shelf
	// gives no such guarantee. Require a real face at this global lower bound.
	var base *big.Rat
	for _, f := range cp.faces {
		if c.budget.Step() != nil {
			return breprecord.Payload{}, false
		}
		box, err := f.box()
		if err != nil {
			return breprecord.Payload{}, false
		}
		c.faces = append(c.faces, box)
		if base == nil || proof.CmpRat(box.Lo[2], base) < 0 {
			base = box.Lo[2]
		}
	}
	if base == nil {
		return breprecord.Payload{}, false
	}
	if c.bottom, ok = base.Float64(); !ok {
		return breprecord.Payload{}, false
	}
	teeth := c.teeth(cp.y)
	if len(teeth) == 0 {
		return breprecord.Payload{}, false
	}
	out := breprecord.Payload{Xform: x.Xform}
	var entry float64
	for i, t := range teeth {
		front, floor := c.supports(cp, t.box)
		if front == nil || floor == nil || floor.slab.Level != c.bottom {
			return breprecord.Payload{}, false
		}
		a := front.slab.Level
		if !(cp.y.Z0 < a && a < cp.y.Z1) || i > 0 && a != entry {
			return breprecord.Payload{}, false
		}
		entry = a
		if !c.splice(front, t, 1, c.bottom) || !c.splice(floor, t, 0, entry) {
			return breprecord.Payload{}, false
		}
		out.Faces = appendPocket(out.Faces, t.path, cp.g, entry, cp.y.Z1)
	}
	for i, f := range x.Faces {
		if p := c.patches[i]; p != nil {
			f = breprecord.Face{Frame: p.frame, Region: &p.slab.Region, Z0: p.slab.Level, Z1: p.slab.Level, Sweep: p.slab.Sweep}
		}
		out.Faces = append(out.Faces, f)
	}
	out.AssignRoles()
	return out, true
}

// teeth clips a counterclockwise outline at the bottom. Both crossings
// must be inside vertical legs. Their U coordinates are already exact.
func (c *pocketCut) teeth(y prismrecord.Payload) []pocketTooth {
	var q []sectionrecord.Point2
	var end sectionrecord.Point2
	for _, seg := range y.Profile.Outer.Segments {
		l, ok := seg.(sectionrecord.LineSeg)
		if !ok || c.budget.Step() != nil {
			return nil
		}
		if l.TStart == 1 {
			l.Start, l.End = l.End, l.Start
		}
		if l.Start.V == c.bottom || len(q) > 0 && l.Start != end {
			return nil
		}
		q = append(q, l.Start)
		end = l.End
	}
	if len(q) == 0 || end != q[0] {
		return nil
	}
	var teeth []pocketTooth
	for j, p := range q {
		next := q[(j+1)%len(q)]
		if p.V > c.bottom || next.V < c.bottom {
			continue
		}
		if next.U != p.U {
			return nil
		}
		path := []sectionrecord.Point2{{U: p.U, V: c.bottom}}
		for i := 1; i <= len(q); i++ {
			if c.budget.Step() != nil {
				return nil
			}
			v := q[(j+i)%len(q)]
			if v.V < c.bottom {
				if v.U != path[len(path)-1].U {
					return nil
				}
				path = append([]sectionrecord.Point2{{U: v.U, V: c.bottom}}, path...)
				break
			}
			path = append(path, v)
		}
		if !flankedPocket(path) {
			return nil
		}
		lo, hi, roof := path[0].U, path[1].U, c.bottom
		for _, v := range path {
			lo = min(lo, v.U)
			hi = max(hi, v.U)
			roof = max(roof, v.V)
		}
		box := Box3{Lo: [3]*big.Rat{proof.FloatRat(y.Z0), proof.FloatRat(lo), proof.FloatRat(c.bottom)},
			Hi: [3]*big.Rat{proof.FloatRat(y.Z1), proof.FloatRat(hi), proof.FloatRat(roof)}}
		for _, t := range teeth {
			if c.budget.Step() != nil || !box.Apart(t.box) {
				return nil
			}
		}
		teeth = append(teeth, pocketTooth{path: path, box: box})
	}
	return teeth
}

// The opening and roof each have two vertices. Three more describe
// an outward pair of slopes strictly between them, on either leg.
func flankedPocket(p []sectionrecord.Point2) bool {
	if len(p) != 7 || p[0].U >= p[1].U {
		return false
	}
	side := func(q []sectionrecord.Point2, sign float64) bool {
		return q[0].U == q[6].U && q[1].U == q[2].U && q[2].U == q[4].U && q[4].U == q[5].U &&
			q[6].V == q[5].V && sign*q[2].U < sign*q[3].U && q[1].V < q[2].V &&
			q[2].V < q[3].V && q[3].V < q[4].V && q[4].V < q[5].V
	}
	return side(p, 1) || side([]sectionrecord.Point2{p[1], p[0], p[6], p[5], p[4], p[3], p[2]}, -1)
}

// supports checks the whole closed sweep, including the start plane.
// With only the two outward-negative faces in the box, the exterior
// side of the front is outside throughout the overhang. A lip misses.
func (c *pocketCut) supports(cp Pair, box Box3) (front, floor *pocketPatch) {
	for i, bb := range c.faces {
		if c.budget.Step() != nil {
			return nil, nil
		}
		if bb.Apart(box) {
			continue
		}
		f, r := cp.x.Faces[i], cp.faces[i]
		if len(f.Side0)+len(f.Side1) > 0 {
			return nil, nil
		}
		wall := f.Wall
		if l, ok := wall.(sectionrecord.LineSeg); ok && l.TStart == 1 {
			l.Start, l.End = l.End, l.Start
			wall = l
		}
		found := false
		for _, d := range []int{0, 2} {
			s, across := Across(AcrossFace{Planar: f.Planar(), Wall: wall, Z0: f.Z0, Outward: f.Outward, Axis: r.Axis, Sign: r.Sign}, d)
			if !across || s.Outward != -1 {
				continue
			}
			p := c.patches[i]
			if p == nil {
				u, v := (d+1)%3, (d+2)%3
				sf, err := RestateSlabFace(c.budget, SlabFaceInput{Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1,
					Sweep: f.Sweep, Normal: f.Frame.N()}, cp.embeds[i], [3]int{u, v, d}, [3]float64{1, 1, 1}, s)
				if err != nil || sf.Outward || len(sf.Region.Holes) != 0 {
					return nil, nil
				}
				p = &pocketPatch{slab: sf, frame: cp.ref}
				if d == 0 {
					p.frame = cp.g
				}
				c.patches[i] = p
			}
			if d == 0 {
				if front != nil {
					return nil, nil
				}
				front = p
			} else {
				if floor != nil {
					return nil, nil
				}
				floor = p
			}
			found = true
			break
		}
		if !found {
			return nil, nil
		}
	}
	return front, floor
}

// splice replaces part of one edge of a finite face. Its direction
// puts the footprint inside the loop. No other edge may reach the
// footprint. The front uses YZ coordinates and the bottom uses XY.
func (c *pocketCut) splice(p *pocketPatch, t pocketTooth, u int, level float64) bool {
	var loop sectionrecord.LoopRecord
	hit := false
	v := u + 1
	for _, seg := range p.slab.Region.Outer.Segments {
		if c.budget.Step() != nil {
			return false
		}
		bb, err := SegmentBox(seg)
		if err != nil {
			return false
		}
		if Apart(bb.Lo[0], bb.Hi[0], t.box.Lo[u], t.box.Hi[u]) || Apart(bb.Lo[1], bb.Hi[1], t.box.Lo[v], t.box.Hi[v]) {
			loop.Segments = append(loop.Segments, seg)
			continue
		}
		l, ok := seg.(sectionrecord.LineSeg)
		if !ok || hit {
			return false
		}
		if l.TStart == 1 {
			l.Start, l.End = l.End, l.Start
		}
		low, high, a, b := l.Start.U, l.End.U, l.Start.V, l.End.V
		if u == 0 {
			low, high, a, b = l.End.V, l.Start.V, l.End.U, l.Start.U
		}
		if proof.CmpFloatRat(low, t.box.Lo[1]) >= 0 || proof.CmpFloatRat(high, t.box.Hi[1]) <= 0 || a != level || b != level {
			return false
		}
		hit = true
		q := t.path
		path := []sectionrecord.Point2{l.Start}
		if u == 0 {
			end, exact := t.box.Hi[0].Float64()
			if !exact {
				return false
			}
			path = append(path, sectionrecord.Point2{U: level, V: q[1].U}, sectionrecord.Point2{U: end, V: q[1].U},
				sectionrecord.Point2{U: end, V: q[0].U}, sectionrecord.Point2{U: level, V: q[0].U})
		} else {
			path = append(path, q[0])
			for i := len(q) - 1; i >= 1; i-- {
				path = append(path, q[i])
			}
		}
		path = append(path, l.End)
		for j := 1; j < len(path); j++ {
			loop.Segments = append(loop.Segments, sectionrecord.LineSeg{Start: path[j-1], End: path[j], TEnd: 1})
		}
	}
	p.slab.Region.Outer = loop
	return hit
}

// The blind end faces the entrance. Reverse each swept edge to keep
// the stock on its left. The closing edge on the bottom has no wall.
func appendPocket(faces []breprecord.Face, q []sectionrecord.Point2, g r3.Frame, start, end float64) []breprecord.Face {
	var endCap momentinput.Profile
	for i, p := range q {
		next := q[(i+1)%len(q)]
		endCap.Outer.Segments = append(endCap.Outer.Segments, sectionrecord.LineSeg{Start: p, End: next, TEnd: 1})
		if i != 0 {
			faces = append(faces, breprecord.Face{Frame: g, Wall: sectionrecord.LineSeg{Start: next, End: p, TEnd: 1}, Z0: start, Z1: end})
		}
	}
	return append(faces, breprecord.Face{Frame: g, Region: &endCap, Z0: end, Z1: end})
}
