package brepmodify

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// This file reads the surface area of a partial chamfer of a straight prism from the prism's stated area
// (agent-docs/modify-design.md §8.3.2, "Area of the result").
//
// Write z for the outward normal of the nearer cap and w = 1 - √2 (n·z) for a face of outward normal n: 1 - √2 on a
// cap, 1 on an upright face and 0 on a bevel. A level section that no cutter reaches parts the body in two. The
// integral of n·z over the boundary of either part is the same before and after the chamfer, so the area changes by
// exactly the change of the integral of w. The bevels drop out of it, and with them the bound of their many small
// facets.

// lean is how a true face lies to the plane of the chamfered cap, and what it is to the chamfer.
type lean uint8

const (
	// leanCap is a cap of the prism.
	leanCap lean = iota
	// leanUpright is a wall of the prism or a side of an end clip.
	leanUpright
	// leanBevel is a plane or a cone at 45 degrees to the cap.
	leanBevel
	// leanOuter is any other face of a cutter or a clip. None may bound the chamfer.
	leanOuter
)

// lie marks the triangles from the last marked one to upTo.
func (m *cutterMesh) lie(at lean, upTo int) {
	for len(m.lean) < upTo {
		m.lean = append(m.lean, at)
	}
}

// leanOf is how the face over the ring's edge from point j to the next lies. A ring is the bevel's side and then the
// margin's, or the other way round when flipped, each of as many points. The two edges between them are the ends.
func (cr cutterRings) leanOf(j int) lean {
	half := len(cr.rings[0]) / 2
	if (j+1)%half != 0 && (j < half) != cr.flipped {
		return leanBevel
	}
	return leanOuter
}

// value is w of a face that can bound a chamfer.
func (l lean) value() float64 {
	switch l {
	case leanCap:
		return 1 - math.Sqrt2
	case leanUpright:
		return 1
	default:
		return 0
	}
}

// weight bounds |w| on the faces whose parts the reading sums.
func (l lean) weight() float64 {
	switch l {
	case leanCap:
		return 0.4143
	case leanUpright:
		return 1
	default:
		return 0
	}
}

// leanSolid is one of the solids a chamfer is cut from or with, as its first Boolean prepared it. counts is set where a
// facet has a weight.
type leanSolid struct {
	mesh          *meshbool.BoolMesh
	bound, weight []float64
	lean          []lean
	counts        bool
}

// runSolids is one run's cutter and end clips. n is the outward normal of the cap the run bounds, and origin the point
// its cutter was placed from.
type runSolids struct {
	n      r3.Vec
	origin r3.Vec
	loose  float64 // cutterMesh.loose
	cutter leanSolid
	clips  []leanSolid
}

// leanMesh is a held mesh with the lean of each facet.
type leanMesh struct {
	held heldmass.Held
	lean []lean
}

func (m leanMesh) is(b *meshbool.BoolMesh) bool {
	return len(m.lean) == len(b.Tris) && slices.Equal(m.held.Tris, b.Tris) && slices.Equal(m.held.Verts, b.Verts)
}

// runArea follows the Booleans of a partial chamfer and reads the area of what they leave. ok turns false, and the
// result keeps its own area alone, at the first Boolean it cannot follow.
type runArea struct {
	ok           bool
	body         *topo.Body
	last         booleaneval.AreaTrace
	stock        leanMesh
	target, tool leanMesh
	whole        bool // tool is a cutter that no clip has cut
	prism        leanSolid
	runs         []runSolids
	// tilt bounds the cosine between a cap's normal and an upright face, and how far a bevel's lies from 1/√2.
	tilt                 float64
	slack, rounded, move float64
}

// newRunArea starts the reading. Only a straight prism has upright walls alone.
func newRunArea(body *topo.Body, meshes []runMeshes) *runArea {
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || p.SurfaceResult || body.Wide != nil || body.LateWide != nil || len(meshes) == 0 {
		return &runArea{}
	}
	a := &runArea{body: body}
	for _, m := range meshes {
		tilt, ok := capTilt(p, m.run.loop.n)
		if !ok {
			return &runArea{}
		}
		a.tilt = max(a.tilt, tilt)
		a.runs = append(a.runs, runSolids{n: m.run.loop.n})
	}
	a.runs, a.ok = a.runs[:0], true
	return a
}

// capTilt bounds the sine of the angle between n and the true normal of p's caps, plus the cosine between that normal
// and any true wall of p. The caps hold the images of the frame's U and V, and every wall the image of N, under one map
// whose departure from orthonormal massmoment.MapCharge states.
func capTilt(p prismrecord.Payload, n r3.Vec) (float64, bool) {
	l, err := massmoment.PrismRotation(p.Frame, p.Xform)
	if err != nil {
		return 0, false
	}
	charge, err := massmoment.MapChargeOf(l)
	if err != nil {
		return 0, false
	}
	off := 0.0
	for k := range 2 {
		sum := new(big.Rat)
		for i, c := range [3]float64{n.X, n.Y, n.Z} {
			at := new(big.Rat).SetFloat64(c)
			if at == nil {
				return 0, false
			}
			sum.Add(sum, at.Mul(at, l[i][k]))
		}
		off = proofbound.AbsSumUpper(off, proofbound.RatFloatUp(sum.Abs(sum)))
	}
	// The images are at least half as long as U and V, and n is a unit vector to rounding.
	tilt := proofbound.ProductUpper(4, proofbound.AbsSumUpper(off, charge.Stretch))
	return tilt, tilt < 1e-6
}

// start names the next cutter, of a run of the loop l.
func (a *runArea) start(m cutterMesh, l *chamferLoop) {
	// The cutter's bound holds only where it charges every chord and every mitre.
	a.ok = a.ok && m.spaced
	a.tool, a.whole = m.leaning(), true
	a.runs = append(a.runs, runSolids{n: l.n, origin: l.origin, loose: m.loose})
}

func (m cutterMesh) leaning() leanMesh {
	return leanMesh{heldmass.Held{Verts: m.verts, Tris: m.tris}, m.lean}
}

// trace asks the next Boolean under ctx for what it reads.
func (a *runArea) trace(ctx context.Context) context.Context {
	a.last = booleaneval.AreaTrace{}
	if !a.ok {
		return ctx
	}
	return booleaneval.WithAreaTrace(ctx, &a.last)
}

// clipped follows the Cut of clip from the cutter.
func (a *runArea) clipped(clip cutterMesh) {
	end := clip.leaning()
	if a.ok = a.ok && a.last.Set && a.tool.is(a.last.MeshA) && end.is(a.last.MeshB); !a.ok {
		return
	}
	run := &a.runs[len(a.runs)-1]
	if a.whole {
		run.cutter = newLeanSolid(a.last.MeshA, a.last.BoundA, a.tool).rounded(run.origin, run.loose)
	}
	run.clips = append(run.clips, newLeanSolid(a.last.MeshB, a.last.BoundB, end))
	a.tool, a.whole = a.result(a.tool, end), false
}

// cut follows the Cut of the cutter from the body.
func (a *runArea) cut() {
	if a.ok = a.ok && a.last.Set && a.tool.is(a.last.MeshB); !a.ok {
		return
	}
	if a.stock.lean == nil {
		a.stock = stockLean(a.body, a.last.MeshA)
		a.target, a.slack = a.stock, a.last.SlackA
		a.prism = newLeanSolid(a.last.MeshA, a.last.BoundA, a.stock)
	} else if a.ok = a.target.is(a.last.MeshA); !a.ok {
		return
	}
	if a.whole {
		run := &a.runs[len(a.runs)-1]
		run.cutter = newLeanSolid(a.last.MeshB, a.last.BoundB, a.tool).rounded(run.origin, run.loose)
	}
	a.target = a.result(a.target, a.tool)
}

func newLeanSolid(m *meshbool.BoolMesh, bound []float64, of leanMesh) leanSolid {
	out := leanSolid{mesh: m, bound: bound, weight: make([]float64, len(of.lean)), lean: of.lean}
	for i, l := range of.lean {
		out.weight[i] = l.weight()
		out.counts = out.counts || out.weight[i] > 0
	}
	return out
}

// rounded is the cutter s with loose and the rounding of its corners, which were placed from origin, added to the bounds
// its chords and layers carry. A cutter of bound zero is its own true solid and owes none.
func (s leanSolid) rounded(origin r3.Vec, loose float64) leanSolid {
	reach := math.Abs(origin.X) + math.Abs(origin.Y) + math.Abs(origin.Z)
	bound := slices.Clone(s.bound)
	for f, t := range s.mesh.Tris {
		if bound[f] == 0 {
			continue
		}
		for _, v := range t {
			bound[f] = max(bound[f], proofbound.AbsSumUpper(s.bound[f], loose, surfaceRound(s.mesh.Verts[v], reach)))
		}
	}
	s.bound = bound
	return s
}

// result gives each facet of the last Boolean's result the lean of the operand face it comes from.
func (a *runArea) result(first, second leanMesh) leanMesh {
	of := map[int]lean{}
	for k, m := range [2]*meshbool.BoolMesh{a.last.MeshA, a.last.MeshB} {
		for t, face := range m.Src {
			l := [2]leanMesh{first, second}[k].lean[t]
			if at, seen := of[face]; seen && at != l {
				a.ok = false
				return leanMesh{}
			}
			of[face] = l
		}
	}
	out := leanMesh{held: a.last.Result, lean: make([]lean, len(a.last.Src))}
	for t, face := range a.last.Src {
		out.lean[t] = of[face]
	}
	a.rounded = proofbound.AbsSumUpper(a.rounded, a.last.Round)
	a.move = proofbound.AbsSumUpper(a.move, a.last.Move)
	a.last = booleaneval.AreaTrace{} // the receiver's mesh is large
	return out
}

// stockLean reads the prism's own mesh: every face but its caps is an upright wall.
func stockLean(body *topo.Body, m *meshbool.BoolMesh) leanMesh {
	faces, caps := topobuild.Faces(body), CapsOf(body)
	out := leanMesh{heldmass.Held{Verts: m.Verts, Tris: m.Tris}, make([]lean, len(m.Src))}
	for t, face := range m.Src {
		if f := faces[face]; f != caps.Start && f != caps.End {
			out.lean[t] = leanUpright
		}
	}
	return out
}

// sum is the integral of w over the held mesh and a bound on its rounding. ok is false where a facet of a face that may
// not bound a chamfer is left.
func (m leanMesh) sum() (total, slop float64, ok bool) {
	whole := 0.0
	for i, t := range m.held.Tris {
		l := m.lean[i]
		if l == leanOuter {
			return 0, 0, false
		}
		if l == leanBevel {
			continue
		}
		a, b, c := m.held.Verts[t[0]], m.held.Verts[t[1]], m.held.Verts[t[2]]
		area := b.Sub(a).Cross(c.Sub(a)).Len() / 2
		whole += area
		total += l.value() * area
		slop = proofbound.AbsSumUpper(slop, proofbound.FacetAreaTermSlop(a, b, c))
	}
	return total, proofbound.AbsSumUpper(proofbound.ProductUpper(2, slop), proofbound.SumSlop(4*len(m.held.Tris), whole)), true
}

// span is a range of heights along a direction that holds a true face or solid.
type span struct{ lo, hi float64 }

func emptySpan() span { return span{math.Inf(1), math.Inf(-1)} }

func (s span) join(o span) span { return span{min(s.lo, o.lo), max(s.hi, o.hi)} }

// heights is the range of p·n over the true pieces of the facets of s that pick marks. A true piece lies within its
// facet's bound of the facet, and n is a unit vector to rounding.
func (s leanSolid) heights(n r3.Vec, pick func(lean) bool) span {
	out := emptySpan()
	for f, t := range s.mesh.Tris {
		if !pick(s.lean[f]) {
			continue
		}
		for _, v := range t {
			p := s.mesh.Verts[v]
			// Three products and two sums round by less than 2⁻⁵⁰ of the coordinates.
			off := proofbound.AbsSumUpper(proofbound.ProductUpper(s.bound[f], 1+0x1p-40),
				(math.Abs(p.X)+math.Abs(p.Y)+math.Abs(p.Z))*0x1p-49)
			at := p.Dot(n)
			out = out.join(span{math.Nextafter(at-off, math.Inf(-1)), math.Nextafter(at+off, math.Inf(1))})
		}
	}
	return out
}

func anyLean(lean) bool { return true }

// parted reports whether one plane square to the first run's normal has the one cap with all of its cutters above it and
// the other cap with all of its own below it. The body's section there is then the same before and after the chamfer.
func (a *runArea) parted() bool {
	n := a.runs[0].n
	faces := topobuild.Faces(a.body)
	caps := CapsOf(a.body)
	var at [2]span
	for k, f := range []*topo.Face{caps.Start, caps.End} {
		at[k] = emptySpan()
		for t, face := range a.prism.mesh.Src {
			if faces[face] == f {
				one := leanSolid{mesh: &meshbool.BoolMesh{Verts: a.prism.mesh.Verts, Tris: a.prism.mesh.Tris[t : t+1]},
					bound: a.prism.bound[t : t+1], lean: a.prism.lean[t : t+1]}
				at[k] = at[k].join(one.heights(n, anyLean))
			}
		}
	}
	upper, lower := at[0], at[1]
	if upper.lo < lower.lo {
		upper, lower = lower, upper
	}
	for _, r := range a.runs {
		if h := r.cutter.heights(n, anyLean); r.n.Dot(n) > 0 {
			upper = upper.join(h)
		} else {
			lower = lower.join(h)
		}
	}
	// An empty range has no finite end, so the difference is not a number or infinite the wrong way.
	return upper.lo > lower.hi && !math.IsInf(upper.lo, 0) && !math.IsInf(lower.hi, 0)
}

// bevelled reports whether no true face of a cutter but its bevel, and no level face of a clip, bounds the chamfer. A
// clip's level faces lie above and below its whole cutter. Every other face of a cutter lies outside the prism or inside
// a clip (meshbool.ClearOf).
func (a *runArea) bevelled(ctx context.Context) (bool, error) {
	prism, err := meshbool.NewSkin(ctx, a.prism.mesh, a.prism.bound)
	if err != nil {
		return false, err
	}
	for _, r := range a.runs {
		cutter := r.cutter.heights(r.n, anyLean)
		var clips []*meshbool.Skin
		for _, c := range r.clips {
			for f, l := range c.lean {
				if c.bound[f] != 0 {
					return false, nil // A clip is its own true solid.
				}
				if l != leanOuter {
					continue
				}
				one := leanSolid{mesh: &meshbool.BoolMesh{Verts: c.mesh.Verts, Tris: c.mesh.Tris[f : f+1]},
					bound: c.bound[f : f+1], lean: c.lean[f : f+1]}
				if h := one.heights(r.n, anyLean); !(h.lo > cutter.hi || h.hi < cutter.lo) {
					return false, nil
				}
			}
			skin, err := meshbool.NewSkin(ctx, c.mesh, c.bound)
			if err != nil {
				return false, err
			}
			clips = append(clips, skin)
		}
		move := 0.0
		for _, b := range r.cutter.bound {
			move = max(move, b)
		}
		ok, err := meshbool.ClearOf(ctx, r.cutter.mesh, func(f int) bool { return r.cutter.lean[f] == leanOuter }, move, prism, clips)
		if err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}

// bevelLean bounds the integral of |w| over any parts of the cutter's true bevels. w is constant over a flat facet, so
// the whole of each facet bounds every part of it. A cutter of bound zero is its own true solid, and the rounding of its
// corners turns its bevels off 45 degrees. The true bevel of any other cutter is the plane or the cone at 45 degrees
// itself, which owes nothing here; its held facets are charged all the same.
func (r runSolids) bevelLean() float64 {
	off := 0.0
	for f, t := range r.cutter.mesh.Tris {
		if r.cutter.lean[f] != leanBevel {
			continue
		}
		p, q, s := r.cutter.mesh.Verts[t[0]], r.cutter.mesh.Verts[t[1]], r.cutter.mesh.Verts[t[2]]
		// The cutter lies above its bevel, so the facet's normal points down where the chamfer's points up.
		cross := q.Sub(p).Cross(s.Sub(p))
		area := cross.Len() / 2
		off = proofbound.AbsSumUpper(off, math.Abs(area+math.Sqrt2*cross.Dot(r.n)/2),
			proofbound.ProductUpper(4, proofbound.FacetAreaTermSlop(p, q, s)), area*0x1p-48)
	}
	return off
}

// clipLean bounds √2 times the integral of |n·z| over the sides of the clips, whose corners are rounded.
func (r runSolids) clipLean() float64 {
	off := 0.0
	for _, c := range r.clips {
		for f, t := range c.mesh.Tris {
			if c.lean[f] == leanUpright {
				p, q, s := c.mesh.Verts[t[0]], c.mesh.Verts[t[1]], c.mesh.Verts[t[2]]
				off = proofbound.AbsSumUpper(off, math.Abs(q.Sub(p).Cross(s.Sub(p)).Dot(r.n)), proofbound.FacetAreaTermSlop(p, q, s))
			}
		}
	}
	return off
}

// read is the area of the result, whose true area is at most upper, and false where no reading follows.
//
// The true faces that count are the prism's own and the sides of the clips. A held point of one is sorted in or out of
// the chamfer by the solids the Booleans started from, so an error lies where its facet comes within both bounds of a
// facet of another of them (meshbool.CloseArea). A cap and a clip's side lie in the plane of their true face, so the
// error is a part of the held facet itself. What a wall's or a cap's chords cost any part of it is in the area slack of
// the prism's mesh. A second pass covers the moves of the Booleans' own rounding, which a later Boolean takes for the
// operand: it knows no record of a face.
func (a *runArea) read(ctx context.Context, upper float64) (measurement.Measurement, bool, error) {
	none := measurement.Measurement{}
	if !a.ok || len(a.runs) == 0 || a.stock.lean == nil {
		return none, false, nil
	}
	after, slopAfter, ok := a.target.sum()
	if !ok || !a.parted() {
		return none, false, nil
	}
	if ok, err := a.bevelled(ctx); err != nil || !ok {
		return none, false, err
	}
	before, slopBefore, _ := a.stock.sum()
	stated := a.body.Area
	bound := proofbound.AbsSumUpper(stated.Bound.Base(), slopAfter, slopBefore, a.slack, a.rounded,
		proofbound.ProductUpper(8*a.tilt, proofbound.AbsSumUpper(upper, stated.Value.Base(), stated.Bound.Base())))
	solids := []leanSolid{a.prism}
	for _, r := range a.runs {
		bound = proofbound.AbsSumUpper(bound, r.bevelLean(), r.clipLean())
		solids = append(append(solids, r.cutter), r.clips...)
	}
	passes := [][]leanSolid{solids}
	if a.move > 0 {
		moved := make([]leanSolid, len(solids))
		for i, s := range solids {
			moved[i] = s.moved(a.move)
		}
		passes = append(passes, moved)
	}
	for _, solids := range passes {
		for i, s := range solids {
			for _, o := range solids[i+1:] {
				if !s.counts && !o.counts {
					continue
				}
				unclear, err := s.unclear(ctx, o)
				if err != nil {
					return none, false, err
				}
				bound = proofbound.AbsSumUpper(bound, unclear)
			}
		}
	}
	value := stated.Value.Base() + (after - before)
	bound = proofbound.AbsSumUpper(bound, proofbound.SumSlop(4, proofbound.AbsSumUpper(stated.Value.Base(), after, before)))
	if proofbound.IsNonFinite(value) || proofbound.IsNonFinite(bound) || !(value-bound > 0) {
		return none, false, nil
	}
	return measurement.Measurement{Value: units.SquareMillimeters(value), Exactness: measurement.ExactnessOf(bound),
		Bound: units.SquareMillimeters(bound)}, true, nil
}

// unclear bounds the weighted area of the facets of s and o whose side of the other true solid the held ones do not
// show.
func (s leanSolid) unclear(ctx context.Context, o leanSolid) (float64, error) {
	return meshbool.CloseAreaShifted(ctx, s.mesh, o.mesh, s.bound, o.bound,
		meshbool.Shifted{WeightA: s.weight, WeightB: o.weight})
}

// moved is s for held facets that rounding moved by at most move, with no record of a face.
func (s leanSolid) moved(move float64) leanSolid {
	mesh := s.mesh.Moved(move)
	return leanSolid{mesh: mesh, bound: mesh.FacetBound, weight: s.weight, lean: s.lean, counts: s.counts}
}

// state gives out the area read as the one it publishes (topo.Body.ReadArea). A reading that fails leaves out as it is.
func (a *runArea) state(ctx context.Context, out *topo.Body) error {
	area, ok, err := a.read(ctx, out.AreaUpper())
	if err == nil && ok {
		heldmass.PublishArea(out, area)
	}
	return ctx.Err()
}
