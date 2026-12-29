// Package boreshell builds the closed inward shell of a box with cylinders cut through it, from the operands its Cut
// history names (agent-docs/modify-design.md, "Closed shell of a bored box").
//
// The receiver is S = P \ (C1 ∪ … ∪ Cn). The complement of S is the outside of P and the cylinders, and distance to a
// union is the minimum of the distances, so S eroded by the ball of radius t is (P eroded) minus every Ci dilated. P is
// a box, so it erodes with sharp corners. A cylinder that runs right through the box dilates
// only radially inside the eroded box. The cavity is therefore a smaller box with wider cylinders cut through it, and the shell
// is S minus that cavity. Every gate here is exact; a receiver that fails one, or whose private Booleans refuse, is not
// matched.
package boreshell

import (
	"context"
	"errors"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// maxTools is the most cylinders one receiver may have cut from it.
const maxTools = boolchain.MaxLiterals - 1

// MaxSpan is the most identities Build uses: a prism for each operand, a cut for each tool and the last cut.
const MaxSpan = 2*maxTools + 2

// Input is a ShellClosed request on a faceted receiver.
type Input struct {
	Body    *topo.Body
	History boolchain.RecordedSource
	T       float64 // the wall, mm, exact
	// Env is the environment of the i-th private identity; the result takes the last one Build uses.
	Env   func(i int) topo.Env
	Hooks booleandispatch.Hooks
	// Surfaces reports a Boolean error that must reach the caller instead of leaving the receiver unmatched.
	Surfaces func(error) bool
}

// Build returns the shell and the number of identities it used. ok is false, with no error, where the receiver's
// history, its operands or a private Boolean does not admit this construction.
func Build(ctx context.Context, in Input) (*topo.Body, int, bool, error) {
	host, tools, ok, err := operands(ctx, in)
	if err != nil || !ok {
		return nil, 0, false, err
	}
	payloads, ok := cavityPayloads(host, tools, in.T)
	if !ok {
		return nil, 0, false, nil
	}
	private := make([]*topo.Body, len(payloads))
	for i, pp := range payloads {
		private[i], err = prismrecord.Build(ctx, in.Env(i), pp, freeform.NewFreeformWork())
		if err != nil {
			return refused(ctx, in, err)
		}
	}
	step := len(private)
	cut := func(a, b *topo.Body) (*topo.Body, error) {
		n, err := booleandispatch.BodyScaled(ctx, meshbool.OpCut, in.Env(step), a, b, in.Hooks, 1)
		step++
		if err == nil && len(n.OperationWarnings) != 0 {
			err = errors.New("the private cut moved geometry")
		}
		return n, err
	}
	cavity := private[0]
	for _, tool := range private[1:] {
		if cavity, err = cut(cavity, tool); err != nil {
			return refused(ctx, in, err)
		}
	}
	out, err := cut(in.Body, cavity)
	if err != nil {
		return refused(ctx, in, err)
	}
	// A wall too thin for the meshes leaves a volume the bound cannot tell from none.
	if !(out.Volume.Value.Base() > out.Volume.Bound.Base()) {
		return nil, 0, false, nil
	}
	// Every shell of the receiver and of the cavity must be a shell of the result.
	if len(out.Lumps) != len(in.Body.Lumps) || shellCount(out) != shellCount(in.Body)+shellCount(cavity) {
		return nil, 0, false, nil
	}
	if !nameCavity(out, in.Body, in.T, in.Env(0).Ref, in.Env(step-1).Ref) {
		return nil, 0, false, nil
	}
	return out, step, true, ctx.Err()
}

func refused(ctx context.Context, in Input, err error) (*topo.Body, int, bool, error) {
	if ctx.Err() != nil {
		return nil, 0, false, ctx.Err()
	}
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) || in.Surfaces(err) {
		return nil, 0, false, err
	}
	return nil, 0, false, nil
}

// operands walks the receiver's recorded Cuts down to the body they started from.
func operands(ctx context.Context, in Input) (*topo.Body, []*topo.Body, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	node := in.Body
	var tools []*topo.Body
	for len(tools) <= maxTools {
		kind, inputs, ok, err := boolchain.RecordedOperands(budget, in.History, node)
		if err != nil {
			return nil, nil, false, err
		}
		if !ok || kind != meshbool.OpCut || len(inputs) != 2 {
			return node, tools, len(tools) > 0, nil
		}
		node = inputs[0]
		tools = append(tools, inputs[1])
	}
	return nil, nil, false, nil
}

// cavityPayloads is the shrunk host followed by each widened tool.
func cavityPayloads(host *topo.Body, tools []*topo.Body, t float64) ([]prismrecord.Payload, bool) {
	wall, ok := proofbound.RatOf(t)
	if !ok || wall.Sign() <= 0 {
		return nil, false
	}
	hp, ok := plainPrism(host)
	if !ok {
		return nil, false
	}
	box, corners, ok := shrunkBox(hp, wall)
	if !ok {
		return nil, false
	}
	out := []prismrecord.Payload{box}
	for _, tool := range tools {
		tp, ok := plainPrism(tool)
		if !ok {
			return nil, false
		}
		wide, ok := widenedCylinder(tp, wall, corners)
		if !ok {
			return nil, false
		}
		out = append(out, wide)
	}
	return out, true
}

// plainPrism is b's record where it is an exact, unmoved solid prism without holes whose frame lies on world axes.
func plainPrism(b *topo.Body) (prismrecord.Payload, bool) {
	pp, ok := b.Payload.(prismrecord.Payload)
	ok = ok && b.Solid && b.Kind == topo.BodySolid && !pp.SurfaceResult && pp.Xform == r3.Identity() &&
		pp.SectionDelta == 0 && pp.Z0Delta == 0 && pp.Z1Delta == 0 && len(pp.Profile.Holes) == 0 &&
		onAxis(pp.Frame.U()) && onAxis(pp.Frame.V()) && pp.Z1 > pp.Z0
	return pp, ok
}

func onAxis(v r3.Vec) bool {
	zero, one := 0, 0
	for _, c := range [...]float64{v.X, v.Y, v.Z} {
		switch c {
		case 0:
			zero++
		case 1, -1:
			one++
		}
	}
	return zero == 2 && one == 1
}

// shift is x + by where that sum is a float.
func shift(x float64, by *big.Rat) (float64, bool) {
	r, ok := proofbound.RatOf(x)
	if !ok {
		return 0, false
	}
	f, exact := r.Add(r, by).Float64()
	return f, exact
}

// shrunkBox is the rectangular prism hp with every face moved in by t, and the eight corners of hp itself.
func shrunkBox(hp prismrecord.Payload, wall *big.Rat) (prismrecord.Payload, [][3]*big.Rat, bool) {
	var none prismrecord.Payload
	segments := hp.Profile.Outer.Segments
	if len(segments) != 4 {
		return none, nil, false
	}
	var lines [4]sectionrecord.LineSeg
	var lo, hi sectionrecord.Point2
	for i, s := range segments {
		line, ok := s.(sectionrecord.LineSeg)
		if !ok || min(line.TStart, line.TEnd) != 0 || max(line.TStart, line.TEnd) != 1 {
			return none, nil, false
		}
		lines[i] = line
		if i == 0 {
			lo, hi = line.Start, line.Start
		}
		lo = sectionrecord.Point2{U: min(lo.U, line.Start.U, line.End.U), V: min(lo.V, line.Start.V, line.End.V)}
		hi = sectionrecord.Point2{U: max(hi.U, line.Start.U, line.End.U), V: max(hi.V, line.Start.V, line.End.V)}
	}
	// Four closed axis lines with every end on a corner of their box are that box's outline.
	for i, line := range lines {
		walk := func(l sectionrecord.LineSeg) (sectionrecord.Point2, sectionrecord.Point2) {
			if l.TStart > l.TEnd {
				return l.End, l.Start
			}
			return l.Start, l.End
		}
		from, to := walk(line)
		next, _ := walk(lines[(i+1)%4])
		corner := (from.U == lo.U || from.U == hi.U) && (from.V == lo.V || from.V == hi.V)
		if !corner || to != next || (from.U == to.U) == (from.V == to.V) {
			return none, nil, false
		}
	}
	back := new(big.Rat).Neg(wall)
	u0, ok0 := shift(lo.U, wall)
	u1, ok1 := shift(hi.U, back)
	v0, ok2 := shift(lo.V, wall)
	v1, ok3 := shift(hi.V, back)
	z0, ok4 := shift(hp.Z0, wall)
	z1, ok5 := shift(hp.Z1, back)
	exact := ok0 && ok1 && ok2 && ok3 && ok4 && ok5
	if !exact || u0 >= u1 || v0 >= v1 || z0 >= z1 {
		return none, nil, false
	}
	move := func(p sectionrecord.Point2) sectionrecord.Point2 {
		out := sectionrecord.Point2{U: u0, V: v0}
		if p.U == hi.U {
			out.U = u1
		}
		if p.V == hi.V {
			out.V = v1
		}
		return out
	}
	moved := make([]sectionrecord.CurveSegment, 4)
	for i, line := range lines {
		line.Start, line.End = move(line.Start), move(line.End)
		moved[i] = line
	}
	var corners [][3]*big.Rat
	for _, u := range [...]float64{lo.U, hi.U} {
		for _, v := range [...]float64{lo.V, hi.V} {
			for _, z := range [...]float64{hp.Z0, hp.Z1} {
				corners = append(corners, worldPoint(hp.Frame, u, v, z))
			}
		}
	}
	return prismrecord.Payload{Profile: momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: moved}},
		Frame: hp.Frame, Z0: z0, Z1: z1, Xform: r3.Identity()}, corners, true
}

// worldPoint is the exact world point of (u, v, z) in a frame on world axes.
func worldPoint(f r3.Frame, u, v, z float64) [3]*big.Rat {
	o, du, dv := axes(f.Origin()), axes(f.U()), axes(f.V())
	n := cross(du, dv)
	var out [3]*big.Rat
	for i := range out {
		p := new(big.Rat).SetFloat64(o[i])
		for _, term := range [...][2]float64{{du[i], u}, {dv[i], v}, {n[i], z}} {
			p.Add(p, new(big.Rat).Mul(new(big.Rat).SetFloat64(term[0]), new(big.Rat).SetFloat64(term[1])))
		}
		out[i] = p
	}
	return out
}

func axes(v r3.Vec) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }

// cross is the normal of two unit axis vectors, exact because every component is 0 or ±1.
func cross(a, b [3]float64) [3]float64 {
	return [3]float64{a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]}
}

// widenedCylinder is the circle prism tp with its radius grown by t, where tp's axis spans the whole host. A tool
// that ended inside the host would leave a step face, which could be taken for a face of the box.
func widenedCylinder(tp prismrecord.Payload, wall *big.Rat, corners [][3]*big.Rat) (prismrecord.Payload, bool) {
	var none prismrecord.Payload
	if len(tp.Profile.Outer.Segments) != 1 {
		return none, false
	}
	circle, ok := tp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || !circle.CCW || circle.TStart != 0 || circle.TEnd != 1 {
		return none, false
	}
	radius, ok := shift(circle.Radius.Base(), wall)
	if !ok {
		return none, false
	}
	o, n := axes(tp.Frame.Origin()), cross(axes(tp.Frame.U()), axes(tp.Frame.V()))
	lo, hi := new(big.Rat).SetFloat64(tp.Z0), new(big.Rat).SetFloat64(tp.Z1)
	for _, p := range corners {
		along := new(big.Rat)
		for i := range p {
			d := new(big.Rat).Sub(p[i], new(big.Rat).SetFloat64(o[i]))
			along.Add(along, d.Mul(d, new(big.Rat).SetFloat64(n[i])))
		}
		if along.Cmp(lo) < 0 || along.Cmp(hi) > 0 {
			return none, false
		}
	}
	circle.Radius = units.Millimeters(radius)
	return prismrecord.Payload{Profile: momentinput.Profile{Outer: sectionrecord.LoopRecord{
		Segments: []sectionrecord.CurveSegment{circle}}}, Frame: tp.Frame, Z0: tp.Z0, Z1: tp.Z1, Xform: r3.Identity()}, true
}

func shellCount(b *topo.Body) int {
	n := 0
	for _, l := range b.Lumps {
		n += len(l.Shells)
	}
	return n
}

// nameCavity gives every cavity face the role cavity(k), k the first receiver face on the wall it is offset from: a
// box face or one bore. The patches a crossing bore splits a wall into share a role, as the receiver's patches do. A
// cavity face is one a private identity named, one from first up.
func nameCavity(out, receiver *topo.Body, t float64, first, ref provenance.Producer) bool {
	fp, ok := out.Payload.(facetedrecord.Payload)
	if !ok {
		return false
	}
	private := func(o provenance.Ref) bool { return o.Producer >= first }
	kept := topobuild.Faces(receiver)
	names := map[provenance.Ref]provenance.Ref{}
	for _, f := range topobuild.Faces(out) {
		if !slices.ContainsFunc(f.Origins, private) {
			continue
		}
		k := slices.IndexFunc(kept, func(r *topo.Face) bool { return liesInside(f, r, t) })
		if k < 0 {
			return false
		}
		name := provenance.Ref{Producer: ref, Role: fmt.Sprintf("cavity(%d)", k)}
		for _, o := range f.Origins {
			if private(o) {
				names[o] = name
			}
		}
		f.Origins = []provenance.Ref{name}
	}
	for _, f := range topobuild.Faces(out) {
		f.Upstream = slices.DeleteFunc(slices.Clone(f.Upstream), private)
	}
	for i := range fp.Groups {
		g := &fp.Groups[i]
		var renamed []provenance.Ref
		for _, o := range g.Origins {
			if private(o) {
				if o, ok = names[o]; !ok {
					return false
				}
			}
			if !slices.Contains(renamed, o) {
				renamed = append(renamed, o)
			}
		}
		g.Origins, g.Upstream = renamed, slices.DeleteFunc(slices.Clone(g.Upstream), private)
	}
	return true
}

// liesInside reports whether the cavity face f is offset from the wall of the receiver face r. A box with cylinders
// cut right through it has one box face for each outward direction, and the cavity face offset from it looks the other
// way. A widened cylinder keeps its axis and has t more radius.
func liesInside(f, r *topo.Face, t float64) bool {
	switch s := f.Surface.(type) {
	case surfacegeom.Plane:
		w, ok := r.Surface.(surfacegeom.Plane)
		return ok && outward(s, f.Reversed) == outward(w, r.Reversed).Scale(-1)
	case surfacegeom.Cylinder:
		w, ok := r.Surface.(surfacegeom.Cylinder)
		return ok && s.Axis.Cross(w.Axis) == (r3.Vec{}) && s.Origin.Sub(w.Origin).Cross(w.Axis) == (r3.Vec{}) &&
			s.Radius.Base()-t == w.Radius.Base()
	}
	return false
}

func outward(p surfacegeom.Plane, reversed bool) r3.Vec {
	if reversed {
		return p.Frame.N().Scale(-1)
	}
	return p.Frame.N()
}
