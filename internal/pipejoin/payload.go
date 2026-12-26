// Package pipejoin builds a straight prism joined to a bent round bar that stands on its caps
// (agent-docs/coplanar-contact-design.md §29.7).
package pipejoin

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Payload is the record of a prism and a bent bar that share one or two discs. Both parts have one placement.
type Payload struct {
	Prism prismrecord.Payload
	Pipe  sweeprecord.Payload
	// Feet names the prism's cap (Caps) that the pipe's start and end stand on, or is -1 for a free end.
	Feet [2]int
	// PrismNames and PipeNames are the names of the faces that the result's come from, by their role in each part.
	PrismNames, PipeNames map[string]Names
}

// Names are one face's provenance.
type Names struct{ Origins, Upstream []provenance.Ref }

// Caps are the cap roles of either part: the prism's low and high one, the pipe's start and end.
var Caps = [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}

// Transform returns the placement both parts share.
func (p Payload) Transform() r3.Transform { return p.Prism.Xform }

// Placed rebuilds the body under a rigid placement. Join's facts are about the parts beside each other in their common
// coordinates, which the placement carries over unchanged.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Prism.Xform = composed
	p.Pipe.Prism.Xform, p.Pipe.Spans = composed, slices.Clone(p.Pipe.Spans)
	for i := range p.Pipe.Spans {
		p.Pipe.Spans[i].Prism.Xform, p.Pipe.Spans[i].Revolve.Xform = composed, composed
	}
	return Build(ctx, env, p)
}

// Join unites a and b where one is a straight prism and the other a composite sweep of a full circle that stands on the
// prism's caps with an end or both. ok is false where the result is not proven to be such a record; another route must
// then answer.
func Join(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	if _, sweep := a.Payload.(sweeprecord.Payload); sweep {
		a, b = b, a
	}
	prism, plate := a.Payload.(prismrecord.Payload)
	pipe, bent := b.Payload.(sweeprecord.Payload)
	if !plate || !bent || pipe.Off != (sweeprecord.OffPath{}) || !a.Solid || !b.Solid || !revolveseat.ExactPrism(prism) || prism.Xform != pipe.Transform() {
		return nil, false, nil
	}
	p := Payload{Prism: prism, Pipe: pipe}
	p.Prism.Carriers = nil // its owner is the operand's body
	var ok bool
	if p.PrismNames, ok = namesOf(a); !ok {
		return nil, false, nil
	}
	if p.PipeNames, ok = namesOf(b); !ok {
		return nil, false, nil
	}
	if p.Feet, ok = feet(ctx, prism, pipe); !ok {
		return nil, false, ctx.Err()
	}
	body, err := Build(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// namesOf reads the names of a body's faces by role. ok is false where a face has no role of the body's own.
func namesOf(body *topo.Body) (map[string]Names, bool) {
	names, named := make(map[string]Names), make(map[*topo.Face]struct{})
	for role, face := range topobuild.FacesByRole(body) {
		names[role] = Names{Origins: slices.Clone(face.Origins), Upstream: slices.Clone(face.Upstream)}
		named[face] = struct{}{}
	}
	return names, len(named) == len(topobuild.Faces(body))
}

// feet proves that pipe meets prism in one or two discs of its ends alone, each strictly inside a cap. An end run that
// stands square on a cap lies beyond that cap's plane, where the prism has no point. Every other run must be strictly
// apart from the prism along one of the prism's axes.
func feet(ctx context.Context, prism prismrecord.Payload, pipe sweeprecord.Payload) ([2]int, bool) {
	none := [2]int{-1, -1}
	outer := pipe.Prism.Profile.Outer.Segments
	if pipe.SurfaceResult || pipe.ClosedComposite || len(pipe.Spans) < 2 || len(outer) != 1 || len(pipe.Prism.Profile.Holes) != 0 {
		return none, false
	}
	if _, circle := outer[0].(sectionrecord.CircleSeg); !circle {
		return none, false
	}
	found, last := none, len(pipe.Spans)-1
	var at [2]sectionrecord.CircleSeg
	for end, i := range [2]int{0, last} {
		found[end], at[end] = foot(ctx, prism, pipe.Spans[i], end)
	}
	if found == none || found[0] == found[1] && !discsApart(at[0], at[1]) {
		return none, false
	}
	for i, span := range pipe.Spans {
		if i == 0 && found[0] >= 0 || i == last && found[1] >= 0 {
			continue
		}
		if span.Axial || !apart(ctx, prism, span) {
			return none, false
		}
	}
	return found, true
}

// foot returns the prism's cap that span, the pipe's first (end 0) or last (end 1) run, stands on from outside with its
// free end, and the disc it covers there in the prism's plane. It returns -1 where that is not proven.
func foot(ctx context.Context, prism prismrecord.Payload, span sweeprecord.SpanPayload, end int) (int, sectionrecord.CircleSeg) {
	none := sectionrecord.CircleSeg{}
	run := span.Prism
	if span.Arc || span.Axial || !revolveseat.ExactPrism(run) {
		return -1, none
	}
	plate, by := prism.PlacementOperand(), run.PlacementOperand()
	relative, stated, err := prismplacement.ComposeExact(plate, by)
	if err != nil || !stated {
		return -1, none
	}
	loop, low, high, exact, err := classbgeom.ReexpressAxialBoreTool(ctx, run.Profile.Outer, relative, plate, by)
	if err != nil || !exact || len(loop.Segments) != 1 {
		return -1, none
	}
	disc, circle := loop.Segments[0].(sectionrecord.CircleSeg)
	if !circle || !revolveseat.HoldsDisc(prism.Profile, disc) {
		return -1, none
	}
	// The free end is the run's start for the first run and its end for the last one. It must be the one at the cap.
	free := low
	if (end == 0) != (relative.Identity || relative.Map.Basis().EZ.Z > 0) {
		free = high
	}
	switch {
	case free == low && low == prism.Z1:
		return 1, disc
	case free == high && high == prism.Z0:
		return 0, disc
	}
	return -1, none
}

// discsApart reports exactly that two discs have no common point.
func discsApart(a, b sectionrecord.CircleSeg) bool {
	squared, ok := proofarith.DySquaredDistance3(a.Center.U, a.Center.V, 0, b.Center.U, b.Center.V, 0)
	ra, rb := proofarith.FloatRat(a.Radius.Mag()), proofarith.FloatRat(b.Radius.Mag())
	if !ok || ra == nil || rb == nil {
		return false
	}
	reach := new(big.Rat).Add(ra, rb)
	return squared.Rat().Cmp(reach.Mul(reach, reach)) > 0
}

// apart proves a run strictly apart from the prism along one of the prism's axes, bounds included.
func apart(ctx context.Context, prism prismrecord.Payload, span sweeprecord.SpanPayload) bool {
	for _, along := range []r3.Vec{prism.Dir(0, 0, 1), prism.Dir(1, 0, 0), prism.Dir(0, 1, 0)} {
		a0, a1, aBound, err := prism.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork(), nil)
		if err != nil {
			continue
		}
		var b0, b1, bBound float64
		if span.Arc {
			b0, b1, bBound, err = span.Revolve.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork())
		} else {
			b0, b1, bBound, err = span.Prism.ExtentBoundedAlong(ctx, along, freeform.NewFreeformWork(), nil)
		}
		if err != nil {
			continue
		}
		ends := func(lo, hi, bound float64) (float64, float64) {
			least, _ := proofbound.BoundedEnds(proofbound.MeasuredScalar(lo, bound))
			_, most := proofbound.BoundedEnds(proofbound.MeasuredScalar(hi, bound))
			return least, most
		}
		aLow, aHigh := ends(a0, a1, aBound)
		bLow, bHigh := ends(b0, b1, bBound)
		if aHigh < bLow || bHigh < aLow {
			return true
		}
	}
	return false
}

// Parts builds the prism and the pipe under one producer. discs are the pipe's ends that stand on a cap, and nil for a
// free end.
func (p Payload) Parts(ctx context.Context, env topo.Env) (prism, pipe *topo.Body, discs [2]*topo.Face, err error) {
	if prism, err = prismrecord.Build(ctx, env, p.Prism, freeform.NewFreeformWork()); err != nil {
		return nil, nil, discs, err
	}
	if pipe, err = p.Pipe.Placed(ctx, env, p.Prism.Xform); err != nil {
		return nil, nil, discs, err
	}
	if len(prism.Lumps) != 1 || len(prism.Lumps[0].Shells) != 1 || len(pipe.Lumps) != 1 || len(pipe.Lumps[0].Shells) != 1 {
		return nil, nil, discs, fmt.Errorf("%w: a joined pipe needs parts of one shell", decaderr.ErrUnsupported)
	}
	ends := topobuild.FacesByRole(pipe)
	for end, c := range p.Feet {
		if c < 0 {
			continue
		}
		if discs[end] = ends[Caps[end]]; discs[end] == nil || len(discs[end].Loops) != 1 {
			return nil, nil, discs, fmt.Errorf("%w: a joined pipe stands on one disc", decaderr.ErrUnsupported)
		}
	}
	return prism, pipe, discs, nil
}

// Build makes the prism's body with the pipe's faces in place of its feet's discs. A disc's rim becomes a hole of the cap,
// shared with the wall that stands on it.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	body, pipe, discs, err := p.Parts(ctx, env)
	if err != nil {
		return nil, err
	}
	shell, sewn := body.Lumps[0].Shells[0], make(map[*topo.Edge]struct{})
	faces, walls := topobuild.FacesByRole(body), topobuild.FacesByRole(pipe)
	for c, role := range Caps {
		var open []*topo.Face
		for end, disc := range discs {
			if disc != nil && p.Feet[end] == c {
				open = append(open, disc)
			}
		}
		if len(open) == 0 {
			continue
		}
		old := faces[role]
		if old == nil {
			return nil, fmt.Errorf("%w: a prism with a joined pipe has no such cap", decaderr.ErrUnsupported)
		}
		faces[role] = topobuild.OpenFace(env.Alloc, body, old, open, false)
		shell.Faces[slices.Index(shell.Faces, old)] = faces[role]
		for _, disc := range open {
			for _, use := range disc.Loops[0].CoEdges {
				use.Edge.Convex = false // the wall rises out of the cap
				sewn[use.Edge] = struct{}{}
			}
		}
	}
	for _, part := range []struct {
		faces map[string]*topo.Face
		names map[string]Names
	}{{faces, p.PrismNames}, {walls, p.PipeNames}} {
		for role, face := range part.faces {
			names := part.names[role]
			face.Origins, face.Upstream = slices.Clone(names.Origins), slices.Clone(names.Upstream)
		}
	}
	for _, face := range topobuild.Faces(pipe) {
		if face != discs[0] && face != discs[1] {
			face.Body = body
			shell.Faces = append(shell.Faces, face)
		}
	}
	if err := compositesweep.AuditBoundary(ctx, body, sewn); err != nil {
		return nil, err
	}
	for _, edge := range topobuild.Edges(body) {
		if len(edge.Faces) != 2 {
			return nil, fmt.Errorf("%w: the boundary of a prism with a joined pipe is not closed", decaderr.ErrUnsupported)
		}
	}
	body.Bounds = around(body.Bounds, pipe.Bounds)
	if err := revolvebore.Add(body, pipe); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}

// around is the box of two boxes. The least and greatest of two readings are off by no more than the worse of them.
func around(a, b measurement.Box) measurement.Box {
	bound := math.Max(a.Bound.Base(), b.Bound.Base())
	return measurement.Box{
		Min:       r3.Vec{X: math.Min(a.Min.X, b.Min.X), Y: math.Min(a.Min.Y, b.Min.Y), Z: math.Min(a.Min.Z, b.Min.Z)},
		Max:       r3.Vec{X: math.Max(a.Max.X, b.Max.X), Y: math.Max(a.Max.Y, b.Max.Y), Z: math.Max(a.Max.Z, b.Max.Z)},
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound),
	}
}
