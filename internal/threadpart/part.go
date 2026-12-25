// Package threadpart builds a prism with a thread on one of its circular walls, without a mesh Boolean
// (agent-docs/thread-surface-design.md). internal/screwshell makes the threaded wall. This package tests the section,
// meshes the rest of the part as a plate whose threaded circle is moved past the groove's root, joins the two at each end
// with a flat strip, and records the bounds of the whole.
package threadpart

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/screwshell"
	"github.com/lestrrat-3d/decad/internal/threadplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Request is a thread on Face, a circular wall of Part.
type Request struct {
	Part *topo.Body
	Face *topo.Face
	// Names are the origins the part's faces have in the threaded part, in topobuild.Faces order, or nil for their own.
	Names [][]provenance.Ref
	// Frame has the wall's axis as its V axis, its origin at the wall's near end, and angle zero along its U axis.
	Frame                 r3.Frame
	Plan                  threadplan.Plan
	Radius, Length, Pitch float64
	// Stopped is a groove that ends inside the wall, External one on a rod, and Left a left-handed one.
	Stopped, External, Left bool
	// Tool is the identity of the groove's coil, which names the groove's faces, and Result that of the threaded part.
	Tool, Result provenance.Producer
}

// Hooks are what the package needs of the document.
type Hooks struct {
	// Env is the environment of a body with the given identity.
	Env func(provenance.Producer) topo.Env
	// Mesh is a Boolean operand's mesh within chord of the body.
	Mesh func(ctx context.Context, b *topo.Body, chord float64) (*topo.Mesh, error)
	// Floor is the floor under the bounds of the part cut by the groove's coil, for a stock whose facets lie at most
	// sagitta inside the wall.
	Floor func(ctx context.Context, sagitta float64) (coilshell.CutFloor, error)
}

// Part is the threaded body.
type Part struct {
	Body *topo.Body
	// MeshBound is how far its mesh may lie from it.
	MeshBound float64
	// Room is how far every corner may still move without two facets that share no corner touching.
	Room float64
	// AreaFloor is a floor under the area bound of the same part cut by the groove's coil.
	AreaFloor float64
}

// declined says why a part has no direct thread. The caller cuts it instead.
type declined string

func (d declined) Error() string { return string(d) }

// Build makes the threaded part. Where the part or the groove lies outside the class of agent-docs/thread-surface-design.md
// §4 it returns no part and the reason. Any refusal on the way is such a reason too, because the cut may still succeed.
// It returns only a context error.
func Build(ctx context.Context, req Request, hooks Hooks) (*Part, string, error) {
	part, err := build(ctx, req, hooks)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, "", ctxErr
	}
	if err != nil {
		return nil, err.Error(), nil //nolint:nilerr // the caller cuts the thread instead
	}
	return part, "", nil
}

func build(ctx context.Context, req Request, hooks Hooks) (*Part, error) {
	s, err := readSite(req)
	if err != nil {
		return nil, err
	}
	in, err := s.input()
	if err != nil {
		return nil, err
	}
	tol, diameter, err := booloperand.PairChord(ctx, req.Part, req.Part)
	if err != nil {
		return nil, err
	}
	want := req.Plan.Chord(req.Pitch)
	chord := min(tol, max(want, tol/booloperand.MaxChordRefinement))
	gap := 0.025 * req.Pitch // from the groove's root to the plate's ring
	in.Gap, in.Fine = gap-1.1*chord, math.Sqrt(8*chord/req.Radius)
	if !(in.Gap > 0) || !(4*gap < in.Q[1][0]) {
		return nil, declined("the pitch is too fine for the part's chord, or the core is too thin")
	}
	if err := s.clearWalls(in.Q[1][0], 2*gap+1.1*chord); err != nil {
		return nil, err
	}
	at, why := in.Choose(req.Plan.Departure(req.Pitch, int64(in.N)))
	if at == nil {
		return nil, declined(why)
	}
	need := in.Rounding()
	if !(in.Margin(at, gap, need) > need) {
		return nil, declined("the groove's corners lie too close for their rounding")
	}
	// The cut meshes the part no coarser than its own chord, or one read from the larger box around the part and the coil.
	floor, err := hooks.Floor(ctx, max(want, (tol+s.coilExtent()*chordFactor)/booloperand.MaxChordRefinement*(1+0x1p-40)))
	if err != nil {
		return nil, err
	}
	if !(floor.Reach > 0) {
		return nil, declined("no floor is known under the bound of the cut")
	}
	shell, err := in.Build(ctx, at, chord)
	if err != nil {
		return nil, err
	}
	p, err := s.plate(ctx, hooks, in, at, chord, gap)
	if err != nil {
		return nil, err
	}
	need = max(need, p.stray)
	room := min(in.Margin(at, gap, need), screwshell.PlateMargin(p.clear, req.Length))
	if !(room > need) {
		return nil, declined("the plate has a sliver or a narrow gap")
	}
	m, err := s.join(shell, p)
	if err != nil {
		return nil, err
	}
	body, bound, err := s.body(ctx, hooks, m, shell, p, diameter, floor.Reach)
	if err != nil {
		return nil, err
	}
	return &Part{Body: body, MeshBound: bound, Room: (room - need) * (1 - 0x1p-48), AreaFloor: floor.Area}, nil
}
