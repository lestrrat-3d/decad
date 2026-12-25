// Package threadpart builds a prism with threads on its circular walls, without a mesh Boolean
// (agent-docs/thread-surface-design.md). internal/screwshell makes each threaded wall. This package tests the section,
// meshes the rest of the part as a plate whose threaded circles are moved past their grooves' roots, joins each wall to it
// at both ends with a flat strip, and records the bounds of the whole.
package threadpart

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/screwshell"
	"github.com/lestrrat-3d/decad/internal/threadplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Request is a plain prism with a thread on each of Walls, which are different circular walls of it.
type Request struct {
	Part *topo.Body
	// Names are the origins the part's faces have in the threaded part, in topobuild.Faces order, or nil for their own.
	Names [][]provenance.Ref
	Walls []Wall
	// Result is the identity of the threaded part.
	Result provenance.Producer
}

// Wall is a thread on Face, a circular wall of the part.
type Wall struct {
	Face *topo.Face
	// Frame has the wall's axis as its V axis, its origin at the wall's near end, and angle zero along its U axis.
	Frame                 r3.Frame
	Plan                  threadplan.Plan
	Radius, Length, Pitch float64
	// Stopped is a groove that ends inside the wall, External one on a rod, and Left a left-handed one.
	Stopped, External, Left bool
	// Tool is the identity of the groove's coil, which names the groove's faces.
	Tool provenance.Producer
	// Floor is the floor under the bounds of the part cut by the groove's coil, for a stock whose facets lie at most
	// sagitta inside the wall.
	Floor func(ctx context.Context, sagitta float64) (coilshell.CutFloor, error)
}

// Hooks are what the package needs of the document.
type Hooks struct {
	// Env is the environment of a body with the given identity.
	Env func(provenance.Producer) topo.Env
	// Mesh is a Boolean operand's mesh within chord of the body.
	Mesh func(ctx context.Context, b *topo.Body, chord float64) (*topo.Mesh, error)
}

// Part is the threaded body.
type Part struct {
	Body *topo.Body
	// MeshBound is how far its mesh may lie from it.
	MeshBound float64
	// Room is how far every corner may still move without two facets that share no corner touching.
	Room float64
	// AreaFloor is a floor under the area bound of the same part cut by the grooves' coils.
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

// threaded is one wall with its groove and its mesh.
type threaded struct {
	*site
	in         screwshell.Input
	chord, gap float64 // the chord its plain rings keep, and how far past the groove's root the plate's ring stands
	at         []float64
	shell      *screwshell.Shell
	ring       [2][]int // the plate's corners over each station, at the wall's near end and its far one
}

func build(ctx context.Context, req Request, hooks Hooks) (*Part, error) {
	tol, diameter, err := booloperand.PairChord(ctx, req.Part, req.Part)
	if err != nil {
		return nil, err
	}
	walls := make([]*threaded, len(req.Walls))
	for i, w := range req.Walls {
		if walls[i], err = grooved(req.Part, w, tol); err != nil {
			return nil, err
		}
	}
	// Several threads add up under the area bound, and the largest reach stands under the surface bound (§7).
	var area, reach, need float64
	for _, w := range walls {
		if err := w.clearWalls(walls); err != nil {
			return nil, err
		}
		floor, err := w.stand(ctx, tol)
		if err != nil {
			return nil, err
		}
		area, reach, need = intervaljet.Down(area+floor.Area), max(reach, floor.Reach), max(need, w.in.Rounding())
	}
	for _, w := range walls {
		if w.shell, err = w.in.Build(ctx, w.at, w.chord); err != nil {
			return nil, err
		}
	}
	p, err := newPlate(ctx, hooks, req.Part, walls)
	if err != nil {
		return nil, err
	}
	need = max(need, p.stray)
	room := screwshell.PlateMargin(p.clear, walls[0].req.Length)
	for _, w := range walls {
		room = min(room, w.in.Margin(w.at, w.gap, need))
	}
	if !(room > need) {
		return nil, declined("the plate has a sliver or a narrow gap")
	}
	m, err := join(walls, p)
	if err != nil {
		return nil, err
	}
	body, bound, err := m.body(ctx, hooks, req, walls, p, diameter, reach)
	if err != nil {
		return nil, err
	}
	return &Part{Body: body, MeshBound: bound, Room: (room - need) * (1 - 0x1p-48), AreaFloor: area}, nil
}

// grooved reads one wall and its groove. tol is the chord tolerance of the part's own Booleans.
func grooved(part *topo.Body, req Wall, tol float64) (*threaded, error) {
	s, err := readSite(part, req)
	if err != nil {
		return nil, err
	}
	w := &threaded{site: s, chord: min(tol, max(req.Plan.Chord(req.Pitch), tol/booloperand.MaxChordRefinement)), gap: 0.025 * req.Pitch}
	if w.in, err = s.input(); err != nil {
		return nil, err
	}
	w.in.Gap, w.in.Fine = w.gap-1.1*w.chord, math.Sqrt(8*w.chord/req.Radius)
	if !(w.in.Gap > 0) || !(4*w.gap < w.in.Q[1][0]) {
		return nil, declined("the pitch is too fine for the part's chord, or the core is too thin")
	}
	return w, nil
}

// stand chooses the wall's stations and returns the floors under the bounds of its cut.
func (w *threaded) stand(ctx context.Context, tol float64) (coilshell.CutFloor, error) {
	req, why := w.req, ""
	if w.at, why = w.in.Choose(req.Plan.Departure(req.Pitch, int64(w.in.N))); w.at == nil {
		return coilshell.CutFloor{}, declined(why)
	}
	if need := w.in.Rounding(); !(w.in.Margin(w.at, w.gap, need) > need) {
		return coilshell.CutFloor{}, declined("the groove's corners lie too close for their rounding")
	}
	// The cut meshes the part no coarser than its own chord, or one read from the larger box around the part and the coil.
	floor, err := req.Floor(ctx, max(req.Plan.Chord(req.Pitch), (tol+w.coilExtent()*chordFactor)/booloperand.MaxChordRefinement*(1+0x1p-40)))
	if err == nil && !(floor.Reach > 0) {
		err = declined("no floor is known under the bound of the cut")
	}
	return floor, err
}

// ringRadius is the radius of the plate's ring in place of the wall.
func (w *threaded) ringRadius() float64 {
	if w.req.External {
		return w.in.Q[1][0] - w.gap
	}
	return w.in.Q[1][0] + w.gap
}
