package helicalsweep

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/measurement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/units"
)

// maxStations is the most stations whose mesh the crossing audit reads. A longer wire spaces its stations wider.
const maxStations = loftmesh.MaxLoftAuditTriangles/(2*ringSize) - 3

// heldWire makes a body's mesh for the first reader that asks and keeps it. Everything but mesh is set by the build.
type heldWire struct {
	reach reachFrame
	box   measurement.Box
	faces []*topo.Face
	// bound is how far the mesh may lie from the wire. round is the part of it that covers a corner's rounding.
	bound, round float64
	// made builds mesh and keeps a refusal. check audits mesh.
	made, check *topo.HeldCheck
	mesh        *topo.Mesh
}

func newHeldWire(p Payload, place placementMap) (*heldWire, error) {
	h := &heldWire{reach: newReachFrame(p.path, p.wire, place)}
	lo, hi, gap, ok := h.reach.box()
	if !ok {
		return nil, fmt.Errorf("%w: unrepresentable helical sweep bounds", decaderr.ErrUnsupported)
	}
	h.box = measurement.Box{Min: lo, Max: hi, Bound: units.Millimeters(gap), Exactness: measurement.ExactnessOf(gap)}
	// Every corner lies in the box, and its float is the middle of an interval a few steps of its coordinate wide.
	// makeMesh refuses a mesh whose corners were rounded by more.
	h.round = b.ProductUpper(3*16, max(b.UlpOf(lo.X), b.UlpOf(lo.Y), b.UlpOf(lo.Z), b.UlpOf(hi.X), b.UlpOf(hi.Y), b.UlpOf(hi.Z)))
	plan := heldMesh{MaxRound: h.round}
	plan.proveMesh(p.path, p.wire, stationCount(p.path), place)
	h.bound = plan.Delta
	if b.IsNonFinite(h.bound) {
		return nil, fmt.Errorf("%w: unrepresentable helical sweep mesh proof", decaderr.ErrUnsupported)
	}
	h.made = topo.NewHeldCheck(func(ctx context.Context) error { return h.makeMesh(ctx, p, place) })
	h.check = topo.NewMeshCheck(func(ctx context.Context) error {
		mesh, err := h.read(ctx)
		if err != nil {
			return err
		}
		return checkHeld(ctx, mesh)
	})
	return h, nil
}

// stationCount is the number of helix intervals a mesh of rec has.
func stationCount(rec helicalpath.Record) int64 {
	count, ok := coil.StationCount(rec.TotalTurns, stationsPerTurn)
	if !ok || count > maxStations {
		return maxStations
	}
	return count
}

// read returns the mesh, which no caller may change.
func (h *heldWire) read(ctx context.Context) (*topo.Mesh, error) {
	if err := h.made.Run(ctx); err != nil {
		return nil, err
	}
	return h.mesh, nil
}

func (h *heldWire) makeMesh(ctx context.Context, p Payload, place placementMap) error {
	held, err := buildMesh(ctx, p.path, p.wire, place)
	if err != nil {
		return err
	}
	if held.MaxRound > h.round {
		return fmt.Errorf("%w: a helical sweep mesh vertex has no close enough float", decaderr.ErrUnsupported)
	}
	mesh := &topo.Mesh{
		Vertices: held.Vertices, Triangles: held.Triangles, Bound: h.bound, CoordBound: held.MaxRound,
		AreaSlack: held.AreaSlack, VolSymDiff: held.VolSymDiff, SymDiffOK: true,
		Source: make([]*topo.Face, len(held.Triangles)),
	}
	for i := range held.Triangles {
		switch {
		case i < held.WallTriangles:
			mesh.Source[i] = h.faces[held.SpanGroups[i]]
		case i < held.StartCapTriangles:
			mesh.Source[i] = h.faces[len(h.faces)-2]
		default:
			mesh.Source[i] = h.faces[len(h.faces)-1]
		}
	}
	for _, face := range h.faces {
		topobuild.SetFaceBound(mesh, face, h.bound)
	}
	h.mesh = mesh
	return nil
}

// finer refuses a chord below the mesh's bound and names the tolerance that is accepted.
func (h *heldWire) finer(rec helicalpath.Record, chord float64) error {
	refusal := fmt.Errorf("%w: helical sweep mesh bound %g mm exceeds the requested %g mm", decaderr.ErrUnsupported, h.bound, chord)
	if proofarith.CmpRat(rec.TotalTurns, big.NewRat(maxStations, stationsPerTurn)) <= 0 {
		return refusal
	}
	turns, _ := rec.TotalTurns.Float64()
	return fmt.Errorf("%w; a helical sweep mesh has at most %d stations, which these %g turns share: ask for a tolerance of %g mm or more",
		refusal, maxStations, turns, h.bound)
}
