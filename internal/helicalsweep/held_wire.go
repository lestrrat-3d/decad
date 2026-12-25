package helicalsweep

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/measurement"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/units"
)

// maxStations is the most stations of a standard mesh. A longer wire spaces its stations wider.
const maxStations = loftmesh.MaxLoftAuditTriangles/(2*ringSize) - 3

// meshCounts is how many helix intervals a mesh has, and how many chords around its section.
type meshCounts struct{ stations, ring int64 }

// maxFineTriangles is the most triangles of a finer mesh. Only a chord that loftmesh.MaxLoftAuditTriangles cannot meet
// gets more than that, and checkHeld then reads the mesh in tiles.
const maxFineTriangles = 1 << 18

// stationLimit is the most stations of a mesh of at most triangles, beside two straight spans and the caps.
func stationLimit(ring, triangles int64) int64 { return triangles/(2*ring) - 3 }

func standardCounts(rec helicalpath.Record) meshCounts {
	return meshCounts{stationCount(rec), ringSize}
}

// heldWire makes a body's mesh for the first reader that asks and keeps it. Everything but mesh is set by the build.
type heldWire struct {
	reach reachFrame
	place placementMap
	box   measurement.Box
	faces []*topo.Face
	// bound is how far the mesh may lie from the wire, stated before the mesh is made. round is the part of it that covers
	// a corner's rounding, and least is bound without that part. The mesh's own bound lies between least and bound.
	bound, round, least float64
	// made builds mesh and keeps a refusal. check audits mesh.
	made, check *topo.HeldCheck
	mesh        *topo.Mesh
	// fine is the last mesh made for a chord below the standard mesh's bound.
	fine atomic.Pointer[fineMesh]
	// refused holds the refusal of each finer mesh whose check failed, by its meshCounts. The mesh made again is the same.
	refused sync.Map
}

// fineMesh is a mesh finer than the standard one, with its own check.
type fineMesh struct {
	at    meshCounts
	mesh  *topo.Mesh
	check *topo.HeldCheck
}

func newHeldWire(ctx context.Context, p Payload, place placementMap) (*heldWire, error) {
	h := &heldWire{reach: newReachFrame(p.path, p.wire, place), place: place}
	lo, hi, gap, ok := h.reach.box()
	if !ok {
		return nil, fmt.Errorf("%w: unrepresentable helical sweep bounds", decaderr.ErrUnsupported)
	}
	h.box = measurement.Box{Min: lo, Max: hi, Bound: units.Millimeters(gap), Exactness: measurement.ExactnessOf(gap)}
	// Every corner lies in the box, and its float is the middle of an interval a few steps of its coordinate wide.
	// makeMesh refuses a mesh whose corners were rounded by more.
	h.round = b.ProductUpper(3*16, max(b.UlpOf(lo.X), b.UlpOf(lo.Y), b.UlpOf(lo.Z), b.UlpOf(hi.X), b.UlpOf(hi.Y), b.UlpOf(hi.Z)))
	if loose(p.path) {
		made, err := buildMesh(ctx, p.path, p.wire, place)
		if err != nil {
			return nil, err
		}
		h.round = max(h.round, made.MaxRound)
	}
	least, plan := heldMesh{}, heldMesh{MaxRound: h.round}
	least.proveMesh(p.path, p.wire, standardCounts(p.path), place)
	plan.proveMesh(p.path, p.wire, standardCounts(p.path), place)
	h.least, h.bound = least.Delta, plan.Delta
	if b.IsNonFinite(h.bound) {
		return nil, fmt.Errorf("%w: unrepresentable helical sweep mesh proof", decaderr.ErrUnsupported)
	}
	h.made = topo.NewHeldCheck(func(ctx context.Context) error {
		mesh, err := h.makeMesh(ctx, p, standardCounts(p.path))
		h.mesh = mesh
		return err
	})
	h.check = topo.NewMeshCheck(func(ctx context.Context) error {
		mesh, err := h.read(ctx)
		if err != nil {
			return err
		}
		return checkHeld(ctx, mesh)
	})
	return h, nil
}

// loose reports a record whose directions or lengths are too wide to leave a corner's interval a few steps of its
// coordinate, as an axis vector of a tiny length gives.
func loose(rec helicalpath.Record) bool {
	wide := func(iv b.RatInterval, scale *big.Rat) bool {
		limit := new(big.Rat).Mul(scale, big.NewRat(1, 1<<60))
		return new(big.Rat).Sub(iv.Hi, iv.Lo).Cmp(limit) > 0
	}
	for _, v := range []b.IvVec3{rec.Normal, rec.Radial, rec.Side} {
		for _, iv := range v {
			if wide(iv, big.NewRat(1, 1)) {
				return true
			}
		}
	}
	for _, iv := range rec.Origin {
		if wide(iv, rec.Radius.Lo) {
			return true
		}
	}
	return wide(rec.Radius, rec.Radius.Lo) || wide(rec.Lead, rec.Speed.Lo) || wide(rec.Speed, rec.Speed.Lo)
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

func (h *heldWire) makeMesh(ctx context.Context, p Payload, at meshCounts) (*topo.Mesh, error) {
	held, err := buildMeshAt(ctx, p.path, p.wire, h.place, at)
	if err != nil {
		return nil, err
	}
	if held.MaxRound > h.round {
		return nil, fmt.Errorf("%w: a helical sweep mesh vertex has no close enough float", decaderr.ErrUnsupported)
	}
	mesh := &topo.Mesh{
		Vertices: held.Vertices, Triangles: held.Triangles, Bound: held.Delta, CoordBound: held.MaxRound,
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
		topobuild.SetFaceBound(mesh, face, held.Delta)
	}
	return mesh, nil
}

// bestRing is the largest ring a finer mesh chooses. The choices run from 12 in steps of 4.
const bestRing = 512

// boundAt is the bound of a mesh with these counts, with the most rounding a corner can have.
func (h *heldWire) boundAt(p Payload, at meshCounts) float64 {
	plan := heldMesh{MaxRound: h.round}
	plan.proveMesh(p.path, p.wire, at, h.place)
	return plan.Delta
}

// countsFor finds the counts with the fewest triangles whose bound is at most chord.
func (h *heldWire) countsFor(p Payload, chord float64) (meshCounts, bool) {
	if at, ok := h.countsWithin(p, chord, loftmesh.MaxLoftAuditTriangles); ok {
		return at, true
	}
	return h.countsWithin(p, chord, maxFineTriangles)
}

// countsWithin is countsFor for a mesh of at most triangles. The estimate only proposes counts: boundAt decides.
func (h *heldWire) countsWithin(p Payload, chord float64, triangles int64) (meshCounts, bool) {
	a, _ := p.wire.Hi.Float64()
	radius, _ := p.path.Radius.Hi.Float64()
	turns, _ := p.path.TotalTurns.Float64()
	angle := 2 * math.Pi * turns
	along := (radius + a) * angle * angle / 8
	var best meshCounts
	found := false
	for ring := int64(12); ring <= bestRing; ring += 4 {
		step := 2 * math.Pi / float64(ring)
		left := chord - h.round - a*step*step/8
		if left <= 0 {
			continue
		}
		mixed, limit := a*angle*step/4, stationLimit(ring, triangles)
		need := math.Ceil((mixed + math.Sqrt(mixed*mixed+4*along*left)) / (2 * left))
		first := limit
		if need < float64(limit) {
			first = max(1, int64(need))
		}
		for _, stations := range [3]int64{first, min(first+1, limit), limit} {
			if found && stations*ring >= best.stations*best.ring {
				break
			}
			if at := (meshCounts{stations, ring}); h.boundAt(p, at) <= chord {
				best, found = at, true
				break
			}
		}
	}
	return best, found
}

// finer makes the mesh for a chord below the standard mesh's bound.
func (h *heldWire) finer(ctx context.Context, p Payload, chord float64) (*fineMesh, error) {
	at, ok := h.countsFor(p, chord)
	if !ok {
		return nil, h.refuse(p, chord)
	}
	if kept := h.fine.Load(); kept != nil && kept.at == at {
		return kept, nil
	}
	mesh, err := h.makeMesh(ctx, p, at)
	if err != nil {
		return nil, err
	}
	out := &fineMesh{at: at, mesh: mesh, check: topo.NewHeldCheck(func(ctx context.Context) error {
		err := checkHeld(ctx, mesh)
		if err != nil && ctx.Err() == nil {
			h.refused.Store(at, err)
		}
		return err
	})}
	h.fine.Store(out)
	return out, nil
}

// refusal is what the check of the finer mesh with these counts refused it for, or nil. It runs no check.
func (h *heldWire) refusal(at meshCounts) error {
	err, _ := h.refused.Load(at)
	refused, _ := err.(error)
	return refused
}

// refuse names the smallest tolerance that a mesh of at most maxFineTriangles accepts.
func (h *heldWire) refuse(p Payload, chord float64) error {
	least := h.bound
	for ring := int64(12); ring <= bestRing; ring += 4 {
		least = min(least, h.boundAt(p, meshCounts{stationLimit(ring, maxFineTriangles), ring}))
	}
	turns, _ := p.path.TotalTurns.Float64()
	return fmt.Errorf("%w: helical sweep mesh bound %g mm exceeds the requested %g mm; "+
		"a mesh has at most %d triangles, which these %g turns share: ask for a tolerance of %g mm or more",
		decaderr.ErrUnsupported, least, chord, maxFineTriangles, turns, least)
}
