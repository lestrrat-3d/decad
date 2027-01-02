package tessdispatch

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// maxChordHalvings bounds the retries of refineChord. Loops that touch fail at
// every chord, so the retries must end.
const maxChordHalvings = 12

// refineChord builds a mesh at chord, and at half the chord again while the
// chords are too coarse to prove the section's loops simple and apart
// (agent-docs/tessellation-design.md §3). A finer mesh meets the requested
// tolerance too. A refusal of straight walls alone holds at every chord and ends
// the retries. Any other error ends the retries and is returned as it is, so
// a spent work budget or a cancellation reaches the caller. When every chord is
// too coarse the first refusal is returned, because it names the gate at the
// tolerance the caller asked for.
func refineChord(chord float64, build func(chord float64) (*topo.Mesh, error)) (*topo.Mesh, error) {
	mesh, first := build(chord)
	err := first
	for range maxChordHalvings {
		if !tooCoarse(err) {
			return mesh, err
		}
		chord /= 2
		mesh, err = build(chord)
	}
	if tooCoarse(err) {
		return nil, first
	}
	return mesh, err
}

// refineLoops is refineChord for a build that chords each loop at its own
// tolerance: a retry makes only the loops finer that the refusal names, and the
// whole mesh when it names none. Each build stands alone, and the refusal lists
// every failing pair, so the mesh depends on the body and chord only. When these
// retries prove nothing, refineChord decides.
func refineLoops(chord float64, build func(chord float64, limits tessellation.LoopLimits) (*topo.Mesh, error)) (*topo.Mesh, error) {
	limits, at := tessellation.LoopLimits{}, chord
	finest := math.Ldexp(chord, -maxChordHalvings)
	mesh, first := build(at, nil)
	err := first
	for range maxChordHalvings {
		if !tooCoarse(err) {
			return mesh, err
		}
		refusal, _ := errors.AsType[*tessellation.ExpectedError](err)
		finer := len(refusal.Limits) == 0
		if finer {
			at /= 2
		}
		for loop, limit := range refusal.Limits {
			held := limits.Chord(loop, at)
			limits[loop] = max(finest, min(held, limit))
			finer = finer || limits[loop] < held
		}
		if !finer {
			break // the same mesh again
		}
		mesh, err = build(at, limits)
	}
	if !tooCoarse(err) {
		return mesh, err
	}
	if len(limits) == 0 {
		return nil, first
	}
	return refineChord(chord, func(chord float64) (*topo.Mesh, error) { return build(chord, nil) })
}

func tooCoarse(err error) bool {
	refusal, ok := errors.AsType[*tessellation.ExpectedError](err)
	return ok && !refusal.AnyChord
}

// throughHalvings bounds the finer chords a bore off the axis tries. A finer source mesh costs more, and the kept mesh
// answers what they do not.
const throughHalvings = 4

// throughMesh is the mesh of a bore off the axis at chord or at a few halvings of it. A record that builds at none of
// them refuses as a clearance refusal, whatever stopped it, so the caller reads the kept mesh Boolean. The finer chords
// are left untried once one is too large for every finer one (tessellation.FinerTooLarge).
func throughMesh(ctx context.Context, chord float64, build func(chord float64) (*topo.Mesh, error)) (*topo.Mesh, error) {
	mesh, first := build(chord)
	err := first
	for range throughHalvings {
		if err == nil || ctx.Err() != nil {
			return mesh, err
		}
		if tessellation.IsFinerTooLarge(err) {
			break
		}
		chord /= 2
		mesh, err = build(chord)
	}
	if err == nil || ctx.Err() != nil {
		return mesh, err
	}
	refusal := tessellation.NewExpectedError(first)
	refusal.Clearance = true
	return nil, refusal
}
