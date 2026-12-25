package tessdispatch

import (
	"errors"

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

func tooCoarse(err error) bool {
	refusal, ok := errors.AsType[*tessellation.ExpectedError](err)
	return ok && !refusal.AnyChord
}
