package revolvemesh

import (
	"sync/atomic"

	"github.com/lestrrat-3d/r3"
)

// Reads keeps the enclosures of one lift's placed axis frame, so that the corners, rims and walls of one build share
// them. Their steps are exact and no reader writes to them, so sharing one changes no bound. It holds one lift, axis
// bound and placement at a time, and another is computed afresh. It is safe for concurrent use. A nil *Reads keeps
// nothing.
type Reads struct {
	swept  atomic.Pointer[read[SweptPoints]]
	leaves atomic.Pointer[read[placedLeaves]]
	wall   atomic.Pointer[read[wallRead]]
	// latitude is what every latitude circle of one build shares.
	latitude atomic.Pointer[read[latitudeFrame]]
}

type readKey struct {
	lift  RevolveLift
	ab    AxisBound
	xform r3.Transform
	// axis is the held circle axis of a latitude read, and zero for every other read.
	axis r3.Vec
}

type read[T any] struct {
	key   readKey
	value T
	ok    bool
}

func readOnce[T any](slot *atomic.Pointer[read[T]], key readKey, compute func() (T, bool)) (T, bool) {
	if held := slot.Load(); held != nil && held.key == key {
		return held.value, held.ok
	}
	value, ok := compute()
	slot.Store(&read[T]{key: key, value: value, ok: ok})
	return value, ok
}
