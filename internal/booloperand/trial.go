package booloperand

import (
	"context"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/topo"
)

// MeshTrial keeps what the operand meshes of one trial cache apart from the bodies and their document. Each cache the
// trial touches is replaced, for reads and writes alike, by a private copy (TrialCache), and the checks an operation
// assumed go to a list of the trial's own. End publishes them all, or drops them. It is safe for concurrent use, and a
// nil MeshTrial stands for no trial.
type MeshTrial struct {
	keepChecks func()

	mu    sync.Mutex
	state trialState
	// copies holds each private copy under its live cache, and publish writes them back.
	copies  map[any]any
	publish []func()
}

type trialState uint8

const (
	trialRunning trialState = iota
	trialKept
	trialDropped
)

type meshTrialKey struct{}

// WithMeshTrial marks the operand meshes requested under the returned context as a trial's: the pair has its ordinary
// evaluation still to come at its own chord. A work ceiling that such a mesh runs into says nothing about that
// evaluation, so it must not start the coarser rungs, and what such a request caches stays with the trial until End.
// Trials do not nest.
func WithMeshTrial(ctx context.Context) (context.Context, *MeshTrial) {
	ctx, keepChecks := topo.WithTrialChecks(ctx)
	t := &MeshTrial{keepChecks: keepChecks}
	return context.WithValue(ctx, meshTrialKey{}, t), t
}

// MeshTrialOf returns the trial that ctx belongs to, or nil. The trial may have ended: a check that a kept result
// carries still reads the context it was made under.
func MeshTrialOf(ctx context.Context) *MeshTrial {
	t, _ := ctx.Value(meshTrialKey{}).(*MeshTrial)
	return t
}

// TrialCache returns the cache that a request of trial t uses in place of live: a private copy while t runs, and live
// itself without a trial or once t was kept. fork copies live and returns the copy with the function that publishes it.
// Callers ask again for each request, so that a request made after the trial was kept uses live.
func TrialCache[C any](t *MeshTrial, live *C, fork func() (*C, func())) *C {
	if t == nil {
		return live
	}
	t.mu.Lock()
	defer t.mu.Unlock()
	if t.state == trialKept {
		return live
	}
	if private, ok := t.copies[live].(*C); ok {
		return private
	}
	private, publish := fork()
	if t.state == trialRunning {
		if t.copies == nil {
			t.copies = make(map[any]any)
		}
		t.copies[live] = private
		t.publish = append(t.publish, publish)
	}
	return private
}

// TrialPointer is TrialCache for a cache of one pointer. Publishing it writes the last pointer the trial stored, and
// nothing when the trial stored none.
func TrialPointer[T any](t *MeshTrial, live *atomic.Pointer[T]) *atomic.Pointer[T] {
	return TrialCache(t, live, func() (*atomic.Pointer[T], func()) {
		private, held := new(atomic.Pointer[T]), live.Load()
		private.Store(held)
		return private, func() {
			if last := private.Load(); last != held {
				live.Store(last)
			}
		}
	})
}

// End ends the trial. With keep the live caches end as if the trial's requests had used them, and otherwise they stay
// as they are. The trial holds no cache afterwards.
func (t *MeshTrial) End(keep bool) {
	t.mu.Lock()
	defer t.mu.Unlock()
	publish := t.publish
	t.copies, t.publish = nil, nil
	if !keep {
		t.state = trialDropped
		return
	}
	t.state = trialKept
	t.keepChecks()
	for _, write := range publish {
		write()
	}
}

type heldMeshKey struct{}

// WithHeldMesh asks for the mesh a body holds, where a Boolean would read one without its cut points
// (meshbool.ThinOperand).
func WithHeldMesh(ctx context.Context) context.Context {
	return context.WithValue(ctx, heldMeshKey{}, true)
}

// WantsHeldMesh reports whether WithHeldMesh made ctx.
func WantsHeldMesh(ctx context.Context) bool { return ctx.Value(heldMeshKey{}) == true }
