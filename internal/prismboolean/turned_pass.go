package prismboolean

import (
	"context"
	"sync/atomic"
)

// TurnedPass says whether one attempt at a Boolean may state a plane turned about its sweep
// (prismplacement.TurnedMap), and records that it had one to state. booleandispatch.Analytic tries every route without it
// first, so a turned map changes only a Cut that no route takes otherwise (agent-docs/prism-boolean-design.md §3.1 "A
// tool turned about its sweep"). A nil pass states none.
type TurnedPass struct {
	allow    bool
	declined atomic.Bool
}

type turnedPassKey struct{}

// WithoutTurned returns a context under which no turned map is stated, and the pass that records a declined one.
func WithoutTurned(ctx context.Context) (context.Context, *TurnedPass) {
	pass := &TurnedPass{}
	return context.WithValue(ctx, turnedPassKey{}, pass), pass
}

// WithTurned returns a context under which turned maps are stated.
func WithTurned(ctx context.Context) context.Context {
	return context.WithValue(ctx, turnedPassKey{}, &TurnedPass{allow: true})
}

// Declined reports whether the attempt passed over a turned map, so that an attempt with them can differ.
func (p *TurnedPass) Declined() bool { return p.declined.Load() }

func turnedPassOf(ctx context.Context) *TurnedPass {
	pass, _ := ctx.Value(turnedPassKey{}).(*TurnedPass)
	return pass
}

// admits reports whether the attempt may use c.
func (p *TurnedPass) admits(c frameChange) bool {
	if c.stretch == nil {
		return true
	}
	if p == nil {
		return false
	}
	if !p.allow {
		p.declined.Store(true)
	}
	return p.allow
}
