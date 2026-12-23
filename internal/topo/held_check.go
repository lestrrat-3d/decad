package topo

import (
	"context"
	"slices"
	"sync"
)

// HeldCheck is a check of a held mesh that its builder left unrun, because its
// failure can only refuse the mesh (agent-docs/command-api-design.md §3.1).
// The first caller that needs the answer runs it, and the answer is kept. It
// is safe for concurrent use.
type HeldCheck struct {
	mu  sync.Mutex
	run func(context.Context) error // nil once the answer is kept
	err error
}

// NewHeldCheck returns a check that run answers. run MUST read only immutable
// data and MUST return ctx.Err() when ctx is canceled.
func NewHeldCheck(run func(context.Context) error) *HeldCheck { return &HeldCheck{run: run} }

// Run returns the kept answer, or runs the check and keeps its answer. An
// answer reached under a canceled ctx is not kept.
func (c *HeldCheck) Run(ctx context.Context) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	c.mu.Lock()
	defer c.mu.Unlock()
	if c.run == nil {
		return c.err
	}
	err := c.run(ctx)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return ctxErr
	}
	c.run, c.err = nil, err
	return err
}

// HeldChecker is implemented by a payload whose builder leaves a check of its
// own held mesh unrun.
type HeldChecker interface {
	// HeldMeshCheck is that check. It is never nil on a built payload.
	HeldMeshCheck() *HeldCheck
}

// UnrunChecks lists the checks b's geometry rests on that no operation ran: the
// ones it inherited, then its own payload's. A listed check may have been
// answered since.
func (b *Body) UnrunChecks() []*HeldCheck {
	checks := slices.Clip(b.HeldChecks)
	if c, ok := b.Payload.(HeldChecker); ok {
		checks = append(checks, c.HeldMeshCheck())
	}
	return checks
}

// RunHeldChecks runs every check b's geometry rests on and returns the first
// refusal.
func RunHeldChecks(ctx context.Context, b *Body) error {
	for _, c := range b.UnrunChecks() {
		if err := c.Run(ctx); err != nil {
			return err
		}
	}
	return nil
}

// AssumedChecks collects the checks one modeling operation assumed to pass.
type AssumedChecks struct {
	mu     sync.Mutex
	checks []*HeldCheck
}

func (a *AssumedChecks) add(checks []*HeldCheck) {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.checks = appendNewChecks(a.checks, checks)
}

type assumedChecksKey struct{}

// WithAssumedChecks returns the context a modeling operation builds under:
// SettleHeldChecks then records the checks instead of running them.
func WithAssumedChecks(ctx context.Context) context.Context {
	return context.WithValue(ctx, assumedChecksKey{}, new(AssumedChecks))
}

// SettleHeldChecks is called before b's held mesh is read as embedded. Inside a
// modeling operation it records b's checks for the operation's result to
// inherit. Every other caller needs the answer, so it runs them.
func SettleHeldChecks(ctx context.Context, b *Body) error {
	if a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok {
		a.add(b.UnrunChecks())
		return nil
	}
	return RunHeldChecks(ctx, b)
}

// InheritHeldChecks gives produced every check its operation assumed and every
// check its sources rest on. A payload that carries its own check was rebuilt
// from its record, so it does not rest on a source's payload check.
func InheritHeldChecks(ctx context.Context, produced *Body, sources []*Body) {
	var checks []*HeldCheck
	if a, ok := ctx.Value(assumedChecksKey{}).(*AssumedChecks); ok {
		a.mu.Lock()
		checks = slices.Clone(a.checks)
		a.mu.Unlock()
	}
	_, rebuilt := produced.Payload.(HeldChecker)
	for _, source := range sources {
		if rebuilt {
			checks = appendNewChecks(checks, source.HeldChecks)
		} else {
			checks = appendNewChecks(checks, source.UnrunChecks())
		}
	}
	own, _ := produced.Payload.(HeldChecker)
	checks = slices.DeleteFunc(checks, func(c *HeldCheck) bool { return own != nil && c == own.HeldMeshCheck() })
	produced.HeldChecks = appendNewChecks(slices.Clip(produced.HeldChecks), checks)
}

func appendNewChecks(to, checks []*HeldCheck) []*HeldCheck {
	for _, c := range checks {
		if !slices.Contains(to, c) {
			to = append(to, c)
		}
	}
	return to
}
