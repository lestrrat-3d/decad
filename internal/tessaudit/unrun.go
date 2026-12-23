package tessaudit

import (
	"context"
	"sync"

	"github.com/lestrrat-3d/decad/internal/topo"
)

type collectorKey struct{}

// Collector gathers the checks one tessellation left unrun, so the mesh it
// caches can carry them.
type Collector struct {
	mu     sync.Mutex
	parent *Collector
	checks []*topo.HeldCheck
}

// Checks returns the checks gathered so far.
func (c *Collector) Checks() []*topo.HeldCheck {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.checks
}

// Collect returns a context under which Leave and Carry also record their
// checks in the returned collector and in every collector ctx already holds.
func Collect(ctx context.Context) (context.Context, *Collector) {
	parent, _ := ctx.Value(collectorKey{}).(*Collector)
	c := &Collector{parent: parent}
	return context.WithValue(ctx, collectorKey{}, c), c
}

// Leave leaves run, a check of a mesh being built, to Document.Verify. Inside a
// modeling operation it is recorded for the result to inherit; every other
// caller asked for the mesh's proof, so it runs now
// (topo.SettleMeshChecks). run MUST read only data nothing writes later.
func Leave(ctx context.Context, run func(context.Context) error) error {
	return Carry(ctx, []*topo.HeldCheck{topo.NewHeldCheck(run)})
}

// Carry is Leave for the checks a cached mesh already holds.
func Carry(ctx context.Context, checks []*topo.HeldCheck) error {
	if len(checks) == 0 {
		return nil
	}
	c, _ := ctx.Value(collectorKey{}).(*Collector)
	for ; c != nil; c = c.parent {
		c.mu.Lock()
		c.checks = append(c.checks, checks...)
		c.mu.Unlock()
	}
	return topo.SettleMeshChecks(ctx, checks)
}
