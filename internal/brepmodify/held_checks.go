package brepmodify

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// cutterChecks are the checks a cutter route leaves to Document.Verify (agent-docs/command-api-design.md §3.1). The
// route collects them while it builds and attaches them to its result, which inherits them to every later body.
type cutterChecks []*topo.HeldCheck

// carry keeps the checks cutter rests on.
func (c *cutterChecks) carry(cutter *topo.Body) { *c = append(*c, cutter.UnrunChecks()...) }

// add keeps one check of the route's own. run MUST read only immutable data.
func (c *cutterChecks) add(run func(context.Context) error) { *c = append(*c, topo.NewHeldCheck(run)) }

// finish gives out, the route's uncommitted result, the collected checks, and one that out removed material from a
// body of volume before.
func (c cutterChecks) finish(out *topo.Body, before float64, what string) {
	after := out.Volume.Value.Base()
	c.add(func(context.Context) error {
		if after >= before {
			return fmt.Errorf(`%w: the %s removed no material`, decaderr.ErrUnsupported, what)
		}
		return nil
	})
	c.attach(out)
}

// attach gives out the collected checks it does not list yet.
func (c cutterChecks) attach(out *topo.Body) {
	for _, check := range c {
		if !slices.Contains(out.HeldChecks, check) {
			out.HeldChecks = append(out.HeldChecks, check)
		}
	}
}
