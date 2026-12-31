package cutshape

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Pocket reports a turned part with a blind pocket on its record. Its Booleans and placements read the ordinary mesh cut,
// whose meshes prove closer volumes through a later operation than the record's own.
func Pocket(n *topo.Body) bool {
	p, ok := n.ReadPayload().(revolvebore.Payload)
	return ok && p.Candidate.Pocket != nil
}

// CrowdedPocket reports a blind pocket's record beside a body of live whose box meets its box. A pair read on the record's
// faces is many times slower than one read on the cut, so Verify reads the cut there.
func CrowdedPocket(n *topo.Body, live []*topo.Body) bool {
	if !Pocket(n) {
		return false
	}
	box := func(b *topo.Body) topo.Box {
		return topo.Box{Lo: b.Bounds.Min, Hi: b.Bounds.Max}.Grown(b.Bounds.Bound.Base())
	}
	at := box(n)
	return slices.ContainsFunc(live, func(o *topo.Body) bool { return o != n && at.Meets(box(o)) })
}
