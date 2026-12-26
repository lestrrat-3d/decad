// Package tessaudit decides which payload classes tessellate with a facet
// contact audit that a lower verification level may decline.
package tessaudit

import (
	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/patchchain"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// A faceted payload is absent because nothing runs an audit when it is
// restated: a placement or a boolean that rounded its held vertices leaves the
// fold check on its result (agent-docs/evaluator-design.md §9), and restatement
// moves no coordinate, so there is no audit for a lower level to decline.
//
// A body that rests on an unrun held check, its payload's own or an inherited
// one, is present: only verification runs it (topo.SettleHeldChecks).
func BodyAuditsFacetContact(b *topo.Body) bool {
	return len(b.UnrunChecks()) != 0 || AuditsFacetContact(b.ReadPayload())
}

// AuditsFacetContact reports whether tessellating p runs a facet-contact audit.
func AuditsFacetContact(p topo.Payload) bool {
	if _, ok := p.(breprecord.AllEdgeChamferPayload); ok {
		return true
	}
	if _, ok := p.(patchchain.Payload); ok {
		return true
	}
	if _, ok := p.(stitchrecord.UnstitchPayload); ok {
		return true
	}
	if _, ok := p.(revolveplan.ChainPayload); ok {
		return true
	}
	_, ok := p.(revolveplan.Payload)
	if ok {
		return true
	}
	if _, ok := p.(revolvebore.Payload); ok {
		return true
	}
	if _, ok := p.(revolveinset.Payload); ok {
		return true
	}
	if _, ok := p.(pipejoin.Payload); ok {
		return true
	}
	if _, ok := p.(apartrecord.Payload); ok {
		return true
	}
	if _, ok := p.(revolveinset.Bored); ok {
		return true
	}
	if sp, ok := p.(sweeprecord.Payload); ok {
		return len(sp.Spans) != 0 || sp.Arc
	}
	if sp, ok := p.(sweeprecord.ChainPayload); ok {
		return len(sp.Spans) != 0 || sp.Arc
	}
	if _, ok := p.(patchchain.BodyPayload); ok {
		return true
	}
	sp, ok := p.(stitchrecord.Payload)
	return ok && sp.Tris == nil
}
