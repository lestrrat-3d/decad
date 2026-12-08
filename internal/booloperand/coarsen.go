package booloperand

import (
	"errors"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// MaxOperandCoarsenings is how many times a revolve-meshed operand's chord request may
// be doubled past the pair tolerance, so it never exceeds 2^3 = 8 times it. The
// cap is fixed; no caller sets it (agent-docs/revolve-loft-design.md, Operand coarsening §2).
const MaxOperandCoarsenings = 3

// CoarsensOperand reports whether err, the refusal of meshing b at its current
// chord request, is one a coarser request can answer: a revolve operand, or a
// sweep operand with an arc span (meshed as a revolve), whose mesh ran into a
// work ceiling, the facet ceiling of one mesh or the facet-contact audit's
// pair ceiling. Both ceilings grow as the chord shrinks. Every other refusal,
// and every other payload, is final.
//
// A nil err asks only whether b's payload is one the ladder applies to.
func CoarsensOperand(b *topo.Body, err error) bool {
	if !revolveMeshed(b.Payload) {
		return false
	}
	if err == nil {
		return true
	}
	var limit *proofbound.WorkLimitError
	return errors.As(err, &limit)
}

// revolveMeshed reports whether payload is a revolve, or a sweep whose mesh
// holds a revolve mesh: a one-span arc sweep or a composite sweep with an arc
// span. Each such mesh is one meridian chording times one angular count.
func revolveMeshed(payload any) bool {
	switch p := payload.(type) {
	case revolveplan.Payload:
		return true
	case sweeprecord.Payload:
		if p.Arc {
			return true
		}
		for _, span := range p.Spans {
			if span.Arc {
				return true
			}
		}
	}
	return false
}
