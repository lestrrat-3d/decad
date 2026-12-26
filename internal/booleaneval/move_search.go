package booleaneval

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// moveSearchKey marks the second evaluation of contactRetry, which runs the
// proximity gate only to learn where to move the second operand.
type moveSearchKey struct{}

func withMoveSearch(ctx context.Context) context.Context {
	return context.WithValue(context.WithValue(ctx, gateRunKey{}, false), moveSearchKey{}, true)
}

// withoutMoveSearch is ctx with the gate reading every face pair.
func withoutMoveSearch(ctx context.Context) context.Context {
	return context.WithValue(ctx, moveSearchKey{}, nil)
}

// searchesMove reports whether the gate of an unmoved pair may stop once its
// contacts leave no move. It may not where a chain-depth refusal of a later
// face pair would start a trial of its own, nor where the attempt spends a
// budget that outlives it, which a second scan would find partly spent.
func searchesMove(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher) bool {
	switch meshes.(type) {
	case *radialInsetMesher, *stationMesher:
		return false
	}
	return proofbound.CarriedWork(ctx) == nil && ctx.Value(moveSearchKey{}) != nil && gaptol.Reach(ctx) > 0 && ctx.Value(torusSlabTrialKey{}) == nil &&
		coarseTrial(ctx, op, a, b) == nil
}

// moveSearch collects the contacts of an unmoved pair and reports when no
// translation of the second operand can open them. Every piece of the operand
// has to open its own contacts, so one piece without a direction ends the
// search. More contacts never bring a direction back: groupContacts keeps every
// contact it holds, and a Decisive one stays wanted (wantedContacts). The gate's
// contacts start no growth either (growShifted).
type moveSearch struct {
	op      meshbool.OperationKind
	reach   float64
	pc      pieces
	byPiece map[int][]meshbool.TouchContact
	stopped bool
}

func newMoveSearch(op meshbool.OperationKind, reach float64, pc pieces) *moveSearch {
	return &moveSearch{op: op, reach: reach, pc: pc}
}

// add takes the contacts of one more face pair.
func (s *moveSearch) add(contacts []meshbool.TouchContact) bool {
	next := groupContacts(s.pc, s.byPiece, contacts)
	for c, held := range next {
		s.stopped = s.stopped || noMoveOpens(held, len(s.byPiece[c]), s.reach)
	}
	s.byPiece = next
	return s.stopped
}

// rescans reports whether the pair has to be read again without the stop. The
// wall proof that follows a stopped gate may be one the full gate never asks
// for, so neither its separation nor its refusal decides anything. Only a
// cancellation ends the attempt.
func (s *moveSearch) rescans(separated bool, err error) bool {
	if s == nil || !s.stopped || errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return false
	}
	return separated || err != nil
}

// moveRounding keeps noMoveOpens on the side of a move where float rounding
// could decide otherwise. It lowers each m before the roots, which grow without
// limit in m as m nears 1, and widens the final comparison as well.
const moveRounding = 1e-9

// noMoveOpens reports that no translation of at most reach opens contacts. The
// first known contacts were tested against each other before.
//
// A unit direction u, turned to the sense the operation wants, has to satisfy
// u·n ≥ m for the normal n of every Decisive contact, where m is the larger of
// shiftSignMargin (shiftOpens) and shiftMargin·Slack/reach (shiftNeed no longer
// than reach). So u lies within acos(m) of n. Two normals more than
// acos(m₁) + acos(m₂) apart share no such u, which reads
// n₁·n₂ < m₁·m₂ − √(1−m₁²)·√(1−m₂²).
func noMoveOpens(contacts []meshbool.TouchContact, known int, reach float64) bool {
	least := func(c meshbool.TouchContact) float64 {
		return max(shiftSignMargin, shiftMargin*c.Slack/reach) - moveRounding
	}
	for i := known; i < len(contacts); i++ {
		c := contacts[i]
		m := least(c)
		if m > 1 {
			return true // Its slack alone passes the reach.
		}
		if !directed(c) {
			continue
		}
		for _, e := range contacts[:i] {
			if !directed(e) {
				continue
			}
			k := least(e)
			if c.NormalA.Dot(e.NormalA) < m*k-math.Sqrt(max(0, 1-m*m))*math.Sqrt(max(0, 1-k*k))-moveRounding {
				return true
			}
		}
	}
	return false
}

// directed reports whether c names the sense it has to open in.
func directed(c meshbool.TouchContact) bool { return c.Decisive && c.NormalA.Len() > 0 }
