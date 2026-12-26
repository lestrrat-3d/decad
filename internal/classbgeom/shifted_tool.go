package classbgeom

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// ShiftedTool re-expresses Y's record into g, Y's axes at the reference
// origin: every coordinate moves by the exact rational dot of the origin
// difference with its axis. The shift is admitted only where every shifted
// coordinate and level is itself a float, so the re-expression rounds
// nothing, and each denoted level moves by the same shift: a datum plane and its CreateOffsetPlane at a float distance meet
// that, and a pair whose sums would round misses. So does one whose axes, stored
// to rounding, do not carry the shift back to the origin difference (ShiftedRecord).
//
// With rounded, a level whose sum rounds is admitted where the level it denotes is
// known: it is held at the nearest float, its displacement grows by that rounding, and
// the denoted level is recorded beside it. A blind cut holds its floor by the same
// rule, so a pocket and a boss drawn at one depth hold one float.
func ShiftedTool(ref r3.Frame, y prismrecord.Payload, g r3.Frame, rounded bool) (prismrecord.Payload, bool) {
	loops := append([]sectionrecord.LoopRecord{y.Profile.Outer}, y.Profile.Holes...)
	moved, z0, z1, ok := ShiftedRecord(ref, y.Frame, g, loops, y.Z0, y.Z1)
	out := y
	out.Frame = g
	out.Profile = momentinput.Profile{Outer: moved[0], Holes: moved[1:]}
	out.Z0, out.Z1 = z0, z1
	out.Z0Denoted = restatedLevel(y.Z0, y.Z0Delta, y.Z0Denoted, 1, z0)
	out.Z1Denoted = restatedLevel(y.Z1, y.Z1Delta, y.Z1Denoted, 1, z1)
	out.Walks = nil
	if ok || !rounded {
		return out, ok
	}
	// The sections must still move exactly, and so must level 0, which gives the shift.
	moved, z0, _, ok = ShiftedRecord(ref, y.Frame, g, loops, 0, 0)
	if !ok {
		return prismrecord.Payload{}, false
	}
	out.Profile = momentinput.Profile{Outer: moved[0], Holes: moved[1:]}
	shift := proofarith.FloatRat(z0)
	out.Z0, out.Z0Delta, out.Z0Denoted, ok = roundedLevel(y.Z0, y.Z0Delta, y.Z0Denoted, shift)
	if !ok {
		return prismrecord.Payload{}, false
	}
	out.Z1, out.Z1Delta, out.Z1Denoted, ok = roundedLevel(y.Z1, y.Z1Delta, y.Z1Denoted, shift)
	return out, ok && out.Z0 < out.Z1
}

// roundedLevel is a level moved by shift, held at the nearest float, with its
// displacement and the exact level it denotes. ok is false where that is not known.
func roundedLevel(held, delta float64, d prismplacement.LevelDenotation, shift *big.Rat) (float64, float64, prismplacement.LevelDenotation, bool) {
	exact := prismplacement.DenotedLevel(held, delta, d)
	if exact == nil {
		return 0, 0, prismplacement.LevelDenotation{}, false
	}
	moved := new(big.Rat).Add(proofarith.FloatRat(held), shift)
	at, _ := moved.Float64()
	if round := proofarith.RationalFloatError(moved, at); round != 0 {
		delta = proofbound.AbsSumUpper(delta, round)
	}
	return at, delta, prismplacement.DenoteLevel(exact.Add(exact, shift), at, delta), !proofbound.IsNonFinite(at) && !proofbound.IsNonFinite(delta)
}

// restatedLevel is the denotation d of the displaced level held, stated for the level
// at on an axis that runs sign's way: the denoted level moves by sign times held's own
// exact move to at. It records nothing where d does not answer for held and delta.
func restatedLevel(held, delta float64, d prismplacement.LevelDenotation, sign, at float64) prismplacement.LevelDenotation {
	if delta == 0 {
		return prismplacement.LevelDenotation{}
	}
	off := prismplacement.DenotedLevel(held, delta, d)
	if off == nil {
		return prismplacement.LevelDenotation{}
	}
	off.Sub(off, proofarith.FloatRat(held))
	off.Mul(off, proofarith.FloatRat(sign))
	return prismplacement.DenoteLevel(new(big.Rat).Add(proofarith.FloatRat(at), off), at, delta)
}
