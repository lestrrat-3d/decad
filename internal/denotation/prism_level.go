package denotation

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// SharedMotion names one rigid world motion of a record: the frame and
// placement the source was recorded under, the pattern's held inputs and the
// instance it moved to. Two equal values move the same plane to the same plane.
type SharedMotion struct {
	Frame             r3.Frame
	Xform             r3.Transform
	Circular          bool
	Dir, Center, Axis r3.Vec
	Step              string
	Count, Index      int
}

// LevelDenotation is the exact rational a held sweep level denotes, recorded
// beside the held float and the displacement bound it was proven against
// (agent-docs/prism-boolean-design.md Part S §2.1). The zero value records nothing.
//
// The held float and bound are part of the record so that a copy which
// rewrites the level without restating its denotation cannot carry a stale
// rational: DenotedLevel answers only for the exact held float and bound the
// denotation was recorded with.
//
// A moved record carries source and motion instead of exact: the true level is
// the image under motion of the source level's plane, which a tilted held frame
// leaves off every level of its own. DenotedLevel answers nil for it, and only
// a comparison with another level of the same motion reads it.
type LevelDenotation struct {
	exact       *big.Rat
	held, delta float64
	source      *big.Rat
	motion      *SharedMotion
}

// DenoteMoved records that held denotes, within delta, the source level moved by
// motion. It returns the zero value when source is nil or held lies farther than
// delta from it.
func DenoteMoved(source *big.Rat, held, delta float64, motion SharedMotion) LevelDenotation {
	if source == nil || !(proofarith.RationalFloatError(source, held) <= delta) {
		return LevelDenotation{}
	}
	return LevelDenotation{held: held, delta: delta, source: new(big.Rat).Set(source), motion: &motion}
}

// MovedLevel returns the source level and motion recorded for a moved held level.
func MovedLevel(held, delta float64, d LevelDenotation) (*big.Rat, SharedMotion, bool) {
	if d.motion == nil || d.held != held || d.delta != delta {
		return nil, SharedMotion{}, false
	}
	return new(big.Rat).Set(d.source), *d.motion, true
}

// Restate carries the record of a level held with delta over to the wider bound
// that a result built from several operands states for the same held float.
func Restate(d LevelDenotation, held, delta, wider float64) LevelDenotation {
	if exact := DenotedLevel(held, delta, d); exact != nil {
		return DenoteLevel(exact, held, wider)
	}
	if source, motion, ok := MovedLevel(held, delta, d); ok {
		return DenoteMoved(source, held, wider, motion)
	}
	return LevelDenotation{}
}

// Unshared drops a moved record. A producer that moves the record again, or
// states it under another placement, calls it.
func (d LevelDenotation) Unshared() LevelDenotation {
	if d.motion != nil {
		return LevelDenotation{}
	}
	return d
}

// DenoteLevel records exact as the level that held denotes within delta. It
// returns the zero value when exact is nil, or when held lies farther than
// delta from exact, which disproves the producer's claim.
func DenoteLevel(exact *big.Rat, held, delta float64) LevelDenotation {
	if exact == nil || !(proofarith.RationalFloatError(exact, held) <= delta) {
		return LevelDenotation{}
	}
	return LevelDenotation{exact: new(big.Rat).Set(exact), held: held, delta: delta}
}

// DenotedLevel returns the exact level a held level denotes, or nil when no
// record proves it. A level with zero displacement denotes its own held
// float. A displaced level needs a denotation recorded for that same held
// float and bound. The result is a fresh value the caller may modify.
func DenotedLevel(held, delta float64, d LevelDenotation) *big.Rat {
	if d.exact != nil && d.held == held && d.delta == delta {
		return new(big.Rat).Set(d.exact)
	}
	if delta == 0 {
		return proofarith.FloatRat(held)
	}
	return nil
}

// SameDenotedLevel reports whether both records prove the same exact level.
func SameDenotedLevel(aHeld, aDelta float64, aDenoted LevelDenotation, bHeld, bDelta float64, bDenoted LevelDenotation) bool {
	a := DenotedLevel(aHeld, aDelta, aDenoted)
	if a == nil {
		return false
	}
	b := DenotedLevel(bHeld, bDelta, bDenoted)
	if b == nil {
		return false
	}
	return a.Cmp(b) == 0
}
