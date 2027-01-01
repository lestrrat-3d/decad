package prismplacement

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/denotation"
)

// LevelDenotation records a validated exact prism level.
type LevelDenotation = denotation.LevelDenotation

// DenoteLevel records an exact level and its held displacement.
func DenoteLevel(exact *big.Rat, held, delta float64) LevelDenotation {
	return denotation.DenoteLevel(exact, held, delta)
}

// DenotedLevel returns a copy of the level denoted by the held value.
func DenotedLevel(held, delta float64, d LevelDenotation) *big.Rat {
	return denotation.DenotedLevel(held, delta, d)
}

// SameDenotedLevel reports whether both records prove the same exact level.
func SameDenotedLevel(aHeld, aDelta float64, a LevelDenotation, bHeld, bDelta float64, b LevelDenotation) bool {
	return denotation.SameDenotedLevel(aHeld, aDelta, a, bHeld, bDelta, b)
}

// DenotedShiftedLevel lifts B's denoted level onto A's axis through G5's exact shift.
func DenotedShiftedLevel(pa, pb Operand, held, delta float64, d LevelDenotation) *big.Rat {
	level := DenotedLevel(held, delta, d)
	if level == nil {
		return nil
	}
	return level.Add(level, ZShift(pa, pb))
}

// SharedMotion names one rigid world motion of a record.
type SharedMotion = denotation.SharedMotion

// DenoteMoved records a level as the image of a source level under motion.
func DenoteMoved(source *big.Rat, held, delta float64, motion SharedMotion) LevelDenotation {
	return denotation.DenoteMoved(source, held, delta, motion)
}

// RestateLevel carries a level's record over to a wider bound on the same held float.
func RestateLevel(d LevelDenotation, held, delta, wider float64) LevelDenotation {
	return denotation.Restate(d, held, delta, wider)
}
