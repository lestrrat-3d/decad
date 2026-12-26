package proofbound

import "sync/atomic"

// KeptRead holds the answer of a read that depends on one unchanging owner alone, for every later caller. The zero value
// holds none. Several callers may read at once: each that finds no answer reads for itself, and the first answer stays.
type KeptRead[T any] struct {
	kept atomic.Pointer[keptAnswer[T]]
}

type keptAnswer[T any] struct {
	value T
	steps uint64
}

// Of is read's answer. A kept answer still takes the steps of the read that made it, so a limited or canceled budget
// refuses it as it refuses a read. Of keeps no refusal and no error, and no answer under a budget that counts its steps
// elsewhere. read must take its steps through budget.Step and budget.StepN alone, and no caller may change its answer.
func (k *KeptRead[T]) Of(budget *WorkBudget, read func() (T, bool, error)) (T, bool, error) {
	if kept := k.kept.Load(); kept != nil {
		if _, err := budget.StepN(kept.steps); err != nil {
			var none T
			return none, false, err
		}
		return kept.value, true, nil
	}
	before, counted := budget.CountedSteps()
	value, ok, err := read()
	if err != nil || !ok || !counted {
		return value, ok, err
	}
	after, _ := budget.CountedSteps()
	k.kept.CompareAndSwap(nil, &keptAnswer[T]{value: value, steps: after - before})
	return value, true, nil
}
