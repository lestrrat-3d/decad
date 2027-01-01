package pipejoin

import (
	"reflect"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
)

// SameSet reports whether p and q record one solid, by the fields that fix the point set: the parts, the bore and the
// wall, and by where each bar stands. Face names are not compared. It is false where a part is recorded
// only within a displacement of its own set, and where a prism is an inset tube
// (agent-docs/interference-design.md §4.1). False only says nothing.
func (p Payload) SameSet(budget *proofbound.WorkBudget, q Payload) (bool, error) {
	if p.Wall != q.Wall || len(p.Prisms) != len(q.Prisms) || len(p.More) != len(q.More) || (p.Bore == nil) != (q.Bore == nil) {
		return false, nil
	}
	for i, prism := range p.Prisms {
		if !revolveseat.ExactPrism(prism) {
			return false, nil
		}
		// A tube holds the body it was inset from, so only the prism's own set test may read it.
		if same, err := prism.SameSet(budget, q.Prisms[i]); err != nil || !same {
			return false, err
		}
	}
	others := q.Bars()
	for i, bar := range p.Bars() {
		if bar.Feet != others[i].Feet {
			return false, nil
		}
		if same, err := samePipe(budget, bar.Pipe, others[i].Pipe); err != nil || !same {
			return false, err
		}
	}
	if p.Bore == nil {
		return true, nil
	}
	return samePipe(budget, p.Bore.Pipe, q.Bore.Pipe)
}

// samePipe compares two recorded pipes span by span, each by the record its kind is built from. A span cut along its
// own axis, or moved off the caller's path, says nothing: its record is only near the set it denotes.
func samePipe(budget *proofbound.WorkBudget, a, b sweeprecord.Payload) (bool, error) {
	if a.Off != (sweeprecord.OffPath{}) || b.Off != (sweeprecord.OffPath{}) || len(a.Spans) != len(b.Spans) {
		return false, nil
	}
	for i, x := range a.Spans {
		y := b.Spans[i]
		if x.Axial || y.Axial || x.Arc != y.Arc || x.ReverseArcCaps != y.ReverseArcCaps {
			return false, nil
		}
		var same bool
		var err error
		if x.Arc {
			if !reflect.DeepEqual(x.Revolve.Den, y.Revolve.Den) {
				return false, nil
			}
			same, err = x.Revolve.SameSet(budget, y.Revolve)
		} else {
			same, err = x.Prism.SameSet(budget, y.Prism)
		}
		if err != nil || !same {
			return false, err
		}
	}
	return true, nil
}
