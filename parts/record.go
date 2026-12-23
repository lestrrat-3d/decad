package parts

import (
	"fmt"

	"github.com/lestrrat-3d/decad"
)

// record is what a result was read from: the Set, and the parts whose body
// carried a check that Document.Verify had not run (agent-docs/parts-design.md §3.5).
// BOM, JointReport, Exploded and Views carry one, and publish its names as Unproven.
//
// Results name parts and joints, and a name means nothing in another Set. A
// call that takes a result therefore asks madeFrom before it reads one.
type record struct {
	set      *Set
	unproven []string // in Set order
}

// read notes one body reading of the named part. Calls come in Set order.
func (r *record) read(name string, proven bool) {
	if !proven {
		r.unproven = append(r.unproven, name)
	}
}

// madeFrom refuses, with decad.ErrDegenerate, a result that was not made by a
// query of s. what names the result in the error.
func (r record) madeFrom(s *Set, what string) error {
	if r.set == nil {
		return fmt.Errorf("parts: %w: the %s was not returned by a query of a set", decad.ErrDegenerate, what)
	}
	if r.set != s {
		return fmt.Errorf("parts: %w: the %s is of another set", decad.ErrDegenerate, what)
	}
	return nil
}
