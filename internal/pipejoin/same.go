package pipejoin

import (
	"reflect"

	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
)

// SameSet reports whether p and q record one solid, by the fields that fix the point set: the parts, the bore and the
// wall, and by where each bar stands. Face names are not compared. It is false where a part is recorded
// only within a displacement of its own set (agent-docs/interference-design.md §4.1). False only says nothing.
func (p Payload) SameSet(q Payload) bool {
	if p.Wall != q.Wall || len(p.Prisms) != len(q.Prisms) || len(p.More) != len(q.More) || (p.Bore == nil) != (q.Bore == nil) {
		return false
	}
	for i, prism := range p.Prisms {
		other := q.Prisms[i]
		prism.Carriers, prism.BlendCarriers, other.Carriers, other.BlendCarriers = nil, nil, nil, nil // their owners are bodies
		if !revolveseat.ExactPrism(prism) || !reflect.DeepEqual(prism, other) {
			return false
		}
	}
	others := q.Bars()
	for i, bar := range p.Bars() {
		if bar.Feet != others[i].Feet || !samePipe(bar.Pipe, others[i].Pipe) {
			return false
		}
	}
	return p.Bore == nil || samePipe(p.Bore.Pipe, q.Bore.Pipe)
}

// samePipe compares two recorded pipes. A placement writes the transform into every part of a span, the one its kind
// does not read too, so both are placed by their own transform first.
func samePipe(a, b sweeprecord.Payload) bool {
	return a.Off == (sweeprecord.OffPath{}) && reflect.DeepEqual(placed(a, a.Transform()), placed(b, b.Transform()))
}
