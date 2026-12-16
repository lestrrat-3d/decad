package planar

import (
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// sharedPrep keeps the derived data of a pose record that several callers reach
// (HoldPose). Each part is built on first use, as an unshared planarPrep builds
// it, and published through its own atomic pointer; a builder that loses the
// race drops its copy for the published one. A published value is never
// written, and no part refers to a solid or a planarPrep, so the record lives
// no longer for holding it.
type sharedPrep struct {
	boxes             atomic.Pointer[floatBoxSet]
	triTree, edgeTree atomic.Pointer[boxTree]
	// sides holds each triangle's side planes, filled as sidePlanes asks.
	sides []atomic.Pointer[facetSides]
}

// floatBoxSet is the outward float boxes floatBoxes builds.
type floatBoxSet struct{ vert, tri, edge, normal []floatBox }

// facetSides is one triangle's side planes and their outward float boxes.
type facetSides struct {
	planes [3]proof.DyV3
	boxes  [3]floatBox
}

// publishOnce stores v in an empty slot and returns the value the slot holds.
func publishOnce[T any](slot *atomic.Pointer[T], v *T) *T {
	if slot.CompareAndSwap(nil, v) {
		return v
	}
	return slot.Load()
}

// sharedTree returns the tree in slot, building it over boxes when empty.
func sharedTree(slot *atomic.Pointer[boxTree], boxes []floatBox) *boxTree {
	if t := slot.Load(); t != nil {
		return t
	}
	return publishOnce(slot, newBoxTree(boxes))
}

// sharedFloatBoxes is floatBoxes over a shared record.
func (p *planarPrep) sharedFloatBoxes() {
	b := p.shared.boxes.Load()
	if b == nil {
		p.buildFloatBoxes()
		b = publishOnce(&p.shared.boxes, &floatBoxSet{p.vertBox, p.triBox, p.edgeBox, p.normalBox})
	}
	p.vertBox, p.triBox, p.edgeBox, p.normalBox = b.vert, b.tri, b.edge, b.normal
}

// sharedSidePlanes is sidePlanes over a shared record.
func (p *planarPrep) sharedSidePlanes(t int) (*[3]proof.DyV3, *[3]floatBox) {
	slot := &p.shared.sides[t]
	f := slot.Load()
	if f == nil {
		f = new(facetSides)
		p.computeSidePlanes(t, &f.planes, &f.boxes)
		f = publishOnce(slot, f)
	}
	return &f.planes, &f.boxes
}
