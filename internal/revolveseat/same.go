package revolveseat

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// SamePrism reports whether p and q are one record of an exact prism, so that both state one solid.
func SamePrism(p, q prismrecord.Payload) bool {
	return p.Frame == q.Frame && p.Xform == q.Xform && p.Z0 == q.Z0 && p.Z1 == q.Z1 && ExactPrism(p) && ExactPrism(q) &&
		p.Rounded == nil && q.Rounded == nil && !p.InsetBlend && !q.InsetBlend && sameProfile(p.Profile, q.Profile)
}

// SameRevolve reports whether p and q are one record of an exact full Revolve, so that both state one solid.
func SameRevolve(p, q revolveplan.Payload) bool {
	return p.Frame == q.Frame && p.Xform == q.Xform && p.Ax == q.Ax && p.OutlineDelta() == 0 && q.OutlineDelta() == 0 &&
		p.Den.OneTurn() && q.Den.OneTurn() && plainRevolve(p) && plainRevolve(q) && sameProfile(p.Profile, q.Profile)
}

// sameProfile reads lines, arcs and circles, field by field. Any other curve answers false.
func sameProfile(p, q momentinput.Profile) bool {
	same := func(a, b sectionrecord.LoopRecord) bool {
		return slices.EqualFunc(a.Segments, b.Segments, func(s, t sectionrecord.CurveSegment) bool {
			switch s.(type) {
			case sectionrecord.LineSeg, sectionrecord.ArcSeg, sectionrecord.CircleSeg:
				return s == t
			}
			return false
		})
	}
	return same(p.Outer, q.Outer) && slices.EqualFunc(p.Holes, q.Holes, same)
}
