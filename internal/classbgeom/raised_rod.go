package classbgeom

import (
	"cmp"
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// This file is the class-B Union of a round rod with a box that stands out of
// its side wall (agent-docs/prism-boolean-design.md Part G §3 "Box standing out
// of a rod").

// tryRaisedRod builds that Union from the crossing reach's faces. X is a whole
// circle, Y a rectangle whose one cap lies inside X, and the window Y leaves in
// X's wall lies strictly between X's caps. ok is false for every other pair.
//
// The crossing reach splits both of X's end circles at the window's sides. The
// record it returns here keeps them whole instead: X's caps take its section,
// and its wall is three bands, a whole circle below the window, the arc round
// it, and a whole circle above, which the body publishes as one face.
func tryRaisedRod(ctx context.Context, x prismrecord.Payload, cp Pair) (breprecord.Payload, bool, error) {
	var no breprecord.Payload
	section := x.Profile.Outer.Segments
	if len(section) != 1 || len(cp.y.Profile.Outer.Segments) != 4 {
		return no, false, nil
	}
	circle, ok := section[0].(sectionrecord.CircleSeg)
	if !ok || slices.ContainsFunc(cp.y.Profile.Outer.Segments, func(s sectionrecord.CurveSegment) bool {
		_, line := s.(sectionrecord.LineSeg)
		return !line
	}) {
		return no, false, nil
	}
	b, ok, err := newCBBuild(ctx, x, cp)
	if err != nil || !ok {
		return no, false, err
	}
	b.union = true
	out, err := b.run(ctx)
	if err != nil || b.inside != 1 {
		return no, false, err
	}
	// The faces on X's frame come first: its two caps, then whatever else
	// shares that frame. The three wall pieces come last.
	var faces []breprecord.Face
	var pieces []breprecord.Face
	caps := 0
	for _, f := range out.Faces {
		switch {
		case !f.Planar():
			pieces = append(pieces, f)
			continue
		case f.Frame == x.Frame && f.Sweep == (r3.Vec{}) && (f.Z0 == x.Z0 || f.Z0 == x.Z1):
			region := x.Profile
			f.Region = &region
			caps++
		}
		faces = append(faces, f)
	}
	if caps != 2 || len(pieces) != 3 {
		return no, false, nil
	}
	slices.SortFunc(pieces, func(a, b breprecord.Face) int {
		if (a.Z0 == x.Z0 && a.Z1 == x.Z1) != (b.Z0 == x.Z0 && b.Z1 == x.Z1) {
			if a.Z0 == x.Z0 && a.Z1 == x.Z1 {
				return -1
			}
			return 1
		}
		if a.Z0 < b.Z0 {
			return -1
		}
		return 1
	})
	around, below, above := pieces[0], pieces[1], pieces[2]
	if around.Z0 != x.Z0 || around.Z1 != x.Z1 || below.Z0 != x.Z0 || above.Z1 != x.Z1 || !(below.Z1 < above.Z0) ||
		below.Wall != above.Wall {
		return no, false, nil
	}
	window, err := boundarywalk.WalkOf(below.Wall, nil)
	if err != nil {
		return no, false, err
	}
	whole, err := boundarywalk.WalkOf(circle, nil)
	if err != nil {
		return no, false, err
	}
	// Both whole bands cut the rim they share with the window's two arcs at the window's ends, in the order the circle
	// runs through them.
	cuts := []sectionrecord.Point2{{U: window.StartU, V: window.StartV}, {U: window.EndU, V: window.EndV}}
	slices.SortFunc(cuts, func(p, q sectionrecord.Point2) int {
		return cmp.Compare(brepgeom.WalkSweep(whole, p), brepgeom.WalkSweep(whole, q))
	})
	lower, upper := below, above
	lower.Wall, upper.Wall = circle, circle
	lower.Side0, lower.Side1, upper.Side0, upper.Side1 = nil, nil, nil, nil
	lower.Rim1Cuts, upper.Rim0Cuts = cuts, cuts
	around.Z0, around.Z1 = below.Z1, above.Z0
	around.Side0, around.Side1 = nil, nil
	for _, f := range []breprecord.Face{lower, around, upper} {
		f.Joined = 1
		faces = append(faces, f)
	}
	out.Faces = faces
	out.AssignRoles()
	return out, true, nil
}
