package stackedshell

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
)

// A boss flush with one or two adjacent sides of its plate, agent-docs/modify-design.md Part G §3.1a. Its root is
// rounded on the sides inside the plate only. Each rounding ends flat on the flush side's inner wall, which is
// one face from the plate's floor to the cavity's top, notched by the quarter arc.

// flushSides reports which sides of plate boss stands on, when it is one side or two adjacent ones and the boss
// is strictly inside the plate elsewhere.
func flushSides(plate, boss prismshell.BossRect) ([4]bool, bool) {
	var flush [4]bool
	outward := [4]float64{-1, 1, 1, -1}
	for k, level := range sideLevels(boss) {
		at := sideLevels(plate)[k]
		flush[k] = level == at
		if !flush[k] && !(outward[k]*(at-level) > 0) {
			return flush, false
		}
	}
	_, _, ok := openRun(flush)
	return flush, ok
}

// flushRoom requires each side of boss inside the plate to stand farther than t from the plate's inner wall.
func flushRoom(plate, boss prismshell.BossRect, flush [4]bool, t float64) bool {
	outward := [4]float64{-1, 1, 1, -1}
	inner := sideLevels(plate.Inset(t))
	for k, level := range sideLevels(boss) {
		if !flush[k] && !(outward[k]*(inner[k]-level) > 0) {
			return false
		}
	}
	return true
}

// flushChains states the partial fillet band over the boss clipped to the plate's inset rectangle, and checks
// that its contour is the upper inset exactly.
func flushChains(ctx context.Context, lower, boss prismshell.BossRect, flush [4]bool,
	t float64) (*prismshell.FlushBoss, bool, error) {
	first, n, _ := openRun(flush)
	root := prismshell.BossRect{U0: max(boss.U0, lower.U0), V0: max(boss.V0, lower.V0),
		U1: min(boss.U1, lower.U1), V1: min(boss.V1, lower.V1)}
	upper := boss.Inset(t)
	out := &prismshell.FlushBoss{Root: root, Side: cutChain(root, first, n, 0), Cap: cutChain(upper, first, n, 0),
		Selected: make([]bool, 4)}
	amounts := make([]float64, 4)
	for k := range 4 {
		if !flush[k] {
			out.Selected[k], amounts[k] = true, t
		}
	}
	budget := proofbound.NewWorkBudget(ctx)
	loop, err := capblend.OneLoopCornerLoop(budget, root.Profile().Outer, freeform.NewFreeformWork())
	if err != nil {
		return nil, false, err
	}
	if len(loop.Walks) != 4 {
		return nil, false, nil
	}
	contour, _, capWalk, capArc, err := offset2d.PartialFilletContour(budget, loop.Walks, out.Selected,
		make([]bool, 4), amounts, offset2d.ShellTol)
	if err != nil {
		return nil, false, err
	}
	want := upper.Profile().Outer.Segments
	if len(contour) != len(want) || slices.ContainsFunc(contour, func(s sectionrecord.CurveSegment) bool {
		line, ok := s.(sectionrecord.LineSeg)
		corners := rectCorners(upper)
		return !ok || !slices.Contains(corners[:], line.Start) || !slices.Contains(corners[:], line.End)
	}) {
		return nil, false, nil
	}
	out.CapWalk, out.CapArc = capWalk, capArc
	return out, true, nil
}

// flushWalls appends the upper cavity's walls inside the plate and the notched wall of each flush side, whose
// arcs it records as the chains' terminals. levels are the cavity's bottom, the ledge, the root and the
// cavity's top.
func (r *record) flushWalls(sp stackedrecord.Payload, lower, upper prismshell.BossRect, chain *prismshell.FlushBoss,
	flush [4]bool, levels [4]float64, t float64) bool {
	bottom, ledge, root, top := levels[0], levels[1], levels[2], levels[3]
	first, n, _ := openRun(flush)
	uc := rectCorners(upper)
	for k := range 4 {
		if !flush[k] {
			r.p.Faces = append(r.p.Faces, breprecord.Face{Frame: sp.Frame,
				Wall: brepgeom.ReverseSegment(lineTo(uc[k], uc[(k+1)%4])), Z0: root, Z1: top})
			continue
		}
		uWall := k == sideUHi || k == sideULo
		s0, s1, m0, m1 := lower.U0, lower.U1, upper.U0, upper.U1
		axis := 1
		if uWall {
			s0, s1, m0, m1 = lower.V0, lower.V1, upper.V0, upper.V1
			axis = 0
		}
		frame, _, err := brepgeom.AxisFrame(sp.Frame, axis)
		if err != nil {
			return false
		}
		segs, arcs := flushWallLoop([4]float64{s0, s1, m0, m1}, [4]float64{bottom, ledge, root, top}, t)
		if !uWall {
			for i := range arcs {
				if arcs[i] >= 0 {
					arcs[i] = len(segs) - 1 - arcs[i]
				}
			}
			segs = swapLoop(segs)
		}
		region := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: segs}}
		at := sideLevels(lower)[k]
		// The chains start on the side before the first inner one and end on the side after the last one. With
		// one flush side both are that side.
		for end, side := range [2]int{(first + 3) % 4, (first + n) % 4} {
			if k != side {
				continue
			}
			point := rectCorners(chain.Root)[(first+end*n)%4]
			coord := point.U
			if uWall {
				coord = point.V
			}
			i := arcs[0]
			if coord > (m0+m1)/2 {
				i = arcs[1]
			}
			if i < 0 {
				return false
			}
			chain.Terminals[end] = prismshell.FlushTerminal{Face: len(r.p.Faces), Seg: i,
				Walk: (first + end*(n-1)) % 4}
		}
		r.p.Faces = append(r.p.Faces, breprecord.Face{Frame: frame, Region: &region, Z0: at, Z1: at,
			Outward: k == sideULo || k == sideVLo})
	}
	return true
}

// flushWallLoop is a flush side's inner wall in (s, z): the lower cavity's rectangle from bottom to ledge under
// the upper cavity's m0..m1 up to top. Where the upper cavity stops short of the wall's end, a quarter arc about
// the root edge joins the two. It walks counter-clockwise, and arcs holds the index of the low and of the high
// arc, −1 where there is none.
func flushWallLoop(s, z [4]float64, t float64) ([]sectionrecord.CurveSegment, [2]int) {
	s0, s1, m0, m1 := s[0], s[1], s[2], s[3]
	bottom, ledge, root, top := z[0], z[1], z[2], z[3]
	pt := func(s, z float64) sectionrecord.Point2 { return sectionrecord.Point2{U: s, V: z} }
	var out []sectionrecord.CurveSegment
	arcs := [2]int{-1, -1}
	at := pt(s0, bottom)
	line := func(to sectionrecord.Point2) {
		out = append(out, lineTo(at, to))
		at = to
	}
	arc := func(end int, center, to sectionrecord.Point2) {
		arcs[end] = len(out)
		out = append(out, brepgeom.ArcPiece(center, at, to, false))
		at = to
	}
	line(pt(s1, bottom))
	if m1 < s1 {
		line(pt(s1, ledge))
		line(pt(m1+t, ledge))
		arc(1, pt(m1+t, root), pt(m1, root))
	}
	line(pt(m1, top))
	line(pt(m0, top))
	if m0 > s0 {
		line(pt(m0, root))
		arc(0, pt(m0-t, root), pt(m0-t, ledge))
		line(pt(s0, ledge))
	}
	line(pt(s0, bottom))
	return out, arcs
}
