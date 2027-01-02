package flatshaft

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file reads a prism of whole lines as a flat: a distance from the axis over the height, along one direction across
// the axis (agent-docs/flat-shaft-design.md §2).

// square is the largest sine or cosine of an angle that still counts as rounding of a right one.
const square = 0x1p-32

// place is a corner of a flat's outline: its distance u from the axis along the flat's direction and its height z.
type place struct{ u, z iv }

// outline is the tool's outline seen across the flat's direction. Edge i runs from corners[i] to the next one and is the
// face with the role roles[i], or a side proven clear of the shaft where that is empty.
type outline struct {
	dir     [2]iv
	corners []place
	roles   []string
}

func pt(x float64) iv { return intervaljet.Point(x) }

func small(x iv) bool { return x.Abs() <= square }

// apart orders a and b: −1 where a is proven below b, 1 where it is proven above and 0 where neither is.
func apart(a, b iv) int {
	switch {
	case a.Hi < b.Lo:
		return -1
	case a.Lo > b.Hi:
		return 1
	}
	return 0
}

func dot2(a [2]iv, b [3]iv) iv { return a[0].Mul(b[0]).Add(a[1].Mul(b[1])) }

// unit2 is a's direction across the axis.
func unit2(x, y iv) ([2]iv, bool) {
	length, ok := x.Sq().Add(y.Sq()).Sqrt()
	if !ok || !(length.Lo > 0.5) {
		return [2]iv{}, false
	}
	a, _ := x.Div(length)
	b, _ := y.Div(length)
	return [2]iv{a, b}, true
}

// across is the direction a quarter turn on from dir about the axis.
func across(dir [2]iv) [2]iv { return [2]iv{dir[1].Neg(), dir[0]} }

// corners are the ends of tool's walls, each at both of its levels, in the order of its outer loop. ok is false for any prism but a
// plain solid one of whole lines without holes.
func corners(f boredshaft.Frame, tool prismrecord.Payload) ([][2][3]iv, bool) {
	if len(tool.Profile.Holes) != 0 || len(tool.Profile.Outer.Segments) < 3 || tool.SectionDelta != 0 || tool.Rounded != nil ||
		tool.SurfaceResult || tool.Carriers != nil || tool.ExactCarriers != nil || len(tool.BlendSegs) != 0 || tool.Xform.IsReflection() ||
		tool.Z0Delta != 0 || tool.Z1Delta != 0 || !(tool.Z1 > tool.Z0) {
		return nil, false
	}
	segs := tool.Profile.Outer.Segments
	out := make([][2][3]iv, len(segs))
	var first, last sectionrecord.Point2
	for i, seg := range segs {
		l, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			return nil, false
		}
		from, to := l.Start, l.End
		switch {
		case l.TStart == 1 && l.TEnd == 0:
			from, to = to, from
		case l.TStart != 0 || l.TEnd != 1:
			return nil, false
		}
		if i == 0 {
			first = from
		} else if from != last {
			return nil, false
		}
		last = to
		for k, z := range [2]float64{tool.Z0, tool.Z1} {
			if out[i][k], ok = f.Point(tool, from, z); !ok {
				return nil, false
			}
		}
	}
	return out, last == first
}

func sideRole(i int) string { return fmt.Sprintf("side(0,%d)", i) }

// outlineOf reads tool about a shaft no wider than radius. ok is false where the tool's own axis is neither along nor
// across the shaft's, where two of its walls reach the shaft from different directions, and where one of its other faces is not proven
// clear of it.
func outlineOf(f boredshaft.Frame, tool prismrecord.Payload, radius float64) (outline, bool) {
	at, ok := corners(f, tool)
	if !ok {
		return outline{}, false
	}
	sweep := f.Dir(tool.Dir(0, 0, 1), tool)
	if small(sweep[0]) && small(sweep[1]) {
		return alongAxis(at, radius)
	}
	if !small(sweep[2]) {
		return outline{}, false
	}
	dir, ok := unit2(sweep[1], sweep[0].Neg())
	if !ok {
		return outline{}, false
	}
	if o, ok := throughAxis(at, dir, radius); ok {
		return o, true
	}
	if o, ok := throughAxis(at, [2]iv{dir[0].Neg(), dir[1].Neg()}, radius); ok {
		return o, true
	}
	if dir, ok = unit2(sweep[0], sweep[1]); !ok {
		return outline{}, false
	}
	if o, ok := onEnd(at, dir, 0, radius); ok {
		return o, true
	}
	return onEnd(at, [2]iv{dir[0].Neg(), dir[1].Neg()}, 1, radius)
}

// throughAxis reads a tool swept across both the axis and dir: its section is the outline itself.
func throughAxis(at [][2][3]iv, dir [2]iv, radius float64) (outline, bool) {
	o := outline{dir: dir}
	v := across(dir)
	var ends [2]iv
	for i, c := range at {
		u := dot2(dir, c[0]).Hull(dot2(dir, c[1]))
		if !(u.Lo > 0) {
			return outline{}, false
		}
		o.corners, o.roles = append(o.corners, place{u: u, z: c[0][2].Hull(c[1][2])}), append(o.roles, sideRole(i))
		for k := range ends {
			if s := dot2(v, c[k]); i == 0 {
				ends[k] = s
			} else {
				ends[k] = ends[k].Hull(s)
			}
		}
	}
	if ends[0].Lo > 0 {
		ends[0], ends[1] = ends[1], ends[0]
	}
	return o, ends[0].Hi < -radius && ends[1].Lo > radius
}

// alongAxis reads a tool swept along the axis: one of its walls passes beside the axis, and its two ends are the outline's.
func alongAxis(at [][2][3]iv, radius float64) (outline, bool) {
	near, area := -1, 0.0
	for i, c := range at {
		n := at[(i+1)%len(at)]
		area += mid(c[0][0])*mid(n[0][1]) - mid(c[0][1])*mid(n[0][0])
		if clearOf(c, n, radius) {
			continue
		}
		if near >= 0 {
			return outline{}, false
		}
		near = i
	}
	if near < 0 {
		return outline{}, false
	}
	a, b := at[near], at[(near+1)%len(at)]
	x, y := b[0][0].Sub(a[0][0]), b[0][1].Sub(a[0][1])
	length, ok := x.Sq().Add(y.Sq()).Sqrt()
	if !ok || !(length.Lo > 0) {
		return outline{}, false
	}
	x, _ = x.Div(length)
	y, _ = y.Div(length)
	dir := [2]iv{y.Neg(), x} // the tool lies on the left of a counterclockwise walk
	if area < 0 {
		dir = [2]iv{y, x.Neg()}
	}
	v := across(dir)
	var u iv
	var ends [2]iv
	for i, c := range [2][2][3]iv{a, b} {
		along, off := dot2(v, c[0]).Hull(dot2(v, c[1])), dot2(dir, c[0]).Hull(dot2(dir, c[1]))
		if i == 0 {
			u = off
		}
		u, ends[i] = u.Hull(off), along
	}
	if ends[0].Lo > 0 {
		ends[0], ends[1] = ends[1], ends[0]
	}
	if !(u.Lo > 0) || !(ends[0].Hi < -radius) || !(ends[1].Lo > radius) {
		return outline{}, false
	}
	var level [2]iv
	for i, c := range at {
		for k := range level {
			if i == 0 {
				level[k] = c[k][2]
			}
			level[k] = level[k].Hull(c[k][2])
		}
	}
	return boxed(dir, u, level, sideRole(near), [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}, radius), true
}

// onEnd reads a tool swept along dir or against it: its end near is the flat, and the two walls across the axis are the
// outline's ends.
func onEnd(at [][2][3]iv, dir [2]iv, near int, radius float64) (outline, bool) {
	v := across(dir)
	var u iv
	for i, c := range at {
		d := dot2(dir, c[near])
		if i == 0 {
			u = d
		}
		u = u.Hull(d)
		if !(dot2(dir, c[1-near]).Lo > radius) {
			return outline{}, false
		}
	}
	if !(u.Lo > 0) {
		return outline{}, false
	}
	var level []iv
	var roles []string
	for i, c := range at {
		n := at[(i+1)%len(at)]
		from, to := dot2(v, c[0]).Hull(dot2(v, c[1])), dot2(v, n[0]).Hull(dot2(v, n[1]))
		if min(from.Lo, to.Lo) > radius || max(from.Hi, to.Hi) < -radius {
			continue
		}
		z := c[0][2].Hull(c[1][2]).Hull(n[0][2]).Hull(n[1][2])
		if max(from.Lo, to.Lo) <= radius || min(from.Hi, to.Hi) >= -radius || z.Width() > square*radius {
			return outline{}, false
		}
		level, roles = append(level, z), append(roles, sideRole(i))
	}
	if len(level) != 2 {
		return outline{}, false
	}
	if level[0].Lo > level[1].Lo {
		level[0], level[1], roles[0], roles[1] = level[1], level[0], roles[1], roles[0]
	}
	face := provenance.RoleCapStart
	if near == 1 {
		face = provenance.RoleCapEnd
	}
	return boxed(dir, u, [2]iv{level[0], level[1]}, face, [2]string{roles[0], roles[1]}, radius), true
}

// boxed is the outline of a flat at the distance u between two ends across the axis.
func boxed(dir [2]iv, u iv, level [2]iv, face string, ends [2]string, radius float64) outline {
	if level[0].Lo > level[1].Lo {
		level[0], level[1], ends[0], ends[1] = level[1], level[0], ends[1], ends[0]
	}
	far := pt(2*radius + u.Hi)
	return outline{dir: dir,
		corners: []place{{u, level[0]}, {u, level[1]}, {far, level[1]}, {far, level[0]}},
		roles:   []string{face, ends[1], "", ends[0]}}
}

// clearOf reports whether the wall between the corners a and b is proven farther than radius from the axis at every height.
func clearOf(a, b [2][3]iv, radius float64) bool {
	from, to := [2]iv{a[0][0].Hull(a[1][0]), a[0][1].Hull(a[1][1])}, [2]iv{b[0][0].Hull(b[1][0]), b[0][1].Hull(b[1][1])}
	x, y := to[0].Sub(from[0]), to[1].Sub(from[1])
	// The line's distance is |from × (to − from)| over its length, and the nearest point lies between the corners only where
	// the two dot products differ in sign.
	cross, length := from[0].Mul(y).Sub(from[1].Mul(x)), x.Sq().Add(y.Sq())
	need := pt(radius).Sq()
	if away := max(cross.Lo, -cross.Hi); away > 0 && pt(away).Sq().Lo > need.Mul(length).Hi {
		return true
	}
	nearest := from
	if to[0].Mul(x).Add(to[1].Mul(y)).Hi < 0 {
		nearest = to
	} else if !(from[0].Mul(x).Add(from[1].Mul(y)).Lo > 0) {
		return false
	}
	return nearest[0].Sq().Add(nearest[1].Sq()).Lo > need.Hi
}

func mid(x iv) float64 { return x.Lo + (x.Hi-x.Lo)/2 }
