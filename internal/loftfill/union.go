// Package loftfill builds the union of a holed straight-walled Loft and a coaxial cylinder that fills every hole
// (agent-docs/loft-design.md §22). The result denotes the Loft of the two outer loops.
package loftfill

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Union tries the filled loft in either operand order. ok=false with a nil error is a miss.
func Union(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	loft, isLoft := a.Payload.(loftrecord.Payload)
	toolFirst := !isLoft
	if toolFirst {
		a, b = b, a
		loft, isLoft = a.Payload.(loftrecord.Payload)
	}
	tool, isPrism := b.Payload.(prismrecord.Payload)
	if !isLoft || !isPrism || !a.Solid || !b.Solid || !plainLoft(loft) || !plainPrism(tool) {
		return nil, false, nil
	}
	start, ok := fills(loft, tool)
	if !ok {
		return nil, false, nil
	}

	next := loft
	next.Profile0 = momentinput.Profile{Outer: loft.Profile0.Outer}
	next.Profile1 = momentinput.Profile{Outer: loft.Profile1.Outer}
	if len(loft.Alignment) != 0 {
		next.Alignment = loft.Alignment[:1:1]
	}
	// The chord target is the only reader of the record areas, and straight walls take no chords.
	next.SourceIdentity, next.Held = nil, nil
	next.Verts, next.Tris, next.Walls = nil, nil, 0
	next.CapStartCount, next.Cell, next.Side, next.Segment = 0, nil, nil, nil
	next.TwistAreaCells = nil
	named, ok := faceNames(a, b, start, toolFirst)
	if !ok {
		return nil, false, nil
	}
	next.FaceNames = named
	body, err := loftrecord.Build(ctx, env, next, proofbound.NewWorkBudget(ctx),
		freeform.NewFreeformWork(), freeform.NewFreeformWork())
	if err != nil {
		// The ordinary Boolean answers a pair this record does not build.
		return nil, false, ctx.Err()
	}
	topo.InheritHeldChecks(ctx, body, []*topo.Body{a, b})
	// The checks of the operands run here, over a few triangles, so a point query answers before Verify.
	for _, check := range body.UnrunChecks() {
		if check.Run(ctx) != nil {
			return nil, false, ctx.Err()
		}
	}
	return body, true, nil
}

func plainLoft(p loftrecord.Payload) bool {
	return p.Xform == r3.Identity() && p.AuthenticatedReconstruction && !p.SurfaceResult && !p.ThroughBoreCut &&
		!p.AnalyticBore && p.FaceNames == nil && len(p.BlendSegs) == 0 && p.ConstructionDelta == 0 && p.JoinDelta == 0 &&
		p.JoinPlaneGap == 0 && len(p.ConstructionArcUpper) == 0 && len(p.ConstructionLengthExtra) == 0 &&
		len(p.ConstructionPathGap) == 0 && len(p.Profile0.Holes) != 0 && len(p.Profile0.Holes) == len(p.Profile1.Holes)
}

func plainPrism(p prismrecord.Payload) bool {
	z0, z1 := p.DenotedZ0(), p.DenotedZ1()
	return p.Xform == r3.Identity() && !p.SurfaceResult && p.SectionDelta == 0 && p.Z0Delta == 0 && p.Z1Delta == 0 &&
		len(p.BlendSegs) == 0 && p.ExactCarriers == nil && p.Carriers == nil && p.BlendCarriers == nil &&
		p.Rounded == nil && !p.InsetBlend && z0 != nil && z1 != nil && z0.Cmp(rat(p.Z0)) == 0 &&
		z1.Cmp(rat(p.Z1)) == 0 && len(p.Profile.Holes) == 0 && len(p.Profile.Outer.Segments) == 1
}

type vec [3]*big.Rat

type point [2]*big.Rat

func rat(v float64) *big.Rat { return new(big.Rat).SetFloat64(v) }

// axis reads a unit vector that lies exactly along a coordinate axis.
func axis(v r3.Vec) (vec, bool) {
	ones, zeros := 0, 0
	for _, c := range [3]float64{v.X, v.Y, v.Z} {
		switch c {
		case 1, -1:
			ones++
		case 0:
			zeros++
		}
	}
	if ones != 1 || zeros != 2 {
		return vec{}, false
	}
	return vec{rat(v.X), rat(v.Y), rat(v.Z)}, true
}

func exact(v r3.Vec) (vec, bool) {
	out := vec{rat(v.X), rat(v.Y), rat(v.Z)}
	return out, out[0] != nil && out[1] != nil && out[2] != nil
}

func mul(a, b *big.Rat) *big.Rat { return new(big.Rat).Mul(a, b) }
func add(a, b *big.Rat) *big.Rat { return new(big.Rat).Add(a, b) }
func sub(a, b *big.Rat) *big.Rat { return new(big.Rat).Sub(a, b) }

func dot(a, b vec) *big.Rat { return add(add(mul(a[0], b[0]), mul(a[1], b[1])), mul(a[2], b[2])) }

// cross2 is the z part of (b−a)×(c−a).
func cross2(a, b, c point) *big.Rat {
	return sub(mul(sub(b[0], a[0]), sub(c[1], a[1])), mul(sub(b[1], a[1]), sub(c[0], a[0])))
}

func length2(a, b point) *big.Rat {
	u, v := sub(b[0], a[0]), sub(b[1], a[1])
	return add(mul(u, u), mul(v, v))
}

// corners reads a loop of whole straight segments as its walk-start points, moved by offset.
func corners(loop sectionrecord.LoopRecord, offset point) ([]point, bool) {
	out := make([]point, len(loop.Segments))
	var ends []point
	for i, segment := range loop.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return nil, false
		}
		from, to := line.Start, line.End
		switch {
		case line.TStart == 0 && line.TEnd == 1:
		case line.TStart == 1 && line.TEnd == 0:
			from, to = to, from
		default:
			return nil, false
		}
		u, v := rat(from.U), rat(from.V)
		s, t := rat(to.U), rat(to.V)
		if u == nil || v == nil || s == nil || t == nil {
			return nil, false
		}
		out[i] = point{add(u, offset[0]), add(v, offset[1])}
		ends = append(ends, point{add(s, offset[0]), add(t, offset[1])})
	}
	for i := range out {
		next := out[(i+1)%len(out)]
		if ends[i][0].Cmp(next[0]) != 0 || ends[i][1].Cmp(next[1]) != 0 {
			return nil, false
		}
	}
	return out, len(out) >= 3
}

// fills proves that tool spans exactly the two section planes of loft, holds every hole corner strictly inside its
// circle and lies strictly inside both outer loops, whose matching edges are parallel, so every outer wall is a plane.
// start reports whether tool's start cap lies on loft's start plane.
func fills(loft loftrecord.Payload, tool prismrecord.Payload) (start, ok bool) {
	u, okU := axis(loft.Plane0.U)
	v, okV := axis(loft.Plane0.V)
	if !okU || !okV || loft.Plane1.U != loft.Plane0.U || loft.Plane1.V != loft.Plane0.V {
		return false, false
	}
	normal, okN := axis(loft.Plane0.U.Cross(loft.Plane0.V))
	toolNormal, okT := axis(tool.Frame.N())
	o0, ok0 := exact(loft.Plane0.Origin)
	o1, ok1 := exact(loft.Plane1.Origin)
	o, okO := exact(tool.Frame.Origin())
	tu, okTU := axis(tool.Frame.U())
	tv, okTV := axis(tool.Frame.V())
	if !okN || !okT || !ok0 || !ok1 || !okO || !okTU || !okTV {
		return false, false
	}
	side := dot(normal, toolNormal)
	if side.Sign() == 0 {
		return false, false
	}
	level0, level1 := dot(o0, normal), dot(o1, normal)
	z0 := add(dot(o, normal), mul(side, rat(tool.Z0)))
	z1 := add(dot(o, normal), mul(side, rat(tool.Z1)))
	switch {
	case z0.Cmp(level0) == 0 && z1.Cmp(level1) == 0:
		start = true
	case z0.Cmp(level1) != 0 || z1.Cmp(level0) != 0:
		return false, false
	}

	circle, isCircle := tool.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !isCircle || min(circle.TStart, circle.TEnd) != 0 || max(circle.TStart, circle.TEnd) != 1 {
		return false, false
	}
	cu, cv, r := rat(circle.Center.U), rat(circle.Center.V), rat(circle.Radius.Base())
	if cu == nil || cv == nil || r == nil || r.Sign() <= 0 {
		return false, false
	}
	var world vec
	for i := range world {
		world[i] = sub(add(add(o[i], mul(cu, tu[i])), mul(cv, tv[i])), o0[i])
	}
	center := point{dot(world, u), dot(world, v)}
	radius2 := mul(r, r)

	var shift vec
	for i := range shift {
		shift[i] = sub(o1[i], o0[i])
	}
	offsets := [2]point{{new(big.Rat), new(big.Rat)}, {dot(shift, u), dot(shift, v)}}

	var outer [2][]point
	for i, profile := range [2]momentinput.Profile{loft.Profile0, loft.Profile1} {
		var read bool
		if outer[i], read = corners(profile.Outer, offsets[i]); !read {
			return false, false
		}
		for _, loop := range profile.Holes {
			hole, read := corners(loop, offsets[i])
			if !read || slices.ContainsFunc(hole, func(p point) bool { return length2(center, p).Cmp(radius2) >= 0 }) {
				return false, false
			}
		}
	}

	n := len(outer[0])
	if len(outer[1]) != n {
		return false, false
	}
	offset := 0
	if len(loft.Alignment) != 0 {
		offset = loft.Alignment[0]
	}
	if offset < 0 || offset >= n {
		return false, false
	}
	winding := cross2(outer[0][0], outer[0][1], outer[0][2%n]).Sign()
	if winding == 0 {
		return false, false
	}
	for i, loop := range outer {
		for j := range n {
			p, q := loop[j], loop[(j+1)%n]
			// Turns of one sign make a simple polygon convex.
			if cross2(p, q, loop[(j+2)%n]).Sign() != winding {
				return false, false
			}
			across := cross2(p, q, center)
			if across.Sign() != winding || mul(across, across).Cmp(mul(radius2, length2(p, q))) <= 0 {
				return false, false
			}
			if i != 0 {
				continue
			}
			s, t := outer[1][(j+offset)%n], outer[1][(j+offset+1)%n]
			du, dv := sub(q[0], p[0]), sub(q[1], p[1])
			eu, ev := sub(t[0], s[0]), sub(t[1], s[1])
			if sub(mul(du, ev), mul(dv, eu)).Sign() != 0 || add(mul(du, eu), mul(dv, ev)).Sign() <= 0 {
				return false, false
			}
		}
	}
	return start, true
}

func facesOf(body *topo.Body) []*topo.Face {
	var out []*topo.Face
	for _, lump := range body.Lumps {
		for _, shell := range lump.Shells {
			out = append(out, shell.Faces...)
		}
	}
	return out
}

// faceNames lists, for each role the Loft of the outer loops gives a face, the roles the ordinary union gives that
// face: a wall keeps the outer wall of a, and a cap takes the roles of both operands' caps on its plane. start reports
// whether b's start cap lies on a's start plane, and toolFirst that b was the first operand, whose roles come first.
func faceNames(a, b *topo.Body, start, toolFirst bool) (map[string][]provenance.Ref, bool) {
	refs := func(from *topo.Body, role string) []provenance.Ref {
		var out []provenance.Ref
		for _, face := range facesOf(from) {
			all := face.AllOrigins()
			if slices.ContainsFunc(all, func(ref provenance.Ref) bool { return ref.Role == role }) {
				out = append(out, all...)
			}
		}
		return out
	}
	capStart, capEnd := provenance.RoleCapStart, provenance.RoleCapEnd
	other := map[string]string{capStart: capStart, capEnd: capEnd}
	if !start {
		other[capStart], other[capEnd] = capEnd, capStart
	}
	outer, ok := a.Payload.(loftrecord.Payload)
	if !ok {
		return nil, false
	}
	roles := []string{capStart, capEnd}
	for j := range outer.Profile0.Outer.Segments {
		for side := range 2 {
			roles = append(roles, fmt.Sprintf("side(0,%d,%d)", j, side))
		}
	}
	named := make(map[string][]provenance.Ref, len(roles))
	for _, role := range roles {
		named[role] = refs(a, role)
		if len(named[role]) == 0 {
			return nil, false
		}
		if across, isCap := other[role]; isCap {
			tool := refs(b, across)
			if len(tool) == 0 {
				return nil, false
			}
			if toolFirst {
				named[role] = append(tool, named[role]...)
			} else {
				named[role] = append(named[role], tool...)
			}
		}
	}
	return named, true
}
