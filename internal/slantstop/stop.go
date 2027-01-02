// Package slantstop reads a flat face as the slanted end of a sweep: the exact plane it lies on and its outline, seen along
// the sweep (agent-docs/orthogonal-design.md B22).
package slantstop

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/decad/internal/slantprism"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

type point = [3]*big.Rat

// Stop is a stop face as a sweep from one sketch plane meets it.
type Stop struct {
	end   slantend.End
	trim  []slantend.Point // the corners of the outline in order, in section coordinates
	frame r3.Frame
}

// Of reads face for a sweep along frame's normal. ok is false where the face's record does not prove its plane and its
// outline, and where the plane is square to the sweep, parallel to it, or outside the slopes a slantprism takes. The error
// names an outline this build does not take on a face that is a slanted stop otherwise.
func Of(face *topo.Face, frame r3.Frame) (stop Stop, ok bool, err error) {
	corners, exact, straight := outline(face)
	if !exact {
		return Stop{}, false, nil
	}
	m, err := slantend.MapOf(frame, r3.Identity())
	if err != nil {
		return Stop{}, false, nil //nolint:nilerr // the ordinary route reports it
	}
	stop.frame = frame
	var levels []*big.Rat
	for _, c := range corners {
		local, ok := solve(m, c)
		if !ok {
			return Stop{}, false, nil
		}
		stop.trim, levels = append(stop.trim, slantend.Point{local[0], local[1]}), append(levels, local[2])
	}
	if stop.end, ok = through(stop.trim, levels); !ok || !slantprism.TakesSlope(stop.end) {
		return Stop{}, false, nil
	}
	if len(face.Loops) != 1 || !straight {
		return Stop{}, false, fmt.Errorf(`%w: a slanted stop face must have one outline of straight edges and no hole`, decaderr.ErrUnsupported)
	}
	if turning(stop.trim) == 0 {
		return Stop{}, false, fmt.Errorf(`%w: a slanted stop face must have a convex outline`, decaderr.ErrUnsupported)
	}
	return stop, true, nil
}

// Sweep is the record of the sweep of profile from start up to the stop, moved on by offset along the travel. offset lies within delta
// of the one it stands for.
func (s Stop) Sweep(profile momentinput.Profile, start extent.Start, offset *big.Rat, delta float64) (slantprism.Payload, error) {
	if !s.holds(profile.Outer.Segments) {
		return slantprism.Payload{}, fmt.Errorf(`%w: the profile reaches past the stop face: a slanted stop face must hold the whole profile, seen along the sweep`, decaderr.ErrUnsupported)
	}
	out, err := slantprism.New(profile, s.frame, start, s.end)
	if err != nil || offset.Sign() == 0 && delta == 0 {
		return out, err
	}
	moved := new(big.Rat).Neg(offset)
	if out.Below {
		moved = offset
	}
	end := s.end.Less(moved)
	end.Delta = proofbound.AbsSumUpper(end.Delta, delta)
	below := out.Below
	if out, err = slantprism.New(profile, s.frame, start, end); err != nil {
		return slantprism.Payload{}, err
	}
	if out.Below != below {
		return slantprism.Payload{}, fmt.Errorf(`%w: the to-face offset pulls the stop behind the sketch plane`, decaderr.ErrDegenerate)
	}
	return out, nil
}

// holds reports a proof that the outline of segments lies inside the trim or on it.
func (s Stop) holds(segments []sectionrecord.CurveSegment) bool {
	side := big.NewRat(int64(turning(s.trim)), 1)
	for i, p := range s.trim {
		q := s.trim[(i+1)%len(s.trim)]
		du, dv := new(big.Rat).Sub(q[0], p[0]), new(big.Rat).Sub(q[1], p[1])
		inward := slantend.End{A: dv.Neg(dv.Mul(dv, side)), B: du.Mul(du, side), C: new(big.Rat)}
		least, ok := inward.Less(inward.Level(p[0], p[1])).Least(segments)
		if !ok || least.Lo.Sign() < 0 {
			return false
		}
	}
	return true
}

// outline lists the exact world corners of face's outer loop in order. exact is false where one of them is rounded or the
// face is not proven flat. straight is false where an edge is no straight line; the corners still lie on the face's plane.
func outline(face *topo.Face) (corners []point, exact, straight bool) {
	if token, ok := face.PrismConstruction(); ok {
		if pp, ok := face.Body.Payload.(prismrecord.Payload); ok {
			kind, loop, segment := token.Place()
			if corners, exact, straight = prismOutline(pp, kind, loop, segment); exact {
				return corners, true, straight
			}
		}
	}
	// The face of a mesh result keeps the route that cuts with its polygon (B19).
	if _, ok := face.Body.Payload.(facetedrecord.Payload); ok {
		return nil, false, false
	}
	if _, ok := face.Surface.(surfacegeom.Plane); !ok || len(face.Loops) == 0 || !face.FlatPatch && (face.NormalBound != 0 || face.InsetPlane || face.RetainedTag || face.ExtentDelta != 0) {
		return nil, false, false
	}
	straight = true
	for _, use := range face.Loops[0].CoEdges {
		at := use.Edge.Start
		if !use.Forward {
			at = use.Edge.End
		}
		if at == nil || at.Bound.Mag() != 0 {
			return nil, false, false
		}
		corner, ok := massmoment.ExactVec(at.Position)
		if !ok {
			return nil, false, false
		}
		if _, ok := use.Edge.Curve.(surfacegeom.Line3); !ok {
			straight = false
		}
		corners = append(corners, corner)
	}
	return corners, true, straight
}

// prismOutline reads a wall or a cap of a prism from its record, which no placement rounds.
func prismOutline(pp prismrecord.Payload, kind topo.PrismFaceKind, loop, segment int) (corners []point, exact, straight bool) {
	if pp.SectionDelta != 0 || pp.InsetBlend || prismrecord.HasInset(pp) {
		return nil, false, false
	}
	m, err := slantend.MapOf(pp.Frame, pp.Xform)
	if err != nil {
		return nil, false, false
	}
	place := func(p slantend.Point, z *big.Rat) point {
		var out point
		for i := range out {
			out[i] = new(big.Rat).Set(m.O[i])
			for k, x := range [3]*big.Rat{p[0], p[1], z} {
				out[i].Add(out[i], new(big.Rat).Mul(m.L[i][k], x))
			}
		}
		return out
	}
	z0, z1 := pp.DenotedZ0(), pp.DenotedZ1()
	switch kind {
	case topo.PrismFaceWall:
		loops := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
		if z0 == nil || z1 == nil || loop < 0 || loop >= len(loops) || segment < 0 || segment >= len(loops[loop].Segments) {
			return nil, false, false
		}
		line, ok := loops[loop].Segments[segment].(sectionrecord.LineSeg)
		if !ok {
			return nil, false, false
		}
		p, q := slantend.LineEnds(line)
		if p[0] == nil || p[1] == nil || q[0] == nil || q[1] == nil {
			return nil, false, false
		}
		return []point{place(p, z0), place(q, z0), place(q, z1), place(p, z1)}, true, true
	case topo.PrismFaceCapStart, topo.PrismFaceCapEnd:
		z := z0
		if kind == topo.PrismFaceCapEnd {
			z = z1
		}
		if z == nil {
			return nil, false, false
		}
		straight = true
		for _, seg := range pp.Profile.Outer.Segments {
			line, ok := seg.(sectionrecord.LineSeg)
			if !ok {
				straight = false
				continue
			}
			p, _ := slantend.LineEnds(line)
			if p[0] == nil || p[1] == nil {
				return nil, false, false
			}
			corners = append(corners, place(p, z))
		}
		if !straight {
			// Any three points of the plane tell its slope, for the refusal.
			zero, one := new(big.Rat), big.NewRat(1, 1)
			corners = []point{place(slantend.Point{zero, zero}, z), place(slantend.Point{one, zero}, z), place(slantend.Point{zero, one}, z)}
		}
		return corners, true, straight
	}
	return nil, false, false
}

// solve is the section point whose exact image under m is at.
func solve(m slantend.Map, at point) (point, bool) {
	det := massmoment.Determinant(m.L)
	if det.Sign() == 0 {
		return point{}, false
	}
	var out point
	for k := range out {
		l := m.L
		for i := range l {
			l[i][k] = new(big.Rat).Sub(at[i], m.O[i])
		}
		out[k] = massmoment.Determinant(l)
		out[k].Quo(out[k], det)
	}
	return out, true
}

// through is the plane that holds the levels over all points. ok is false where there is none, or it is parallel to the
// sweep.
func through(points []slantend.Point, levels []*big.Rat) (slantend.End, bool) {
	if len(points) < 3 {
		return slantend.End{}, false
	}
	step := func(i int) point {
		return point{new(big.Rat).Sub(points[i][0], points[0][0]), new(big.Rat).Sub(points[i][1], points[0][1]), new(big.Rat).Sub(levels[i], levels[0])}
	}
	for i := 1; i < len(points); i++ {
		for j := i + 1; j < len(points); j++ {
			p, q := step(i), step(j)
			det := minor(p, q, 0, 1)
			if det.Sign() == 0 {
				continue
			}
			a, b := minor(p, q, 2, 1), minor(p, q, 0, 2)
			end := slantend.End{A: a.Quo(a, det), B: b.Quo(b, det), C: new(big.Rat)}
			end = end.Less(new(big.Rat).Sub(end.Level(points[0][0], points[0][1]), levels[0]))
			for k, at := range points {
				if end.Level(at[0], at[1]).Cmp(levels[k]) != 0 {
					return slantend.End{}, false
				}
			}
			return end, true
		}
	}
	return slantend.End{}, false
}

func minor(p, q point, i, j int) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(p[i], q[j]), new(big.Rat).Mul(p[j], q[i]))
}

// turning is the sense in which a convex outline runs, +1 counterclockwise, and 0 for an outline that is not convex.
func turning(points []slantend.Point) int {
	sense := 0
	for i := range points {
		a, b, c := points[i], points[(i+1)%len(points)], points[(i+2)%len(points)]
		du, dv := new(big.Rat).Sub(b[0], a[0]), new(big.Rat).Sub(b[1], a[1])
		eu, ev := new(big.Rat).Sub(c[0], b[0]), new(big.Rat).Sub(c[1], b[1])
		turn := proofarith.SubRat(new(big.Rat), du.Mul(du, ev), dv.Mul(dv, eu)).Sign()
		if turn != 0 && sense != 0 && turn != sense {
			return 0
		}
		if sense == 0 {
			sense = turn
		}
	}
	return sense
}
