package revolveseat

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Host is a turned body with turned parts in two of its flat faces, which the segments Faces of its outer loop sweep: the
// lower one and then the higher one along its axis.
type Host struct {
	Turned revolveplan.Payload
	Faces  [2]int
}

// OnRing reads the part of a turned host that tool, a full Revolve about a parallel axis, stands in, as a record with no
// parts yet: the ring between two circles about the host's axis whose flat ends lie in two flat faces of the host. In the
// whole column over the ring's section the host holds the ring and nothing else, so a tool inside the column meets the
// ring alone.
//
// It walks the host's meridian once. A segment whose radii do not reach the tool's axis narrows the ring. One that passes
// the axis must be flat, and there must be two of them: the meridian is one closed loop, so the host lies between them.
// The tool's distance only chooses the ring, so nothing rests on it. A tool that does not fit fails in AddVoid.
func OnRing(host, tool revolveplan.Payload) (Inset, bool) {
	// A turned part of a prism has no reading of a shifted arc.
	if !plainRevolve(host) || host.ArcShift != 0 || host.Xform != tool.Xform {
		return Inset{}, false
	}
	m, ok := readLoop(host)
	b := host.Basis()
	if !ok || host.Lift().BasisRound(b) != ([4]float64{}) || !squareBasis(b) {
		return Inset{}, false
	}
	frame, err := r3.NewFrame(b.A3, b.E0, b.E1)
	if err != nil || frame.Origin() != b.A3 || frame.U() != b.E0 || frame.V() != b.E1 || frame.N() != b.W {
		return Inset{}, false
	}
	// The squared distance between the axes, measured square to the host's.
	off := proofarith.DvSub(proofarith.DyVec(tool.Basis().A3), proofarith.DyVec(b.A3))
	x, y := proofarith.DvDot(off, proofarith.DyVec(b.E0)).Rat(), proofarith.DvDot(off, proofarith.DyVec(b.E1)).Rat()
	d2 := point{u: x, v: y}.norm2()

	in, out := new(big.Rat), (*big.Rat)(nil)
	var levels []*big.Rat
	var faces [2]int
	for i, s := range m.segs {
		lo, hi, ok := s.radii()
		if !ok {
			return Inset{}, false
		}
		below, above := new(big.Rat).Mul(hi, hi).Cmp(d2) < 0, new(big.Rat).Mul(lo, lo).Cmp(d2) > 0
		if below && hi.Cmp(in) > 0 {
			in = hi
		}
		if above && (out == nil || lo.Cmp(out) < 0) {
			out = lo
		}
		// A flat face's own radii need not bound the ring: each of its ends is also an end of the next segment, which
		// is below or above, or is another flat face and so bounded the same way.
		if below || above {
			continue
		}
		if !s.line || s.start.z.Cmp(s.end.z) != 0 || len(levels) == 2 {
			return Inset{}, false
		}
		faces[len(levels)] = i
		levels = append(levels, s.start.z)
	}
	if len(levels) != 2 || out == nil || in.Cmp(out) >= 0 {
		return Inset{}, false
	}
	if levels[0].Cmp(levels[1]) > 0 {
		levels[0], levels[1], faces[0], faces[1] = levels[1], levels[0], faces[1], faces[0]
	}
	z0, exact0 := levels[0].Float64()
	z1, exact1 := levels[1].Float64()
	inner, _ := in.Float64()
	if ratOf(inner).Cmp(in) < 0 {
		inner = math.Nextafter(inner, math.Inf(1))
	}
	outer, _ := out.Float64()
	if ratOf(outer).Cmp(out) > 0 {
		outer = math.Nextafter(outer, 0)
	}
	if !exact0 || !exact1 || !(z0 < z1) || !(inner < outer) {
		return Inset{}, false
	}
	rim := func(radius float64) sectionrecord.LoopRecord {
		return sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
			sectionrecord.CircleSeg{Radius: units.Millimeters(radius), TEnd: 1}}}
	}
	ring := prismrecord.Payload{Profile: momentinput.Profile{Outer: rim(outer)}, Frame: frame, Xform: host.Xform, Z0: z0, Z1: z1}
	if inner > 0 {
		ring.Profile.Holes = []sectionrecord.LoopRecord{rim(inner)}
	}
	return Inset{Prism: ring, Host: &Host{Turned: host, Faces: faces}}, true
}

// squareBasis reports that b's three directions are exactly of unit length and square to one another. The ring's caps, whose
// normal the cap proofs take from E0 and E1, are then the host's own flat faces, and a radius is a true distance. b.E1 must
// be exactly W × E0. With E0 × E1 = W that gives E0 the length one, square to W, and E1 the length of W.
func squareBasis(b revolvemesh.RevolveBasis) bool {
	w := proofarith.DyVec(b.W)
	return proofarith.DvEqual(proofarith.DvCross(proofarith.DyVec(b.E0), proofarith.DyVec(b.E1)), w) &&
		proofarith.DyCmp(proofarith.DvDot(w, w), proofarith.MustDyOf(1)) == 0
}

// radii are the least and the greatest distance from the axis of a segment with exact ends. An arc counts by its whole
// carrier circle. ok is false for any other segment.
func (s mseg) radii() (lo, hi *big.Rat, ok bool) {
	switch {
	case s.line && s.whole:
		lo, hi = order(new(big.Rat).Abs(s.start.r), new(big.Rat).Abs(s.end.r))
		return lo, hi, true
	case s.arc && s.whole:
		radius, _ := s.rMax2.Float64()
		radius = math.Sqrt(radius)
		for r := ratOf(radius); r == nil || new(big.Rat).Mul(r, r).Cmp(s.rMax2) < 0; r = ratOf(radius) {
			if r == nil {
				return nil, nil, false
			}
			radius = math.Nextafter(radius, math.Inf(1))
		}
		at, r := new(big.Rat).Abs(s.cr), ratOf(radius)
		if lo = new(big.Rat).Sub(at, r); lo.Sign() < 0 {
			lo.SetInt64(0)
		}
		return lo, new(big.Rat).Add(at, r), true
	}
	return nil, nil, false
}
