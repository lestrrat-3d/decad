package brepgeom

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/r3"
)

// Embed maps one face's local axes into the first face's reference frame.
// The signed permutation preserves recorded coordinates exactly.
type Embed struct {
	Axis [3]int
	Sign [3]float64
}

// Canon maps a face-local point into reference coordinates. Adding zero
// canonicalizes negative zero so equal points compare as map keys.
func (e Embed) Canon(u, v, z float64) [3]float64 {
	var out [3]float64
	for i, x := range [3]float64{u, v, z} {
		out[e.Axis[i]] = e.Sign[i]*x + 0
	}
	return out
}

// Local is Canon's inverse.
func (e Embed) Local(c [3]float64) [3]float64 {
	var out [3]float64
	for i := range out {
		out[i] = e.Sign[i]*c[e.Axis[i]] + 0
	}
	return out
}

// Embeds requires every frame to share the first origin and to carry a
// handed signed permutation of its axes. unsupported is the caller's sentinel.
func Embeds(frames []r3.Frame, unsupported error) ([]Embed, error) {
	ref := frames[0]
	refAxes := [3]r3.Vec{ref.U(), ref.V(), ref.N()}
	out := make([]Embed, len(frames))
	for fi, frame := range frames {
		if frame.Origin() != ref.Origin() {
			return nil, fmt.Errorf(`%w: brep face %d's frame does not share the reference origin`, unsupported, fi)
		}
		var e Embed
		used := [3]bool{}
		for i, a := range [3]r3.Vec{frame.U(), frame.V(), frame.N()} {
			found := false
			for j, b := range refAxes {
				switch {
				case a == b:
					e.Axis[i], e.Sign[i], found = j, 1, true
				case a == b.Scale(-1):
					e.Axis[i], e.Sign[i], found = j, -1, true
				}
				if found {
					break
				}
			}
			if !found || used[e.Axis[i]] {
				return nil, fmt.Errorf(`%w: brep face %d's frame is not a signed permutation of the reference frame`, unsupported, fi)
			}
			used[e.Axis[i]] = true
		}
		if determinant(e) < 0 {
			return nil, fmt.Errorf(`%w: brep face %d's frame reverses the reference frame's handedness`, unsupported, fi)
		}
		out[fi] = e
	}
	return out, nil
}

func determinant(e Embed) float64 {
	det := e.Sign[0] * e.Sign[1] * e.Sign[2]
	inversions := 0
	for i := range 3 {
		for j := i + 1; j < 3; j++ {
			if e.Axis[i] > e.Axis[j] {
				inversions++
			}
		}
	}
	if inversions%2 == 1 {
		det = -det
	}
	return det
}

// Part names the boundary piece whose edge use is recorded.
type Part int

const (
	LoopSeg Part = iota
	Rim0
	Rim1
	Side0
	Side1
)

// EdgeKey identifies a line by sorted endpoints, an arc by its centre,
// axis and directed ends, and a whole circle by its centre, axis and radius.
type EdgeKey struct {
	Circular, Closed bool
	A, B, C          [3]float64
	Axis             int
	Radius           float64
}

// LineKey sorts the endpoints by their first distinct reference coordinate.
func LineKey(a, b [3]float64) EdgeKey {
	for i := range 3 {
		if a[i] != b[i] {
			if a[i] > b[i] {
				a, b = b, a
			}
			break
		}
	}
	return EdgeKey{A: a, B: b}
}

// CurveKey keys a walk at one level and reports its counterclockwise sense
// about the reference axis. The frame's signed map keeps handedness.
func CurveKey(e Embed, w survey2d.SegmentWalk, z float64) (EdgeKey, bool) {
	from, to := e.Canon(w.StartU, w.StartV, z), e.Canon(w.EndU, w.EndV, z)
	if !w.IsCircular() {
		return LineKey(from, to), false
	}
	ccw := (w.Th1 > w.Th0) == (e.Sign[2] > 0)
	key := EdgeKey{Circular: true, C: e.Canon(w.CU, w.CV, z), Axis: e.Axis[2]}
	if w.Closed {
		key.Closed, key.Radius = true, w.Radius
		return key, ccw
	}
	if !ccw {
		from, to = to, from
	}
	key.A, key.B = from, to
	return key, ccw
}

// NoSweep is a face's Sweep when it is no wall: a planar cap, floor or
// ceiling.
const NoSweep = -1

// Use is the edge identity and direction needed to pair face uses. A side
// piece's SideDelta holds the level displacements at its two ends, lower
// first. Sweep is the reference axis the use's face sweeps along as a wall —
// a swept face's own, a planar face's recorded one, NoSweep for a cap — and
// Outward is a planar face's outward flag. Record is the recorded segment a
// rim or loop-segment use walks, nil on a side line. Piece is one more than the
// index of a rim's piece where the rim is cut into several edges
// (FaceWalks.Rim0), and zero for any other use.
type Use struct {
	Face            int
	Loop            int
	Seg             int
	Piece           int
	Part            Part
	Key             EdgeKey
	From, To        [3]float64
	DirFrom, DirTo  [3]float64
	Sense, DirSense bool
	Walk            survey2d.SegmentWalk
	Record          sectionrecord.CurveSegment
	Level           float64
	LevelDelta      float64
	SideDelta       [2]float64
	Sweep           int
	Outward         bool
}

// StartBound is the per-component bound on the distance from DirFrom, the
// held start of a rim's or loop segment's walk, to the point its Record
// denotes there (boundarywalk.DenotedStartBound). It is the walk's own start
// bound except at an arc's natural t = 1 end, which adds the arc's radial
// residual.
func (u Use) StartBound() proofbound.WalkEndBound {
	return boundarywalk.DenotedStartBound(u.Record, u.Walk)
}

// EndBound is StartBound for DirTo, the walk's held end.
func (u Use) EndBound() proofbound.WalkEndBound {
	return boundarywalk.DenotedEndBound(u.Record, u.Walk)
}

// Split is one level strictly inside a swept face's interval at which a side
// line is a vertex of the body, with that level's displacement.
type Split struct {
	Z, ZDelta float64
}

// FaceWalks is one validated face's recorded walks and sweep levels. Side0
// and Side1 are a swept face's side-line splits, ascending. A planar face
// states its outward flag and, when it restates a straight wall as a plane,
// the reference axis that wall sweeps along (NoSweep for a cap); a swept
// face's axis is its own frame normal's, and Build reads it from Embed.
// PlanarSegs and WallSeg are the recorded segments Planar and Wall walk, in
// the same order; Build copies each onto its uses' Record.
//
// Rim0 and Rim1 are the edges a swept circular face's rim at Z0 and at Z1 is cut
// into, in the wall's walk order, where a vertex of the body lies inside the rim
// (agent-docs/prism-boolean-design.md Part G §4.2 "Rim pieces"). Empty is the
// whole rim as one edge.
type FaceWalks struct {
	Rim0, Rim1       []RimPiece
	Embed            Embed
	Planar           [][]survey2d.SegmentWalk
	PlanarSegs       [][]sectionrecord.CurveSegment
	Wall             survey2d.SegmentWalk
	WallSeg          sectionrecord.CurveSegment
	IsPlanar         bool
	Outward          bool
	Sweep            int
	Z0, Z1           float64
	Z0Delta, Z1Delta float64
	Side0, Side1     []Split
}

// RimPiece is one edge of a swept face's rim: an arc of the wall's circle.
type RimPiece struct {
	Seg  sectionrecord.CurveSegment
	Walk survey2d.SegmentWalk
}

// ArcPiece is the arc about center from one point to another, walked in the
// given sense. A wall's rim piece and the planar loop segment that shares it
// are both made here, so their records, walks and edge keys are identical.
func ArcPiece(center, from, to sectionrecord.Point2, ccw bool) sectionrecord.CurveSegment {
	if ccw {
		return sectionrecord.ArcSeg{Center: center, Start: from, End: to, TStart: 0, TEnd: 1}
	}
	return sectionrecord.ArcSeg{Center: center, Start: to, End: from, TStart: 1, TEnd: 0}
}

// WalkSweep is the angle the circular walk w turns through from its start to
// p, in [0, 2π).
func WalkSweep(w survey2d.SegmentWalk, p sectionrecord.Point2) float64 {
	d := math.Atan2(p.V-w.CV, p.U-w.CU) - math.Atan2(w.StartV-w.CV, w.StartU-w.CU)
	if w.Th1 < w.Th0 {
		d = -d
	}
	if d < 0 {
		d += 2 * math.Pi
	}
	if d >= 2*math.Pi {
		d -= 2 * math.Pi
	}
	return d
}

// SideLevels lists a side's levels from Z0 through its splits to Z1, each
// with its displacement.
func (f FaceWalks) SideLevels(side1 bool) []Split {
	splits := f.Side0
	if side1 {
		splits = f.Side1
	}
	out := make([]Split, 0, len(splits)+2)
	out = append(out, Split{Z: f.Z0, ZDelta: f.Z0Delta})
	out = append(out, splits...)
	return append(out, Split{Z: f.Z1, ZDelta: f.Z1Delta})
}

// Topology holds each face's uses in walk order and paired edge indices.
// Open lists the uses whose key the caller named open, one per key, in use
// order; EdgeOf holds -1 for each of them.
type Topology struct {
	Walls      map[int]survey2d.SegmentWalk
	Planar     map[int][][]survey2d.SegmentWalk
	Uses       []Use
	Edges      [][2]int
	EdgeOf     []int
	Open       []int
	FaceUses   [][]int
	CoordUpper float64
}

// Build records every face's uses, then pairs them by exact edge identity.
// Every face's walks must already have passed the caller's record audit.
// open names edge keys the record bounds on one side only, because a face
// outside the record closes them (a route L band,
// agent-docs/modify-design.md Part G §4.2); nil names none.
func Build(faces []FaceWalks, open map[EdgeKey]struct{}, unsupported error) (*Topology, error) {
	topo := &Topology{
		Walls:    map[int]survey2d.SegmentWalk{},
		Planar:   map[int][][]survey2d.SegmentWalk{},
		FaceUses: make([][]int, len(faces)),
	}
	add := func(u Use) {
		topo.FaceUses[u.Face] = append(topo.FaceUses[u.Face], len(topo.Uses))
		topo.Uses = append(topo.Uses, u)
	}
	for fi, f := range faces {
		e := f.Embed
		topo.CoordUpper = math.Max(topo.CoordUpper, math.Max(math.Abs(f.Z0), math.Abs(f.Z1)))
		if f.IsPlanar {
			for li, loop := range f.Planar {
				for si, w := range loop {
					topo.CoordUpper = math.Max(topo.CoordUpper, momentinput.WalkCoordinateUpper(w))
					u := Use{Face: fi, Loop: li, Seg: si, Part: LoopSeg, Walk: w, Record: f.PlanarSegs[li][si],
						Level: f.Z0, LevelDelta: f.Z0Delta, Sweep: f.Sweep, Outward: f.Outward}
					u.Key, u.Sense = CurveKey(e, w, f.Z0)
					u.DirSense = u.Sense
					u.From, u.To = e.Canon(w.StartU, w.StartV, f.Z0), e.Canon(w.EndU, w.EndV, f.Z0)
					u.DirFrom, u.DirTo = u.From, u.To
					add(u)
				}
			}
			topo.Planar[fi] = f.Planar
			continue
		}
		w := f.Wall
		topo.CoordUpper = math.Max(topo.CoordUpper, momentinput.WalkCoordinateUpper(w))
		topo.Walls[fi] = w
		s0, s1 := e.Canon(w.StartU, w.StartV, f.Z0), e.Canon(w.StartU, w.StartV, f.Z1)
		t0, t1 := e.Canon(w.EndU, w.EndV, f.Z0), e.Canon(w.EndU, w.EndV, f.Z1)
		_ = t0
		rim := func(part Part, z, zDelta float64, from, to, dirFrom, dirTo [3]float64, reversed bool) Use {
			u := Use{Face: fi, Loop: -1, Seg: -1, Part: part, Walk: w, Record: f.WallSeg, Level: z, LevelDelta: zDelta,
				From: from, To: to, DirFrom: dirFrom, DirTo: dirTo, Sweep: e.Axis[2]}
			u.Key, u.Sense = CurveKey(e, w, z)
			u.DirSense = u.Sense
			if reversed {
				u.Sense = !u.Sense
			}
			return u
		}
		// pieces adds a cut rim's edges: Rim0's in walk order, Rim1's against it.
		pieces := func(part Part, list []RimPiece, z, zDelta float64) {
			for n := range list {
				i := n
				if part == Rim1 {
					i = len(list) - 1 - n
				}
				pw := list[i].Walk
				from, to := e.Canon(pw.StartU, pw.StartV, z), e.Canon(pw.EndU, pw.EndV, z)
				u := Use{Face: fi, Loop: -1, Seg: -1, Piece: i + 1, Part: part, Walk: pw, Record: list[i].Seg, Level: z,
					LevelDelta: zDelta, From: from, To: to, DirFrom: from, DirTo: to, Sweep: e.Axis[2]}
				u.Key, u.Sense = CurveKey(e, pw, z)
				u.DirSense = u.Sense
				if part == Rim1 {
					u.From, u.To, u.Sense = to, from, !u.Sense
				}
				add(u)
			}
		}
		if len(f.Rim0) != 0 {
			pieces(Rim0, f.Rim0, f.Z0, f.Z0Delta)
		} else {
			add(rim(Rim0, f.Z0, f.Z0Delta, s0, t0, s0, t0, false))
		}
		if w.Closed {
			if len(f.Rim1) != 0 {
				pieces(Rim1, f.Rim1, f.Z1, f.Z1Delta)
			} else {
				add(rim(Rim1, f.Z1, f.Z1Delta, s1, s1, s1, s1, true))
			}
			continue
		}
		// Each side line is one use per piece between consecutive levels:
		// Side1 walks up the wall's end, Side0 down its start.
		levels1 := f.SideLevels(true)
		for i := 0; i+1 < len(levels1); i++ {
			lo, hi := e.Canon(w.EndU, w.EndV, levels1[i].Z), e.Canon(w.EndU, w.EndV, levels1[i+1].Z)
			add(Use{Face: fi, Loop: -1, Seg: -1, Part: Side1, Key: LineKey(lo, hi), Sweep: e.Axis[2],
				From: lo, To: hi, DirFrom: lo, DirTo: hi, SideDelta: [2]float64{levels1[i].ZDelta, levels1[i+1].ZDelta}})
		}
		if len(f.Rim1) != 0 {
			pieces(Rim1, f.Rim1, f.Z1, f.Z1Delta)
		} else {
			add(rim(Rim1, f.Z1, f.Z1Delta, t1, s1, s1, t1, true))
		}
		levels0 := f.SideLevels(false)
		for i := len(levels0) - 1; i > 0; i-- {
			lo, hi := e.Canon(w.StartU, w.StartV, levels0[i-1].Z), e.Canon(w.StartU, w.StartV, levels0[i].Z)
			add(Use{Face: fi, Loop: -1, Seg: -1, Part: Side0, Key: LineKey(lo, hi), Sweep: e.Axis[2],
				From: hi, To: lo, DirFrom: lo, DirTo: hi, SideDelta: [2]float64{levels0[i-1].ZDelta, levels0[i].ZDelta}})
		}
	}
	var err error
	topo.Edges, topo.EdgeOf, topo.Open, err = Pair(topo.Uses, open, unsupported)
	if err != nil {
		return nil, err
	}
	return topo, nil
}

// Pair requires each edge to bound exactly two distinct faces. The first use
// is the owner whose natural direction and geometry define the edge. A key in
// open must instead be used exactly once, and every key in open must be used:
// its use is returned in the third result, and its EdgeOf entry is -1.
func Pair(uses []Use, open map[EdgeKey]struct{}, unsupported error) ([][2]int, []int, []int, error) {
	byKey := map[EdgeKey][]int{}
	var order []EdgeKey
	for ui, u := range uses {
		if _, seen := byKey[u.Key]; !seen {
			order = append(order, u.Key)
		}
		byKey[u.Key] = append(byKey[u.Key], ui)
	}
	edgeOf := make([]int, len(uses))
	var edges [][2]int
	var openUses []int
	for _, key := range order {
		pair := byKey[key]
		if _, ok := open[key]; ok {
			if len(pair) != 1 {
				return nil, nil, nil, fmt.Errorf(`%w: a chamfer band's boundary edge must bound exactly one face of the record; one bounds %d face uses`, unsupported, len(pair))
			}
			edgeOf[pair[0]] = -1
			openUses = append(openUses, pair[0])
			continue
		}
		if len(pair) != 2 || uses[pair[0]].Face == uses[pair[1]].Face {
			return nil, nil, nil, fmt.Errorf(`%w: a brep edge must bound exactly two distinct faces; one bounds %d face uses`, unsupported, len(pair))
		}
		a, b := pair[0], pair[1]
		if ownerRank(uses[b].Part) < ownerRank(uses[a].Part) {
			a, b = b, a
		}
		if key.Circular && uses[a].Part == LoopSeg {
			return nil, nil, nil, fmt.Errorf(`%w: a circular brep edge must bound a swept face`, unsupported)
		}
		// Two wall pieces of one circle may share an arc at a level, the upper
		// one's lower rim against the lower one's upper rim, where one of them is
		// cut there: the key states the circle, the level and both ends.
		seam := key.Circular && IsRim(uses[b].Part) && uses[a].Part != uses[b].Part &&
			(uses[a].Piece > 0 || uses[b].Piece > 0)
		if IsRim(uses[a].Part) && uses[b].Part != LoopSeg && !seam {
			return nil, nil, nil, fmt.Errorf(`%w: a swept face's rim must meet a planar face`, unsupported)
		}
		edgeOf[a], edgeOf[b] = len(edges), len(edges)
		edges = append(edges, [2]int{a, b})
	}
	if len(openUses) != len(open) {
		return nil, nil, nil, fmt.Errorf(`%w: a chamfer band's boundary holds %d edges and the record bounds %d of them`, unsupported, len(open), len(openUses))
	}
	return edges, edgeOf, openUses, nil
}

// Forward reports whether use ui walks its owner's natural direction.
func Forward(uses []Use, edges [][2]int, edgeOf []int, ui int) bool {
	u := uses[ui]
	owner := uses[edges[edgeOf[ui]][0]]
	if u.Key.Closed {
		return u.Sense == owner.DirSense
	}
	return u.From == owner.DirFrom && u.To == owner.DirTo
}

// IsRim reports whether a part is either swept-face rim.
func IsRim(p Part) bool { return p == Rim0 || p == Rim1 }

func ownerRank(p Part) int {
	switch p {
	case Rim0, Rim1:
		return 0
	case Side0, Side1:
		return 1
	default:
		return 2
	}
}

// Convex reads an edge's walked-boundary convexity from its owner and mate
// (agent-docs/prism-boolean-design.md Part G §4.2).
//
// A rim reads the wall it runs along: a circular wall by its own turn, a
// straight wall by its loop's role, which the planar face sharing the rim
// states — its own role when it walks the rim the wall's way, the other when
// it walks it the opposite way.
//
// A JUNCTION is a line two walls of one sweep share: two swept faces, a swept
// face and a planar face restating a wall along the same axis (a side line),
// or two such planar faces. It is convex when the walk turns left there, the
// material wedge closing to under a half turn. Two swept walls compare their
// tangents. A planar wall reads the same turn from its own loop walk: the
// direction it runs from the line into its face — its frame normal crossed
// with the way its loop walks the line — is convex when it points to the
// inner side of the other wall, whose outward normal is a swept wall's
// tangent crossed with its axis or a planar face's own. Every vector but a
// swept wall's tangent is a signed reference axis, so the sign is exactly the
// tangent component's. A tangent-continuous junction turns neither way and
// reads tangent, as two swept walls do (survey2d.LeftTurn).
//
// Any other line — a planar cap meeting a planar wall, or two planar faces of
// different sweeps — reads the owner's loop role: outer convex, hole concave.
func Convex(pair [2]int, uses []Use, embeds []Embed, walls map[int]survey2d.SegmentWalk,
	unsupported error) (convex, tangent bool, err error) {
	owner, other := uses[pair[0]], uses[pair[1]]
	switch owner.Part {
	case Rim0, Rim1:
		if IsRim(other.Part) {
			return false, true, nil // two pieces of one wall: no turn, a tangent junction
		}
		if owner.Walk.IsCircular() {
			return owner.Walk.Th1 >= owner.Walk.Th0, false, nil
		}
		hole := other.Loop != 0
		same := other.DirFrom == owner.DirFrom && other.DirTo == owner.DirTo
		return !hole == same, false, nil
	case Side0, Side1:
		if other.Part != Side0 && other.Part != Side1 {
			if other.Sweep != owner.Sweep {
				return other.Loop == 0, false, nil
			}
			convex, tangent = inwardTurn(planarInward(other, embeds), sweptOutward(owner, embeds, walls))
			return convex, tangent, nil
		}
		prev, next := owner, other
		if prev.Part == Side0 {
			prev, next = next, prev
		}
		if prev.Part != Side1 || next.Part != Side0 {
			return false, false, fmt.Errorf(`%w: two swept faces meet at a junction both walk the same way`, unsupported)
		}
		pe, ne := embeds[prev.Face], embeds[next.Face]
		if pe.Axis[2] != ne.Axis[2] {
			return false, false, fmt.Errorf(`%w: two swept faces meeting at a junction sweep along different axes`, unsupported)
		}
		pw, nw := walls[prev.Face], walls[next.Face]
		tOut := (vec(pe.Canon(pw.TanOutU, pw.TanOutV, 0)))
		tIn := (vec(ne.Canon(nw.TanInU, nw.TanInV, 0)))
		axis := (vec(pe.Canon(0, 0, 1)))
		convex, tangent = survey2d.LeftTurn(tOut.Cross(tIn).Dot(axis), tOut.Dot(tIn), tOut.Len()*tIn.Len())
		return convex, tangent, nil
	default:
		if owner.Sweep == NoSweep || other.Sweep != owner.Sweep {
			return owner.Loop == 0, false, nil
		}
		convex, tangent = inwardTurn(planarInward(other, embeds), planarOutward(owner, embeds))
		return convex, tangent, nil
	}
}

// inwardTurn reads a junction from the direction one face runs away from the
// line and the other face's outward normal: the edge is convex when the first
// falls behind the second, and tangent when it runs along that face.
func inwardTurn(inward, outward r3.Vec) (convex, tangent bool) {
	d := inward.Dot(outward)
	if math.Abs(d) <= survey2d.JunctionTol*inward.Len()*outward.Len() {
		return false, true
	}
	return d < 0, false
}

// MaterialWedgeConvex reads the solid angle across a straight edge from the
// two oriented adjacent faces. This is distinct from Convex's walked-boundary
// reading. The first face's edge walk gives the tangent; crossing its outward
// normal with the second face's outward normal gives the convex turn sense.
// A nearly tangent pair has no decided wedge at this precision.
func MaterialWedgeConvex(pair [2]int, uses []Use, embeds []Embed,
	walls map[int]survey2d.SegmentWalk) (bool, bool) {
	outward := func(u Use) (r3.Vec, bool) {
		switch u.Part {
		case LoopSeg:
			return planarOutward(u, embeds), true
		case Side0, Side1:
			_, ok := walls[u.Face]
			if !ok {
				return r3.Vec{}, false
			}
			return sweptOutward(u, embeds, walls), true
		default:
			return r3.Vec{}, false
		}
	}
	first, second := uses[pair[0]], uses[pair[1]]
	n0, ok0 := outward(first)
	n1, ok1 := outward(second)
	if !ok0 || !ok1 {
		return false, false
	}
	// From/To follow the recorded face boundary. An inward planar face walks
	// that boundary in reverse when viewed from the solid exterior. A Side0
	// use walks down even though DirFrom/DirTo name its line upwards.
	from, to := first.From, first.To
	if first.Part == LoopSeg && !first.Outward {
		from, to = to, from
	}
	// The dyadic triple product decides the sign of the held normals and points.
	start, stop := proof.DyVec(vec(from)), proof.DyVec(vec(to))
	direction := proof.DvSub(stop, start)
	turnSign := proof.DvDot(proof.DvCross(proof.DyVec(n0), proof.DyVec(n1)), direction).Sign()
	if turnSign == 0 {
		return false, false
	}
	tangent := vec(to).Sub(vec(from))
	turn := n0.Cross(n1).Dot(tangent)
	scale := n0.Len() * n1.Len() * tangent.Len()
	if scale == 0 || math.IsInf(scale, 0) || math.IsNaN(scale) || math.IsInf(turn, 0) || math.IsNaN(turn) ||
		math.Abs(turn) <= 1e-9*scale {
		return false, false
	}
	return turnSign > 0, true
}

// sweptOutward is a swept wall's outward normal at the side line a use
// names: the wall's walk tangent there (its end for Side1, its start for
// Side0) crossed with its sweep axis, the material lying on the walk's left.
func sweptOutward(side Use, embeds []Embed, walls map[int]survey2d.SegmentWalk) r3.Vec {
	e, w := embeds[side.Face], walls[side.Face]
	tu, tv := w.TanInU, w.TanInV
	if side.Part == Side1 {
		tu, tv = w.TanOutU, w.TanOutV
	}
	return vec(e.Canon(tu, tv, 0)).Cross(vec(e.Canon(0, 0, 1)))
}

// planarOutward is a planar face's outward normal, a signed reference axis.
func planarOutward(u Use, embeds []Embed) r3.Vec {
	n := vec(embeds[u.Face].Canon(0, 0, 1))
	if !u.Outward {
		return n.Scale(-1)
	}
	return n
}

// PlanarInwardAlong is the sign, −1, 0 or 1, of reference axis n in the
// direction the planar face of loop use u runs from its line into the face.
func PlanarInwardAlong(u Use, embeds []Embed, n int) float64 {
	d := planarInward(u, embeds)
	return [3]float64{d.X, d.Y, d.Z}[n]
}

// planarInward is the direction a planar face runs from one of its lines
// into the face: its frame normal crossed with the way its loop walks the
// line, the material lying on the walk's left in frame coordinates. The walk
// direction is taken by the sign of each coordinate difference, so every
// component is exactly −1, 0 or 1.
func planarInward(u Use, embeds []Embed) r3.Vec {
	var d [3]float64
	for i := range d {
		switch {
		case u.To[i] > u.From[i]:
			d[i] = 1
		case u.To[i] < u.From[i]:
			d[i] = -1
		}
	}
	return vec(embeds[u.Face].Canon(0, 0, 1)).Cross(vec(d))
}

func vec(c [3]float64) r3.Vec { return r3.NewVec(c[0], c[1], c[2]) }
