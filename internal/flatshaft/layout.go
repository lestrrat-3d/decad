package flatshaft

import (
	"cmp"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
)

// This file lays the flats out on the shaft: which walls each one crosses, between which heights, and what ends it there
// (agent-docs/flat-shaft-design.md §3).

// Line is a length that changes evenly with the height: At is its value at the height From.
type Line struct{ From, At, Slope iv }

// Value is the length at the height z.
func (l Line) Value(z iv) iv { return l.At.Add(l.Slope.Mul(z.Sub(l.From))) }

// lineThrough joins two places. Where their lengths are not proven apart the line is level, and holds both.
func lineThrough(z0, at0, z1, at1 iv) (Line, bool) {
	if apart(at0, at1) == 0 {
		return Line{From: z0, At: at0.Hull(at1)}, true
	}
	slope, ok := at1.Sub(at0).Div(z1.Sub(z0))
	// A slope this small would state a conic whose size and place no figure holds.
	return Line{From: z0, At: at0, Slope: slope}, ok && min(abs(slope.Lo), abs(slope.Hi)) > 0x1p-20 && slope.Lo*slope.Hi > 0
}

func abs(x float64) float64 { return max(x, -x) }

// Wall is a round wall of the shaft, a cylinder or a cone.
type Wall struct {
	revolveplan.MeridianLine
	Ends  [2]iv
	Round Line
	Face  int // among the shaft's faces, once Build has found it
}

func (w Wall) radius(end int) iv { return w.Round.Value(w.Ends[end]) }

// joint is where a wall ends: another wall with the same rim, or a flat ring between two rims. next is the wall
// beyond it, or −1, and ring the ring's line in the meridian, or −1.
type joint struct{ next, ring int }

// side is one plane side of a flat, between two heights.
type side struct {
	role string
	z    [2]iv
	off  Line
}

// flat is one flat as the shaft meets it.
type flat struct {
	dir   [2]iv
	sides []side
	// ends are the roles of the planes across the axis at its two ends, empty where it runs out of the shaft.
	ends [2]string
	// walls are the walls over its heights, in order, and joints what lies between each and the next, and at the two ends.
	walls  []int
	joints []joint
	pieces []Piece
}

// stop says what a piece ends at.
type stop int

const (
	atJoint stop = iota // the end of its wall
	atFold              // a corner between two sides of the flat
	atEnd               // the plane at an end of the flat
	runsOut             // the flat leaves the shaft there, at one point
)

// Piece is the part of one side of a flat on one wall. Over its heights radius − off is positive, but for an end where the
// flat runs out.
type Piece struct {
	Wall       int
	Ends       [2]iv
	Round, Off Line
	side       int
	stops      [2]stop
}

// shaft is a turned solid's meridian in the coordinates of its frame.
type shaft struct {
	frame  boredshaft.Frame
	prism  prismrecord.Payload
	walls  []Wall
	rings  []Ring
	curved [][2]iv
	// lined reports that the meridian holds lines only.
	lined bool
}

// Ring is a flat face of the shaft across the axis.
type Ring struct {
	revolveplan.MeridianLine
	Level iv
	Face  int // among the shaft's faces, once Build has found it
}

func shaftOf(record revolveplan.Payload) (shaft, bool) {
	m, ok := record.AxialMeridian()
	if !ok {
		return shaft{}, false
	}
	frame, ok := boredshaft.FrameOf(m.Prism)
	if !ok {
		return shaft{}, false
	}
	s := shaft{frame: frame, prism: m.Prism, lined: len(m.Curved) == 0}
	up := func(z float64) iv {
		at := pt(z).Sub(pt(m.Prism.Z0))
		return at.Mul(frame.Wide(1))
	}
	for _, l := range m.Lines {
		if l.Z[0] == l.Z[1] {
			s.rings = append(s.rings, Ring{MeridianLine: l, Level: up(l.Z[0])})
			continue
		}
		r := [2]iv{frame.Wide(l.Radius[0]), frame.Wide(l.Radius[1])}
		w := Wall{MeridianLine: l, Ends: [2]iv{up(l.Z[0]), up(l.Z[1])}}
		if l.Radius[0] == l.Radius[1] {
			w.Round = Line{From: w.Ends[0], At: r[0]}
		} else if w.Round, ok = lineThrough(w.Ends[0], r[0], w.Ends[1], r[1]); !ok || w.Round.Slope == (iv{}) {
			return shaft{}, false
		}
		s.walls = append(s.walls, w)
	}
	slices.SortStableFunc(s.walls, func(a, b Wall) int { return cmp.Compare(a.Z[0], b.Z[0]) })
	for _, c := range m.Curved {
		s.curved = append(s.curved, [2]iv{up(c[0]), up(c[1])})
	}
	return s, len(s.walls) != 0
}

// widest bounds the distance of every point of the shaft's lines from the axis between two heights.
func (s shaft) widest(low, high float64) float64 {
	out := 0.0
	for _, w := range s.walls {
		if w.Ends[1].Hi >= low && w.Ends[0].Lo <= high {
			out = max(out, w.radius(0).Hi, w.radius(1).Hi)
		}
	}
	return out
}

// flatOf lays the tool out on s. ok is false for a pair outside the class.
func (s shaft) flatOf(tool prismrecord.Payload) (flat, bool) {
	o, ok := outlineOf(s.frame, tool, s.widest(-1e300, 1e300))
	if !ok {
		return flat{}, false
	}
	// The checks below read the walls alone, so no curved part of the meridian may lie at any height of the tool.
	reach := o.corners[0].z
	for _, c := range o.corners {
		reach = reach.Hull(c.z)
	}
	for _, c := range s.curved {
		if c[1].Hi >= reach.Lo && c[0].Lo <= reach.Hi {
			return flat{}, false
		}
	}
	f, ok := s.chain(o)
	if !ok || !s.cover(&f) || !s.cut(&f) || len(f.pieces) == 0 {
		return flat{}, false
	}
	return f, true
}

// chain reads the sides of o that can reach the shaft. They must follow one another up the axis, and only the first and the
// last may lie across it.
func (s shaft) chain(o outline) (flat, bool) {
	n := len(o.corners)
	beyond := make([]bool, n)
	for i, a := range o.corners {
		b := o.corners[(i+1)%n]
		beyond[i] = o.roles[i] == "" || min(a.u.Lo, b.u.Lo) > s.widest(min(a.z.Lo, b.z.Lo), max(a.z.Hi, b.z.Hi))
	}
	first := -1
	for i := range n {
		if !beyond[i] && beyond[(i+n-1)%n] {
			if first >= 0 {
				return flat{}, false
			}
			first = i
		}
	}
	if first < 0 {
		return flat{}, false
	}
	type step struct {
		role     string
		from, to place
	}
	var steps []step
	for i := first; !beyond[i%n]; i++ {
		steps = append(steps, step{o.roles[i%n], o.corners[i%n], o.corners[(i+1)%n]})
	}
	if apart(steps[0].from.z, steps[len(steps)-1].to.z) > 0 {
		slices.Reverse(steps)
		for i := range steps {
			steps[i].from, steps[i].to = steps[i].to, steps[i].from
		}
	}
	f := flat{dir: o.dir}
	for i, t := range steps {
		if apart(t.from.z, t.to.z) < 0 {
			off, ok := lineThrough(t.from.z, t.from.u, t.to.z, t.to.u)
			if !ok {
				return flat{}, false
			}
			f.sides = append(f.sides, side{role: t.role, z: [2]iv{t.from.z, t.to.z}, off: off})
			continue
		}
		// A plane across the axis reaches from the corner it shares with the flat to beyond the shaft.
		if apart(t.from.z, t.to.z) > 0 || i != 0 && i != len(steps)-1 || len(steps) == 1 {
			return flat{}, false
		}
		z, out := t.from.z.Hull(t.to.z), t.from
		at := 0
		if i != 0 {
			at, out = 1, t.to
		}
		if z.Width() > square*s.widest(-1e300, 1e300) || !(out.u.Lo > s.widest(z.Lo, z.Hi)) {
			return flat{}, false
		}
		f.ends[at] = t.role
	}
	return f, len(f.sides) != 0
}

// cover lists the walls over f's heights. They must follow one another with no other part of the solid's boundary there, so
// over each of those heights the solid is the whole disc inside its one wall.
func (s shaft) cover(f *flat) bool {
	low, high := f.sides[0].z[0].Lo, f.sides[len(f.sides)-1].z[1].Hi
	for i, w := range s.walls {
		if w.Ends[1].Hi >= low && w.Ends[0].Lo <= high {
			f.walls = append(f.walls, i)
		}
	}
	if len(f.walls) == 0 {
		return false
	}
	used := 0
	meet := func(at float64, a, b float64, next int) bool { // what lies at the height at between the radii a and b
		j := joint{next: next, ring: -1}
		if a != b {
			for i, r := range s.rings {
				if r.Z[0] == at && (r.Radius == [2]float64{a, b} || r.Radius == [2]float64{b, a}) {
					j.ring = i
				}
			}
			if j.ring < 0 {
				return false
			}
			used++
		}
		f.joints = append(f.joints, j)
		return true
	}
	first, last := s.walls[f.walls[0]], s.walls[f.walls[len(f.walls)-1]]
	// Below the first wall and above the last the solid must end, or the flat must.
	if first.Ends[0].Lo <= low {
		f.joints = append(f.joints, joint{next: -1, ring: -1})
	} else if !meet(first.Z[0], first.Radius[0], 0, -1) {
		return false
	}
	for k := 1; k < len(f.walls); k++ {
		a, b := s.walls[f.walls[k-1]], s.walls[f.walls[k]]
		if a.Z[1] != b.Z[0] || a.Radius[1] == 0 || b.Radius[0] == 0 || !meet(a.Z[1], a.Radius[1], b.Radius[0], f.walls[k]) {
			return false
		}
	}
	if last.Ends[1].Hi >= high {
		f.joints = append(f.joints, joint{next: -1, ring: -1})
	} else if !meet(last.Z[1], last.Radius[1], 0, -1) {
		return false
	}
	for _, r := range s.rings {
		if r.Level.Hi >= low && r.Level.Lo <= high {
			used--
		}
	}
	return used == 0
}

// cut splits f's sides at the walls' ends and the walls at the sides' corners, and keeps the pieces inside the shaft.
func (s shaft) cut(f *flat) bool {
	for _, w := range f.walls {
		wall := s.walls[w]
		for e, sd := range f.sides {
			if wall.Ends[1].Hi < sd.z[0].Lo || sd.z[1].Hi < wall.Ends[0].Lo {
				continue
			}
			p := Piece{Wall: w, side: e, Round: wall.Round, Off: sd.off}
			for end, later := range [2]int{1, -1} {
				switch apart(wall.Ends[end], sd.z[end]) * later {
				case 1:
					p.Ends[end], p.stops[end] = wall.Ends[end], atJoint
				case -1:
					p.Ends[end], p.stops[end] = sd.z[end], atFold
					if end == 0 && e == 0 || end == 1 && e == len(f.sides)-1 {
						p.stops[end] = atEnd
					}
				default:
					return false // a corner of the flat lies at a rim, or too close to tell
				}
			}
			if apart(p.Ends[0], p.Ends[1]) >= 0 {
				return false
			}
			var room [2]iv
			for end := range room {
				room[end] = p.Round.Value(p.Ends[end]).Sub(p.Off.Value(p.Ends[end]))
				if room[end].Lo <= 0 && room[end].Hi >= 0 {
					return false // the flat grazes the shaft
				}
			}
			in := [2]bool{room[0].Lo > 0, room[1].Lo > 0}
			if !in[0] && !in[1] {
				continue
			}
			for end := range in {
				if in[end] {
					if p.stops[end] == atEnd && f.ends[end] == "" {
						return false
					}
					continue
				}
				share, ok := room[end].Div(room[end].Sub(room[1-end]))
				if !ok {
					return false
				}
				p.Ends[end], p.stops[end] = p.Ends[end].Add(p.Ends[1-end].Sub(p.Ends[end]).Mul(share)), runsOut
			}
			if apart(p.Ends[0], p.Ends[1]) >= 0 {
				return false
			}
			f.pieces = append(f.pieces, p)
		}
	}
	slices.SortStableFunc(f.pieces, func(a, b Piece) int { return cmp.Compare(mid(a.Ends[0]), mid(b.Ends[0])) })
	return true
}

// heights encloses the heights f takes material from.
func (f flat) heights() iv { return f.pieces[0].Ends[0].Hull(f.pieces[len(f.pieces)-1].Ends[1]) }
