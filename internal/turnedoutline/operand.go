// Package turnedoutline answers a Boolean of two round parts about one line by their (radius, height) outlines
// (agent-docs/prism-boolean-design.md Part M). Where both outlines hold only lines along and across the axis, each part is a
// set of rectangles in that half plane, and the result is the same set operation on them. Every radius and height is a
// float that a record holds, or an exact sum of two, so the operation compares them with no tolerance. It asks no sketch
// scene, which joins two lines that lie within its tolerance of each other.
package turnedoutline

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// line is the axis of a part: the coordinate it runs along, where it crosses the other two, and the placement over both.
type line struct {
	k     int
	at    [2]float64 // coordinates k+1 and k+2, taken mod 3
	xform r3.Transform
}

// rect is one rectangle of an outline: radius r0 to r1, height z0 to z1.
type rect struct{ r0, r1, z0, z1 float64 }

// edge is one piece of an operand's outline that states a face: a wall at radius at, or a level at height at, over from
// lo to hi. names are the face's.
type edge struct {
	wall       bool
	at, lo, hi float64
	names      []provenance.Ref
}

// maxSides caps the sides of a turned outline, which keeps the grid of a pair small.
const maxSides = 128

type part struct {
	axis  line
	rects []rect
	edges []edge
	// prism is set where the part is one extruded circle, with at most one concentric bore.
	prism *prismrecord.Payload
}

// read states body as a part, where its record proves that it is one.
func read(body *topo.Body) (part, bool) {
	if body.Kind != topo.BodySolid || !body.Solid || body.Wide != nil || body.LateWide != nil || len(body.UnrunChecks()) != 0 {
		return part{}, false
	}
	switch p := body.Payload.(type) {
	case prismrecord.Payload:
		return readPrism(body, p)
	case revolveplan.Payload:
		return readTurned(body, p)
	}
	return part{}, false
}

// unit reports the coordinate and sign of v where v is plus or minus one coordinate axis.
func unit(v r3.Vec) (int, float64, bool) {
	c := [3]float64{v.X, v.Y, v.Z}
	for k := range c {
		if math.Abs(c[k]) == 1 && c[(k+1)%3] == 0 && c[(k+2)%3] == 0 {
			return k, c[k], true
		}
	}
	return 0, 0, false
}

// sum adds the terms and reports the result where it is a float exactly.
func sum(terms ...float64) (float64, bool) {
	total := new(big.Rat)
	for _, t := range terms {
		r := proofarith.FloatRat(t)
		if r == nil {
			return 0, false
		}
		total.Add(total, r)
	}
	f, exact := total.Float64()
	return f, exact
}

// circle reads a loop of one whole circle.
func circle(loop sectionrecord.LoopRecord) (sectionrecord.CircleSeg, bool) {
	if len(loop.Segments) != 1 {
		return sectionrecord.CircleSeg{}, false
	}
	c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
	whole := c.CCW && c.TStart == 0 && c.TEnd == 1 || !c.CCW && c.TStart == 1 && c.TEnd == 0
	// A radius in another unit is rounded on the way to millimetres, so it is no exact part.
	r := c.Radius.Mag()
	return c, ok && whole && c.Radius.Unit() == units.Millimeter && r > 0 && !math.IsInf(r, 1)
}

// heldLevel reports whether the level a prism denotes is the float it holds.
func heldLevel(held, delta float64, d prismplacement.LevelDenotation) bool {
	level, at := prismplacement.DenotedLevel(held, 0, d), proofarith.FloatRat(held)
	return delta == 0 && level != nil && at != nil && level.Cmp(at) == 0
}

func readPrism(body *topo.Body, p prismrecord.Payload) (part, bool) {
	// The circle test comes first: it turns most parts away at once.
	outer, ok := circle(p.Profile.Outer)
	if !ok || p.SurfaceResult || prismrecord.HasInset(p) || p.SectionDelta != 0 || len(p.Profile.Holes) > 1 ||
		!heldLevel(p.Z0, p.Z0Delta, p.Z0Denoted) || !heldLevel(p.Z1, p.Z1Delta, p.Z1Denoted) || !(p.Z0 < p.Z1) {
		return part{}, false
	}
	r0, r1 := 0.0, outer.Radius.Base()
	if len(p.Profile.Holes) == 1 {
		bore, ok := circle(p.Profile.Holes[0])
		if !ok || bore.Center != outer.Center || !(bore.Radius.Base() < r1) {
			return part{}, false
		}
		r0 = bore.Radius.Base()
	}
	i, si, okU := unit(p.Frame.U())
	j, sj, okV := unit(p.Frame.V())
	k, sk, okN := unit(p.Frame.N())
	if !okU || !okV || !okN {
		return part{}, false
	}
	o := p.Frame.Origin()
	origin := [3]float64{o.X, o.Y, o.Z}
	at := origin
	var ok0, ok1, ok2, ok3 bool
	at[i], ok0 = sum(origin[i], si*outer.Center.U)
	at[j], ok1 = sum(origin[j], sj*outer.Center.V)
	z0, ok2 := sum(origin[k], sk*p.Z0)
	z1, ok3 := sum(origin[k], sk*p.Z1)
	if !ok0 || !ok1 || !ok2 || !ok3 {
		return part{}, false
	}
	// low and high name the caps at the lower and the higher height.
	low, high := provenance.RoleCapStart, provenance.RoleCapEnd
	if sk < 0 {
		z0, z1, low, high = z1, z0, high, low
	}
	out := part{axis: line{k: k, at: [2]float64{at[(k+1)%3], at[(k+2)%3]}, xform: p.Xform},
		rects: []rect{{r0, r1, z0, z1}}, prism: &p}
	walls := []edge{{wall: true, at: r1, lo: z0, hi: z1}, {at: z0, lo: r0, hi: r1}, {at: z1, lo: r0, hi: r1}}
	roles := []string{"side(0,0)", low, high}
	if r0 > 0 {
		walls, roles = append(walls, edge{wall: true, at: r0, lo: z0, hi: z1}), append(roles, "side(1,0)")
	}
	for n, e := range walls {
		if e.names, ok = faceNames(body, roles[n]); !ok {
			return part{}, false
		}
		out.edges = append(out.edges, e)
	}
	return out, true
}

// faceNames are the names of body's face that carries the given role of its own.
func faceNames(body *topo.Body, role string) ([]provenance.Ref, bool) {
	ref := provenance.Ref{Producer: body.Origin.Producer, Role: role}
	for _, face := range topobuild.Faces(body) {
		if slices.Contains(face.Origins, ref) {
			return append(slices.Clone(face.Origins), face.Upstream...), true
		}
	}
	return nil, false
}

// readTurned reads a full turn whose meridian holds only whole lines along and across its axis.
func readTurned(body *topo.Body, p revolveplan.Payload) (part, bool) {
	ax := p.Ax
	if !p.Full || p.SurfaceResult || p.OutlineDelta() != 0 || p.SectionWhole || p.OriginRest != (r3.Vec{}) ||
		len(p.Profile.Holes) != 0 || ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 {
		return part{}, false
	}
	i, si, okU := unit(p.Frame.U())
	j, sj, okV := unit(p.Frame.V())
	if !okU || !okV {
		return part{}, false
	}
	// The axis runs along the frame's u or v coordinate; the radius is the other one.
	var along, across int
	switch {
	case math.Abs(ax.DU) == 1 && ax.DV == 0:
		along, across = 0, 1
	case math.Abs(ax.DV) == 1 && ax.DU == 0:
		along, across = 1, 0
	default:
		return part{}, false
	}
	coord, sign := [2]int{i, j}, [2]float64{si, sj}
	pivot := [2]float64{ax.AU, ax.AV}
	k := coord[along]
	o := p.Frame.Origin()
	origin := [3]float64{o.X, o.Y, o.Z}
	at := origin
	var ok bool
	if at[coord[across]], ok = sum(origin[coord[across]], sign[across]*pivot[across]); !ok {
		return part{}, false
	}
	// radius and height state a recorded meridian point. The radius is signed from the axis, and side holds the sign of
	// the first one off it: a meridian with radii of both signs folds over the axis, and one within the snap tolerance of
	// the operand's own build is the axis to that build, whatever the record states.
	side := 0.0
	radius := func(q sectionrecord.Point2) (float64, bool) {
		c := [2]float64{q.U, q.V}
		r, ok := sum(c[across], -pivot[across])
		if !ok || r == 0 {
			return 0, ok
		}
		if side == 0 {
			side = math.Copysign(1, r)
		}
		return math.Abs(r), math.Copysign(1, r) == side && math.Abs(r) > ax.SnapTol
	}
	height := func(q sectionrecord.Point2) (float64, bool) {
		c := [2]float64{q.U, q.V}
		return sum(origin[k], sign[along]*c[along])
	}
	segs := p.Profile.Outer.Segments
	if len(segs) > maxSides {
		return part{}, false
	}
	walls := make([]edge, 0, len(segs))
	var ends [][2][2]float64
	for n, seg := range segs {
		l, straight := seg.(sectionrecord.LineSeg)
		if !straight || !(l.TStart == 0 && l.TEnd == 1 || l.TStart == 1 && l.TEnd == 0) {
			return part{}, false
		}
		from, to := l.Start, l.End
		if l.TStart == 1 {
			from, to = to, from
		}
		r0, ok0 := radius(from)
		z0, ok1 := height(from)
		r1, ok2 := radius(to)
		z1, ok3 := height(to)
		if !ok0 || !ok1 || !ok2 || !ok3 || (r0 == r1) == (z0 == z1) {
			return part{}, false
		}
		ends = append(ends, [2][2]float64{{r0, z0}, {r1, z1}})
		e := edge{wall: r0 == r1, at: r0, lo: min(z0, z1), hi: max(z0, z1)}
		if !e.wall {
			e = edge{at: z0, lo: min(r0, r1), hi: max(r0, r1)}
		}
		if e.wall && e.at == 0 {
			walls = append(walls, e) // the axis: no face
			continue
		}
		names, ok, err := revolveplan.SourceFace(body, p, prismcells.Origin{Hole: -1, Segment: n})
		if err != nil || !ok || len(names) == 0 {
			return part{}, false
		}
		e.names = names
		walls = append(walls, e)
	}
	for n := range ends {
		if ends[n][1] != ends[(n+1)%len(ends)][0] {
			return part{}, false
		}
	}
	rects := decompose(walls)
	if len(rects) == 0 {
		return part{}, false
	}
	named := slices.DeleteFunc(walls, func(e edge) bool { return e.names == nil })
	return part{axis: line{k: k, at: [2]float64{at[(k+1)%3], at[(k+2)%3]}, xform: p.Xform}, rects: rects, edges: named}, true
}

// decompose cuts the region a closed outline of walls and levels bounds into the cells of the grid through its corners.
func decompose(walls []edge) []rect {
	var rs, zs []float64
	for _, e := range walls {
		if e.wall {
			rs, zs = append(rs, e.at), append(zs, e.lo, e.hi)
		}
	}
	rs, zs = sorted(append(rs, 0)), sorted(zs)
	var out []rect
	for j := range max(0, len(zs)-1) {
		inside := false
		for i := range max(0, len(rs)-1) {
			// Walking outward from the axis, each wall over this row crosses the outline once.
			for _, e := range walls {
				if e.wall && e.at == rs[i] && e.at > 0 && e.lo <= zs[j] && zs[j+1] <= e.hi {
					inside = !inside
				}
			}
			if i == 0 {
				inside = slices.ContainsFunc(walls, func(e edge) bool {
					return e.wall && e.at == 0 && e.lo <= zs[j] && zs[j+1] <= e.hi
				})
			}
			if inside {
				out = append(out, rect{rs[i], rs[i+1], zs[j], zs[j+1]})
			}
		}
	}
	return out
}

func sorted(v []float64) []float64 {
	slices.Sort(v)
	return slices.Compact(v)
}
