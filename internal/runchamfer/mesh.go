package runchamfer

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cornerfamily"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// This file meshes the body: one vertex ring per level of the bevel, one more at
// the other cap, each wall a strip between consecutive rings, and the two caps.
// Every vertex has a denoted station on the surface. A line wall's facets lie in
// its plane but for the stations' own displacement, so only the circular walls
// hold a volume the mesh and the body differ by (volumeDifference).

const (
	meshLimit   = 1 << 20 // cells of one wall strip set
	levelsLimit = 1 << 10
)

// A Boolean of the body adds the mesh's volume difference to its own volume
// bound, and an arc that holds a large share of that difference is chorded to a
// fraction of the chord: a long arc of a large radius costs few cells there and
// most of the difference. The mesh route chords its prism finely, so without
// this its Booleans state a narrower volume than the exact body's.
const (
	volumeShare = 0.25
	volumeChord = 0.22
)

// grid is the number of steps down the bevel and along each wall.
type grid struct {
	levels int
	counts [][]int
	bounds [][]float64 // each wall's departure
	corner [][]float64 // the part of it the corner curves add
}

// estimate is one wall in floats: enough to choose a grid, which Steps then
// proves.
type estimate struct {
	circular             bool
	sweep, radius, swing float64 // swing is how far an end turns over the whole bevel
	sag                  float64 // the corner curves' chord term at one level
}

// count is the least count along the wall that keeps it within target over
// levels, or zero where no count does.
func (e estimate) count(d, target float64, levels int) float64 {
	rest := target - e.sag/float64(levels*levels)
	if rest <= 0 {
		return 0
	}
	if !e.circular {
		return 1
	}
	// The departure is about r·φ²/8 + step·φ/4 over the corner's chord.
	step := d / float64(levels)
	phi := (math.Sqrt(step*step+8*e.radius*rest)-step)/e.radius - e.swing/float64(levels)
	if !(phi > 0) {
		return 0
	}
	return math.Max(8, math.Ceil(e.sweep/phi))
}

func estimates(family *cornerfamily.Family, d cornerfamily.IV) ([][]estimate, error) {
	rise := cornerfamily.Q(1, 1)
	height := cornerfamily.FloatOf(d)
	out := make([][]estimate, len(family.Loops))
	for li := range family.Loops {
		cl := &family.Loops[li]
		for i := range cl.Walks {
			w := &cl.Walks[i]
			steps, err := cl.Steps(w, d, rise, 1)
			if err != nil {
				return nil, err
			}
			e := estimate{circular: w.IsCircular(), sag: steps.Corner}
			if e.circular {
				turn, err := cl.Sweep(w, d)
				if err != nil {
					return nil, err
				}
				e.sweep = math.Max(math.Abs(cornerfamily.FloatOf(w.Sweep0)), math.Abs(cornerfamily.FloatOf(turn)))
				e.radius = w.Radius
				if w.Moving && w.Sigma < 0 {
					e.radius += height
				}
				for _, end := range []int{w.From, w.To} {
					if end < 0 {
						continue
					}
					swung, err := cl.Corners[end].Swung(d)
					if err != nil {
						return nil, err
					}
					e.swing = math.Max(e.swing, math.Abs(cornerfamily.FloatOf(swung)))
				}
			}
			out[li] = append(out[li], e)
		}
	}
	return out, nil
}

// choose picks the grid with about the fewest cells that keeps every wall within
// target. More levels shrink the corner curves' chords and the drift along an
// arc, so the numbers of levels are compared in floats and the chosen one proven.
func choose(ctx context.Context, family *cornerfamily.Family, d cornerfamily.IV, target float64) (grid, error) {
	budget := proofbound.NewWorkBudget(ctx)
	walls, err := estimates(family, d)
	if err != nil {
		return grid{}, err
	}
	height := cornerfamily.FloatOf(d)
	best, cells := 0, float64(meshLimit)
	for levels := 1; levels <= levelsLimit; levels++ {
		if err := budget.Step(); err != nil {
			return grid{}, err
		}
		n := 0.0
		for _, loop := range walls {
			for _, e := range loop {
				c := e.count(height, target, levels)
				if c == 0 {
					n = math.Inf(1)
				}
				n += c * float64(levels+1)
			}
		}
		if n < cells {
			best, cells = levels, n
		}
	}
	tooFine := fmt.Errorf(`%w: the requested tolerance needs more facets than this mesher writes for a chamfered run`, decaderr.ErrUnsupported)
	if best == 0 {
		return grid{}, tooFine
	}
	// The estimate reads a corner's chord and drift as even steps, so the proof
	// may want a few more of either.
	for levels := best; levels <= levelsLimit; levels += max(1, levels/4) {
		g, ok, err := prove(ctx, family, d, walls, target, levels)
		if err != nil {
			return grid{}, err
		}
		if ok {
			return g, refineVolume(family, d, walls, target, g)
		}
	}
	return grid{}, tooFine
}

// refineVolume raises the counts of the arcs that hold most of the mesh's volume
// difference, and states their departures anew.
func refineVolume(family *cornerfamily.Family, d cornerfamily.IV, walls [][]estimate, target float64, g grid) error {
	rise := cornerfamily.Q(1, 1)
	total := 0.0
	for li := range family.Loops {
		for i := range family.Loops[li].Walks {
			if w := &family.Loops[li].Walks[i]; w.IsCircular() {
				total += tessellation.WalkSegmentArea(w.SegmentWalk, g.counts[li][i])
			}
		}
	}
	for li := range family.Loops {
		cl := &family.Loops[li]
		for i := range cl.Walks {
			w := &cl.Walks[i]
			if !w.IsCircular() || !(tessellation.WalkSegmentArea(w.SegmentWalk, g.counts[li][i]) > volumeShare*total) {
				continue
			}
			n := math.Ceil(walls[li][i].sweep * math.Sqrt(walls[li][i].radius/(8*volumeChord*target)))
			if !(n > float64(g.counts[li][i]) && n*float64(g.levels+1) <= meshLimit) {
				continue
			}
			steps, err := cl.Steps(w, d, rise, g.levels)
			if err != nil {
				return err
			}
			g.counts[li][i], g.bounds[li][i] = int(n), steps.Departure(int(n))
		}
	}
	return nil
}

// prove raises each wall's estimated count until its proven departure is within
// target. It is false where some wall needs more levels.
func prove(ctx context.Context, family *cornerfamily.Family, d cornerfamily.IV, walls [][]estimate, target float64, levels int) (grid, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	rise := cornerfamily.Q(1, 1)
	g := grid{levels: levels}
	height, cells := cornerfamily.FloatOf(d), 0
	for li := range family.Loops {
		cl := &family.Loops[li]
		counts, bounds, corner := make([]int, len(cl.Walks)), make([]float64, len(cl.Walks)), make([]float64, len(cl.Walks))
		for i := range cl.Walks {
			estimated := walls[li][i].count(height, target, levels)
			if estimated == 0 || estimated*float64(levels+1) > meshLimit {
				return g, false, nil
			}
			steps, err := cl.Steps(&cl.Walks[i], d, rise, levels)
			if err != nil {
				return g, false, err
			}
			n := int(estimated)
			for {
				if err := budget.Step(); err != nil {
					return g, false, err
				}
				bounds[i], corner[i] = steps.Departure(n), steps.Corner
				if bounds[i] <= target {
					break
				}
				if !walls[li][i].circular || n*(levels+1) > meshLimit/2 {
					return g, false, nil
				}
				n += max(1, n/16)
			}
			counts[i] = n
			cells += (levels + 1) * n
			if cells > meshLimit {
				return g, false, nil
			}
		}
		g.counts, g.bounds, g.corner = append(g.counts, counts), append(g.bounds, bounds), append(g.corner, corner)
	}
	return g, true, nil
}

// Tessellate meshes body, whose payload is p, to within chord.
func Tessellate(ctx context.Context, body *topo.Body, p Payload, chord float64) (*topo.Mesh, error) {
	s, err := p.solid(ctx)
	if err != nil {
		return nil, err
	}
	// The rest of chord is left for the stations' own displacement.
	g, err := choose(ctx, s.family, s.d, chord*(63.0/64))
	if err != nil {
		return nil, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	family := s.family
	add, sub, mul := cornerfamily.Add, cornerfamily.Sub, cornerfamily.Mul

	mesh := new(topo.Mesh)
	byRef := map[provenance.Ref]*topo.Face{}
	for _, f := range topobuild.Faces(body) {
		for _, o := range f.Origins {
			byRef[o] = f
		}
	}
	face := func(ref provenance.Ref) (*topo.Face, error) {
		f, ok := byRef[ref]
		if !ok {
			return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, ref.Role)
		}
		return f, nil
	}
	pl := prismrecord.Payload{Frame: p.Prism.Frame, Xform: p.Prism.Xform}
	l, err := massmoment.PrismRotation(p.Prism.Frame, p.Prism.Xform)
	if err != nil {
		return nil, err
	}
	charge, err := massmoment.MapChargeOf(l)
	if err != nil {
		return nil, err
	}
	place := placing{charge}
	var vertexBound []float64
	addVertex := func(pt sectionrecord.Point2, z, moved float64) int {
		v := pl.Point(pt.U, pt.V, z)
		mesh.Vertices = append(mesh.Vertices, v)
		vertexBound = append(vertexBound, place.station(moved, pl.PointRound(pt.U, pt.V, z, v)))
		return len(mesh.Vertices) - 1
	}

	// rows run from the chamfered cap to the other one: the bevel's levels from
	// amount d to 0, then the other cap's ring, which is the ring at 0.
	type row struct {
		amount cornerfamily.IV
		level  cornerfamily.IV
	}
	rows := make([]row, 0, g.levels+2)
	at := proofbound.PointInterval
	for j := g.levels; j >= 0; j-- {
		amount := mul(s.d, cornerfamily.Q(int64(j), int64(g.levels)))
		level := sub(at(s.levels.wall), mul(cornerfamily.Q(s.levels.dir, 1), amount))
		rows = append(rows, row{amount, level})
	}
	rows = append(rows, row{cornerfamily.Q(0, 1), at(s.levels.far)})

	rings := make([][][]int, len(rows))
	var capPts [2][]sectionrecord.Point2
	var capIdx [2][]int
	var capLoops [2][][]int
	for j, r := range rows {
		z, zMoved := cornerfamily.FloatOf(r.level), cornerfamily.ErrorOf(r.level)
		rings[j] = make([][]int, len(family.Loops))
		for li := range family.Loops {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			pts, moved, err := family.Loops[li].RingByRotation(r.amount, g.counts[li])
			if err != nil {
				return nil, err
			}
			for k, pt := range pts {
				rings[j][li] = append(rings[j][li], addVertex(pt, z, proofbound.AbsSumUpper(moved[k], zMoved, s.gap)))
			}
			if j != 0 && j != len(rows)-1 {
				continue
			}
			end := min(j, 1)
			var loopIdx []int
			for k, pt := range pts {
				loopIdx = append(loopIdx, len(capPts[end]))
				capPts[end] = append(capPts[end], pt)
				capIdx[end] = append(capIdx[end], rings[j][li][k])
			}
			capLoops[end] = append(capLoops[end], loopIdx)
		}
	}

	name := capblend.CapNameOf(1)
	if !p.Start {
		name = capblend.CapNameOf(-1)
	}
	chordOf := map[*topo.Face]float64{}
	for j := range len(rows) - 1 {
		// The lower ring first.
		lower, upper := rings[j], rings[j+1]
		if !p.Start {
			lower, upper = upper, lower
		}
		for li := range family.Loops {
			base := 0
			n := len(lower[li])
			for i := range family.Loops[li].Walks {
				ref := p.walls[li][i][0]
				if family.Loops[li].Walks[i].Moving && j < g.levels {
					ref = provenance.Ref{Producer: p.bevel, Role: bevelRole(name, li, i)}
				}
				f, err := face(ref)
				if err != nil {
					return nil, err
				}
				for k := range g.counts[li][i] {
					a, b := base+k, (base+k+1)%n
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], lower[li][b], upper[li][b]}, f)
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], upper[li][b], upper[li][a]}, f)
					if err := budget.Step(); err != nil {
						return nil, err
					}
				}
				base += g.counts[li][i]
				chordOf[f] = g.bounds[li][i]
			}
		}
	}

	sag := 0.0
	for li := range g.bounds {
		for _, b := range g.bounds[li] {
			sag = math.Max(sag, b)
		}
	}
	// End 0 is the chamfered cap and end 1 the other.
	for end := range 2 {
		start := (end == 0) == p.Start
		ref := p.capEnd[0]
		if start {
			ref = p.capStart[0]
		}
		f, err := face(ref)
		if err != nil {
			return nil, err
		}
		tris, err := triangulation.Triangulate(ctx, capPts[end], capLoops[end])
		if err != nil {
			return nil, err
		}
		for _, tri := range tris {
			v := [3]int{capIdx[end][tri[0]], capIdx[end][tri[1]], capIdx[end][tri[2]]}
			if start {
				v[1], v[2] = v[2], v[1]
			}
			topobuild.AddTriangle(mesh, v, f)
		}
		chordOf[f] = sag
	}
	if pl.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
		return nil, fmt.Errorf(`%w: this chamfered body's cells do not close into a watertight boundary`, decaderr.ErrUnsupported)
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return nil, err
	}
	// A vertex's bound is its station's displacement plus the largest chord term of a face whose facets touch it, so
	// that every facet's true piece lies within the largest of its three corners' bounds (agent-docs/
	// faceted-vertex-bounds-design.md §2), and each face's bound is that corner maximum.
	beta := 0.0
	chordAt := make([]float64, len(mesh.Vertices))
	for t, tri := range mesh.Triangles {
		for _, v := range tri {
			chordAt[v] = math.Max(chordAt[v], chordOf[mesh.Source[t]])
		}
	}
	bounds := make([]float64, len(vertexBound))
	for v, moved := range vertexBound {
		beta = math.Max(beta, moved)
		bounds[v] = place.vertex(moved, chordAt[v])
		if !(bounds[v] <= chord) {
			return nil, fmt.Errorf(`%w: the requested tolerance is finer than this mesher places a chamfered run`, decaderr.ErrUnsupported)
		}
	}
	topobuild.SetVertexBounds(mesh, bounds)

	// The area slack is each face's facet area against its proven area.
	facets := map[*topo.Face]float64{}
	total := 0.0
	for t, tri := range mesh.Triangles {
		a := triangleArea(mesh.Vertices[tri[0]], mesh.Vertices[tri[1]], mesh.Vertices[tri[2]])
		facets[mesh.Source[t]] += a
		total = proofbound.AbsSumUpper(total, a)
	}
	for _, f := range topobuild.Faces(body) {
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
			math.Abs(facets[f]-f.Area), f.AreaBound, proofbound.ProductUpper(1e-12, f.Area))
	}
	diff, err := s.volumeDifference(g)
	if err != nil {
		return nil, err
	}
	straight := proofbound.RatFloatUp(proofbound.IntervalAbsUpper(add(at(s.levels.far), mul(at(s.levels.wall), cornerfamily.Q(-1, 1)))))
	local := proofbound.AbsSumUpper(proofbound.ProductUpper(diff.straight, straight), diff.bevel)
	swept := proofbound.SweptVolumeAllow(beta, total)
	mesh.VolSymDiff = proofbound.AbsSumUpper(place.volume(local), swept)
	mesh.SymDiffOK = true
	var walls []wallError
	for li := range family.Loops {
		base := 0
		for i := range family.Loops[li].Walks {
			n := g.counts[li][i]
			if share := diff.walls[li][i]; share != (difference{}) {
				w := wallError{straight: place.volume(proofbound.ProductUpper(share.straight, straight)),
					bevel: place.volume(share.bevel)}
				for k := range n + 1 {
					column := make([]int, len(rows))
					for j := range rows {
						column[j] = rings[j][li][(base+k)%len(rings[j][li])]
					}
					w.columns = append(w.columns, column)
				}
				walls = append(walls, w)
			}
			base += n
		}
	}
	if err := locate(budget, mesh, walls, bounds, swept); err != nil {
		return nil, err
	}
	return mesh, nil
}

// placing carries the mesh's terms through the map the prism denotes, which r3 keeps orthonormal only to rounding
// (massmoment.MapCharge). Station, chord and volume terms are read in plane coordinates; the rounding of a placed vertex
// and the swept volume are read on the placed points already.
type placing struct{ charge massmoment.MapCharge }

// length is the placed size of a length x read in plane coordinates.
func (m placing) length(x float64) float64 {
	return proofbound.BoundedStretch(proofbound.MeasuredScalar(0, x), m.charge.Stretch).Bound
}

// station is a placed vertex's distance from its station: the station's own displacement and the vertex's rounding.
func (m placing) station(moved, round float64) float64 {
	return proofbound.AbsSumUpper(m.length(moved), round)
}

// vertex adds the chord term of the faces at a vertex to its station bound.
func (m placing) vertex(station, chord float64) float64 {
	return proofbound.AbsSumUpper(station, m.length(chord))
}

// volume is the placed size of a volume read in plane coordinates.
func (m placing) volume(local float64) float64 {
	return proofbound.BoundedStretch(proofbound.MeasuredScalar(0, local), m.charge.Volume).Bound
}

// difference is the volume between the mesh and the body its stations denote:
// the area between the two sections over the straight part, and the volume
// over the bevel.
type difference struct{ straight, bevel float64 }

// differences is the difference and each wall's share of it, zero for a line wall.
type differences struct {
	difference
	walls [][]difference
}

// volumeDifference bounds it. Below the wall level the section's circular walls
// differ from their chords by circular segments. Over the bevel, the mesh's
// section at any level stays within a circular wall's departure e of its circle,
// over the arc it turns through and the angle each corner's chord may move its
// end; a line wall's section lies on its line.
func (s solid) volumeDifference(g grid) (differences, error) {
	var out differences
	height := cornerfamily.FloatOf(s.d)
	height = proofbound.UpRound(height)
	for li := range s.family.Loops {
		cl := &s.family.Loops[li]
		out.walls = append(out.walls, make([]difference, len(cl.Walks)))
		for i := range cl.Walks {
			w := &cl.Walks[i]
			if !w.IsCircular() {
				continue
			}
			segment := tessellation.WalkSegmentArea(w.SegmentWalk, g.counts[li][i])
			out.straight = proofbound.AbsSumUpper(out.straight, segment)
			e, corner := g.bounds[li][i], g.corner[li][i]
			// A moving arc's radius runs from R to R − σd, so σ says which end
			// is the larger.
			radius, shrink := w.Radius, e
			if w.Moving && w.Sigma > 0 {
				shrink = proofbound.AbsSumUpper(height, e)
			} else if w.Moving {
				radius = proofbound.AbsSumUpper(w.Radius, height)
			}
			inner := freeform.DownRound(w.Radius - shrink)
			sweep := 0.0
			for _, t := range []cornerfamily.IV{cornerfamily.Q(0, 1), s.d} {
				turn, err := cl.Sweep(w, t)
				if err != nil {
					return out, err
				}
				sweep = math.Max(sweep, proofbound.RatFloatUp(proofbound.IntervalAbsUpper(turn)))
			}
			ends := 0.0
			if corner > 0 {
				if !(inner > 0) {
					return out, fmt.Errorf(`%w: an arc of this chamfered run is too small to bound its mesh's volume`, decaderr.ErrUnsupported)
				}
				ends = proofbound.DivUpper(proofbound.ProductUpper(4, corner), inner)
			}
			area := proofbound.ProductUpper(proofbound.ProductUpper(proofbound.AbsSumUpper(radius, e), e),
				proofbound.AbsSumUpper(sweep, ends))
			bevel := proofbound.ProductUpper(area, height)
			out.bevel = proofbound.AbsSumUpper(out.bevel, bevel)
			out.walls[li][i] = difference{straight: segment, bevel: bevel}
		}
	}
	return out, nil
}

func triangleArea(a, b, c r3.Vec) float64 {
	return b.Sub(a).Cross(c.Sub(a)).Len() / 2
}
