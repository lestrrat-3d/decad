package crossprism

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// This file meshes the body (agent-docs/cross-extrusion-design.md §6). Every slab is cut into rows at shared values of w.
// The four walls take a row each between the same four corners, so the mesh closes, and a wall's strip is flat because
// both its rails run along a sweep.

// mostRows bounds the rows of one slab.
const mostRows = 1 << 14

// row is the four walls at one w.
type row struct {
	w  Coordinate
	at [sides]Coordinate
}

// gap is what the strips between two rows leave between themselves and the walls.
type gap struct {
	far    float64 // how far either one is from the other
	volume float64
}

func (p Payload) row(s slab, t float64) (row, error) {
	r, ok := s.read(intervaljet.SeriesVar(pt(t)), every...)
	if !ok {
		return row{}, fmt.Errorf(`%w: a wall of this common part has no proven place`, decaderr.ErrUnsupported)
	}
	out := row{w: markIn(r.w[0]).held()}
	for i := range sides {
		out.at[i] = markIn(r.at[i][0]).held()
	}
	return out, nil
}

// between bounds the gap of the strips from a to b. A chord c of a circle of radius R leaves it by R − √(R² − c²/4), and
// cuts off at most c³/(12R)·(1 + c²/R²) of its area while c is at most R. Where the two walls of a corner face partly
// against each other the corner moves further than either wall, by 1/cos of half the angle between their normals.
func (s slab) between(a, b row) (gap, bool) {
	var g gap
	var sag, area [sides]float64
	var lean [sides][2]float64 // the least and the greatest share of w in the wall's outward normal
	height := b.w.Value - a.w.Value
	for i, w := range s.walls {
		if w.Flat {
			continue
		}
		chord := intervaljet.Up(math.Hypot(height, b.at[i].Value-a.at[i].Value) + a.at[i].Error + b.at[i].Error + a.w.Error + b.w.Error)
		if !(chord <= w.Radius) {
			return g, false
		}
		share := intervaljet.Up(chord / w.Radius)
		share = intervaljet.Up(share * share)
		sag[i] = proofbound.ProductUpper(proofbound.ProductUpper(chord, chord)/(8*w.Radius)*(1+0x1p-50), 1+share)
		area[i] = proofbound.ProductUpper(proofbound.ProductUpper(chord, proofbound.ProductUpper(chord, chord))/(12*w.Radius)*(1+0x1p-50), 1+share)
		x, y := (a.w.Value-w.Mid)/w.Radius, (b.w.Value-w.Mid)/w.Radius
		if !w.bulges(i) {
			x, y = -x, -y
		}
		lean[i] = [2]float64{max(-1, min(x, y)), min(1, max(x, y))}
	}
	for v := lowV; v <= highV; v++ {
		for u := lowU; u <= highU; u++ {
			far := max(sag[v], sag[u])
			if sag[v] > 0 && sag[u] > 0 {
				against := min(0, lean[v][0]*lean[u][1], lean[v][1]*lean[u][0]) // the cosine where it is negative
				half := math.Sqrt(intervaljet.Down(intervaljet.Down(1+against) / 2))
				if !(half > 0x1p-10) {
					return g, false
				}
				far = proofbound.ProductUpper(proofbound.DivUpper(far, half), 1+0x1p-40)
			}
			g.far = max(g.far, far)
		}
	}
	width := func(low int) float64 {
		at := 0.0
		for _, side := range []struct{ i, sign int }{{low, -1}, {low + 1, 1}} {
			x, y := float64(side.sign)*a.at[side.i].Value, float64(side.sign)*b.at[side.i].Value
			at += max(x, y) + a.at[side.i].Error + b.at[side.i].Error
		}
		return intervaljet.Up(math.Abs(at))
	}
	for i := range sides {
		other := lowU
		if i >= lowU {
			other = lowV
		}
		g.volume = proofbound.AbsSumUpper(g.volume, proofbound.ProductUpper(area[i], proofbound.AbsSumUpper(width(other), sag[other], sag[other+1])))
	}
	return g, true
}

// rows cuts slab k finely enough that no strip is further than target from its wall.
func (p Payload) rows(k int, target float64) ([]row, []gap, error) {
	s := p.slabAt(k, every...)
	n := 1
	for _, w := range s.walls {
		if !w.Flat {
			n = 4
		}
	}
	for {
		out, gaps, most, fits := make([]row, 0, n+1), make([]gap, 0, n), 0.0, true
		for i := range n + 1 {
			r, err := p.row(s, float64(i)/float64(n))
			if err != nil {
				return nil, nil, err
			}
			out = append(out, r)
			if i > 0 {
				g, ok := s.between(out[i-1], r)
				fits = fits && ok
				gaps, most = append(gaps, g), max(most, g.far)
			}
		}
		if fits && most <= target {
			return out, gaps, nil
		}
		// A gap shrinks with the square of the count.
		more := 2 * n
		if fits {
			more = int(math.Ceil(1.02*float64(n)*math.Sqrt(most/target))) + 1
		}
		if more > mostRows {
			return nil, nil, fmt.Errorf(`%w: the requested tolerance needs more rows than this mesher writes for a common part`, decaderr.ErrUnsupported)
		}
		n = max(more, n+1)
	}
}

// weaver writes the mesh.
type weaver struct {
	*builder
	mesh   *topo.Mesh
	moved  []float64 // how far each vertex is from the point it stands for
	chord  []float64 // the largest gap of a facet at each vertex
	level  map[corner]int
	faceOf []*topo.Face
}

func (m *weaver) point(u, v, w Coordinate) int {
	at, bound := m.place(u, v, w)
	m.mesh.Vertices = append(m.mesh.Vertices, at)
	m.moved = append(m.moved, proofbound.AbsSumUpper(bound, proofbound.ProductUpper(2*m.factor, m.Delta)))
	m.chord = append(m.chord, 0)
	return len(m.mesh.Vertices) - 1
}

func (m *weaver) at(c corner) int {
	i, ok := m.level[c]
	if !ok {
		l := m.Levels[c.level]
		i = m.point(l.U[c.u], l.V[c.v], l.W)
		m.level[c] = i
	}
	return i
}

func (m *weaver) facet(f *topo.Face, a, b, c int, ahead bool, far float64) {
	if ahead != m.rightHanded {
		b, c = c, b
	}
	topobuild.AddTriangle(m.mesh, [3]int{a, b, c}, f)
	for _, v := range [3]int{a, b, c} {
		m.chord[v] = max(m.chord[v], far)
	}
}

// rail lists the vertices of a wall's strip along a level, where every entry of the level between its ends is one.
func (m *weaver) rail(level, side int, ends [sides]int) []int {
	low := lowU
	if side >= lowU {
		low = lowV
	}
	var out []int
	for k := ends[low]; k <= ends[low+1]; k++ {
		c := corner{level: level, v: ends[side], u: k}
		if side >= lowU {
			c.v, c.u = k, ends[side]
		}
		out = append(out, m.at(c))
	}
	return out
}

// Tessellate meshes body, whose payload is p, to within chord.
func Tessellate(ctx context.Context, body *topo.Body, p Payload, chord float64) (*topo.Mesh, error) {
	l, err := p.layout()
	if err != nil {
		return nil, err
	}
	b := &builder{Payload: p, layout: l, lifted: p.lift()}
	b.factor = b.lifted.LiftFactor()
	b.rightHanded = p.dir(1, 0, 0).Cross(p.dir(0, 1, 0)).Dot(p.dir(0, 0, 1)) > 0
	m := &weaver{builder: b, mesh: new(topo.Mesh), level: map[corner]int{}}
	// Build lists the faces in the order of their first cells.
	faces := topobuild.Faces(body)
	m.faceOf = make([]*topo.Face, len(l.cells))
	n := 0
	for i, root := range l.face {
		if root == i {
			if n == len(faces) {
				break
			}
			m.faceOf[i] = faces[n]
			n++
		}
		m.faceOf[i] = m.faceOf[root]
	}
	if n != len(faces) || m.faceOf[len(l.cells)-1] == nil {
		return nil, fmt.Errorf(`%w: the body does not carry the faces of its record`, decaderr.ErrDegenerate)
	}
	volume := 0.0
	budget := proofbound.NewWorkBudget(ctx)
	for k := range p.Slabs {
		rows, gaps, err := p.rows(k, chord*(63.0/64)/b.factor)
		if err != nil {
			return nil, err
		}
		var below [sides][]int
		for s := range below {
			below[s] = m.rail(k, s, p.Levels[k].Above)
		}
		for i, g := range gaps {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			volume = proofbound.AbsSumUpper(volume, g.volume)
			var above [sides][]int
			if i == len(gaps)-1 {
				for s := range above {
					above[s] = m.rail(k+1, s, p.Levels[k+1].Below)
				}
			} else {
				r := rows[i+1]
				var at [2][2]int
				for v := range at {
					for u := range at[v] {
						at[v][u] = m.point(r.at[lowU+u], r.at[lowV+v], r.w)
					}
				}
				above = [sides][]int{{at[0][0], at[0][1]}, {at[1][0], at[1][1]}, {at[0][0], at[1][0]}, {at[0][1], at[1][1]}}
			}
			for s := range above {
				m.strip(m.faceOf[sides*k+s], below[s], above[s], s == highV || s == lowU, proofbound.ProductUpper(b.factor, g.far))
			}
			below = above
		}
	}
	for i := sides * len(p.Slabs); i < len(l.cells); i++ {
		c := l.cells[i]
		at := func(v, u int) int { return m.at(corner{level: c.level, v: c.gapV + v, u: c.gapU + u}) }
		m.facet(m.faceOf[i], at(0, 0), at(0, 1), at(1, 1), c.up, 0)
		m.facet(m.faceOf[i], at(0, 0), at(1, 1), at(1, 0), c.up, 0)
	}
	return m.mesh, m.finish(ctx, faces, chord, volume)
}

// strip joins a wall's two rails. ahead says that going up and then along the rail turns counterclockwise seen from outside.
func (m *weaver) strip(f *topo.Face, below, above []int, ahead bool, far float64) {
	i, j := 0, 0
	for i < len(below)-1 || j < len(above)-1 {
		if j == len(above)-1 || i < len(below)-1 && i*(len(above)-1) <= j*(len(below)-1) {
			m.facet(f, below[i], above[j], below[i+1], ahead, far)
			i++
		} else {
			m.facet(f, below[i], above[j], above[j+1], ahead, far)
			j++
		}
	}
}

// finish checks the mesh and states how far it is from the body.
func (m *weaver) finish(ctx context.Context, faces []*topo.Face, chord, volume float64) error {
	mesh := m.mesh
	if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
		return fmt.Errorf(`%w: the strips of this common part do not close into a watertight boundary`, decaderr.ErrUnsupported)
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return err
	}
	beta := 0.0
	bounds := make([]float64, len(m.moved))
	for v, moved := range m.moved {
		beta = max(beta, moved)
		bounds[v] = proofbound.AbsSumUpper(moved, m.chord[v])
		if !(bounds[v] <= chord) {
			return fmt.Errorf(`%w: the requested tolerance is finer than this mesher places a common part`, decaderr.ErrUnsupported)
		}
	}
	topobuild.SetVertexBounds(mesh, bounds)
	facets := map[*topo.Face]float64{}
	total := 0.0
	for t, tri := range mesh.Triangles {
		a, b, c := mesh.Vertices[tri[0]], mesh.Vertices[tri[1]], mesh.Vertices[tri[2]]
		area := b.Sub(a).Cross(c.Sub(a)).Len() / 2
		facets[mesh.Source[t]] += area
		total = proofbound.AbsSumUpper(total, area)
	}
	for _, f := range faces {
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, math.Abs(facets[f]-f.Area), f.AreaBound, proofbound.ProductUpper(1e-12, f.Area))
	}
	linear, err := massmoment.PrismRotation(m.Frame, m.Xform)
	if err != nil {
		return err
	}
	charge, err := massmoment.MapChargeOf(linear)
	if err != nil {
		return err
	}
	held := proofbound.BoundedStretch(proofbound.MeasuredScalar(0, proofbound.AbsSumUpper(volume, m.outlineCharge())), charge.Volume).Bound
	mesh.VolSymDiff = proofbound.AbsSumUpper(held, proofbound.SweptVolumeAllow(beta, total))
	mesh.SymDiffOK = true
	return nil
}
