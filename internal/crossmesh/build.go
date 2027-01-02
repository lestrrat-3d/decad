// Package crossmesh meshes a round shaft with round bores through its wall straight from the exact faces
// (agent-docs/bored-shaft-design.md §8).
package crossmesh

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// The faces of a Mesh. The wall of bore i is FirstBore + 2·i, and the floor of a blind one comes after it.
const (
	Wall = iota
	Start
	End
	FirstBore
)

// Mesh is the closed mesh and what it states of the true body.
type Mesh struct {
	Verts []r3.Vec
	// Bound is the vertex bound of each corner.
	Bound []float64
	// Facets are the triangles of each face.
	Facets [][][3]int
	// Rims is how many of the vertices are on the two rims. They come first, and every other one is on a mouth.
	Rims int
	// checked reports that Check has passed while the mesh was built.
	checked bool
	// Volume bounds the symmetric difference with the true body, which lies in Cells but for a volume of at most Rest,
	// and Area what the area of any set of facets misses.
	Volume, Area, Rest float64
	Cells              []topo.ErrorCell
	bars, common       bool    // the faces are those of joined bars, or of the common part of two (bars.go)
	pipe               *pipe   // the parts of a mesh of bored bars (pipe.go)
	move               float64 // how far a held corner may be from its true place
	tube               *tubed  // the faces of a bored pipe (tube.go)
	order              []int   // for a turned solid, the entry in Facets of each face of the body (turned.go)
	remade             []int   // the turned solid's own corners beside the strips made anew
	whole              bool    // the corners on the rims do not span the body (flat.go)
}

// declined is the refusal of a pair the Boolean then meshes.
func declined(why string) error {
	return fmt.Errorf(`%w: the bored shaft's mesh is left to the Boolean: %s`, decaderr.ErrUnsupported, why)
}

// store holds the corners and facets of one mesh. The two cylinders of a pipe share it.
type store struct {
	at     []r3.Vec       // the corners in the shaft's coordinates
	facing map[int]r3.Vec // the bore's direction out of the shaft, for each corner on a mouth
	move   float64        // how far a held corner may be from its true place
	out    Mesh
}

type builder struct {
	boredshaft.Model
	*store
	wall  int     // the face of the shaft's own wall
	chord float64 // the shaft's tolerance
	n     int
	// Two neighbouring lines are step apart, with half sine q, and their chords lie within sag of the wall. The first is at off.
	step, q, sag, off float64
	lines             [][2]iv
	// on lists each line's vertices, those of the rims first.
	on [][]int
	// next holds each cell's boundary chain, by the vertex a piece of it starts at. The wall is on its left.
	next []map[int]int
	near []float64 // what a cell's facets are charged for the mouth chords in it

	inside bool       // the wall is kept inside the mouths, and has no rims
	kept   [][][3]int // a turned solid's own facets of each strip of the wall
}

// Build meshes the shaft m. tol is the chord tolerance of the shaft, and then that of each bore. It declines a shaft whose
// facets come out turned over.
func Build(ctx context.Context, m boredshaft.Model, tol []float64) (*Mesh, error) {
	b, err := newBuilder(m, tol)
	if err != nil {
		return nil, err
	}
	b.rims()
	budget := proofbound.NewWorkBudget(ctx)
	for i, c := range m.Cuts {
		if err := b.bore(budget, FirstBore+2*i, c, tol[i+1]); err != nil {
			return nil, err
		}
	}
	return b.walls(ctx, budget)
}

func newBuilder(m boredshaft.Model, tol []float64) (*builder, error) {
	// The strips beside a mouth hold long narrow facets, which add to the area bound, and a facet from a mouth to a rim is
	// charged for both walls. A tenth finer chords leave room for that within tol.
	n, sag, err := chords(m.Radius.Hi, 0.9*tol[0], 8)
	if err != nil {
		return nil, err
	}
	b := lined(m, tol, n, sag)
	b.turnLines()
	return b, nil
}

// lined is a builder whose shaft has n lines and chords within sag of it.
func lined(m boredshaft.Model, tol []float64, n int, sag float64) *builder {
	step := 2 * math.Pi / float64(n)
	b := &builder{Model: m, chord: tol[0], n: n, step: step, q: up(math.Sin(step / 2)), sag: sag, on: make([][]int, n),
		next: make([]map[int]int, n), near: make([]float64, n), store: &store{facing: map[int]r3.Vec{}}}
	b.out.Facets = make([][][3]int, FirstBore+2*len(m.Cuts))
	return b
}

// walls adds the shaft's wall and states the bounds of the whole mesh.
func (b *builder) walls(ctx context.Context, budget *proofbound.WorkBudget) (*Mesh, error) {
	for j := range b.n {
		if err := b.cell(ctx, j); err != nil {
			return nil, err
		}
	}
	return b.finish(budget)
}

// chords is how many chords a whole circle gets, and the bound on their distance from it.
func chords(radius, tol float64, least int) (int, float64, error) {
	return tessellation.ChordCount(survey2d.SegmentWalk{Radius: radius, Th1: 2 * math.Pi}, tol, least)
}

// ends lists where the ends of the mouths lie between two of the shaft's lines, as shares of a strip, and reports whether one of
// them lies on a line or close beside one.
func (b *builder) ends() (ends []float64, near bool) {
	for _, c := range b.Cuts {
		u := along(c)
		for _, s := range sides {
			for _, x := range [2]iv{c.Radius, c.Radius.Neg()} {
				w, _ := mouth{c, s}.w(x, b.Radius)
				g := mid(c.Offset.Add(x))
				a := math.Atan2(g*mid(c.Normal[1])+mid(w)*mid(u[1]), g*mid(c.Normal[0])+mid(w)*mid(u[0])) - b.off
				part := a/b.step - math.Floor(a/b.step)
				near = near || part < 1.0/16 || part > 15.0/16
				ends = append(ends, part)
			}
		}
	}
	return ends, near
}

// turnLines sets the shaft's lines. They turn together where a mouth's end would lie on one or close beside one.
// A builder of a second wall with the same lines takes part, and gets the same ones.
func (b *builder) turnLines(others ...*builder) {
	ends, near := b.ends()
	for _, o := range others {
		more, beside := o.ends()
		ends, near = append(ends, more...), near || beside
	}
	if near {
		slices.Sort(ends)
		widest := 0.0
		for i, to := range append(ends[1:len(ends):len(ends)], ends[0]+1) {
			if gap := to - ends[i]; gap > widest {
				widest, b.off = gap, (ends[i]+gap/2)*b.step
			}
		}
	}
	b.setLines()
	for _, o := range others {
		o.off = b.off
		o.setLines()
	}
}

func (b *builder) setLines() {
	for j := range b.n {
		c, s := unit(b.off + float64(j)*b.step)
		b.lines = append(b.lines, [2]iv{c, s})
	}
}

// vertex adds the corner whose true place p encloses. bound is what its facets are charged for the chords beside it.
func (b *builder) vertex(p [3]iv, bound float64) int {
	held, moved := b.World(p)
	return b.corner(p, held, moved, bound)
}

// endVertex is vertex for a corner of a flat end.
func (b *builder) endVertex(p [3]iv, bound float64) int {
	held, moved := b.OnEnd(p)
	return b.corner(p, held, moved, bound)
}

func (b *builder) corner(p [3]iv, held r3.Vec, moved, bound float64) int {
	b.move = max(b.move, moved)
	b.at = append(b.at, r3.NewVec(mid(p[0]), mid(p[1]), mid(p[2])))
	b.out.Verts, b.out.Bound = append(b.out.Verts, held), append(b.out.Bound, bound)
	return len(b.at) - 1
}

// tri adds a facet of a face. side is the direction of its cylinder's radius in the middle of the facet's strip, and q the
// strip's half sine; a flat face has none. at is each corner's place between the strip's lines, which are at −1 and 1.
func (b *builder) tri(face, i, j, k int, side r3.Vec, q float64, at [3]float64) {
	b.out.Facets[face] = append(b.out.Facets[face], [3]int{i, j, k})
	p, u, v := b.at[i], b.at[j], b.at[k]
	if q > 0 {
		normal := u.Sub(p).Cross(v.Sub(p))
		flat, across := math.Abs(normal.Dot(side)), normal.Cross(side).Len()
		// The wall over a point at x between the lines is 1/sqrt(1 − (q·x)²) times its projection, so at most 1 + x²·stretch(q).
		// Over a triangle the mean of x² is (Σx² + (Σx)²)/12.
		sum := at[0] + at[1] + at[2]
		mean := min(1, up((at[0]*at[0]+at[1]*at[1]+at[2]*at[2]+sum*sum)/12))
		// The facet and the wall over it are both at least their common projection, so the two excesses are not added.
		b.out.Area += max(across*across/(normal.Len()+flat)/2, flat/2*stretch(q)*mean)
	}
	// The corners move by at most this much on their way to the held ones, and the figures above are as rough as that.
	b.out.Area += 2*b.move*(u.Sub(p).Len()+v.Sub(u).Len()+p.Sub(v).Len()) + 16*b.move*b.move
}

// quad adds the two facets of a whole strip from the line of v[0] and v[3] to that of v[1] and v[2].
func (b *builder) quad(face int, v [4]int, side r3.Vec, q float64, at [4]float64) {
	b.tri(face, v[0], v[1], v[2], side, q, [3]float64{at[0], at[1], at[2]})
	b.tri(face, v[0], v[2], v[3], side, q, [3]float64{at[0], at[2], at[3]})
}

// rims adds the two rims and the flat ends.
func (b *builder) rims() {
	n := b.n
	b.out.Rims = 2 * n
	b.rimCorners()
	b.discs()
}

// rimCorners adds the corners of the two rims, the bottom one first.
func (b *builder) rimCorners() {
	for _, z := range [2]iv{{}, b.Height} {
		for j, l := range b.lines {
			b.on[j] = append(b.on[j], b.endVertex([3]iv{b.Radius.Mul(l[0]), b.Radius.Mul(l[1]), z}, b.sag))
		}
	}
}

// discs adds the flat ends of a solid shaft.
func (b *builder) discs() {
	n := b.n
	flat := func(i, j, k int) {
		b.tri(Start, k, j, i, r3.Vec{}, 0, [3]float64{})
		b.tri(End, n+i, n+j, n+k, r3.Vec{}, 0, [3]float64{})
	}
	for lo, hi := 0, n-1; lo+1 < hi; {
		flat(hi, lo, lo+1)
		if lo++; lo+1 < hi {
			flat(hi-1, hi, lo)
			hi--
		}
	}
}

// bore adds the corners of the mouths, the facets of the bore's wall and floor, and the mouths' chords to the cells they cross.
func (b *builder) bore(budget *proofbound.WorkBudget, face int, c boredshaft.Cut, tol float64) error {
	ends := rails{{b: b, cut: c, side: 0}, {b: b, cut: c, side: 1}}
	at, err := b.stations(ends, tol)
	if err != nil {
		return err
	}
	ring, err := mouths(ends, at, [2]bool{stops(c, 0), stops(c, 1)})
	if err != nil {
		return err
	}
	for side := range sides {
		if stops(c, side) { // the hole goes from its floor to the other mouth
			return b.piece(budget, c, at, ring, 1-side, c.Ends[1-side], face, face+1)
		}
	}
	return b.ruled(budget, face, ends, at, ring)
}

// rail is one of the two mouths that a bore's wall runs between: cut's mouth on side of the shaft that b meshes.
type rail struct {
	b    *builder
	cut  boredshaft.Cut
	side int
}

func (r rail) mouth() mouth { return mouth{r.cut, sides[r.side]} }

// rails are the two ends of a bore's wall, the one farther along the bore's axis first.
type rails [2]rail

// ruled adds the facets of the bore's wall between the two rails, and their mouths' chords to the cells they cross.
func (b *builder) ruled(budget *proofbound.WorkBudget, face int, ends rails, at [][2]station, ring [][2]int) error {
	c := ends[0].cut
	u, radius := along(c), c.Radius.Hi
	upright := r3.NewVec(-mid(c.Cos)*mid(u[0]), -mid(c.Cos)*mid(u[1]), mid(c.Sin))
	normal := r3.NewVec(mid(c.Normal[0]), mid(c.Normal[1]), 0)
	var err error
	for k, from := range at {
		n := (k + 1) % len(at)
		to := at[n]
		q, middle, short := arc(c.Radius, from[0], from[1], to[0], to[1])
		x, y := span(c.Radius, from[0], from[1], to[0], to[1])
		// A mouth's place along the bore is (y·Cos + w)/Sin, with w signed by its side.
		w0, ok0 := ends[0].mouth().w(x, ends[0].b.Radius)
		w1, ok1 := ends[1].mouth().w(x, ends[1].b.Radius)
		if !short || !ok0 || !ok1 {
			return declined("a mouth has no bound")
		}
		wide := max(w0.Width(), w1.Width())
		f0, f1, n0, n1 := ring[k][0], ring[n][0], ring[k][1], ring[n][1]
		quad := [4]int{f0, f1, n1, n0}
		share := [4]float64{-1, 1, 1, -1}
		// The corners must be proven on the strip's two lines, but for a share of 2⁻²⁰ that adds less than up does to the mean.
		// Else the facets are charged the most that the wall stretches there.
		if edge := (1 - 0x1p-20) * c.Radius.Hi * q; !shared(from) || !shared(to) ||
			!(from[0].beside(middle).Hi < -edge) || !(to[0].beside(middle).Lo > edge) {
			share = [4]float64{1, 1, 1, 1}
		}
		b.quad(face, quad, normal.Scale(middle[0]).Add(upright.Scale(middle[1])), q, share)
		// A line whose ends differ in t runs below the wall. Seen from the middle of either strip beside it, it stands for a
		// place on the wall at most 2q times that depth away.
		for _, l := range [2][2]int{{k, f0}, {n, f1}} {
			s, _, _ := arc(c.Radius, at[l[0]][0], at[l[0]][1])
			b.out.Area += up(b.at[l[1]].Sub(b.at[ring[l[0]][1]]).Len() * radius * (s*s + s*s*s*s) * q)
		}

		// The sliver between the quad and the bore's wall runs from mouth to mouth.
		deep := up(radius * (q*q + q*q*q*q) / 2)
		sway := y.Width() * c.Cos.Abs()
		volume := up(up((w0.Hi-w1.Lo+sway)/c.Sin.Lo) * radius * radius / 2 * segment(q))
		b.out.Volume += volume
		if b.out.Cells, err = topo.AppendSliver(budget, b.out.Cells, b.out.Verts[f0], b.out.Verts[f1], b.out.Verts[n0], b.out.Verts[n1],
			up(deep+(wide+sway)/c.Sin.Lo+2*b.move), volume, 1); err != nil {
			return err
		}
		for i, r := range ends {
			if err := r.b.mouthChord(r.cut, r.side, from[i], to[i], [2]int{ring[k][i], ring[n][i]}, quad, q, deep); err != nil {
				return err
			}
		}
	}
	return nil
}

// mouths adds the corners of the two rails' mouths, one of each for each station. A rail that skip names has none.
func mouths(ends rails, at [][2]station, skip [2]bool) ([][2]int, error) {
	ring := make([][2]int, len(at))
	for k, pair := range at {
		for i, r := range ends {
			if skip[i] {
				continue
			}
			b, c, s := r.b, r.cut, sides[r.side]
			u, axis := along(c), r3.NewVec(mid(c.Axis[0]), mid(c.Axis[1]), mid(c.Axis[2]))
			st := pair[i]
			w, ok := r.mouth().w(st.x, b.Radius)
			if !ok {
				return nil, declined("a mouth has no place")
			}
			rise, _ := st.y.Add(w.Mul(c.Cos)).Div(c.Sin)
			g := c.Offset.Add(st.x)
			p := [3]iv{g.Mul(c.Normal[0]).Add(w.Mul(u[0])), g.Mul(c.Normal[1]).Add(w.Mul(u[1])), c.Foot[2].Add(rise)}
			if st.line >= 0 {
				l := b.lines[st.line]
				p[0], p[1] = b.Radius.Mul(l[0]), b.Radius.Mul(l[1])
				b.on[st.line] = append(b.on[st.line], len(b.at))
			}
			ring[k][i] = b.vertex(p, 0)
			b.facing[ring[k][i]] = axis.Scale(s)
		}
	}
	return ring, nil
}

// stops reports whether c has no mouth on the side that sides lists there.
func stops(c boredshaft.Cut, side int) bool { return c.Stops[1-side] }

// mouthChord charges the chord v between the stations from and to of one mouth, and hands it to the wall's cell. quad is the
// facet pair of the bore's or the bar's wall beside it, q its half sine and deep its depth under that wall.
func (b *builder) mouthChord(c boredshaft.Cut, side int, from, to station, v [2]int, quad [4]int, q, deep float64) error {
	e, ok := b.departure(mouth{c, sides[side]}, from, to)
	if !ok {
		return declined("a mouth has no bound")
	}
	// A held point between the mouth and its chord may lie on any facet of the cell or of the quads there. Each
	// quad has a corner of either of its two lines.
	bound := up(math.Hypot(max(deep, b.sag), e))
	for _, w := range quad {
		b.out.Bound[w] = max(b.out.Bound[w], bound)
	}
	i, j := v[0], v[1]
	middle := b.at[i].Add(b.at[j])
	cell := int(math.Floor((math.Atan2(middle.Y, middle.X) - b.off) / b.step))
	cell = (cell%b.n + b.n) % b.n
	b.near[cell] = max(b.near[cell], bound)
	// Between the mouth and its chord either face may miss the surface that the straight move from one to the other
	// sweeps: at most e times the mean of their lengths. The mouth is at most 4e longer than the chord.
	b.out.Area += (b.at[i].Sub(b.at[j]).Len() + 2*e) * e * (2 + stretch(q) + stretch(b.q))
	if sides[side] > 0 {
		i, j = j, i // seen from outside the shaft the far mouth runs counterclockwise
	}
	return b.link(cell, i, j)
}

func (b *builder) link(cell, from, to int) error {
	if b.next[cell] == nil {
		b.next[cell] = map[int]int{}
	}
	if _, taken := b.next[cell][from]; taken {
		return declined("two mouths meet in one strip of the wall")
	}
	b.next[cell][from] = to
	return nil
}

// slivers charges what lies between the shaft's wall and its chords from rim to rim, and at the two flat ends. Of a turned solid
// it charges the strips made anew: the solid's own mesh has charged its wall and all its other faces.
func (b *builder) slivers(budget *proofbound.WorkBudget) error {
	r, h, out := b.Radius.Hi, b.Height.Hi, &b.out
	sliver := up(r * r / 2 * segment(b.q))
	var err error
	charged := 0
	for j, on := range b.on {
		if b.kept != nil && b.next[j] == nil {
			continue
		}
		charged++
		beside := b.on[(j+1)%b.n]
		if out.Cells, err = topo.AppendSliver(budget, out.Cells, out.Verts[on[0]], out.Verts[beside[0]],
			out.Verts[on[len(on)-1]], out.Verts[beside[len(beside)-1]],
			up(b.sag+2*b.move), sliver*h, 8); err != nil {
			return err
		}
	}
	out.Volume = up(out.Volume + float64(charged)*sliver*h)
	if b.kept == nil {
		out.Area += 2 * float64(b.n) * sliver
	}
	return nil
}

// finish states the bounds of the whole mesh.
func (b *builder) finish(budget *proofbound.WorkBudget) (*Mesh, error) {
	if !b.inside {
		if err := b.slivers(budget); err != nil {
			return nil, err
		}
	}
	out := &b.out
	facets := slices.Concat(out.Facets...)
	for j, own := range b.kept {
		if b.next[j] != nil {
			facets = append(facets, own...) // the strip's new facets and its old ones both stand for lines that move
		}
	}
	area, err := proofbound.PerturbedAreaUpperWithBudget(budget, out.Verts, facets, b.move)
	if err != nil {
		return nil, err
	}
	out.Rest = proofbound.SweptVolumeAllow(b.move, area)
	out.Volume = proofbound.AbsSumUpper(out.Volume, out.Rest)
	out.Area, out.move = up(out.Area), b.move
	for i := range out.Bound {
		out.Bound[i] = up(out.Bound[i] + b.move)
	}
	if proofbound.IsNonFinite(out.Volume + out.Area) {
		return nil, declined("the mesh has no finite bound")
	}
	return out, nil
}
