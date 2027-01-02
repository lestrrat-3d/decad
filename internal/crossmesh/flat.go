package crossmesh

import (
	"cmp"
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/flatshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolvetess"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// This file meshes a turned shaft with flats (agent-docs/flat-shaft-design.md §6). The shaft's own mesh gives every facet but
// those of the strips a flat meets and of the flat faces it cuts.

// flatWall is a wall of the shaft as its own mesh has it. Strip j lies between line j and the next.
type flatWall struct {
	flatshaft.Wall
	index  int
	rims   [2][]int   // the corner of each line on the two rims, the lower one first, or −1 where a flat took it
	kept   [][][3]int // the shaft's own facets of each strip
	on     [][]int    // the corners on each line that the flats add
	chords [][][2]int // the chords in each strip, the wall on their left
	met    []bool     // whether a flat meets the strip
	near   []float64  // how far a chord in the strip is from its curve
	cut    [2]bool
}

type flatMesher struct {
	*flatshaft.Layout
	n            int
	step, q, off float64
	tol          float64
	lines        [][2]iv
	at           []r3.Vec // the corners in the shaft's coordinates
	own          int      // how many of them are the shaft's
	corner       []int    // of each of the layout's corners
	walls        map[int]*flatWall
	chords       map[flatshaft.Face][][2]int // of the faces across the axis and the flats' own, the face on their left
	near         map[flatshaft.Face]float64
	faces        []flatshaft.Face // the keys of chords as they were first met
	facets       [][][3]int       // by face, the shaft's first
	gone         [][3]int         // the shaft's facets that are made anew
	remade       map[int]bool
	out          Mesh
}

// flatShare is the share of the Boolean's chord that the shaft's lines take. The rest is for the corners of the flats, so that
// the mesh states no wider bound than the Boolean's.
const flatShare = 0.85

// BuildFlat meshes l, the layout of a shaft with flats, from host, the whole shaft. tol is the shaft's chord tolerance.
func BuildFlat(ctx context.Context, l *flatshaft.Layout, host *topo.Body, tol float64) (*Mesh, error) {
	turned, ok := host.Payload.(revolveplan.Payload)
	if !ok || turned.OutlineDelta() != 0 {
		return nil, declined("the solid is not a plain turned one")
	}
	b := &flatMesher{Layout: l, tol: tol, walls: map[int]*flatWall{}, chords: map[flatshaft.Face][][2]int{},
		near: map[flatshaft.Face]float64{}, remade: map[int]bool{}}
	if err := b.setLines(ctx, turned); err != nil {
		return nil, err
	}
	// Only the full level states the volume and area that the bounds start from.
	mesh, err := revolvetess.TessellateRevolveWithAngularCount(ctx, host, turned, flatShare*tol, revolvetess.VerifyAll, nil, b.n)
	if err != nil {
		return nil, err
	}
	located := mesh.Located.Of(mesh.Vertices, mesh.Triangles, mesh.VolSymDiff)
	if !mesh.SymDiffOK || located == nil {
		return nil, declined("the turned solid's mesh states no volume error")
	}
	if b.out.Bound, err = topobuild.VertexBounds(mesh); err != nil {
		return nil, err
	}
	b.own = len(mesh.Vertices)
	b.out.Verts = slices.Clone(mesh.Vertices)
	for _, v := range mesh.Vertices {
		b.at = append(b.at, l.Frame.Held(v))
	}
	b.out.Volume, b.out.Area, b.out.Cells = mesh.VolSymDiff, mesh.AreaSlack, located.Cells

	hosts := topobuild.Faces(host)
	index := map[*topo.Face]int{}
	for i, f := range hosts {
		index[f] = i
	}
	b.facets = make([][][3]int, len(hosts)+len(l.News))
	for t, f := range mesh.Source {
		i, ok := index[f]
		if !ok {
			return nil, declined("a facet stands for no face of the solid")
		}
		b.facets[i] = append(b.facets[i], mesh.Triangles[t])
	}
	if err := b.readWalls(); err != nil {
		return nil, err
	}
	for _, c := range l.Corners {
		b.corner = append(b.corner, b.vertex(l.At(c)))
	}
	for _, e := range l.Edges {
		if err := b.edge(e); err != nil {
			return nil, err
		}
	}
	for _, i := range b.wallOrder() {
		if err := b.wall(ctx, b.walls[i]); err != nil {
			return nil, err
		}
	}
	if err := b.flats(ctx, len(hosts)); err != nil {
		return nil, err
	}
	return b.finish(ctx, located.Rest)
}

func (b *flatMesher) wallOrder() []int {
	var out []int
	for i := range b.walls {
		out = append(out, i)
	}
	slices.Sort(out)
	return out
}

// setLines takes the lines where the shaft's own mesh has them. That mesh cannot turn its lines, so it gets a few more where a
// corner of a flat would lie close beside one.
func (b *flatMesher) setLines(ctx context.Context, turned revolveplan.Payload) error {
	res, err := revolvetess.ResolveRevolve(ctx, turned)
	if err != nil {
		return err
	}
	counts, err := revolveplan.PlanCounts(revolveplan.CountInput{Resolution: res, Chord: flatShare * b.tol,
		Phi0: turned.Phi0, Phi1: turned.Phi1, Full: turned.Full})
	if err != nil {
		return err
	}
	first := b.Frame.Held(turned.Xform.Apply(res.Basis.A3.Add(res.Basis.E0)))
	b.off = math.Atan2(first.Y, first.X)
	var turns []float64
	for _, c := range b.Corners {
		p := b.At(c)
		turns = append(turns, math.Atan2(mid(p[1]), mid(p[0]))-b.off)
	}
	const ample, least = 1.0 / 16, 1.0 / 128
	best := 0.0
	for n := max(counts.Angular, 8); n < counts.Angular+24; n++ {
		step, near := 2*math.Pi/float64(n), 0.5
		for _, t := range turns {
			part := t/step - math.Floor(t/step)
			near = min(near, part, 1-part)
		}
		if near > best {
			best, b.n, b.step = near, n, step
		}
		if near >= ample {
			break
		}
	}
	if best < least {
		return declined("a corner of a flat lies on a line of the turned solid")
	}
	b.q = up(math.Sin(b.step / 2))
	for j := range b.n {
		c, s := unit(b.off + float64(j)*b.step)
		b.lines = append(b.lines, [2]iv{c, s})
	}
	return nil
}

// readWalls reads the walls that a flat meets, and those beside a cut flat face, from the shaft's facets.
func (b *flatMesher) readWalls() error {
	need := map[int]bool{}
	for _, e := range b.Edges {
		for _, f := range [2]flatshaft.Face{e.Left, e.Right} {
			switch f.Kind {
			case flatshaft.OnWall:
				need[f.Index] = true
			case flatshaft.OnRing:
				for _, r := range b.ringRims(f.Index) {
					need[r.wall] = true
				}
			case flatshaft.Added:
			}
		}
	}
	for i := range need {
		w, err := b.readWall(i)
		if err != nil {
			return err
		}
		b.walls[i] = w
	}
	return nil
}

func (b *flatMesher) readWall(i int) (*flatWall, error) {
	w := &flatWall{Wall: b.Walls[i], index: i, kept: make([][][3]int, b.n), on: make([][]int, b.n), chords: make([][][2]int, b.n),
		met: make([]bool, b.n), near: make([]float64, b.n)}
	if w.Face < 0 {
		return nil, declined("a wall has no face")
	}
	own := b.facets[w.Face]
	if len(own) != 2*b.n {
		return nil, declined("the wall is not one strip between two rims")
	}
	w.rims = [2][]int{slices.Repeat([]int{-1}, b.n), slices.Repeat([]int{-1}, b.n)}
	middle := (mid(w.Ends[0]) + mid(w.Ends[1])) / 2
	line := func(v int) int {
		p := b.at[v]
		j := int(math.Round((math.Atan2(p.Y, p.X) - b.off) / b.step))
		return (j%b.n + b.n) % b.n
	}
	for _, t := range own {
		strip := -1
		for k, v := range t {
			j, end := line(v), 0
			if b.at[v].Z > middle {
				end = 1
			}
			if old := w.rims[end][j]; old >= 0 && old != v {
				return nil, declined("the wall is not one strip between two rims")
			}
			w.rims[end][j] = v
			if next := line(t[(k+1)%3]); next == (j+1)%b.n {
				strip = j
			} else if j == (next+1)%b.n {
				strip = next
			} else if next != j {
				return nil, declined("the wall's lines are not evenly spaced")
			}
		}
		if strip < 0 || len(w.kept[strip]) == 2 {
			return nil, declined("the wall's lines are not evenly spaced")
		}
		w.kept[strip] = append(w.kept[strip], t)
	}
	for end, rim := range w.rims {
		r := w.Round.Value(w.Ends[end])
		for j, v := range rim {
			if v < 0 || len(w.kept[j]) != 2 {
				return nil, declined("the wall's lines are not where the solid's record has them")
			}
			p := [3]iv{r.Mul(b.lines[j][0]), r.Mul(b.lines[j][1]), w.Ends[end]}
			held, moved := b.Frame.World(p)
			b.at[v] = r3.NewVec(mid(p[0]), mid(p[1]), mid(p[2]))
			b.out.move = max(b.out.move, up(moved+b.out.Verts[v].Sub(held).Len()))
		}
		if !(b.out.move <= 0x1p-32*r.Lo) {
			return nil, declined("the wall's lines are not where the solid's record has them")
		}
	}
	return w, nil
}

// rimOf is one rim of a flat face of the shaft: the rim of a wall at its end.
type rimOf struct{ wall, end int }

// ringRims lists the rims of ring i, the wider one first.
func (b *flatMesher) ringRims(i int) []rimOf {
	r := b.Rings[i]
	var out []rimOf
	for _, radius := range [2]float64{max(r.Radius[0], r.Radius[1]), min(r.Radius[0], r.Radius[1])} {
		for k, w := range b.Walls {
			for end := range 2 {
				if radius != 0 && w.Z[end] == r.Z[0] && w.Radius[end] == radius {
					out = append(out, rimOf{k, end})
				}
			}
		}
	}
	return out
}

// vertex adds the corner whose true place p encloses.
func (b *flatMesher) vertex(p [3]iv) int {
	held, moved := b.Frame.World(p)
	b.out.move = max(b.out.move, moved)
	b.at = append(b.at, r3.NewVec(mid(p[0]), mid(p[1]), mid(p[2])))
	b.out.Verts, b.out.Bound = append(b.out.Verts, held), append(b.out.Bound, 0)
	return len(b.at) - 1
}

// spot is a place on an edge of a flat. c and s are the cosine and sine of its angle from the flat's direction, and t that
// angle as held.
type spot struct {
	c, s, z iv
	t       float64
	line    int
	v       int
}

// cornerSpot is a corner of the layout.
func (b *flatMesher) cornerSpot(i int) spot {
	c := b.Corners[i]
	out := spot{z: c.Z, line: -1, v: b.corner[i]}
	out.c, _ = c.Off.Div(c.Radius)
	out.s, _ = c.Half.Div(c.Radius)
	if !c.Right {
		out.s = out.s.Neg()
	}
	out.t = math.Atan2(mid(out.s), mid(out.c))
	return out
}

// crossed lists the shaft's lines strictly between two angles from the direction of a flat, going counterclockwise from the
// first to the last. ok is false where a line is not proven on one side of a corner. far picks the arc that goes round the
// side away from the flat.
func (b *flatMesher) crossed(flat int, from, to spot, far bool) ([]spot, bool) {
	dir, side := b.Dir(flat)
	var out []spot
	for j, l := range b.lines {
		x := spot{c: l[0].Mul(dir[0]).Add(l[1].Mul(dir[1])), s: l[0].Mul(side[0]).Add(l[1].Mul(side[1])), line: j, v: -1}
		x.t = math.Atan2(mid(x.s), mid(x.c))
		// Seen from the axis, x is counterclockwise of a where a × x is positive. Every corner is within a right angle of dir.
		left := func(a spot) iv { return a.c.Mul(x.s).Sub(a.s.Mul(x.c)) }
		if !(x.c.Hi < 0) {
			a, z := left(from), left(to)
			if a.Lo <= 0 && a.Hi >= 0 || z.Lo <= 0 && z.Hi >= 0 {
				return nil, false
			}
			in := a.Lo > 0 && z.Hi < 0
			if far {
				in = a.Lo > 0 || z.Hi < 0
			}
			if !in {
				continue
			}
		} else if !far {
			continue
		}
		if far && x.t < from.t {
			x.t += 2 * math.Pi
		}
		out = append(out, x)
	}
	slices.SortFunc(out, func(a, z spot) int { return cmp.Compare(a.t, z.t) })
	return out, true
}

// edge adds the corners of an edge between its two ends, and hands its chords to the faces on its two sides.
func (b *flatMesher) edge(e flatshaft.Edge) error {
	from, to := b.cornerSpot(e.From), b.cornerSpot(e.To)
	if e.Kind == flatshaft.Straight {
		b.chord(e, from, to, 0)
		return nil
	}
	first, last := from, to
	back := e.Kind != flatshaft.Rim && from.t > to.t
	if back {
		first, last = to, from
	}
	run, ok := b.crossed(e.Flat, first, last, e.Kind == flatshaft.Rim)
	if !ok {
		return declined("a corner of a flat lies on a line of the turned solid")
	}
	if back {
		slices.Reverse(run)
	}
	round := e.Piece.Round
	switch e.Kind {
	case flatshaft.Rim:
		w := b.walls[e.Wall]
		if w.cut[e.End] {
			return declined("two flats cut one rim")
		}
		w.cut[e.End] = true
		rim := slices.Repeat([]int{-1}, b.n)
		for i := range run {
			rim[run[i].line] = w.rims[e.End][run[i].line]
			run[i].v = rim[run[i].line]
		}
		if len(run) == b.n {
			return declined("a flat is narrower than a strip of the wall")
		}
		for j, v := range w.rims[e.End] {
			if rim[j] < 0 {
				b.remade[v] = true
			}
		}
		w.rims[e.End] = rim
		if next, shared := b.walls[e.Left.Index]; shared && e.End == 1 && e.Left.Kind == flatshaft.OnWall {
			if next.cut[0] {
				return declined("two flats cut one rim")
			}
			next.cut[0], next.rims[0] = true, rim // the wall above has the same rim
		}
		return b.chain(e, slices.Concat([]spot{from}, run, []spot{to}), b.Corners[e.From].Radius)
	case flatshaft.Arc:
		if len(run) == 0 {
			return declined("a flat is narrower than a strip of the wall")
		}
		radius := b.Corners[e.From].Radius
		for i := range run {
			l := b.lines[run[i].line]
			run[i].v = b.vertex([3]iv{radius.Mul(l[0]), radius.Mul(l[1]), from.z})
			b.walls[e.Wall].on[run[i].line] = append(b.walls[e.Wall].on[run[i].line], run[i].v)
		}
		return b.chain(e, slices.Concat([]spot{from}, run, []spot{to}), radius)
	case flatshaft.Rail, flatshaft.Straight:
	}
	if e.Over && len(run) == 0 {
		return declined("a flat is narrower than a strip of the wall")
	}
	wall := b.walls[e.Right.Index]
	for i := range run {
		if run[i].z, ok = height(e.Piece, run[i].c); !ok {
			return declined("a line meets a flat at no proven height")
		}
		l, r := b.lines[run[i].line], round.Value(run[i].z)
		run[i].v = b.vertex([3]iv{r.Mul(l[0]), r.Mul(l[1]), run[i].z})
		wall.on[run[i].line] = append(wall.on[run[i].line], run[i].v)
	}
	return b.rail(e, slices.Concat([]spot{from}, run, []spot{to}))
}

// height is where the side of p is at the angle with cosine c from the flat's direction, on the wall: radius·c = off.
func height(p flatshaft.Piece, c iv) (iv, bool) {
	z := intervaljet.Point((mid(p.Ends[0]) + mid(p.Ends[1])) / 2)
	miss := p.Round.Value(z).Mul(c).Sub(p.Off.Value(z))
	step, ok := miss.Div(p.Round.Slope.Mul(c).Sub(p.Off.Slope))
	return z.Sub(step), ok
}

// chain hands on the chords of an arc of a circle.
func (b *flatMesher) chain(e flatshaft.Edge, run []spot, radius iv) error {
	for i := range len(run) - 1 {
		half, ok := halfSine(run[i], run[i+1])
		if !ok {
			return declined("a chord of a rim is too long")
		}
		b.chord(e, run[i], run[i+1], up(radius.Hi*(half*half+half*half*half*half)/2))
	}
	return nil
}

// halfSine is an upper bound of the sine of half the angle between two places.
func halfSine(a, z spot) (float64, bool) {
	c, s := a.c.Sub(z.c), a.s.Sub(z.s)
	half := up(math.Sqrt(c.Sq().Add(s.Sq()).Hi) / 2)
	return half, half <= 0.5
}

// rail hands on the chords of where a side meets a wall, and splits those that lie too far from it.
func (b *flatMesher) rail(e flatshaft.Edge, run []spot) error {
	sag := b.sag(b.walls[e.Right.Index])
	within := max(math.Sqrt(max(0, b.tol*b.tol-sag*sag)), b.tol/4)
	for i := range len(run) - 1 {
		for parts := 1; ; parts++ {
			if parts > 64 {
				return declined("a side of a flat needs too many chords")
			}
			part := []spot{run[i]}
			for k := 1; k < parts; k++ {
				share := float64(k) / float64(parts)
				x := spot{t: run[i].t + share*(run[i+1].t-run[i].t), line: -1, v: -1}
				x.c, x.s = unit(x.t)
				var ok bool
				if x.z, ok = height(e.Piece, x.c); !ok {
					return declined("a side of a flat has no bound")
				}
				part = append(part, x)
			}
			part = append(part, run[i+1])
			off := make([]float64, parts)
			fine := true
			for k := range parts {
				var ok bool
				if off[k], ok = departs(e.Piece, part[k], part[k+1]); !ok {
					return declined("a side of a flat has no bound")
				}
				fine = fine && off[k] <= within
			}
			if !fine {
				continue
			}
			for k := range parts {
				if x := &part[k+1]; x.v < 0 {
					r := e.Piece.Round.Value(x.z)
					x.v = b.vertex(b.Place(e.Flat, r.Mul(x.c), r.Mul(x.s), x.z))
				}
				b.chord(e, part[k], part[k+1], off[k])
			}
			break
		}
	}
	return nil
}

// departs bounds how far the edge of p between two places is from its chord: an eighth of the square of a parameter's step times
// the largest second derivative by it. Either of two parameters serves, the angle t and the height.
func departs(p flatshaft.Piece, a, z spot) (float64, bool) {
	best := math.Inf(1)
	if half, ok := halfSine(a, z); ok {
		// Both places are within a right angle of the flat's direction, and so is all between them.
		c, s := a.c.Hull(z.c), a.s.Hull(z.s)
		if s.Lo <= 0 && s.Hi >= 0 {
			c.Hi = 1
		}
		// z(t) is N/D with N = off(0) − radius(0)·cos t and D = radius'·cos t − off'. The place is (off(z), radius(z)·sin t, z).
		zero := intervaljet.Point(0)
		r0, o0, r1, o1 := p.Round.Value(zero), p.Off.Value(zero), p.Round.Slope, p.Off.Slope
		d := r1.Mul(c).Sub(o1)
		if d.Lo > 0 || d.Hi < 0 {
			top := o0.Mul(r1).Sub(r0.Mul(o1)) // z' is top·sin t/D²
			sq := d.Sq()
			z1, _ := top.Mul(s).Div(sq)
			z2a, _ := top.Mul(c).Div(sq)
			z2b, _ := top.Mul(r1).Mul(s.Sq()).Mul(intervaljet.Point(2)).Div(sq.Mul(d))
			z2 := z2a.Add(z2b)
			r := p.Round.Value(a.z.Hull(z.z).Hull(at0(p, a, z)))
			v2 := r1.Mul(z2).Mul(s).Add(intervaljet.Point(2).Mul(r1).Mul(z1).Mul(c)).Sub(r.Mul(s))
			bend, ok := o1.Mul(z2).Sq().Add(v2.Sq()).Add(z2.Sq()).Sqrt()
			if dt := turn2(half); ok {
				best = up(bend.Hi * dt * dt / 8)
			}
		}
	}
	over := a.z.Hull(z.z)
	r, o := p.Round.Value(over), p.Off.Value(over)
	if g := r.Sub(o).Mul(r.Add(o)); g.Lo > 0 && (a.s.Lo > 0) == (z.s.Lo > 0) {
		h, _ := g.Sqrt()
		slope := r.Mul(p.Round.Slope).Sub(o.Mul(p.Off.Slope))
		h2a, _ := p.Round.Slope.Sq().Sub(p.Off.Slope.Sq()).Div(h)
		h2b, _ := slope.Sq().Div(g.Mul(h))
		dz := over.Width()
		best = min(best, up(h2a.Sub(h2b).Abs()*dz*dz/8))
	}
	return best, !math.IsInf(best, 1) && !math.IsNaN(best)
}

// turn2 is turn, for a half sine of zero too.
func turn2(half float64) float64 {
	if half == 0 {
		return 0
	}
	return turn(half)
}

// at0 is where the piece runs out, if the two places are on different sides of it, and else the first one's height.
func at0(p flatshaft.Piece, a, z spot) iv {
	if a.s.Lo > 0 && z.s.Lo > 0 || a.s.Hi < 0 && z.s.Hi < 0 {
		return a.z
	}
	return p.Ends[0].Hull(p.Ends[1])
}

// chord hands the chord from a to z to the faces on its two sides. off is its distance from the edge.
func (b *flatMesher) chord(e flatshaft.Edge, a, z spot, off float64) {
	b.side(e.Left, a.v, z.v, off, e.Kind == flatshaft.Rim)
	b.side(e.Right, z.v, a.v, off, e.Kind == flatshaft.Rim)
}

func (b *flatMesher) side(f flatshaft.Face, from, to int, off float64, rim bool) {
	// Between the edge and its chord the area of a face changes by at most the distance times the longer one's length. The
	// edge is at most 4·off longer than the chord. A wall is at most twice as large as its projection on the chord's plane.
	charge := (b.at[from].Sub(b.at[to]).Len() + 4*off) * off
	if f.Kind != flatshaft.OnWall {
		b.out.Area += charge
		b.add(f, from, to, off)
		return
	}
	w := b.walls[f.Index]
	middle := b.at[from].Add(b.at[to])
	j := int(math.Floor((math.Atan2(middle.Y, middle.X) - b.off) / b.step))
	j = (j%b.n + b.n) % b.n
	w.chords[j] = append(w.chords[j], [2]int{from, to})
	if whole := rim && from < b.own && to < b.own; whole {
		return // the shaft's own chord, which its mesh has charged
	}
	w.met[j] = true
	w.near[j] = max(w.near[j], off)
	b.out.Area += 2 * charge
}

func (b *flatMesher) add(f flatshaft.Face, from, to int, off float64) {
	if _, met := b.chords[f]; !met {
		b.faces = append(b.faces, f)
	}
	b.chords[f] = append(b.chords[f], [2]int{from, to})
	b.near[f] = max(b.near[f], off)
}

// sag is how far a chord between two lines is from the wall w.
func (b *flatMesher) sag(w *flatWall) float64 {
	return tessellation.ChordSagitta(max(w.Round.Value(w.Ends[0]).Hi, w.Round.Value(w.Ends[1]).Hi), 2*math.Pi, b.n)
}

// wall makes the strips of w that a flat meets.
func (b *flatMesher) wall(ctx context.Context, w *flatWall) error {
	for end := range w.rims {
		if w.cut[end] {
			continue
		}
		for j, v := range w.rims[end] { // a whole rim's chords
			chord := [2]int{v, w.rims[end][(j+1)%b.n]}
			if end == 1 {
				chord[0], chord[1] = chord[1], chord[0]
			}
			w.chords[j] = append(w.chords[j], chord)
		}
	}
	gone := func(j int) bool { return w.rims[0][j] < 0 || w.rims[1][j] < 0 }
	var facets [][3]int
	for j := range b.n {
		next := (j + 1) % b.n
		if !w.met[j] && !gone(j) && !gone(next) {
			facets = append(facets, w.kept[j]...)
			continue
		}
		b.gone = append(b.gone, w.kept[j]...)
		chords := w.chords[j]
		for k, line := range [2]int{j, next} {
			on := slices.Clone(w.on[line])
			for _, rim := range w.rims {
				if rim[line] >= 0 {
					on = append(on, rim[line])
				}
			}
			if len(on)%2 != 0 {
				return declined("a flat meets a shaft line once")
			}
			slices.SortFunc(on, func(x, y int) int { return cmp.Compare(b.at[x].Z, b.at[y].Z) })
			for pair := range slices.Chunk(on, 2) {
				if k == 0 {
					chords = append(chords, [2]int{pair[1], pair[0]})
				} else {
					chords = append(chords, [2]int{pair[0], pair[1]})
				}
			}
		}
		made, err := b.strip(ctx, w, j, chords)
		if err != nil {
			return err
		}
		facets = append(facets, made...)
	}
	b.facets[w.Face] = facets
	return nil
}

// strip triangulates what the flats leave of strip j of w. A corner's place there is its distance along the strip's chords and its
// height.
func (b *flatMesher) strip(ctx context.Context, w *flatWall, j int, chords [][2]int) ([][3]int, error) {
	if len(chords) == 0 {
		return nil, nil
	}
	sin, cos := math.Sincos(b.off + (float64(j)+0.5)*b.step)
	low, tall := mid(w.Ends[0]), mid(w.Ends[1])-mid(w.Ends[0])
	width := 2 * mid(w.Round.Value(w.Ends[0])) * b.q
	onLine := func(v, line int) bool {
		return w.rims[0][line] == v || w.rims[1][line] == v || slices.Contains(w.on[line], v)
	}
	place := func(v int) triangulation.Point2 {
		p := triangulation.Point2{U: b.at[v].Y*cos - b.at[v].X*sin, V: b.at[v].Z}
		// Three corners on one line are never one facet, as in cell.
		h := (p.V - low) / tall
		if in := bend * width * 4 * h * (1 - h); onLine(v, j) {
			p.U += in
		} else if onLine(v, (j+1)%b.n) {
			p.U -= in
		}
		return p
	}
	slope := mid(w.Round.Slope)
	half := math.Cos(b.step / 2)
	out, _ := r3.NewVec(cos, sin, -slope*half).Normalize()
	facets, err := b.region(ctx, chords, place, out, true, 4*bend*width)
	if err != nil {
		return nil, err
	}
	sag := b.sag(w)
	bound := up(math.Hypot(sag, w.near[j]))
	// Over the plane of the two lines the wall is (1 + x²·stretch)/f times its projection, where x is the place between the
	// lines and f the cosine between that plane and the wall at the middle.
	lean, give := 1.0, stretch(b.q)
	if w.Round.Slope != (iv{}) {
		a := slope * slope * b.q * b.q
		if !(a <= 0.125) {
			return nil, declined("a strip of a cone is too wide")
		}
		lean, give = math.Sqrt(1-b.q*b.q*b.q*b.q), give*(1+8*a)
	}
	for _, t := range facets {
		var x, r [3]float64
		for k, v := range t {
			r[k] = mid(w.Round.Value(intervaljet.Point(b.at[v].Z)))
			x[k] = (b.at[v].Y*cos - b.at[v].X*sin) / b.q
			b.out.Bound[v] = max(b.out.Bound[v], bound)
		}
		thin := min(r[0], r[1], r[2])
		for k := range x {
			x[k] /= thin
		}
		sum := x[0] + x[1] + x[2]
		mean := min(1, up((x[0]*x[0]+x[1]*x[1]+x[2]*x[2]+sum*sum)/12))
		p, u, v := b.at[t[0]], b.at[t[1]], b.at[t[2]]
		normal := u.Sub(p).Cross(v.Sub(p))
		flat, across := math.Abs(normal.Dot(out)), normal.Cross(out).Len()
		b.out.Area += max(across*across/(normal.Len()+flat)/2, up(flat/2*((1+give*mean)/lean-1)+flat*0x1p-50))
	}
	return facets, nil
}

// region is regionOf on b's corners, and notes those that its facets use.
func (b *flatMesher) region(ctx context.Context, chords [][2]int, place func(int) triangulation.Point2, out r3.Vec,
	swap bool, level float64) ([][3]int, error) {
	facets, err := regionOf(ctx, b.at, chords, place, out, swap, level)
	for _, f := range facets {
		for _, v := range f {
			b.remade[v] = true
		}
	}
	return facets, err
}

// regionOf triangulates the region on the left of chords between the corners held, which place puts on a plane seen from the side
// out points to.
func regionOf(ctx context.Context, held []r3.Vec, chords [][2]int, place func(int) triangulation.Point2, out r3.Vec,
	swap bool, level float64) ([][3]int, error) {
	next := map[int]int{}
	for _, c := range chords {
		if _, taken := next[c[0]]; taken {
			return nil, declined("two flats meet at one corner")
		}
		next[c[0]] = c[1]
	}
	var points []triangulation.Point2
	var corners []int
	var regions [][][]int
	var holes [][]int
	for _, c := range chords {
		if _, open := next[c[0]]; !open {
			continue
		}
		var loop []int
		for v := c[0]; ; {
			to, ok := next[v]
			if !ok {
				return nil, declined("a face has an open edge")
			}
			delete(next, v)
			loop = append(loop, len(points))
			points, corners = append(points, place(v)), append(corners, v)
			if v = to; v == c[0] {
				break
			}
		}
		if triangulation.SignedLoopArea(points, loop) > 0 {
			regions = append(regions, [][]int{loop})
		} else {
			holes = append(holes, loop)
		}
	}
	for _, hole := range holes {
		at := slices.IndexFunc(regions, func(r [][]int) bool { return inside(points, r[0], points[hole[0]]) })
		if at < 0 {
			return nil, declined("a hole lies in no part of its face")
		}
		regions[at] = append(regions[at], hole)
	}
	var facets [][3]int
	for _, region := range regions {
		tris, err := triangulation.Triangulate(ctx, points, region)
		if err != nil {
			return nil, err
		}
		if swap {
			if err := swapStrip(ctx, points, tris, level, true); err != nil {
				return nil, err
			}
		}
		for _, t := range tris {
			f := [3]int{corners[t[0]], corners[t[1]], corners[t[2]]}
			if !(held[f[1]].Sub(held[f[0]]).Cross(held[f[2]].Sub(held[f[0]])).Dot(out) > 0) {
				return nil, declined("a facet comes out turned over")
			}
			facets = append(facets, f)
		}
	}
	return facets, nil
}

// flats makes the flat faces: those of the shaft that a flat cuts, and those the flats add.
func (b *flatMesher) flats(ctx context.Context, hosts int) error {
	for _, f := range b.faces {
		chords := b.chords[f]
		var place func(int) triangulation.Point2
		var out r3.Vec
		face := 0
		up := func(above bool) { // a face across the axis
			out = r3.NewVec(0, 0, 1)
			place = func(v int) triangulation.Point2 { return triangulation.Point2{U: b.at[v].X, V: b.at[v].Y} }
			if !above {
				out = r3.NewVec(0, 0, -1)
				place = func(v int) triangulation.Point2 { return triangulation.Point2{U: b.at[v].Y, V: b.at[v].X} }
			}
		}
		if f.Kind == flatshaft.OnRing {
			face = b.Rings[f.Index].Face
			rims := b.ringRims(f.Index)
			above := rims[0].end == 1 // the wider wall ends there, so the face looks up
			up(above)
			for k, r := range rims {
				w := b.walls[r.wall]
				if w.cut[r.end] {
					continue // its chords are there
				}
				for j, v := range w.rims[r.end] {
					chord := [2]int{v, w.rims[r.end][(j+1)%b.n]}
					if above == (k == 1) {
						chord[0], chord[1] = chord[1], chord[0]
					}
					chords = append(chords, chord)
				}
			}
			b.gone = append(b.gone, b.facets[face]...)
		} else {
			n := b.News[f.Index]
			face = hosts + f.Index
			if n.End >= 0 {
				up(n.End == 0)
			} else {
				dir, side := b.Dir(n.Flat)
				x, y := mid(side[0]), mid(side[1])
				out = r3.NewVec(mid(dir[0]), mid(dir[1]), 0)
				place = func(v int) triangulation.Point2 {
					return triangulation.Point2{U: b.at[v].X*x + b.at[v].Y*y, V: b.at[v].Z}
				}
			}
		}
		made, err := b.region(ctx, chords, place, out, false, 0)
		if err != nil {
			return err
		}
		for _, t := range made {
			for _, v := range t {
				b.out.Bound[v] = max(b.out.Bound[v], b.near[f])
			}
		}
		b.facets[face] = made
	}
	return nil
}

// finish states the bounds of the whole mesh. The facets made anew and the ones they replace both stand for places that
// their corners are at most move from.
func (b *flatMesher) finish(ctx context.Context, rest float64) (*Mesh, error) {
	moved := slices.Clone(b.gone)
	for _, facets := range b.facets {
		for _, t := range facets {
			if b.remade[t[0]] && b.remade[t[1]] && b.remade[t[2]] {
				moved = append(moved, t)
			}
		}
	}
	out := &b.out
	area, err := proofbound.PerturbedAreaUpperWithBudget(proofbound.NewWorkBudget(ctx), out.Verts, moved, out.move)
	if err != nil {
		return nil, err
	}
	swept := proofbound.SweptVolumeAllow(out.move, area)
	out.Volume, out.Rest = proofbound.AbsSumUpper(out.Volume, swept), proofbound.AbsSumUpper(rest, swept)
	for _, t := range moved {
		p, u, v := b.at[t[0]], b.at[t[1]], b.at[t[2]]
		out.Area += 2*out.move*(u.Sub(p).Len()+v.Sub(u).Len()+p.Sub(v).Len()) + 16*out.move*out.move
	}
	out.Area = up(out.Area)

	// The corners that the flats took are left out.
	place := slices.Repeat([]int{-1}, len(out.Verts))
	for _, facets := range b.facets {
		for _, t := range facets {
			for _, v := range t {
				place[v] = 0
			}
		}
	}
	verts, bound := out.Verts[:0:0], out.Bound[:0:0]
	for v, used := range place {
		if v == b.own {
			out.Rims = len(verts)
		}
		if used < 0 {
			continue
		}
		place[v] = len(verts)
		if b.remade[v] && v < b.own {
			out.remade = append(out.remade, len(verts))
		}
		verts, bound = append(verts, out.Verts[v]), append(bound, up(out.Bound[v]+out.move))
	}
	for i, facets := range b.facets {
		next := make([][3]int, len(facets))
		for k, t := range facets {
			next[k] = [3]int{place[t[0]], place[t[1]], place[t[2]]}
		}
		out.Facets = append(out.Facets, next)
		out.order = append(out.order, i)
	}
	out.Verts, out.Bound, out.whole = verts, bound, true
	if proofbound.IsNonFinite(out.Volume + out.Area) {
		return nil, declined("the mesh has no finite bound")
	}
	return out, nil
}
