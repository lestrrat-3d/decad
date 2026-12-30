package equalbars

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/r3"
)

// A tee is a round trunk with round branches of the same radius that start on its axis at right angles, and bores of one
// smaller radius on the same axes (agent-docs/equal-bars-design.md §6).

// Tee is the record of such a body, kept so that the next union or cut meshes it again from the bars.
type Tee struct {
	Trunk     prismrecord.Payload
	TrunkBore *prismrecord.Payload
	Branches  []TeeBranch
	// Faces names each face of the held body by the first origin it carries.
	Faces map[TeeFace]provenance.Ref
	// Buried names the branches' start caps. They lie inside the trunk, so a mesh of the tee has no face for them.
	Buried []provenance.Ref
	// Direct says that the body's mesh was built from the record, and not by a Boolean.
	Direct bool
	// head and tris name the mesh the record describes: a body whose mesh was rebuilt holds other slices.
	head *r3.Vec
	tris int
}

// TeeBranch is one branch and, once it is cut, its bore.
type TeeBranch struct {
	Bar  prismrecord.Payload
	Bore *prismrecord.Payload
}

// TeeFace names one face of a tee. Branch is 0 on the trunk's faces.
type TeeFace struct {
	Kind   TeeKind
	Branch int
}

// TeeKind is the kind of a tee's face.
type TeeKind int

// The faces of a tee: the trunk's wall and its two ends, a branch's wall and far end, and the walls of the bores.
const (
	TrunkWall TeeKind = iota
	TrunkLow
	TrunkHigh
	BranchWall
	BranchEnd
	TrunkBoreWall
	BranchBoreWall
)

// Bind names the mesh the record describes.
func (t *Tee) Bind(verts []r3.Vec, tris int) {
	if len(verts) > 0 {
		t.head, t.tris = &verts[0], tris
	}
}

// Describes reports whether the record still describes this mesh.
func (t *Tee) Describes(verts []r3.Vec, tris int) bool {
	return t != nil && len(verts) > 0 && t.head == &verts[0] && t.tris == tris
}

const (
	// teeStations is the number of chords of a quarter circle. Every step of one tee takes the same, so a chain of cuts
	// does not refine itself.
	teeStations = 96
	// teeClear keeps every end, neighbor and bore clear of what it must not reach, as a share of the radius.
	teeClear = 0x1p-10
	// teeRound is the rounding of a built corner, as a share of the tee's size.
	teeRound = 0x1p-46
)

// teeLayout is an admitted tee in the trunk's coordinates: the point o + z·d + x·e + y·f.
type teeLayout struct {
	o, d, e, f r3.Vec
	r, bore    float64
	level      [2]float64
	trunkBored bool
	branches   []teeArm
	size       float64
}

// teeArm is one branch: it leaves the trunk's axis at z in the direction turn quarter turns from e, and ends length out.
type teeArm struct {
	z, length float64
	turn      int
	bored     bool
	index     int
}

// FarEnd reports which end of the branch bar lies away from the trunk's axis.
func FarEnd(trunk, bar prismrecord.Payload) (Part, bool) {
	t, ok := lineOf(trunk)
	l, ok2 := lineOf(bar)
	if !ok || !ok2 {
		return 0, false
	}
	switch {
	case onAxis(l.from, t.c, t.dir):
		return High, true
	case onAxis(l.to, t.c, t.dir):
		return Low, true
	}
	return 0, false
}

// line is a bar read with its axis: its start and end points and its direction from the start to the end.
type line struct {
	bar
	from, to, dir proof.DyV3
	length        float64
}

// lineOf reads a bar of a tee. Its held frame is orthonormal exactly: with the rounding that barOf allows, the section
// is an ellipse, and equal radii would not say that a branch is as wide as the trunk.
func lineOf(p prismrecord.Payload) (line, bool) {
	b, ok := barOf(p)
	if !ok || !b.orthonormal() {
		return line{}, false
	}
	l := line{bar: b, dir: b.d,
		from: proof.DvAdd(b.c, proof.DvScale(b.d, proof.DyOfFinite(b.level[0]))),
		to:   proof.DvAdd(b.c, proof.DvScale(b.d, proof.DyOfFinite(b.level[1])))}
	l.length = b.level[1] - b.level[0]
	return l, true
}

// orthonormal reports whether the bar's axes are of unit length and at right angles, exactly.
func (b bar) orthonormal() bool {
	axes := []proof.DyV3{b.u, b.v, b.d}
	for i, x := range axes {
		for j, y := range axes[i:] {
			dot := proof.DvDot(x, y)
			if j == 0 {
				dot = proof.DySubScalar(dot, proof.DyInt(1))
			}
			if dot.Sign() != 0 {
				return false
			}
		}
	}
	return true
}

// exactLength is the bar's length, unrounded.
func (l line) exactLength() proof.Dyadic {
	return proof.DySubScalar(proof.DyOfFinite(l.level[1]), proof.DyOfFinite(l.level[0]))
}

// reversed is l read from its other end.
func (l line) reversed() line {
	l.from, l.to = l.to, l.from
	l.dir = proof.DvScale(l.dir, proof.DyInt(-1))
	return l
}

func isZero(v proof.DyV3) bool { return v[0].Sign() == 0 && v[1].Sign() == 0 && v[2].Sign() == 0 }

// onAxis reports whether p lies on the line through q along d, exactly.
func onAxis(p, q, d proof.DyV3) bool { return isZero(proof.DvCross(proof.DvSub(p, q), d)) }

// along is how far p lies from q along the unit direction d, to within its own rounding.
func along(p, q, d proof.DyV3) float64 {
	return proof.DyQuoFloat64(proof.DvDot(proof.DvSub(p, q), d), proof.DvDot(d, d))
}

// layoutOf admits a tee. Every meeting, direction and radius is compared in exact arithmetic on the held numbers.
func layoutOf(t *Tee) (teeLayout, bool) {
	trunk, ok := lineOf(t.Trunk)
	if !ok || len(t.Branches) == 0 {
		return teeLayout{}, false
	}
	R := trunk.r
	// Every clearance below is compared in exact arithmetic: a coordinate far from the trunk's origin rounds by more than
	// the margin.
	radius := proof.DyOfFinite(R)
	gap := proof.DyOfFinite(R * teeClear)
	reach := proof.DyAdd(radius, gap)
	apart := proof.DyAdd(reach, radius)
	low, high := proof.DyOfFinite(trunk.level[0]), proof.DyOfFinite(trunk.level[1])
	above := func(a, b proof.Dyadic) bool { return proof.DyCmp(a, b) > 0 }
	var stations []proof.Dyadic
	out := teeLayout{r: R, level: trunk.level, o: vec(trunk.c), d: vec(trunk.d), size: 64*R + taxi(vec(trunk.c)) +
		math.Abs(trunk.level[0]) + math.Abs(trunk.level[1])}
	var first proof.DyV3
	for i, branch := range t.Branches {
		arm, ok := lineOf(branch.Bar)
		if !ok || arm.r != R || proof.DvDot(arm.dir, trunk.dir).Sign() != 0 {
			return teeLayout{}, false
		}
		if !onAxis(arm.from, trunk.c, trunk.dir) {
			arm = arm.reversed()
		}
		if !onAxis(arm.from, trunk.c, trunk.dir) {
			return teeLayout{}, false
		}
		z := proof.DvDot(proof.DvSub(arm.from, trunk.c), trunk.dir)
		a := teeArm{z: along(arm.from, trunk.c, trunk.dir), length: arm.length, index: i}
		if !above(arm.exactLength(), reach) || !above(z, proof.DyAdd(low, reach)) || !above(high, proof.DyAdd(z, reach)) {
			return teeLayout{}, false
		}
		if i == 0 {
			first = arm.dir
			out.e = vec(first)
			out.f = vec(proof.DvCross(trunk.dir, first))
		}
		switch {
		case isZero(proof.DvCross(arm.dir, first)):
			if proof.DvDot(arm.dir, first).Sign() < 0 {
				a.turn = 2
			}
		case proof.DvDot(arm.dir, first).Sign() == 0:
			a.turn = 1
			if proof.DvDot(arm.dir, proof.DvCross(trunk.dir, first)).Sign() < 0 {
				a.turn = 3
			}
		default:
			return teeLayout{}, false
		}
		if branch.Bore != nil {
			tool, ok := lineOf(*branch.Bore)
			if !ok || !out.takeBore(tool.r) || !isZero(proof.DvCross(tool.dir, arm.dir)) {
				return teeLayout{}, false
			}
			if !isZero(proof.DvSub(tool.from, arm.from)) {
				tool = tool.reversed()
			}
			// The tool starts on the trunk's axis, inside the trunk's bore, and runs out beyond the branch's end.
			if !isZero(proof.DvSub(tool.from, arm.from)) || proof.DvDot(tool.dir, arm.dir).Sign() <= 0 || !above(tool.exactLength(), proof.DyAdd(arm.exactLength(), gap)) ||
				t.TrunkBore == nil {
				return teeLayout{}, false
			}
			a.bored = true
		}
		for _, other := range stations {
			if !above(proof.DyAbs(proof.DySubScalar(other, z)), apart) {
				return teeLayout{}, false
			}
		}
		stations = append(stations, z)
		out.branches = append(out.branches, a)
		out.size += math.Abs(a.z) + a.length
	}
	if t.TrunkBore != nil {
		tool, ok := lineOf(*t.TrunkBore)
		if !ok || !out.takeBore(tool.r) || !isZero(proof.DvCross(tool.dir, trunk.dir)) || !onAxis(tool.from, trunk.c, trunk.dir) {
			return teeLayout{}, false
		}
		from := proof.DvDot(proof.DvSub(tool.from, trunk.c), trunk.dir)
		to := proof.DvDot(proof.DvSub(tool.to, trunk.c), trunk.dir)
		if above(from, to) {
			from, to = to, from
		}
		if !above(proof.DySubScalar(low, gap), from) || !above(to, proof.DyAdd(high, gap)) {
			return teeLayout{}, false
		}
		out.trunkBored = true
	}
	slices.SortFunc(out.branches, func(a, b teeArm) int {
		if a.z < b.z {
			return -1
		}
		return 1
	})
	// The build rounds a corner by at most size·teeRound. Far below the margin, two mouths that are clear of each other
	// stay clear in the mesh.
	return out, !proofbound.IsNonFinite(out.size) && out.size*teeRound*8 < R*teeClear
}

// takeBore records the radius of a bore, which every bore of a tee shares.
func (l *teeLayout) takeBore(r float64) bool {
	if l.bore == 0 {
		l.bore = r
	}
	below := proof.DySubScalar(proof.DyOfFinite(l.r), proof.DyOfFinite(l.r*teeClear))
	return r == l.bore && proof.DyCmp(proof.DyOfFinite(r), below) <= 0
}

// Admits reports whether the record describes a tee of the class.
func (t *Tee) Admits() bool {
	_, ok := layoutOf(t)
	return ok
}

// NewTee meshes a tee. It reports false for a record outside the class, and once ctx is canceled.
func NewTee(ctx context.Context, t *Tee) (Mesh, bool) {
	l, ok := layoutOf(t)
	if !ok {
		return Mesh{}, false
	}
	b := newTeeBuilder(l, teeStations)
	b.charge()
	outer := b.surface(l.r, false, func(a teeArm) bool { return true })
	if !l.trunkBored {
		b.disk(outer.low, false, TeeFace{Kind: TrunkLow})
		b.disk(outer.high, true, TeeFace{Kind: TrunkHigh})
		for _, a := range l.branches {
			b.disk(outer.ends[a.index], false, TeeFace{Kind: BranchEnd, Branch: a.index})
		}
	} else {
		inner := b.surface(l.bore, true, func(a teeArm) bool { return a.bored })
		b.ring(outer.low, inner.low, false, TeeFace{Kind: TrunkLow})
		b.ring(outer.high, inner.high, true, TeeFace{Kind: TrunkHigh})
		for _, a := range l.branches {
			face := TeeFace{Kind: BranchEnd, Branch: a.index}
			if a.bored {
				b.ring(outer.ends[a.index], inner.ends[a.index], false, face)
			} else {
				b.disk(outer.ends[a.index], false, face)
			}
		}
	}
	if ctx.Err() != nil {
		return Mesh{}, false
	}
	m := &b.mesh
	area, allows, err := proofbound.PerturbedAreaUpperAllowsContext(ctx, m.Verts, m.Tris, b.round)
	m.Volume = proofbound.AbsSumUpper(m.Volume, proofbound.SweptVolumeAllow(b.round, area))
	m.Area = proofbound.AbsSumUpper(append(allows, m.Area)...)
	return b.mesh, err == nil
}

type teeBuilder struct {
	teeLayout
	// n is the number of chords of a circle, q of a quarter of it, and cos and sin the stations.
	n, q     int
	cos, sin []float64
	round    float64
	mesh     Mesh
}

func newTeeBuilder(l teeLayout, q int) *teeBuilder {
	b := &teeBuilder{teeLayout: l, n: 4 * q, q: q, round: l.size * teeRound}
	b.cos, b.sin = make([]float64, b.n), make([]float64, b.n)
	// The quarters repeat one table, so that the stations of the four directions are the same numbers.
	for k := range q + 1 {
		s, c := math.Sincos(math.Pi / 2 * float64(k) / float64(q))
		if k == 0 {
			s, c = 0, 1
		}
		if k == q {
			s, c = 1, 0
		}
		b.cos[k], b.sin[k] = c, s
		b.cos[(2*q-k)%b.n], b.sin[(2*q-k)%b.n] = -c, s
		b.cos[(2*q+k)%b.n], b.sin[(2*q+k)%b.n] = -c, -s
		b.cos[(4*q-k)%b.n], b.sin[(4*q-k)%b.n] = c, -s
	}
	return b
}

// sag is how far a chord of the circle of radius r may lie from it, and missing the area between circle and chords.
func (b *teeBuilder) sag(r float64) float64 {
	return r*(1/math.Cos(math.Pi/float64(b.n))-1)*slop + r*0x1p-40
}

// charge states the volume and area bounds before rounding (§6).
func (b *teeBuilder) charge() {
	prism := func(r, length float64, mouths int) {
		half := math.Pi / float64(b.n)
		near := r * math.Cos(half)
		missing := math.Pi*r*r - float64(b.n)*r*r*math.Sin(half)*math.Cos(half) + r*r*0x1p-40
		speed := r*r/near - near + r*0x1p-40
		// A wall's lines end off by at most sag at each of the two crossings of a mouth.
		wall := 2*math.Pi*r*length*speed/r + float64(mouths)*2*math.Pi*r*r/near*2*b.sag(r)
		b.mesh.Volume += missing * length * slop
		b.mesh.Area += (wall + 2*missing) * slop
	}
	bored := 0
	for _, a := range b.branches {
		prism(b.r, a.length, 1)
		if a.bored {
			prism(b.bore, a.length, 1)
			bored++
		}
	}
	length := b.level[1] - b.level[0]
	prism(b.r, length, len(b.branches))
	if b.trunkBored {
		prism(b.bore, length, bored)
	}
}

// teeSurface holds the rims of one radius: the trunk's two ends and each branch's far end.
type teeSurface struct {
	low, high []int
	ends      map[int][]int
}

func (b *teeBuilder) vertex(x, y, z, bound float64) int {
	p := b.o.Add(b.d.Scale(z)).Add(b.e.Scale(x)).Add(b.f.Scale(y))
	b.mesh.Verts, b.mesh.Bound = append(b.mesh.Verts, p), append(b.mesh.Bound, bound)
	return len(b.mesh.Verts) - 1
}

// turned is the point x along the direction turn quarter turns from e, and y to its left.
func turned(turn int, x, y float64) (float64, float64) {
	switch turn {
	case 1:
		return -y, x
	case 2:
		return -x, -y
	case 3:
		return y, -x
	}
	return x, y
}

func (b *teeBuilder) tri(i, j, k int, face TeeFace, flip bool) {
	if i == j || j == k || k == i {
		return
	}
	if flip {
		j, k = k, j
	}
	b.mesh.Tris, b.mesh.Tee = append(b.mesh.Tris, [3]int{i, j, k}), append(b.mesh.Tee, face)
}

func (b *teeBuilder) quad(i, j, k, l int, face TeeFace, flip bool) {
	b.tri(i, j, k, face, flip)
	b.tri(i, k, l, face, flip)
}

// surface builds the walls of radius r: the trunk, cut by the mouths of the branches that take reports, and those
// branches. inner turns them to face the axes.
func (b *teeBuilder) surface(r float64, inner bool, take func(teeArm) bool) teeSurface {
	rim, mouth := b.sag(r)+b.round, b.sag(r)*math.Sqrt2*slop+b.round
	var arms []teeArm
	for _, a := range b.branches {
		if take(a) {
			arms = append(arms, a)
		}
	}
	n, q := b.n, b.q
	trunkFace, branchKind := TeeFace{Kind: TrunkWall}, BranchWall
	if inner {
		trunkFace, branchKind = TeeFace{Kind: TrunkBoreWall}, BranchBoreWall
	}
	out := teeSurface{low: make([]int, n), high: make([]int, n), ends: map[int][]int{}}
	// lo[i][k] and hi[i][k] are where the trunk's line at station k meets the mouth of arm i.
	lo, hi := make([][]int, len(arms)), make([][]int, len(arms))
	for i := range arms {
		lo[i], hi[i] = make([]int, n), make([]int, n)
	}
	for k := range n {
		x, y := r*b.cos[k], r*b.sin[k]
		out.low[k] = b.vertex(x, y, b.level[0], rim)
		out.high[k] = b.vertex(x, y, b.level[1], rim)
		for i, a := range arms {
			// The reach of the mouth along the trunk at this station, from the branch's own station.
			c := b.cos[(k-a.turn*q+n)%n]
			if c > 0 {
				lo[i][k] = b.vertex(x, y, a.z-r*c, mouth)
				hi[i][k] = b.vertex(x, y, a.z+r*c, mouth)
				continue
			}
			bound := rim
			if c == 0 {
				bound = mouth
			}
			lo[i][k] = b.vertex(x, y, a.z, bound)
			hi[i][k] = lo[i][k]
		}
	}
	for k := range n {
		m := (k + 1) % n
		from, to := out.low[k], out.low[m]
		for i := range arms {
			b.quad(from, to, lo[i][m], lo[i][k], trunkFace, inner)
			from, to = hi[i][k], hi[i][m]
		}
		b.quad(from, to, out.high[m], out.high[k], trunkFace, inner)
	}
	for i, a := range arms {
		start, end := make([]int, n), make([]int, n)
		for j := range n {
			c, s := b.cos[j], b.sin[j]
			// The branch's station j is w = r·cos along the trunk and y = r·sin across it; it starts on the trunk's station
			// that sees the same x = |w|.
			if c >= 0 {
				start[j] = hi[i][(a.turn*q+j)%n]
			} else {
				start[j] = lo[i][(a.turn*q+2*q-j+2*n)%n]
			}
			x, y := turned(a.turn, a.length, r*s)
			end[j] = b.vertex(x, y, a.z+r*c, rim)
		}
		face := TeeFace{Kind: branchKind, Branch: a.index}
		for j := range n {
			m := (j + 1) % n
			b.quad(start[j], start[m], end[m], end[j], face, !inner)
		}
		out.ends[a.index] = end
	}
	return out
}

// disk closes a rim. up says that its stations turn about the outward normal.
func (b *teeBuilder) disk(rim []int, up bool, face TeeFace) {
	n := len(rim)
	for k := range n / 2 {
		b.quad(rim[k], rim[k+1], rim[n-k-1], rim[(n-k)%n], face, !up)
	}
}

// ring closes the space between two rims of one center and the same stations.
func (b *teeBuilder) ring(outer, inner []int, up bool, face TeeFace) {
	n := len(outer)
	for k := range n {
		m := (k + 1) % n
		b.quad(outer[k], outer[m], inner[m], inner[k], face, !up)
	}
}
