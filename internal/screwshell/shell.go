package screwshell

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/ctxpoll"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

// The walls of a shell, as Shell.Wall numbers them.
const (
	LowFlank = iota
	Root
	HighFlank
	Land
	GrooveEnd // the flat end of a stopped groove
	walls
)

// Shell is the threaded wall between the two end planes, with its bounds. Its two rims are open.
type Shell struct {
	// Verts are the corners, and Beta bounds each one's distance from the true surface along the facets that meet there.
	Verts []r3.Vec
	Beta  []float64
	// Tris are the facets, wound outward, and Wall the wall each lies on.
	Tris [][3]int
	Wall []int
	// Rim lists each end's rim, by station at height zero, and by station or finer place at height L.
	Rim [2][]int
	// First is each station's place on a finer far rim, followed by that rim's length. It is nil without finer rings.
	First []int
	// Vol bounds the volume between the facets and the true surface. It leaves out the corners' rounding along the whole
	// surface, which the caller charges with Round.
	Vol float64
	// WallArea bounds how far each wall's held area is from the true one, and CapArea the same for each end face's rim.
	WallArea [walls]float64
	CapArea  [2]float64
	// Round is the most that rounding and the placement move a corner.
	Round float64

	ps     []corner
	charge *charger
	spend  func(int) error
}

// corner is a corner's reference on the true surface. The angle is in turns and exact. The radius and the height carry
// the rounding charger.exact allows for.
type corner struct{ rho, turn, z float64 }

// line is one groove edge inside a wedge.
type line struct {
	v, m int     // the corner of Input.Q and the turn it is on
	h    float64 // its height at the wedge's middle
}

// Build makes the shell over the stations at, which Choose returned. Past a stopped groove the plain cylinder passes to
// rings held within plain of it, where there is room for them and the whole shell stays within maxFacets. Beside an
// error of its context or of Work it returns only decaderr.ErrDegenerate, for a stopped groove whose end is not one of the
// stations.
func (in Input) Build(ctx context.Context, at []float64, plain float64) (*Shell, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if !in.Stopped {
		return in.shell(ctx, at)
	}
	if !slices.Contains(at, frac(in.Turns)) {
		return nil, fmt.Errorf(`%w: no station lies where the groove ends`, decaderr.ErrDegenerate)
	}
	if err := in.charge(3 * len(at)); err != nil { // this loop, and those of parts and extend
		return nil, err
	}
	step := 0.0
	for k := range at {
		step = max(step, stepAt(at, k))
	}
	top := in.Q[3][1] + in.P*in.Turns
	d := min((in.L-top)/5, 2*math.Pi*in.R*step)
	// The coarse and the fine rings must both keep their corners apart, and the fine ones must pay.
	turn := 2 * math.Pi * step
	flat, near := in.R*turn*turn/8, 2.2*in.departure(step, 0)
	fine := math.Sqrt(8 * plain * in.R)
	if !(d > near) || !(0.45*fine > near) || !(flat > plain) || 16*math.Pi*in.R/fine > maxFacets {
		return in.shell(ctx, at)
	}
	low := in
	low.L, low.full = top+d, in.L
	parts, places := in.parts(at, plain)
	if low.most(len(at))+extended(len(at), places) > maxFacets {
		return in.shell(ctx, at)
	}
	if in.Work != nil {
		if err := in.Work.Reserve(uint64(2 * extended(len(at), places))); err != nil {
			return nil, err
		}
	}
	sh, err := low.shell(ctx, at)
	if err != nil {
		return nil, err
	}
	if err := in.extend(sh, at, parts, [3]float64{top + 2*d, top + 3*d, in.L}); err != nil {
		return nil, err
	}
	return sh, nil
}

// most is the most facets a shell over n stations has without finer rings. A wedge meets at most four edges a turn, over
// one turn more than the length holds, and has two facets for each and for the last cell. The groove's flat end adds two
// facets beside it and two of its own.
func (in Input) most(n int) float64 { return 8 * float64(n) * (in.L/in.P + 3) }

// extended is how many facets extend adds: a fan from each station and each finer place onto the first ring, and two
// facets a place up to each of the other two.
func extended(stations, places int) float64 { return float64(stations) + 5*float64(places) }

// parts is how many finer places each step is split in for a chord to stay within plain of the cylinder, and their sum.
func (in Input) parts(at []float64, plain float64) ([]int, int) {
	parts, sum := make([]int, len(at)), 0
	for k := range at {
		parts[k] = int(math.Ceil(2 * math.Pi * stepAt(at, k) / math.Sqrt(8*plain/in.R)))
		sum += parts[k]
	}
	return parts, sum
}

// extend carries the shell's level top rim up the cylinder, onto finer rings at the heights z, with parts places a step.
func (in Input) extend(sh *Shell, at []float64, parts []int, z [3]float64) error {
	stations := len(at)
	var fine []float64
	var first []int
	for k := range at {
		first = append(first, len(fine))
		step := stepAt(at, k)
		n := parts[k]
		for i := range n {
			if err := sh.spend(1); err != nil {
				return err
			}
			fine = append(fine, at[k]+step*float64(i)/float64(n))
		}
	}
	n := len(fine)
	first = append(first, n)
	ring := func(h float64) ([]int, error) {
		ids := make([]int, n)
		for i, a := range fine {
			if err := sh.spend(1); err != nil {
				return nil, err
			}
			ids[i] = sh.add(in, in.R, a, h)
		}
		return ids, nil
	}
	low := sh.Rim[1]
	up, err := ring(z[0])
	if err != nil {
		return err
	}
	for k := range stations {
		a, b := low[k], low[(k+1)%stations]
		mid := first[k] + (first[k+1]-first[k])/2
		for i := first[k]; i < mid; i++ {
			if err := sh.spend(1); err != nil {
				return err
			}
			sh.tri(a, up[(i+1)%n], up[i], Land)
		}
		sh.tri(a, b, up[mid%n], Land)
		for i := mid; i < first[k+1]; i++ {
			if err := sh.spend(1); err != nil {
				return err
			}
			sh.tri(b, up[(i+1)%n], up[i], Land)
		}
	}
	for _, h := range z[1:] {
		next, err := ring(h)
		if err != nil {
			return err
		}
		for i := range n {
			if err := sh.spend(2); err != nil {
				return err
			}
			j := (i + 1) % n
			sh.tri(up[i], up[j], next[i], Land)
			sh.tri(up[j], next[j], next[i], Land)
		}
		up = next
	}
	sh.Rim[1], sh.CapArea[1], sh.First = up, 0, first
	for i := range n {
		if err := sh.spend(1); err != nil {
			return err
		}
		sh.CapArea[1] = sumUp(sh.CapArea[1], sh.charge.round(fine[i], fine[(i+1)%n]))
	}
	return nil
}

// add places a corner and returns its index.
func (sh *Shell) add(in Input, rho, turn, z float64) int {
	sin, cos := math.Sincos(2 * math.Pi * turn)
	sh.Verts = append(sh.Verts, in.At(rho*cos, rho*sin, z))
	sh.Beta = append(sh.Beta, sh.Round)
	sh.ps = append(sh.ps, corner{rho, turn, z})
	return len(sh.ps) - 1
}

// builder is the state of one shell call.
type builder struct {
	in    Input
	at    []float64
	sh    *Shell
	same  float64
	ids   []int // each groove edge's corner at each station, plus one: zero is not placed yet
	turns int   // the turns ids has room for
	stop  int   // the station a stopped groove ends on, or -1, and the turn it does so
	stopM int
}

// helix is the corner of groove edge v on turn m at station k. An edge that meets an end plane there is that end's rim
// corner.
func (b *builder) helix(k, v, m int) int {
	in, n := b.in, len(b.at)
	if k == n {
		k, m = 0, m+1
	}
	h := in.Q[v][1] + in.P*(b.at[k]+float64(m))
	if math.Abs(h) < 2*b.same*in.P {
		return b.sh.Rim[0][k]
	}
	if math.Abs(h-in.L) < 2*b.same*in.P {
		return b.sh.Rim[1][k]
	}
	id := &b.ids[((m+1)*4+v)*n+k]
	if *id == 0 {
		*id = b.sh.add(in, in.Q[v][0], b.at[k], h) + 1
	}
	return *id - 1
}

func (in Input) shell(ctx context.Context, at []float64) (*Shell, error) {
	n, turns := len(at), int(in.L/in.P)+3
	if in.Work != nil { // the facets, half as many corners with their references, and the corners of the edges
		if err := in.Work.Reserve(uint64(2*in.most(n)) + uint64((turns+6)*4*n)); err != nil {
			return nil, err
		}
		if err := in.charge((turns+6)*4*n + 16*n); err != nil {
			return nil, err
		}
	}
	sh := &Shell{Round: in.round(), charge: newCharger(in), spend: ctxpoll.New(ctx, 1<<12).Add}
	if in.Work != nil {
		sh.spend = in.charge
	}
	b := &builder{in: in, at: at, sh: sh, same: in.same(), ids: make([]int, (turns+6)*4*n), turns: turns, stop: -1}
	for e, h := range [2]float64{0, in.L} {
		for k := range n {
			rho := in.radius(at[k], h)
			for _, c := range in.Q {
				if t := (h-c[1])/in.P - at[k]; math.Abs(t-math.Round(t)) < 2*b.same {
					rho = c[0]
				}
			}
			if in.Stopped && e == 1 {
				rho = in.R
			}
			sh.Rim[e] = append(sh.Rim[e], sh.add(in, rho, at[k], h))
		}
	}
	if in.Stopped {
		b.stop = slices.Index(at, frac(in.Turns))
		b.stopM = int(math.Floor(in.Turns))
	}
	for k := range n {
		if err := b.wedge(k); err != nil {
			return nil, err
		}
	}
	if b.stop >= 0 {
		b.grooveEnd()
	}
	return sh, nil
}

// wedge makes the facets between station k and the next.
func (b *builder) wedge(k int) error {
	in, sh, n := b.in, b.sh, len(b.at)
	j := (k + 1) % n
	mid := b.at[k] + stepAt(b.at, k)/2
	var ls []line
	for m := -1; m <= b.turns+3; m++ {
		t := mid + float64(m)
		if t < 0 || in.Stopped && t > in.Turns {
			continue
		}
		for v := range 4 {
			if h := in.Q[v][1] + in.P*t; h > 0 && h < in.L {
				ls = append(ls, line{v, m, h})
			}
		}
	}
	if err := sh.spend(4*b.turns + 2*len(ls)); err != nil {
		return err
	}
	slices.SortFunc(ls, func(a, b line) int { return cmp.Compare(a.h, b.h) }) // at most four lines for each turn
	wall := Land
	switch {
	case len(ls) > 0:
		wall = (ls[0].v + 3) % 4
	case !in.Stopped:
		x := frac((in.L/2-in.Q[0][1])/in.P-mid)*in.P + in.Q[0][1]
		for wall = LowFlank; wall < Land && x > in.Q[wall+1][1]; wall++ {
		}
	}
	a0, a1 := sh.Rim[0][k], sh.Rim[0][j]
	for _, l := range ls {
		b0, b1 := b.helix(k, l.v, l.m), b.helix(k+1, l.v, l.m)
		b.quad(k, wall, a0, a1, b0, b1)
		a0, a1, wall = b0, b1, l.v
	}
	b.quad(k, wall, a0, a1, sh.Rim[1][k], sh.Rim[1][j])
	for e := range 2 {
		sh.CapArea[e] = sumUp(sh.CapArea[e], sh.charge.rim(sh.ps[sh.Rim[e][k]], sh.ps[sh.Rim[e][j]]))
	}
	return nil
}

// quad splits the cell with the lower corners a0 and a1 and the upper ones b0 and b1 into two facets of a wall.
func (b *builder) quad(k, wall, a0, a1, b0, b1 int) {
	sh := b.sh
	if wall == Land && k == b.stop {
		// The stopped groove's mouth corners lie on this cell's side.
		lo, hi := b.helix(k, 0, b.stopM), b.helix(k, 3, b.stopM)
		if sh.ps[a0].z < sh.ps[lo].z && sh.ps[b0].z > sh.ps[hi].z {
			sh.tri(a0, a1, lo, wall)
			sh.tri(lo, a1, hi, wall)
			sh.tri(hi, a1, b0, wall)
			sh.tri(a1, b1, b0, wall)
			return
		}
	}
	// A cell between two whole groove edges is the same on every turn.
	if rims := 2 * len(b.at); a0 >= rims && a1 >= rims && b0 >= rims && b1 >= rims {
		sh.repeated(a0, a1, b0, wall, [3]int{k, wall, 0})
		sh.repeated(a1, b1, b0, wall, [3]int{k, wall, 1})
		return
	}
	sh.tri(a0, a1, b0, wall)
	sh.tri(a1, b1, b0, wall)
}

// grooveEnd closes a stopped groove with its flat end. The end's corners are true, so only their rounding counts.
func (b *builder) grooveEnd() {
	sh, in := b.sh, b.in
	var q [4]int
	for v := range q {
		q[v] = b.helix(b.stop, v, b.stopM)
	}
	for _, t := range [2][3]int{{q[0], q[1], q[2]}, {q[0], q[2], q[3]}} {
		sh.WallArea[GrooveEnd] = sumUp(sh.WallArea[GrooveEnd], sh.charge.flat(sh.ps[t[0]], sh.ps[t[1]], sh.ps[t[2]]))
		if in.Left != in.External {
			t[1], t[2] = t[2], t[1]
		}
		sh.Tris, sh.Wall = append(sh.Tris, t), append(sh.Wall, GrooveEnd)
	}
}

// tri adds a facet of a wall and charges it.
func (sh *Shell) tri(a, b, c, wall int) {
	if a != b && b != c && c != a {
		sh.put(a, b, c, wall, sh.charge.facet(sh.ps[a], sh.ps[b], sh.ps[c], wall))
	}
}

// repeated is tri for a facet that recurs on every turn under the same key. Its exact figure is the same each time, and
// the charge covers the rounding of every turn's corners, so it is worked out once.
func (sh *Shell) repeated(a, b, c, wall int, key [3]int) {
	x, ok := sh.charge.seen[key]
	if !ok {
		x = sh.charge.facet(sh.ps[a], sh.ps[b], sh.ps[c], wall)
		sh.charge.seen[key] = x
	}
	sh.put(a, b, c, wall, x)
}

func (sh *Shell) put(a, b, c, wall int, x charge) {
	for _, k := range [3]int{a, b, c} {
		sh.Beta[k] = max(sh.Beta[k], x.dep)
	}
	sh.Vol = sumUp(sh.Vol, x.vol)
	sh.WallArea[wall] = sumUp(sh.WallArea[wall], x.area)
	if sh.charge.in.Left == sh.charge.in.External {
		b, c = c, b
	}
	sh.Tris, sh.Wall = append(sh.Tris, [3]int{a, b, c}), append(sh.Wall, wall)
}
