package spherepipe

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
)

// Plane is an end plane: outward unit normal and origin.
type Plane struct{ Normal, Origin r3.Vec }

// EndColumn is the end of a member on a plane (D4.6).
type EndColumn struct {
	U      []intervaljet.Interval // per row, the enclosure of the root θ*_j as a station parameter
	Points []r3.Vec               // per row, the float end point, on the plane within rounding
	Chord  float64                // the end curve's largest distance from its chords between rows
	// Length[j] bounds from above the end curve's length between rows j and j + 1.
	Length []float64
	// Sliver bounds from above the distance from a pipe point between the end edge's parameter chord and the end
	// curve, F(u, t) with u between the chord's parameter and θ*(t), to the end curve's point X(t) at the same row
	// parameter.
	Sliver float64
	// Last is the last regular station, before every root: the grid's last station, or its first for a column
	// before the grid (Before).
	Last float64
	// Fan is the number of fan columns per row, from Last to the row's root: fan column i (1 ≤ i ≤ Fan) of row j
	// stands at Station(i, j), and fan column Fan is the end point.
	Fan int
	// Before is set for a column before the grid's first station: its roots lie below Last.
	Before bool

	// pieces[j] splits row gap j along t; each piece holds an enclosure Θ
	// of the end curve's station over it. far[j] is the far station of row
	// gap j's covering rectangle, which runs from Last to it: the farthest
	// from Last of U[j], U[j+1] and every piece's Θ in the gap.
	pieces [][]endPiece
	far    []float64
}

// dir is +1 for a column after the grid's last station, −1 for one before its first.
func (c EndColumn) dir() float64 {
	if c.Before {
		return -1
	}
	return 1
}

// Station is the station of fan column i (1 ≤ i ≤ Fan) at row j: the float point i/Fan of the way from Last to
// the midpoint of U[j], and U[j] itself for i = Fan. i = 0 gives Last.
func (c EndColumn) Station(i, j int) intervaljet.Interval {
	switch {
	case i <= 0:
		return intervaljet.Point(c.Last)
	case i >= c.Fan:
		return c.U[j]
	}
	return intervaljet.Point(splitPoint(c.Last, midpoint(c.U[j]), i, c.Fan))
}

// span is the parameter rectangle of row gap j's end cells: from Last to far[j].
func (c EndColumn) span(j int) (float64, float64) {
	if c.Before {
		return c.far[j], c.Last
	}
	return c.Last, c.far[j]
}

// fanWidth bounds from above the width in u of every fan quad of row gap j, the hull of the stations of fan
// columns i and i + 1 at rows j and j + 1, over i. A fan quad's two triangles lie in that hull, which the chord
// bound of Prove reads.
func (c EndColumn) fanWidth(j int) float64 {
	w := 0.0
	for i := range c.Fan {
		h := c.Station(i, j).Hull(c.Station(i, j+1)).Hull(c.Station(i+1, j)).Hull(c.Station(i+1, j+1))
		w = max(w, intervaljet.Up(h.Hi-h.Lo))
	}
	return w
}

type endPiece struct {
	t0, t1 float64
	theta  intervaljet.Interval
	// at0 and at1 are the root enclosures at t0 and t1.
	at0, at1 intervaljet.Interval
}

// minSine is the smallest sine of the angle at which a row may cross its end
// plane (D4.6 transversality).
const minSine = 1e-3

// Trial and refinement limits of the end column's root search.
const (
	rootTrials    = 64
	rootBisection = 200
	maxEndPieces  = 64
	widenTrials   = 64
)

func refuseGrazing() error {
	return fmt.Errorf("%w: the sphere chain's blend meets its end plane at a grazing angle", decaderr.ErrUnsupported)
}

// endPlane evaluates g(u, t) = n_G·F(u, t) − n_G·o_G in intervals.
type endPlane struct {
	m    Member
	n, o ivec
}

// value encloses g over U × T: the natural extension, intersected over a
// row piece with the mean-value form g(U, tm) + ∂t g·(T − tm), which the
// natural extension's dependency through the blend's normalisation leaves
// far wider. At a single row it reads F's values alone (makeBase0), and over
// a row piece its values and first partials (makeBase1), which equal
// makeBase's bit for bit.
func (e endPlane) value(U, T intervaljet.Interval) (intervaljet.Interval, bool) {
	if !(T.Lo < T.Hi) {
		base, ok := e.m.makeBase0(U)
		if !ok {
			return intervaljet.Interval{}, false
		}
		f, ok := e.m.evalBase0(base, T)
		if !ok {
			return intervaljet.Interval{}, false
		}
		return e.gValue(f), true
	}
	base, ok := e.m.makeBase1(U)
	if !ok {
		return intervaljet.Interval{}, false
	}
	f, _, ok := e.m.evalBase1(base, T)
	if !ok {
		return intervaljet.Interval{}, false
	}
	var v, gt intervaljet.Interval
	for i := range 3 {
		v = v.Add(f[i].V.Sub(e.o[i]).Mul(e.n[i]))
		gt = gt.Add(f[i].B.Mul(e.n[i]))
	}
	tm := T.Lo + (T.Hi-T.Lo)/2
	fm, _, ok := e.m.evalBase1(base, intervaljet.Point(tm))
	if !ok {
		return v, true
	}
	var vm intervaljet.Interval
	for i := range 3 {
		vm = vm.Add(fm[i].V.Sub(e.o[i]).Mul(e.n[i]))
	}
	mv := vm.Add(gt.Mul(intervaljet.Interval{Lo: intervaljet.Down(T.Lo - tm), Hi: intervaljet.Up(T.Hi - tm)}))
	return intersect(v, mv), true
}

// gValue is n_G·(F − o_G) from F's values, summed as value sums it.
func (e endPlane) gValue(f [3]intervaljet.Interval) intervaljet.Interval {
	var v intervaljet.Interval
	for i := range 3 {
		v = v.Add(f[i].Sub(e.o[i]).Mul(e.n[i]))
	}
	return v
}

// intersect is the overlap of two enclosures of one quantity.
func intersect(a, b intervaljet.Interval) intervaljet.Interval {
	return intervaljet.Interval{Lo: max(a.Lo, b.Lo), Hi: min(a.Hi, b.Hi)}
}

// box encloses F over Θ × T: the natural extension intersected with the
// mean-value form F(um, tm) + F_u·(Θ − um) + F_t·(T − tm).
// It reads the values and first partials over the rectangle (makeBase1) and
// the value at its midpoint (makeBase0), which equal makeBase's bit for bit.
func (m Member) box(theta, T intervaljet.Interval) (ivec, bool) {
	base, ok := m.makeBase1(theta)
	if !ok {
		return ivec{}, false
	}
	f, _, ok := m.evalBase1(base, T)
	if !ok {
		return ivec{}, false
	}
	um, tm := theta.Lo+(theta.Hi-theta.Lo)/2, T.Lo+(T.Hi-T.Lo)/2
	midBase, ok := m.makeBase0(intervaljet.Point(um))
	if !ok {
		return ivec{}, false
	}
	fm, ok := m.evalBase0(midBase, intervaljet.Point(tm))
	if !ok {
		return ivec{}, false
	}
	du := intervaljet.Interval{Lo: intervaljet.Down(theta.Lo - um), Hi: intervaljet.Up(theta.Hi - um)}
	dt := intervaljet.Interval{Lo: intervaljet.Down(T.Lo - tm), Hi: intervaljet.Up(T.Hi - tm)}
	var out ivec
	for i := range 3 {
		out[i] = intersect(f[i].V, fm[i].Add(f[i].A.Mul(du)).Add(f[i].B.Mul(dt)))
	}
	return out, true
}

// Limits of the side check over [from, Last]: the deepest halving of a cell in
// u or in t, and the most cell enclosures it reads before it refuses.
const (
	maxSideDepth = 24
	maxSideCells = 1 << 16
)

// sidePiece is a row range of the side check, halved depth times.
type sidePiece struct {
	t     intervaljet.Interval
	depth int
}

// sideCell is a station range of the side check with the row ranges still to
// decide over it, halved depth times.
type sideCell struct {
	lo, hi float64
	pieces []sidePiece
	depth  int
}

// holdsSide reports whether g is strictly of the sign near over every cell of
// [lo, hi] × [t_j, t_{j+1}], for every row gap of rows, so over every row and
// the strip between rows. It starts from [lo, hi] × each row gap and halves an
// undecided cell along the parameter whose term in the mean-value enclosure is
// the wider. A cell too wide for its enclosure to form is halved along u. It
// returns false at a cell strictly of the other sign, at a cell still undecided
// or unformed after maxSideDepth halvings, or past maxSideCells enclosures.
func (e endPlane) holdsSide(lo, hi float64, rows []float64, near int) bool {
	start := sideCell{lo: lo, hi: hi, pieces: make([]sidePiece, len(rows)-1)}
	for j := range len(rows) - 1 {
		start.pieces[j] = sidePiece{t: intervaljet.Interval{Lo: rows[j], Hi: rows[j+1]}}
	}
	stack := []sideCell{start}
	read := 0
	for len(stack) > 0 {
		c := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		U := intervaljet.Interval{Lo: c.lo, Hi: c.hi}
		um := c.lo + (c.hi-c.lo)/2
		mb, ok := e.m.makeBase1(intervaljet.Point(um))
		if !ok {
			return false
		}
		cb, ok := e.m.makeBase1(U)
		if !ok {
			if read++; read > maxSideCells || c.depth >= maxSideDepth {
				return false
			}
			stack = append(stack, sideCell{lo: c.lo, hi: um, pieces: c.pieces, depth: c.depth + 1},
				sideCell{lo: um, hi: c.hi, pieces: slices.Clone(c.pieces), depth: c.depth + 1})
			continue
		}
		du := intervaljet.Interval{Lo: intervaljet.Down(c.lo - um), Hi: intervaljet.Up(c.hi - um)}
		queue := c.pieces
		var down []sidePiece
		for len(queue) > 0 {
			p := queue[len(queue)-1]
			queue = queue[:len(queue)-1]
			if read++; read > maxSideCells {
				return false
			}
			v, wu, wt, ok := e.cellValue(cb, mb, du, p.t)
			switch {
			case !ok:
				if c.depth >= maxSideDepth {
					return false
				}
			case (near > 0 && v.Lo > 0) || (near < 0 && v.Hi < 0):
				continue
			case (near > 0 && v.Hi < 0) || (near < 0 && v.Lo > 0):
				return false
			case wt > wu && p.depth < maxSideDepth:
				tm := p.t.Lo + (p.t.Hi-p.t.Lo)/2
				queue = append(queue, sidePiece{t: intervaljet.Interval{Lo: p.t.Lo, Hi: tm}, depth: p.depth + 1},
					sidePiece{t: intervaljet.Interval{Lo: tm, Hi: p.t.Hi}, depth: p.depth + 1})
				continue
			case c.depth >= maxSideDepth:
				return false
			}
			down = append(down, p)
		}
		if len(down) > 0 {
			stack = append(stack, sideCell{lo: c.lo, hi: um, pieces: down, depth: c.depth + 1},
				sideCell{lo: um, hi: c.hi, pieces: slices.Clone(down), depth: c.depth + 1})
		}
	}
	return true
}

// cellValue encloses g over U × T, U the range of the first-order bases cb
// (over U) and mb (at its float midpoint um), du = U − um: the natural
// extension intersected with the mean-value form
// g(um, tm) + ∂u g·(U − um) + ∂t g·(T − tm), the partials enclosed over the
// cell, which is convex. wu and wt are the widths of the form's two partial
// terms, which pick the parameter to halve.
func (e endPlane) cellValue(cb, mb pipeBase1, du, T intervaljet.Interval) (intervaljet.Interval, float64, float64,
	bool) {
	f, _, ok := e.m.evalBase1(cb, T)
	if !ok {
		return intervaljet.Interval{}, 0, 0, false
	}
	tm := T.Lo + (T.Hi-T.Lo)/2
	fm, _, ok := e.m.evalBase1(mb, intervaljet.Point(tm))
	if !ok {
		return intervaljet.Interval{}, 0, 0, false
	}
	dt := intervaljet.Interval{Lo: intervaljet.Down(T.Lo - tm), Hi: intervaljet.Up(T.Hi - tm)}
	var v, vm, gu, gt intervaljet.Interval
	for i := range 3 {
		v = v.Add(f[i].V.Sub(e.o[i]).Mul(e.n[i]))
		vm = vm.Add(fm[i].V.Sub(e.o[i]).Mul(e.n[i]))
		gu = gu.Add(f[i].A.Mul(e.n[i]))
		gt = gt.Add(f[i].B.Mul(e.n[i]))
	}
	tu, tt := gu.Mul(du), gt.Mul(dt)
	return intersect(v, vm.Add(tu).Add(tt)), tu.Width(), tt.Width(), true
}

// sign is +1 or −1 when g's enclosure over U × T is strictly of that sign,
// else 0.
func (e endPlane) sign(U, T intervaljet.Interval) int {
	v, ok := e.value(U, T)
	switch {
	case !ok:
		return 0
	case v.Lo > 0:
		return 1
	case v.Hi < 0:
		return -1
	}
	return 0
}

// root brackets row t's crossing past from in the direction dir: g is of the
// near sign at from, and the first trial bound of the far sign closes the
// bracket, which interval bisection then narrows. It also returns that far
// trial bound.
func (e endPlane) root(from intervaljet.Interval, t float64, near int, dir float64) (intervaljet.Interval, float64,
	bool) {
	T := intervaljet.Point(t)
	start := from.Hi
	if dir < 0 {
		start = from.Lo
	}
	in, out := start, math.NaN()
	step := (dir - start) / rootTrials
	for i := 1; i < rootTrials; i++ {
		u := start + step*float64(i)
		s := e.sign(intervaljet.Point(u), T)
		if s == -near {
			out = u
			break
		}
		if s == near {
			in = u
		}
	}
	if math.IsNaN(out) {
		return intervaljet.Interval{}, 0, false
	}
	return e.bisect(in, out, T, near), out, true
}

// bisect narrows the bracket between in, where g over T is of the near sign,
// and out, where it is of the far sign, by interval bisection until a
// midpoint's sign is undecided or the bracket has no float inside. in and out
// may come in either order.
func (e endPlane) bisect(in, out float64, T intervaljet.Interval, near int) intervaljet.Interval {
	for range rootBisection {
		mid := in + (out-in)/2
		if !(mid > min(in, out) && mid < max(in, out)) {
			break
		}
		s := e.sign(intervaljet.Point(mid), T)
		if s == 0 {
			break
		}
		if s == near {
			in = mid
		} else {
			out = mid
		}
	}
	return intervaljet.Interval{Lo: min(in, out), Hi: max(in, out)}
}

// EndColumn solves the member's rows on g past from, the junction parameter U at the member's other end (D4.6).
// before is set for an end below from, at the member's first station; otherwise the end lies above from, at its
// last. doubling is the grid's station doubling (D3): it halves the regular station spacing, Last's offset from
// the roots and the fan's spacing. It refuses D7 rows 16 and 19.
//
// It brackets each row's root past from, takes D3's station spacing over
// [from, nearest root], 2^doubling times finer, and places Last half a
// spacing before the nearest root. g must be strictly of from's side over
// every cell of [from, Last] × [t_j, t_{j+1}], for every row gap, so on every
// row and between rows (holdsSide). Fan is the number of spacings from Last
// to the farthest root, at least one, and every fan column but the last must
// lie strictly before its row's root. The end curve between rows is split
// into p = 4, 8, … 64 pieces along t until its chord bound is at most tau,
// else the reached bound is published. Over each row gap's covering rectangle from Last to far[j],
// the farthest of the gap's two roots and its pieces, ∂g/∂u must exclude zero
// with |∂g/∂u| ≥ minSine·|F_u|. The pieces then bound the end curve's length per row gap and the pipe's reach past
// the end edge's parameter chord (curveBounds).
func (m Member) EndColumn(g Plane, rows []float64, from intervaljet.Interval, tau float64, doubling int,
	before bool) (EndColumn, error) {
	if len(rows) < 2 || !from.FiniteOrdered() || !(tau > 0) || doubling < 0 || !finiteVec(g.Normal) ||
		!finiteVec(g.Origin) {
		return EndColumn{}, refuseGrazing()
	}
	col := EndColumn{U: make([]intervaljet.Interval, len(rows)), Points: make([]r3.Vec, len(rows)), Before: before}
	dir := col.dir()
	e := endPlane{m: m, n: ipt(g.Normal), o: ipt(g.Origin)}
	near := e.sign(from, intervaljet.Point(rows[0]))
	if near == 0 {
		return EndColumn{}, refuseGrazing()
	}
	// nearest and farthest are the roots' ends nearest and farthest from from, farTrial the farthest trial
	// bound that closed a bracket, all measured along dir.
	nearest, farthest, farTrial := math.Inf(1), math.Inf(-1), math.Inf(-1)
	for j, t := range rows {
		if e.sign(from, intervaljet.Point(t)) != near {
			return EndColumn{}, refuseGrazing()
		}
		u, out, ok := e.root(from, t, near, dir)
		if !ok {
			return EndColumn{}, refuseGrazing()
		}
		col.U[j] = u
		lo, hi := u.Lo, u.Hi
		if before {
			lo, hi = -u.Hi, -u.Lo
		}
		nearest, farthest, farTrial = min(nearest, lo), max(farthest, hi), max(farTrial, dir*out)
	}
	nearest, farthest, farTrial = dir*nearest, dir*farthest, dir*farTrial
	m0 := midpoint(from)
	n := math.Ldexp(m.stationCount(min(m0, nearest), max(m0, nearest), tau), doubling)
	spacing := math.Abs(nearest-m0) / n
	col.Last = nearest - dir*spacing/2
	if !(dir*(col.Last-m0) > 0) || (!before && !(col.Last > from.Hi)) || (before && !(col.Last < from.Lo)) {
		return EndColumn{}, refuseGrazing()
	}
	fan := math.Ceil(math.Abs(farthest-col.Last) / spacing)
	if !(fan <= maxStations) {
		return EndColumn{}, fmt.Errorf("%w: the sphere chain needs more than %d stations in member %d",
			decaderr.ErrUnsupported, maxStations, m.index)
	}
	col.Fan = max(1, int(fan))
	last := intervaljet.Point(col.Last)
	for j, t := range rows {
		if e.sign(last, intervaljet.Point(t)) != near {
			return EndColumn{}, refuseGrazing()
		}
		if col.Fan > 1 {
			// The last fan column before the end point must lie strictly before the row's root.
			f := col.Station(col.Fan-1, j)
			if (!before && !(f.Hi < col.U[j].Lo)) || (before && !(f.Lo > col.U[j].Hi)) {
				return EndColumn{}, refuseGrazing()
			}
		}
		p := m.Point(midpoint(col.U[j]), t)
		col.Points[j] = p.Sub(g.Normal.Scale(g.Normal.Dot(p.Sub(g.Origin))))
	}
	// Every row, and the strip between rows, keeps from's side over the
	// whole of [from, Last].
	lo, hi := from.Lo, col.Last
	if before {
		lo, hi = col.Last, from.Hi
	}
	if !e.holdsSide(lo, hi, rows, near) {
		return EndColumn{}, refuseGrazing()
	}
	if err := col.chord(e, rows, near, farTrial, tau); err != nil {
		return EndColumn{}, err
	}
	if !col.transversal(e, rows, near) || !col.curveBounds(e, rows) {
		return EndColumn{}, refuseGrazing()
	}
	return col, nil
}

// curveBounds sets Length and Sliver from the end curve's pieces. Over a piece [t0, t1] with root enclosure Θ, the
// end curve X(t) = F(θ*(t), t) has X′ = F_t + F_u·θ*′ with θ*′ = −g_t/g_u and θ*(t) in Θ, so |X′| is at most the
// enclosure of |F_t − F_u·(g_t/g_u)| over Θ × [t0, t1], g_u excluding zero there (transversal), and the curve's
// length over the piece at most that times t1 − t0.
//
// The end edge's parameter chord ℓ(t) runs from a point of U[j] at t_j to one of U[j+1] at t_{j+1}, so its slope
// lies in (U[j+1] − U[j])/(t_{j+1} − t_j) and its value at t in U[j] + (U[j+1] − U[j])·(t − t_j)/(t_{j+1} − t_j).
// δ(t) = θ*(t) − ℓ(t) is enclosed at t0 and t1 from the roots there, and its slope over the piece by θ*′'s
// enclosure less ℓ's, so |δ| ≤ min(|δ(t0)|, |δ(t1)|) + (t1 − t0)·|δ′| = D over the piece. A pipe point F(u, t) with
// u between ℓ(t) and θ*(t) lies within |F_u|·D of X(t), F_u enclosed over the hull of Θ and ℓ's values. It returns
// false when an enclosure does not form.
func (col *EndColumn) curveBounds(e endPlane, rows []float64) bool {
	norm := func(v [3]intervaljet.Interval) (float64, bool) {
		s, ok := v[0].Sq().Add(v[1].Sq()).Add(v[2].Sq()).Sqrt()
		return s.Hi, ok && s.FiniteOrdered()
	}
	col.Length = make([]float64, len(rows)-1)
	col.Sliver = 0
	for j, pieces := range col.pieces {
		span := intervaljet.Interval{Lo: intervaljet.Down(rows[j+1] - rows[j]), Hi: intervaljet.Up(rows[j+1] - rows[j])}
		rise := col.U[j+1].Sub(col.U[j])
		chordSlope, ok := rise.Div(span)
		if !ok {
			return false
		}
		chordAt := func(t float64) (intervaljet.Interval, bool) {
			frac, ok := intervaljet.Interval{Lo: intervaljet.Down(t - rows[j]), Hi: intervaljet.Up(t - rows[j])}.Div(span)
			return col.U[j].Add(rise.Mul(frac)), ok
		}
		for _, pc := range pieces {
			T := intervaljet.Interval{Lo: pc.t0, Hi: pc.t1}
			base, ok := e.m.makeBase1(pc.theta)
			if !ok {
				return false
			}
			f, _, ok := e.m.evalBase1(base, T)
			if !ok {
				return false
			}
			var gu, gt intervaljet.Interval
			for i := range 3 {
				gu = gu.Add(f[i].A.Mul(e.n[i]))
				gt = gt.Add(f[i].B.Mul(e.n[i]))
			}
			slope, ok := gt.Div(gu)
			if !ok {
				return false
			}
			var dx [3]intervaljet.Interval
			for i := range 3 {
				dx[i] = f[i].B.Sub(f[i].A.Mul(slope))
			}
			speed, ok := norm(dx)
			if !ok {
				return false
			}
			width := intervaljet.Up(pc.t1 - pc.t0)
			col.Length[j] = intervaljet.Up(col.Length[j] + intervaljet.Up(speed*width))
			l0, ok0 := chordAt(pc.t0)
			l1, ok1 := chordAt(pc.t1)
			if !ok0 || !ok1 {
				return false
			}
			d := intervaljet.Up(min(pc.at0.Sub(l0).Abs(), pc.at1.Sub(l1).Abs()) +
				intervaljet.Up(slope.Neg().Sub(chordSlope).Abs()*width))
			hb, ok := e.m.makeBase1(pc.theta.Hull(l0).Hull(l1))
			if !ok {
				return false
			}
			fh, _, ok := e.m.evalBase1(hb, T)
			if !ok {
				return false
			}
			fu, ok := norm([3]intervaljet.Interval{fh[0].A, fh[1].A, fh[2].A})
			if !ok {
				return false
			}
			col.Sliver = max(col.Sliver, intervaljet.Up(fu*d))
		}
	}
	return !math.IsInf(col.Sliver, 0) && !math.IsNaN(col.Sliver)
}

// EndReach is a station past from, in the direction of the end (below from when before is set), at which the
// member's spine stands more than twice the ball radius past g, on the side away from from's. Every row point lies
// within r of the spine, so where every row lies on from's side at from, as EndColumn requires, every row's first
// crossing of g lies between from and it, and PhiMax over that range covers the end cells; a covering rectangle that
// still reaches past it can only make the caller's φ check refuse (D3, D4.6). It refuses D7 row 16 when no trial
// station reaches it.
func (m Member) EndReach(g Plane, from intervaljet.Interval, before bool) (float64, error) {
	if !from.FiniteOrdered() || !finiteVec(g.Normal) || !finiteVec(g.Origin) {
		return 0, refuseGrazing()
	}
	n, o := ipt(g.Normal), ipt(g.Origin)
	side := func(U intervaljet.Interval) (intervaljet.Interval, bool) {
		b, ok := m.makeBase0(U)
		if !ok {
			return intervaljet.Interval{}, false
		}
		var d intervaljet.Interval
		for i := range 3 {
			d = d.Add(b.centre[i].Sub(o[i]).Mul(n[i]))
		}
		return d, true
	}
	d0, ok := side(from)
	if !ok || !(d0.Lo > 0 || d0.Hi < 0) {
		return 0, refuseGrazing()
	}
	dir, start := 1.0, from.Hi
	if before {
		dir, start = -1, from.Lo
	}
	reach := m.r.Add(m.r).Hi
	step := (dir - start) / rootTrials
	for i := 1; i < rootTrials; i++ {
		u := start + step*float64(i)
		d, ok := side(intervaljet.Point(u))
		if !ok {
			break
		}
		if (d0.Hi < 0 && d.Lo > reach) || (d0.Lo > 0 && d.Hi < -reach) {
			return u, nil
		}
	}
	return 0, refuseGrazing()
}

// widen finds a station on side want of the root curve over T, stepping
// from start by doubling steps in direction dir, no farther than stop.
func (e endPlane) widen(start, stop, dir float64, T intervaljet.Interval, want int, step float64) (float64, bool) {
	if e.sign(intervaljet.Point(start), T) == want {
		return start, true
	}
	for i := range widenTrials {
		u := start + dir*math.Ldexp(step, i)
		if dir*(u-stop) >= 0 {
			u = stop
		}
		if e.sign(intervaljet.Point(u), T) == want {
			return u, true
		}
		if u == stop {
			return 0, false
		}
	}
	return 0, false
}

// rootAt encloses the root at the row parameter t between Last, where g is
// of the near sign, and a far bound found from far.
func (col *EndColumn) rootAt(e endPlane, t, far float64, near int) (intervaljet.Interval, bool) {
	T := intervaljet.Point(t)
	dir := col.dir()
	out, ok := e.widen(far, dir, dir, T, -near, max(0x1p-20, math.Abs(dir-far)/rootTrials))
	if !ok || !(math.Abs(out) < 1) || e.sign(intervaljet.Point(col.Last), T) != near {
		return intervaljet.Interval{}, false
	}
	return e.bisect(col.Last, out, T, near), true
}

// chord encloses the end curve over pieces of each row gap and bounds its
// distance from the chord between the gap's two end points. Each piece's Θ
// starts as the hull of the roots at the piece's two ends and widens until g
// is strictly of the near side at Θ's end toward Last and of the far side at
// its other end over the whole piece. A root depends only on its row
// parameter, and doubling p keeps every split point bit for bit (splitPoint
// scales by powers of two) as neighbouring gaps share their row, so each root
// is solved once. A round ends at the first piece past tau, unless it is the
// last one: a finer round follows either way.
func (col *EndColumn) chord(e endPlane, rows []float64, near int, far, tau float64) error {
	roots := map[float64]intervaljet.Interval{}
	rootAt := func(t float64) (intervaljet.Interval, bool) {
		if r, ok := roots[t]; ok {
			return r, true
		}
		r, ok := col.rootAt(e, t, far, near)
		if ok {
			roots[t] = r
		}
		return r, ok
	}
	dir := col.dir()
	// farthest is the farther end of x from Last, along dir.
	farthest := func(x intervaljet.Interval) float64 {
		if col.Before {
			return x.Lo
		}
		return x.Hi
	}
rounds:
	for p := 4; p <= maxEndPieces; p *= 2 {
		pieces := make([][]endPiece, len(rows)-1)
		worst, fars := 0.0, make([]float64, len(rows)-1)
		for j := range len(rows) - 1 {
			fars[j] = farthest(col.U[j].Hull(col.U[j+1]))
			ends := make([]intervaljet.Interval, p+1)
			for i := range p + 1 {
				r, ok := rootAt(splitPoint(rows[j], rows[j+1], i, p))
				if !ok {
					return refuseGrazing()
				}
				ends[i] = r
			}
			pieces[j] = make([]endPiece, p)
			for i := range p {
				t0, t1 := splitPoint(rows[j], rows[j+1], i, p), splitPoint(rows[j], rows[j+1], i+1, p)
				T := intervaljet.Interval{Lo: t0, Hi: t1}
				hull := ends[i].Hull(ends[i+1])
				toLast, away := hull.Lo, hull.Hi
				if col.Before {
					toLast, away = hull.Hi, hull.Lo
				}
				step := max(intervaljet.Up(hull.Hi-hull.Lo), 0x1p-40)
				a, ok1 := e.widen(toLast, col.Last, -dir, T, near, step)
				b, ok2 := e.widen(away, dir, dir, T, -near, step)
				if !ok1 || !ok2 || !(math.Abs(b) < 1) {
					return refuseGrazing()
				}
				theta := intervaljet.Interval{Lo: min(a, b), Hi: max(a, b)}
				f, ok := e.m.box(theta, T)
				if !ok {
					return refuseGrazing()
				}
				worst = max(worst, boxChordDistance(f, col.Points[j], col.Points[j+1]))
				if worst > tau && 2*p <= maxEndPieces {
					continue rounds
				}
				pieces[j][i] = endPiece{t0: t0, t1: t1, theta: theta, at0: ends[i], at1: ends[i+1]}
				if col.Before {
					fars[j] = min(fars[j], b)
				} else {
					fars[j] = max(fars[j], b)
				}
			}
		}
		col.Chord, col.pieces, col.far = worst, pieces, fars
		if worst <= tau {
			break
		}
	}
	return nil
}

// boxChordDistance bounds from above the largest distance from a corner of
// the box f to the segment a → b. The distance from a box to a segment is
// convex, so its largest value is at a corner; each corner's distance to the
// segment is at most its interval distance to one float point of it.
func boxChordDistance(f ivec, a, b r3.Vec) float64 {
	d := b.Sub(a)
	dd := d.Dot(d)
	worst := 0.0
	for c := range 8 {
		corner := r3.Vec{X: f[0].Lo, Y: f[1].Lo, Z: f[2].Lo}
		if c&1 != 0 {
			corner.X = f[0].Hi
		}
		if c&2 != 0 {
			corner.Y = f[1].Hi
		}
		if c&4 != 0 {
			corner.Z = f[2].Hi
		}
		s := 0.0
		if dd > 0 {
			s = min(1, max(0, corner.Sub(a).Dot(d)/dd))
		}
		// The foot a + s·(b − a) is exactly on the segment for the float s;
		// b − a is taken in intervals, since its float image is rounded.
		foot := ipt(a).add(ipt(b).sub(ipt(a)).scale(intervaljet.Point(s)))
		gap := ipt(corner).sub(foot)
		dist, ok := gap.dot(gap).Sqrt()
		if !ok {
			return math.Inf(1)
		}
		worst = max(worst, dist.Hi)
	}
	return worst
}

// transversal checks D4.6's transversality over each row gap's covering
// rectangle, from Last to far[j], × [t_j, t_{j+1}]: g crosses from the near
// side to the far one as u moves away from Last.
func (col *EndColumn) transversal(e endPlane, rows []float64, near int) bool {
	want := -near
	if col.Before {
		want = near
	}
	for j := range len(rows) - 1 {
		passed := false
		lo, hi := col.span(j)
		for q := 1; q <= maxSplit && !passed; q *= 2 {
			passed = transversalSplit(e, lo, hi, rows[j], rows[j+1], want, q)
		}
		if !passed {
			return false
		}
	}
	return true
}

// transversalSplit splits [lo, hi] × [t0, t1] q × q and requires every piece
// to have ∂g/∂u of sign want, firmly.
func transversalSplit(e endPlane, lo, hi, t0, t1 float64, want, q int) bool {
	for a := range q {
		U := intervaljet.Interval{Lo: splitPoint(lo, hi, a, q), Hi: splitPoint(lo, hi, a+1, q)}
		base, ok := e.m.makeBase1(U)
		if !ok {
			return false
		}
		for b := range q {
			T := intervaljet.Interval{Lo: splitPoint(t0, t1, b, q), Hi: splitPoint(t0, t1, b+1, q)}
			f, _, ok := e.m.evalBase1(base, T)
			if !ok || !crossesFirmly(f, e.n, want) {
				return false
			}
		}
	}
	return true
}

// crossesFirmly reports whether n·F_u has sign want over the enclosure and
// |n·F_u| ≥ minSine·|F_u|.
func crossesFirmly(f intervaljet.JVec1, n ivec, want int) bool {
	var dg, fu2 intervaljet.Interval
	for i := range 3 {
		dg = dg.Add(f[i].A.Mul(n[i]))
		fu2 = fu2.Add(f[i].A.Sq())
	}
	fu, ok := fu2.Sqrt()
	if !ok {
		return false
	}
	floor := intervaljet.Up(minSine * fu.Hi)
	if want > 0 {
		return dg.Lo > 0 && dg.Lo >= floor
	}
	return dg.Hi < 0 && -dg.Hi >= floor
}
