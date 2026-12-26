package polytri

// earRing is the ring a cutting takes its ears from. It keeps each corner's turn
// and the corner that blocks it, so a cut costs two new corners rather than a
// new reading of every corner before the next ear. Both answers are the ones a
// reading from the start would give: a corner's turn and triangle change only
// when a neighbour is cut, and the first corner that blocks a triangle stays the
// first for as long as it is in the ring, since cutting keeps the order.
type earRing struct {
	corners []earCorner
	at      []int // each place's position in corners, -1 once it is cut
	cross   func(o, a, b Point) float64
}

type earCorner struct {
	point   Point
	turn    float64 // positive where the ring turns left, once turned is set
	turned  bool
	index   int // the corner's point
	place   int // the corner's position in the joined ring
	blocked int // the place that blocks its triangle, -1 where none is known
}

// newEarRing takes in the joined ring and reads no turn yet. cross gives the sign of a turn.
func newEarRing(points []Point, joined []int, cross func(o, a, b Point) float64) *earRing {
	r := &earRing{corners: make([]earCorner, len(joined)), at: make([]int, len(joined)), cross: cross}
	for i, index := range joined {
		r.corners[i] = earCorner{point: points[index], index: index, place: i, blocked: -1}
		r.at[i] = i
	}
	return r
}

// around returns the positions before and after i.
func (r *earRing) around(i int) (prev, next int) {
	prev, next = i-1, i+1
	if prev < 0 {
		prev = len(r.corners) - 1
	}
	if next == len(r.corners) {
		next = 0
	}
	return prev, next
}

// turn returns the turn at position i, worked out when it is first asked for.
func (r *earRing) turn(i int) float64 {
	c := &r.corners[i]
	if !c.turned {
		prev, next := r.around(i)
		c.turn, c.turned = r.cross(r.corners[prev].point, c.point, r.corners[next].point), true
	}
	return c.turn
}

// forget drops what is known of the corner at position i, a neighbour of a cut one.
func (r *earRing) forget(i int) {
	r.corners[i].turned, r.corners[i].blocked = false, -1
}

// knownBlocker returns the position of the corner known to block the triangle at
// i, or -1 where the ring has to be searched.
func (r *earRing) knownBlocker(i int) int {
	if place := r.corners[i].blocked; place >= 0 {
		return r.at[place]
	}
	return -1
}

// block records that the corner at position by blocks the triangle at i, and
// returns by. A negative by records nothing.
func (r *earRing) block(i, by int) int {
	if by >= 0 {
		r.corners[i].blocked = r.corners[by].place
	}
	return by
}

// cut takes the corner at position i out of the ring and returns its triangle.
func (r *earRing) cut(i int) [3]int {
	prev, next := r.around(i)
	ear := [3]int{r.corners[prev].index, r.corners[i].index, r.corners[next].index}
	r.at[r.corners[i].place] = -1
	r.corners = append(r.corners[:i], r.corners[i+1:]...)
	for k := i; k < len(r.corners); k++ {
		r.at[r.corners[k].place] = k
	}
	if prev > i {
		prev--
	}
	if next > i {
		next--
	}
	r.forget(prev)
	r.forget(next)
	return ear
}

// floatBlocker returns the first position whose point is in the triangle at i by
// the float turns and is not one of its corners, or -1.
func (r *earRing) floatBlocker(i int) int {
	prev, next := r.around(i)
	ia, ib, ic := r.corners[prev].index, r.corners[i].index, r.corners[next].index
	a, b, c := r.corners[prev].point, r.corners[i].point, r.corners[next].point
	abx, aby, bcx, bcy, cax, cay := b[0]-a[0], b[1]-a[1], c[0]-b[0], c[1]-b[1], a[0]-c[0], a[1]-c[1]
	for j := range r.corners {
		other := &r.corners[j]
		p := other.point
		// These are inTriangle's turns, whose first two settle most points.
		d1 := abx*(p[1]-a[1]) - aby*(p[0]-a[0])
		d2 := bcx*(p[1]-b[1]) - bcy*(p[0]-b[0])
		if d1 > 0 && d2 < 0 || d1 < 0 && d2 > 0 {
			continue
		}
		d3 := cax*(p[1]-c[1]) - cay*(p[0]-c[0])
		if !(d1 >= 0 && d2 >= 0 && d3 >= 0 || d1 <= 0 && d2 <= 0 && d3 <= 0) {
			continue
		}
		if other.index == ia || other.index == ib || other.index == ic || p == a || p == b || p == c {
			continue
		}
		return j
	}
	return -1
}
