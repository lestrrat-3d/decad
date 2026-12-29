package linkage

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/motionbound"
	"github.com/lestrrat-3d/decad/internal/motionengine"
	"github.com/lestrrat-3d/decad/internal/pair/diskrect"
)

// This file prepares a joint box's disk-and-rectangle pairs once per call and
// reads them at each cell's centre (agent-docs/linkage-check-design.md §5.10).

// centrePair is one pair the box reads from its records: the two prisms at
// rest and the turns that carry the disk's centre into the rectangle's frame,
// in the order they apply.
type centrePair struct {
	shapes *motionengine.DiskRect
	turns  []centreTurn
}

// centreTurn is one revolute joint on the mover's path as a planar turn.
// against marks a turn by the joint's negative angle about the plane's own
// normal: the joint's axis points against it, or the turn undoes the joint.
type centreTurn struct {
	joint   int
	pivot   diskrect.Point
	against bool
}

// prepareCentres reads every undeclared pair of a mover and a static body into
// a centrePair where both records and every moving joint on the mover's path
// admit one. A closed loop's box prepares none.
func (b *boxRun[B]) prepareCentres() {
	if len(b.dr.spec.loops) > 0 {
		return
	}
	r := b.run
	b.centres = make(map[[2]int]*centrePair)
	for i := range r.Movers {
		for k, pair := range r.Pairs[i] {
			if pair.Other >= 0 || pair.Declared || !pair.Evaluated() {
				continue
			}
			if p, ok := b.prepareCentre(i, k); ok {
				b.centres[[2]int{i, k}] = p
			}
		}
	}
}

func (b *boxRun[B]) prepareCentre(i, k int) (*centrePair, bool) {
	r, spec := b.run, b.dr.spec
	shapes, ok := motionengine.ReadDiskRect(r.Movers[i].Body, r.Partner(i, k))
	if !ok {
		return nil, false
	}
	p := &centrePair{shapes: shapes}
	for _, j := range b.dr.bounds[r.Movers[i].Group].Path {
		jt := spec.joints[j]
		if heldAtZeroJoint(jt) {
			continue
		}
		sense, ok := jointSense(b.dr.frames[j], shapes.Axis)
		if !jt.revolute || !ok {
			return nil, false
		}
		u, v := motionengine.PlaneAxes(shapes.Axis)
		centre := [3]float64{jt.center.X, jt.center.Y, jt.center.Z}
		p.turns = append(p.turns, centreTurn{
			joint: j,
			pivot: diskrect.Point{intervaljet.Point(centre[u]), intervaljet.Point(centre[v])},
			// The link's pose applies its own joint first and the ground's
			// last. A moving disk takes the pose, and a disk seen from a
			// moving rectangle its inverse.
			against: (sense < 0) == shapes.DiskMoves,
		})
	}
	if shapes.DiskMoves {
		slices.Reverse(p.turns)
	}
	return p, len(p.turns) > 0
}

// jointSense is the sign of the joint's axis along the coordinate axis; ok is
// false unless the two are exactly parallel.
func jointSense(f motionbound.MotionFrame, axis int) (int, bool) {
	u, v := motionengine.PlaneAxes(axis)
	if f.Axis[u].Sign() != 0 || f.Axis[v].Sign() != 0 {
		return 0, false
	}
	return f.Axis[axis].Sign(), true
}

// centreSource answers the engine for one cell's centre. It lives for the one
// evaluation.
type centreSource[B comparable] struct {
	box    *boxRun[B]
	params []motionbound.MotionParam
	sinCos map[int]jointSinCos
}

// jointSinCos encloses a joint's sine and cosine at a centre; exact marks a
// whole number of quarter turns.
type jointSinCos struct {
	sin, cos intervaljet.Interval
	exact    bool
}

func (c *centreSource[B]) Ideals() []motionbound.IdealPose {
	return idealPosesOf(c.box.dr.spec, c.box.dr.frames, c.params)
}

func (c *centreSource[B]) ReadPair(i, k int) (motionengine.CentreReading, bool) {
	p, ok := c.box.centres[[2]int{i, k}]
	if !ok {
		return motionengine.CentreReading{}, false
	}
	turns := make([]diskrect.Turn, len(p.turns))
	exact := true
	for n, t := range p.turns {
		at := c.at(t.joint)
		exact = exact && at.exact
		turns[n] = diskrect.Turn{Pivot: t.pivot, Sin: at.sin, Cos: at.cos}
		if t.against {
			turns[n].Sin = at.sin.Neg()
		}
	}
	// Every joint at whole quarter turns may leave the pair exact, and only
	// the general procedure publishes an exact reading.
	if exact {
		return motionengine.CentreReading{}, false
	}
	return p.shapes.Read(turns, c.box.run.Cfg.Rel)
}

// at encloses joint j's sine and cosine at the centre, once per centre.
func (c *centreSource[B]) at(j int) jointSinCos {
	if got, ok := c.sinCos[j]; ok {
		return got
	}
	sin, cos := motionbound.ParamSinCos(c.params[j])
	got := jointSinCos{
		sin: diskrect.OfRat(sin.Lo, sin.Hi), cos: diskrect.OfRat(cos.Lo, cos.Hi),
		exact: sin.Lo.Cmp(sin.Hi) == 0 && cos.Lo.Cmp(cos.Hi) == 0,
	}
	if c.sinCos == nil {
		c.sinCos = make(map[int]jointSinCos)
	}
	c.sinCos[j] = got
	return got
}
