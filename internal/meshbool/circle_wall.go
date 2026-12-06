package meshbool

import (
	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/r3"
)

// CircleWallPair binds exact same-facing supports from two straight prisms.
type CircleWallPair struct {
	CapOperand int
	Cap, Wall  CapSide
	Center     r3.Vec
	Radii      []float64
}

// CircleWallTrial is scoped to one unshifted mesh Intersect retry.
type CircleWallTrial struct {
	Pairs    []CircleWallPair
	Accepted []CircleWallPair
}

// AttachCircleWallTrial makes the certificates available to the flush memo.
func AttachCircleWallTrial(m *BoolMesh, trial *CircleWallTrial) {
	m.Flush.circleWall = trial
}

func (ff *FlushFaces) decideCircleWall(key [2]int) (flushface.Verdict, error) {
	for _, pair := range ff.circleWall.Pairs {
		c, w := pair.CapOperand, 1-pair.CapOperand
		capOp, wallOp := ff.ops[c], ff.ops[w]
		capFace, wall := capOp.head(key[c]), wallOp.head(key[w])
		if capFace == nil || wall == nil || capFace.source != pair.Cap.Face || wall.source != pair.Wall.Face {
			continue
		}
		for _, check := range []struct {
			op   *flushOperand
			face *flushFace
			side CapSide
		}{{capOp, capFace, pair.Cap}, {wallOp, wall, pair.Wall}} {
			ok, err := check.op.faceOnSide(ff.budget, check.face, check.side)
			if err != nil || !ok {
				return flushface.Verdict{}, err
			}
			ok, err = check.op.readHeldInsideSide(ff.budget, check.side, nil)
			if err != nil || !ok {
				return flushface.Verdict{}, err
			}
			if err := check.op.readOutline(ff.budget, check.face); err != nil {
				return flushface.Verdict{}, err
			}
		}
		verdict, err := flushface.CircleAgainstWall(ff.budget, capFace.outline, wall.outline, pair.Center, pair.Radii)
		if err != nil || !verdict.Clear {
			return verdict, err
		}
		first, second := capFace, wall
		if c != 0 {
			first, second = wall, capFace
		}
		for _, p := range ff.overlapCandidates(first, second) {
			insideCap, err := flushface.Deep(ff.budget, capFace.outline, p, capFace.outline.Reach())
			if err != nil {
				return flushface.Verdict{}, err
			}
			if !insideCap {
				continue
			}
			insideWall, err := flushface.Deep(ff.budget, wall.outline, p, wall.outline.Reach())
			if err != nil {
				return flushface.Verdict{}, err
			}
			if insideWall {
				ff.circleWall.Accepted = append(ff.circleWall.Accepted, pair)
				return verdict, nil
			}
		}
	}
	return flushface.Verdict{}, nil
}
