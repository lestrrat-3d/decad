package export

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/closedstep"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/step"
	"github.com/lestrrat-3d/step/ap214"
)

// admitClosedSTEP reads a body of one complete sphere or ring. The points the writer adds to it are exact, or rounded so
// little that they and the surface keep within statedUncertainty.
func admitClosedSTEP(ctx context.Context, body *decad.Body) (closedstep.Coverage, bool, error) {
	c, ok, err := closedstep.Read(ctx, body, body.Faces()[0])
	if !ok || err != nil {
		return c, ok, err
	}
	reach, out := c.Radius, r3.NewVec(0, 0, 1)
	exact := exactPole
	if c.Ring {
		reach, out, exact = c.Major+c.Minor, c.Reference, exactRing
	}
	if !c.Placed && exact(body, c) || placedWell(c, reach) && facesOut(body, c.Center.Add(out.Scale(reach)), out) {
		return c, true, ctx.Err()
	}
	return closedstep.Coverage{}, false, ctx.Err()
}

// exactPole reports whether the sphere's top point is an exact float triple where the face states its exact normal.
func exactPole(body *decad.Body, c closedstep.Coverage) bool {
	pole := c.Center.Add(r3.NewVec(0, 0, c.Radius))
	if math.IsInf(pole.Z, 0) || math.IsNaN(pole.Z) {
		return false
	}
	exact := proof.DyAdd(proof.MustDyOf(c.Center.Z), proof.MustDyOf(c.Radius))
	if proof.DyCmp(exact, proof.MustDyOf(pole.Z)) != 0 {
		return false
	}
	normal, err := body.Faces()[0].NormalAt(pole)
	return err == nil && normal.Bound.Base() == 0 && normal.Value == r3.NewVec(0, 0, 1)
}

// placedWell reports whether a placed surface of the given reach, and the vertex and the curves the writer adds to it, keep
// within statedUncertainty.
func placedWell(c closedstep.Coverage, reach float64) bool {
	return c.Gap+0x1p-49*(c.Center.Len()+reach) <= statedUncertainty
}

// facesOut reports whether the only face of body has its outward normal along out at p. A complete surface written as
// facing out needs no more than that side of it.
func facesOut(body *decad.Body, p, out r3.Vec) bool {
	normal, err := body.Faces()[0].NormalAt(p)
	return err == nil && normal.Value.Dot(out) > 0.5
}

func (b *fileBuilder) addClosedSphere(c closedstep.Coverage) []step.Reference {
	a := &analyticSTEPBuilder{fileBuilder: b}
	point := a.addPoint(c.Center.Add(r3.NewVec(0, 0, c.Radius)))
	vertex := b.Add(ap214.VertexPoint("", point))
	loop := b.Add(step.NewEntity("VERTEX_LOOP", step.String(""), vertex))
	bound := b.Add(ap214.FaceOuterBound("", loop, true))
	placement := a.addPlacement(c.Center, r3.NewVec(0, 0, 1), r3.NewVec(1, 0, 0))
	surface := b.Add(ap214.SphericalSurface("", placement, step.Real(c.Radius)))
	return []step.Reference{b.Add(ap214.AdvancedFace("", surface, true, bound))}
}

// exactRing is exactPole for the ring's outermost point along its reference direction, and its tube's centre there.
func exactRing(body *decad.Body, c closedstep.Coverage) bool {
	sum := c.Major + c.Minor
	if math.IsInf(sum, 0) || proof.DyCmp(proof.DyAdd(proof.MustDyOf(c.Major), proof.MustDyOf(c.Minor)), proof.MustDyOf(sum)) != 0 {
		return false
	}
	for _, distance := range []float64{c.Major, sum} {
		p := c.Center.Add(c.Reference.Scale(distance))
		for i, v := range []float64{p.X, p.Y, p.Z} {
			if math.IsInf(v, 0) || math.IsNaN(v) {
				return false
			}
			center := []float64{c.Center.X, c.Center.Y, c.Center.Z}[i]
			ref := []float64{c.Reference.X, c.Reference.Y, c.Reference.Z}[i]
			expected := proof.DyAdd(proof.MustDyOf(center), proof.DyMul(proof.MustDyOf(ref), proof.MustDyOf(distance)))
			if proof.DyCmp(expected, proof.MustDyOf(v)) != 0 {
				return false
			}
		}
	}
	p := c.Center.Add(c.Reference.Scale(sum))
	n, err := body.Faces()[0].NormalAt(p)
	return err == nil && n.Bound.Base() == 0 && n.Value == c.Reference
}

func (b *fileBuilder) addClosedRing(c closedstep.Coverage) []step.Reference {
	a := &analyticSTEPBuilder{fileBuilder: b}
	p := c.Center.Add(c.Reference.Scale(c.Major + c.Minor))
	tube := c.Center.Add(c.Reference.Scale(c.Major))
	point := a.addPoint(p)
	vertex := b.Add(ap214.VertexPoint("", point))
	surface := b.Add(ap214.ToroidalSurface("", a.addPlacement(c.Center, c.Axis, c.Reference), step.Real(c.Major), step.Real(c.Minor)))
	parallel := b.Add(ap214.Circle("", a.addPlacement(c.Center, c.Axis, c.Reference), step.Real(c.Major+c.Minor)))
	meridian := b.Add(ap214.Circle("", a.addPlacement(tube, c.Reference.Cross(c.Axis), c.Reference), step.Real(c.Minor)))
	pe := b.Add(ap214.EdgeCurve("", vertex, vertex, parallel, true))
	me := b.Add(ap214.EdgeCurve("", vertex, vertex, meridian, true))
	uses := []step.Reference{b.Add(ap214.OrientedEdge("", pe, true)), b.Add(ap214.OrientedEdge("", me, true)), b.Add(ap214.OrientedEdge("", pe, false)), b.Add(ap214.OrientedEdge("", me, false))}
	loop := b.Add(ap214.EdgeLoop("", uses...))
	bound := b.Add(ap214.FaceOuterBound("", loop, true))
	return []step.Reference{b.Add(ap214.AdvancedFace("", surface, true, bound))}
}
