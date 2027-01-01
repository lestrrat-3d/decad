package pairkernel

import (
	"context"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/clearance/contactpoint"
	"github.com/lestrrat-3d/decad/internal/contactround"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// SharedPoint reports that a and b hold one common point (agent-docs/clearance-design.md §6.1). It proves nothing
// about the interiors. It reads the faces of a body whose carriers are exact, a complete ball from its record, and the
// exact axis points of a turned solid.
func SharedPoint(ctx context.Context, a, b *topo.Body, cache *Cache) (bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	var faces [2][]*clearance.CFace
	scale := 1.0
	for i, body := range [2]*topo.Body{a, b} {
		scale = max(scale, magnitude(body.Bounds.Min), magnitude(body.Bounds.Max))
		if ball, ok := exactBall(body); ok {
			faces[i] = []*clearance.CFace{ball}
			continue
		}
		g, ok, err := cache.get(budget, body)
		if err != nil {
			return false, err
		}
		if ok && g.carrierDelta == 0 && !g.movedWalls {
			faces[i] = g.faces
		}
	}
	tol := 1e-9 * scale
	for _, fa := range faces[0] {
		for _, fb := range faces[1] {
			if err := budget.Step(); err != nil {
				return false, err
			}
			shared, err := contactpoint.Shared(budget, tol, fa, fb)
			if err != nil || shared {
				return shared, err
			}
		}
	}
	for i, body := range [2]*topo.Body{a, b} {
		for _, p := range contactround.AxisPoints(body) {
			for _, f := range faces[1-i] {
				if err := budget.Step(); err != nil {
					return false, err
				}
				if contactpoint.PointOnPlane(tol, f, p) {
					return true, nil
				}
			}
		}
	}
	return false, nil
}

// magnitude is the largest coordinate of p by size.
func magnitude(p r3.Vec) float64 { return max(p.X, -p.X, p.Y, -p.Y, p.Z, -p.Z) }

// exactBall is the sphere carrier of a body whose record is one complete ball with a center and a radius that floats
// hold exactly.
func exactBall(b *topo.Body) (*clearance.CFace, bool) {
	ball, ok := contactround.SphereAtPose(b, r3.Identity())
	if !ok {
		return nil, false
	}
	var at [4]float64
	for i, v := range [4]proofarith.Dyadic{ball.Center[0], ball.Center[1], ball.Center[2], ball.Radius} {
		if at[i], ok = v.Float64(); !ok {
			return nil, false
		}
	}
	return &clearance.CFace{
		Kind: clearance.CkSphere, Anchor: r3.NewVec(at[0], at[1], at[2]), Radius: at[3],
		Sweep: clearance.AngWindow{Full: true}, Merid: clearance.AngWindow{Full: true},
	}, true
}
