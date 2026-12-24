package twistsweep

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// stateTwistWalls gives each wall of a straight twist its exact surface (topo.TrueWall), for a profile of straight edges.
// The wall over the edge p–q is the edge turned by angle·z/height at height z, so with n the edge's unit normal in the
// profile it is the surface n(z)·(x, y) = n·p. Its Delta covers the width of angle's enclosure at the profile's largest
// radius, and xform's departure from orthonormal over the whole sweep. The two caps lie in the planes of their tags, though
// each states the walls' displacement as its own.
func stateTwistWalls(body *topo.Body, poly TwistPolygon, height float64, angle proofbound.RatInterval,
	charge massmoment.MapCharge, xform r3.Transform) {
	if poly.HasArc {
		return
	}
	theta, _ := angle.Lo.Float64()
	placed := proofbound.ProductUpper(4*charge.Stretch, proofbound.AbsSumUpper(height, poly.MaxRadiusL1))
	delta := proofbound.AbsSumUpper(placed,
		proofbound.ProductUpper(proofbound.IntervalFloatError(angle, theta), poly.MaxRadiusL1))
	place := func(v r3.Vec) r3.Vec { return xform.ApplyDir(v) }
	walls := make([]*topo.TrueWall, len(poly.Points))
	for j, p := range poly.Points {
		q := poly.Points[(j+1)%len(poly.Points)]
		length := math.Hypot(q.U-p.U, q.V-p.V)
		if !(length > 0) {
			continue
		}
		nu, nv := (q.V-p.V)/length, (p.U-q.U)/length
		walls[j] = &topo.TrueWall{Delta: delta, Twist: &surfacegeom.Twist{
			Origin: xform.Apply(r3.Vec{}), Axis: place(r3.Vec{Z: 1}),
			Radial: place(r3.Vec{X: nu, Y: nv}), Turn: place(r3.Vec{X: -nv, Y: nu}),
			Offset: nu*p.U + nv*p.V, Lead: theta / height,
		}}
	}
	for _, f := range topobuild.Faces(body) {
		if plane, ok := f.Surface.(surfacegeom.Plane); ok {
			f.SetTrueWall(&topo.TrueWall{Surface: plane, Delta: placed})
			continue
		}
		var span, loop, edge int
		if n, _ := fmt.Sscanf(f.Origins[0].Role, "side(%d,%d,%d)", &span, &loop, &edge); n == 3 && loop == 0 && edge < len(walls) {
			f.SetTrueWall(walls[edge])
		}
	}
}
