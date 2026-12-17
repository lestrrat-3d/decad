package stitchrecord

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/patchchain"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file compares a stitched circular prism's centroid with the solid its
// record denotes (agent-docs/surface-design.md §6.4). The flux integral reads
// the held faces, whose rim centres are rounded world points, and its bound
// does not cover that rounding.

// circularPrism is the record behind a stitched set that is the whole boundary
// of one circular prism: the patch placement, the prism and its circle.
type circularPrism struct {
	patch  r3.Transform
	prism  prismrecord.Payload
	circle momentinput.CircleSeg
}

// readCircularPrism admits srcFaces only where they are every face, once each,
// of one PatchEdges body over one surface-extruded prism whose section is a
// single whole circle. The caller has proven the set closed and Rule S, so Rule
// P holds and both level caps are present. Every other source keeps the flux
// reading alone.
func readCircularPrism(srcFaces []*topo.Face) (circularPrism, bool) {
	// The one set read here is a circle's wall and its two caps. The count is
	// asked first, so that every other curved set pays no walk over its faces.
	if len(srcFaces) != 3 {
		return circularPrism{}, false
	}
	bodies := topobuild.OperandBodies(srcFaces)
	if len(bodies) != 1 || bodies[0] == nil {
		return circularPrism{}, false
	}
	patch, ok := bodies[0].Payload.(patchchain.BodyPayload)
	if !ok {
		return circularPrism{}, false
	}
	missing := map[*topo.Face]struct{}{}
	for _, f := range topobuild.Faces(bodies[0]) {
		missing[f] = struct{}{}
	}
	for _, f := range srcFaces {
		if _, ok := missing[f]; !ok {
			return circularPrism{}, false
		}
		delete(missing, f)
	}
	receivers := topobuild.OperandBodies(patch.Faces)
	if len(missing) != 0 || len(receivers) != 1 || receivers[0] == nil {
		return circularPrism{}, false
	}
	prism, ok := receivers[0].Payload.(prismrecord.Payload)
	if !ok || !prism.SurfaceResult || prism.SectionDelta != 0 ||
		len(prism.Profile.Holes) != 0 || len(prism.Profile.Outer.Segments) != 1 {
		return circularPrism{}, false
	}
	circle, ok := prism.Profile.Outer.Segments[0].(momentinput.CircleSeg)
	if !ok {
		return circularPrism{}, false
	}
	return circularPrism{patch: patch.Xform, prism: prism, circle: circle}, true
}

// centroid returns the centre of the denoted solid under the record's, the
// patch's and the stitch's placements, read over the held numbers, and how far
// the denoted centre can lie from it because a sweep level is only bounded.
func (c circularPrism) centroid(stitch r3.Transform) ([3]*big.Rat, float64, error) {
	var centre [3]*big.Rat
	linear, err := massmoment.PrismRotation(c.prism.Frame, c.prism.Xform)
	if err != nil {
		return centre, 0, err
	}
	z0, z1 := c.prism.DenotedZ0(), c.prism.DenotedZ1()
	spread := new(big.Rat)
	if z0 == nil || z1 == nil {
		z0, z1 = proofarith.FloatRat(c.prism.Z0), proofarith.FloatRat(c.prism.Z1)
		d0, d1 := proofarith.FloatRat(c.prism.Z0Delta), proofarith.FloatRat(c.prism.Z1Delta)
		if z0 == nil || z1 == nil || d0 == nil || d1 == nil {
			return centre, 0, fmt.Errorf(`%w: a stitched prism's sweep level is not finite`, decaderr.ErrNotFinite)
		}
		spread.Add(d0, d1).Mul(spread, big.NewRat(1, 2))
	}
	mid := new(big.Rat).Add(z0, z1)
	mid.Mul(mid, big.NewRat(1, 2))
	local := [3]*big.Rat{proofarith.FloatRat(c.circle.Center.U), proofarith.FloatRat(c.circle.Center.V), mid}
	origin, ok := massmoment.ExactVec(c.prism.Frame.Origin())
	if !ok || local[0] == nil || local[1] == nil {
		return centre, 0, fmt.Errorf(`%w: a stitched prism's record is not finite`, decaderr.ErrNotFinite)
	}
	// normal is the image of the frame's N, along which the level moves.
	normal := [3]*big.Rat{linear[0][2], linear[1][2], linear[2][2]}
	for i := range centre {
		centre[i] = new(big.Rat)
		for k := range local {
			centre[i].Add(centre[i], new(big.Rat).Mul(linear[i][k], local[k]))
		}
	}
	// The record's placement moves the frame's origin; the two later placements
	// move the whole solid.
	for step, placement := range []r3.Transform{c.prism.Xform, c.patch, stitch} {
		basis, err := massmoment.PlacementRotation(placement)
		if err != nil {
			return centre, 0, err
		}
		offset, ok := massmoment.ExactVec(placement.Translation())
		if !ok {
			return centre, 0, fmt.Errorf(`%w: a stitched prism's placement is not finite`, decaderr.ErrNotFinite)
		}
		if step == 0 {
			for i := range centre {
				for k := range origin {
					centre[i].Add(centre[i], new(big.Rat).Mul(basis[i][k], origin[k]))
				}
				centre[i].Add(centre[i], offset[i])
			}
			continue
		}
		var moved, turned [3]*big.Rat
		for i, row := range basis {
			moved[i], turned[i] = new(big.Rat).Set(offset[i]), new(big.Rat)
			for k, factor := range row {
				moved[i].Add(moved[i], new(big.Rat).Mul(factor, centre[k]))
				turned[i].Add(turned[i], new(big.Rat).Mul(factor, normal[k]))
			}
		}
		centre, normal = moved, turned
	}
	if spread.Sign() == 0 {
		return centre, 0, nil
	}
	square := new(big.Rat)
	for _, n := range normal {
		square.Add(square, new(big.Rat).Mul(n, n))
	}
	length := proofarith.FloatRat(proofbound.RatSqrtUp(square))
	if length == nil {
		return centre, 0, fmt.Errorf(`%w: a stitched prism's axis is not finite`, decaderr.ErrNotFinite)
	}
	return centre, proofbound.RatFloatUp(spread.Mul(spread, length)), nil
}

// coverPrismCentroid widens body's centroid bound until it covers the centre of
// the circular prism that srcFaces bound, under the stitch placement xform. No
// value changes and no bound shrinks, and every other source changes nothing.
func coverPrismCentroid(body *topo.Body, srcFaces []*topo.Face, xform r3.Transform) error {
	prism, ok := readCircularPrism(srcFaces)
	if !ok {
		return nil
	}
	centre, radius, err := prism.centroid(xform)
	if err != nil {
		return err
	}
	held, ok := massmoment.ExactVec(body.Centroid.Value)
	if !ok {
		return fmt.Errorf(`%w: a stitched centroid is not finite`, decaderr.ErrNotFinite)
	}
	square := new(big.Rat)
	for i := range held {
		gap := new(big.Rat).Sub(held[i], centre[i])
		square.Add(square, gap.Mul(gap, gap))
	}
	far := proofbound.RatSqrtUp(square)
	if radius > 0 {
		far = proofbound.AbsSumUpper(far, radius)
	}
	bound := max(body.Centroid.Bound.Base(), far)
	body.Centroid.Bound, body.Centroid.Exactness = units.Millimeters(bound), measurement.ExactnessOf(bound)
	return nil
}

// ReadsCircularPrism reports whether the record comparison reads srcFaces, the
// operand faces of a closed set, as one circular prism.
func ReadsCircularPrism(srcFaces []*topo.Face) bool {
	_, ok := readCircularPrism(srcFaces)
	return ok
}
