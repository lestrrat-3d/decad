// Package cavityrecord cuts a solid that lies strictly inside another and keeps both records: the body is the outer
// solid with a closed cavity. The pairs are a straight-walled prism inside a turned solid, a ring torus or a ball, and a
// ring torus inside a cylinder or a turned solid with straight walls (agent-docs/prism-boolean-design.md Part N).
package cavityrecord

import (
	"context"
	"errors"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Payload is the record of a solid with one closed cavity. Outer and Void are the operands of the Cut and Xform moves
// both: a move builds from them, so the rounding of one move never adds to that of another.
type Payload struct {
	Outer, Void apartrecord.Part
	Xform       r3.Transform
	// Clearance is a proven distance between the outer surface and the cavity under Xform.
	Clearance float64
	now       [2]apartrecord.Part
}

// Parts are the outer solid and the cavity's as they stand under p's placement. A caller only reads them.
func (p Payload) Parts() (apartrecord.Part, apartrecord.Part) { return p.now[0], p.now[1] }

// Transform returns the placement of the whole body.
func (p Payload) Transform() r3.Transform { return p.Xform }

// Placed builds the body under composed. It refuses a placement whose rounding leaves the cavity unproven.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Xform = composed
	return build(ctx, env, p)
}

// Bodies builds the outer solid and the cavity's solid under p's placement, each with its faces' names. Those are the
// ones its builders know, or where shown is set the ones a caller sees.
func (p Payload) Bodies(ctx context.Context, env topo.Env, shown bool) ([]*topo.Body, error) {
	return apartrecord.Payload{Base: []apartrecord.Part{p.Outer, p.Void}, Xform: p.Xform}.Bodies(ctx, env, shown)
}

// wallChords is how many chords of the pair's mesh Boolean the clearance must span. A wall that thin is within the
// reach of the mesh, which can then open the cavity through it and drop a face this record has.
const wallChords = 64

// Cut takes b from a where b is proven inside a, clear of its wall: a prism inside a ring torus or ball, or a ring torus
// inside a cylinder or a turned solid with straight walls. ok is false for any other pair.
// chordOf gives the chord the mesh Boolean of the two asks of a, or of b.
func Cut(ctx context.Context, env topo.Env, a, b *topo.Body,
	chordOf func(ofB bool) (float64, error)) (*topo.Body, bool, error) {
	for _, body := range []*topo.Body{a, b} {
		if body.Kind != topo.BodySolid || !body.Solid || body.Wide != nil || body.LateWide != nil ||
			len(body.UnrunChecks()) != 0 {
			return nil, false, nil
		}
	}
	gap, ok := proven(a.Payload, b.Payload)
	if !ok {
		return nil, false, ctx.Err()
	}
	// The clearance must span the outer solid's chords, and a torus cavity's too.
	_, torus := b.Payload.(revolveplan.Payload)
	for _, ofB := range []bool{false, true} {
		if ofB && !torus {
			break
		}
		chord, err := chordOf(ofB)
		if err != nil || !(gap > wallChords*chord) {
			return nil, false, ctx.Err() // the mesh route answers or states the refusal
		}
	}
	outer, ok1 := apartrecord.PartOf(ctx, a)
	void, ok2 := apartrecord.PartOf(ctx, b)
	if !ok1 || !ok2 {
		return nil, false, ctx.Err()
	}
	body, err := build(ctx, env, Payload{Outer: outer, Void: void, Xform: r3.Identity()})
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// build makes the body of p: the outer solid's shell and, as a void shell, the cavity solid's faces turned inward.
func build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	parts, err := p.Bodies(ctx, env, true)
	if err != nil {
		return nil, err
	}
	outer, void := parts[0], parts[1]
	clearance, ok := proven(outer.Payload, void.Payload)
	p.Clearance = clearance
	if !ok || len(outer.Lumps) != 1 || len(void.Lumps) != 1 || len(void.Lumps[0].Shells) != 1 {
		return nil, fmt.Errorf("%w: the cavity is not proven inside the body under this placement", decaderr.ErrUnsupported)
	}
	p.now = [2]apartrecord.Part{p.Outer, p.Void}
	p.now[0].Record, p.now[1].Record = outer.Payload, void.Payload
	body := env.Alloc.NewBody()
	body.Solid, body.Kind, body.Doc = true, topo.BodySolid, env.Doc
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	body.Volume, body.Centroid, body.Bounds = outer.Volume, outer.Centroid, outer.Bounds
	body.Lumps = outer.Lumps
	shell := env.Alloc.NewFaceShell()
	shell.Void = true
	for _, edge := range topobuild.Edges(void) {
		edge.Convex = !edge.Convex && !edge.Tangent
	}
	for _, face := range topobuild.Faces(void) {
		stitchrecord.ReverseFaceOrientation(face)
		shell.Faces = append(shell.Faces, face)
	}
	body.Lumps[0].Shells = append(body.Lumps[0].Shells, shell)
	for _, face := range topobuild.Faces(body) {
		face.Body = body
	}
	volume, centroid := body.Volume, body.Centroid
	if err := revolvebore.Subtract(body, void); err != nil {
		return nil, err
	}
	if _, torus := void.Payload.(revolveplan.Payload); torus {
		at, err := restCentroid(volume, centroid, void)
		if err != nil {
			return nil, err
		}
		body.Centroid = at
	}
	if p.Xform != r3.Identity() {
		if err := centre(ctx, env, body, p); err != nil {
			return nil, err
		}
	}
	body.Payload = p
	return body, nil
}

// centre restates a placed body's centroid as the unplaced body's, mapped by the placement, and its volume as the
// unplaced body's where that states a tighter bound. An affine map takes a
// centroid to the centroid of the image, and moments summed about the origin of a placed body widen with its distance
// from it.
func centre(ctx context.Context, env topo.Env, body *topo.Body, p Payload) error {
	placement := p.Xform
	p.Xform = r3.Identity()
	unplaced, err := build(ctx, env, p)
	if err != nil {
		return err
	}
	rotation, err := massmoment.PlacementRotation(placement)
	if err != nil {
		return err
	}
	charge, err := massmoment.MapChargeOf(rotation)
	if err != nil {
		return err
	}
	shift, ok1 := massmoment.ExactVec(placement.Apply(r3.Vec{}))
	at, ok2 := massmoment.ExactVec(unplaced.Centroid.Value)
	if !ok1 || !ok2 {
		return fmt.Errorf("%w: result centroid is not finite", decaderr.ErrNotFinite)
	}
	var value [3]float64
	bound := massmoment.PlacedBound(unplaced.Centroid.Bound.Base(), charge)
	for i := range value {
		image := new(big.Rat).Set(shift[i])
		for k := range at {
			image.Add(image, new(big.Rat).Mul(rotation[i][k], at[k]))
		}
		value[i], _ = image.Float64()
		bound = proofbound.AbsSumUpper(bound, proofbound.RatAbsDiff(image, value[i]))
	}
	if proofbound.IsNonFinite(bound) {
		return fmt.Errorf("%w: result centroid has no finite bound", decaderr.ErrUnsupported)
	}
	body.Centroid = measurement.VecMeasurement{Value: r3.Vec{X: value[0], Y: value[1], Z: value[2]},
		Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound)}
	// The placement multiplies every volume by its determinant, so the unplaced volume bounds the placed one too.
	volume := unplaced.Volume.Value.Base()
	held := unplaced.Volume.Bound.Base()
	held = proofbound.AbsSumUpper(held, proofbound.ProductUpper(charge.Volume, proofbound.AbsSumUpper(volume, held)))
	if held < body.Volume.Bound.Base() {
		body.Volume = measurement.Measurement{Value: unplaced.Volume.Value, Bound: units.CubicMillimeters(held),
			Exactness: measurement.ExactnessOf(held)}
	}
	return topobuild.ValidateAnalyticMeasurements(body)
}

// restCentroid is the centroid of a solid of the given volume and centroid less void, which it holds. It is read in
// rationals and bounded by a distance: the float sums of revolvebore.Subtract state a wider bound than the mesh Boolean
// of a cylinder and a torus does. With k = vv/(v-vv), the centroid is c + k(c - cv).
func restCentroid(volume measurement.Measurement, centroid measurement.VecMeasurement,
	void *topo.Body) (measurement.VecMeasurement, error) {
	var none measurement.VecMeasurement
	at, ok1 := massmoment.ExactVec(centroid.Value)
	of, ok2 := massmoment.ExactVec(void.Centroid.Value)
	exact := func(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
	v, vb := exact(volume.Value.Base()), exact(volume.Bound.Base())
	w, wb := exact(void.Volume.Value.Base()), exact(void.Volume.Bound.Base())
	atBound, ofBound := exact(centroid.Bound.Base()), exact(void.Centroid.Bound.Base())
	if !ok1 || !ok2 || v == nil || vb == nil || w == nil || wb == nil || atBound == nil || ofBound == nil {
		return none, fmt.Errorf("%w: result centroid is not finite", decaderr.ErrNotFinite)
	}
	rest := new(big.Rat).Sub(v, w)
	slop := new(big.Rat).Add(vb, wb)
	least := new(big.Rat).Sub(rest, slop)
	low := new(big.Rat).Sub(w, wb)
	if least.Sign() <= 0 || low.Sign() < 0 {
		return none, fmt.Errorf("%w: result volume is not proven positive", decaderr.ErrUnsupported)
	}
	k := new(big.Rat).Quo(w, rest)
	most := new(big.Rat).Quo(new(big.Rat).Add(w, wb), least)
	fewest := new(big.Rat).Quo(low, new(big.Rat).Add(rest, slop))
	off := new(big.Rat).Sub(most, k)
	if other := new(big.Rat).Sub(k, fewest); other.Cmp(off) > 0 {
		off = other
	}
	var value [3]float64
	square := new(big.Rat)
	for i := range value {
		apart := new(big.Rat).Sub(at[i], of[i])
		exactly := new(big.Rat).Add(at[i], new(big.Rat).Mul(k, apart))
		value[i], _ = exactly.Float64()
		// |dc| (1+K) + |dcv| K + |dk| |c - cv|, and the rounding of the value.
		bound := new(big.Rat).Mul(atBound, new(big.Rat).Add(big.NewRat(1, 1), most))
		bound.Add(bound, new(big.Rat).Mul(ofBound, most))
		reach := new(big.Rat).Add(new(big.Rat).Abs(apart), new(big.Rat).Add(atBound, ofBound))
		bound.Add(bound, new(big.Rat).Mul(off, reach))
		bound.Add(bound, new(big.Rat).Abs(new(big.Rat).Sub(exactly, exact(value[i]))))
		square.Add(square, bound.Mul(bound, bound))
	}
	bound := proofbound.RatSqrtUp(square)
	if proofbound.IsNonFinite(bound) {
		return none, fmt.Errorf("%w: result centroid has no finite bound", decaderr.ErrUnsupported)
	}
	return measurement.VecMeasurement{Value: r3.Vec{X: value[0], Y: value[1], Z: value[2]},
		Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound)}, nil
}
