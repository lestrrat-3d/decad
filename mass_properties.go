package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/crossprism"
	"github.com/lestrrat-3d/decad/internal/massdispatch"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// MassProperties contains the uniform-density mass, world-space center, and
// centroidal inertia of a solid. Each scalar is accompanied by an absolute
// bound on its numerical error.
type MassProperties struct {
	Mass    Measurement
	Center  VecMeasurement
	Inertia InertiaReading
}

// InertiaReading is the symmetric inertia tensor about the mass center in
// world axes. Mixed entries include the physical minus sign.
type InertiaReading struct {
	XX, YY, ZZ Measurement
	XY, XZ, YZ Measurement
}

// massPropertiesFromReadings assembles the public record from integrator data.
func massPropertiesFromReadings(readings massmoment.MassReadings, err error) (MassProperties, error) {
	if err != nil {
		return MassProperties{}, err
	}
	tensor := readings.Tensor
	return MassProperties{
		Mass: readings.Mass, Center: readings.Center,
		Inertia: InertiaReading{
			XX: tensor[0], YY: tensor[1],
			ZZ: tensor[2], XY: tensor[3],
			XZ: tensor[4], YZ: tensor[5],
		},
	}, nil
}

// MassProperties computes the properties of b for a stated positive, uniform
// density. The density must have kind units.Density. The current evaluator
// admits untapered solid prisms under any frame and rigid placement, including
// those whose recorded section or levels carry a proven displacement, full
// source spheres under rigid placements, cardinal full source cylinders made
// by revolving an axis-incident rectangle, full and partial revolves of any
// integrated section about an exact in-plane axis under any frame and rigid
// placement, admitted full-length axial prism cuts of a linear Revolve,
// sweeps whose spans those prism and revolve paths admit, a bent round bar with
// the flanges joined to its ends and a bore along it, cups
// whose outer and cavity prisms they admit, and faceted Boolean solids with a
// certified occupied-volume bound. Every other solid, and a sweep or cup the
// analytic arms refuse, is integrated over its VerifyAll mesh when that mesh
// carries an occupied-volume proof, refining the mesh until the tensor
// interval proves positive: lofts, tapered extrudes, exact stitched solids
// and curved payloads the analytic arms refuse.
// A faceted result of a strictly contained Cut may use immutable source V/P/Q
// moments when they agree with the audited mesh readings and improve the full
// mass-property tuple. Otherwise the verified-mesh reading is returned.
// A round shaft or pipe with round bores cut through or into it is integrated from its exact faces, without Verify.
// A body of exact faces that keeps the recipe of the ordinary mesh Boolean and whose chamfered rims only a mesh reads
// is meshed at the finest step first, and takes its mass and centre from its own volume and centroid where those are
// closer.
// It returns ErrUnsupported for other solids rather than estimating their inertia.
// It runs no check left to [Document.Verify]. An answer integrated over the
// body's mesh needs those checks passed, so it is ErrUnsupported until Verify
// has run them; an answer from the body's own record does not wait. Once Verify
// has found a check failing, every answer is that check's own error unchanged.
// The receiver and context must not be nil.
func (b *Body) MassProperties(ctx context.Context, density units.Value) (MassProperties, error) {
	if b == nil {
		return MassProperties{}, fmt.Errorf("%w: nil body", ErrDegenerate)
	}
	if _, crossed := ownNode(b).ReadPayload().(crossprism.Payload); !crossed { // that record answers itself
		var err error
		if b, err = b.recipeMesh(ctx); err != nil {
			return MassProperties{}, err
		}
	}
	if b.cut != nil && b.boxCarved() {
		b = b.proven(ctx) // the cut reads the moments far closer than the record's own mesh
	}
	if b.cut != nil && b.cut.exact {
		// A shaft or a pipe with round bores answers from its own faces, which wait for no check.
		if err := topo.SettleHeldChecks(ctx, ownNode(b)); err != nil {
			return MassProperties{}, err
		}
		if readings, ok, err := massdispatch.BoredProperties(ctx, ownNode(b), density); ok || err != nil {
			return massPropertiesFromReadings(readings, err)
		}
		if b.builtCut() == nil {
			// The mesh that answers waits for Verify, so the refusal before it needs no mesh.
			if err := massmoment.CheckDensity(density); err != nil {
				return MassProperties{}, err
			}
			if err := topo.RequireHeldChecksPassed(ctx, ownNode(b)); err != nil {
				return MassProperties{}, err
			}
		}
		o, err := b.operandIn(ctx)
		if err != nil {
			return MassProperties{}, err
		}
		return o.massProperties(ctx, density)
	}
	m, err := b.massProperties(ctx, density)
	if err == nil {
		return m, nil
	}
	if o := b.passedCut(ctx); o != nil { // the thread's own mesh refuses
		if again, err := o.massProperties(ctx, density); err == nil || b.proven(ctx) == o {
			return again, err
		}
	}
	return m, err
}

func (b *Body) massProperties(ctx context.Context, density units.Value) (MassProperties, error) {
	if err := topo.SettleHeldChecks(ctx, ownNode(b)); err != nil {
		return MassProperties{}, err
	}
	if b.spare != nil {
		ctx = massdispatch.ForMeshResult(ctx)
	}
	return massPropertiesFromReadings(massdispatch.Properties(ctx, verifyAllMesher{}, ownNode(b), density))
}
