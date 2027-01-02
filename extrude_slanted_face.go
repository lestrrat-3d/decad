package decad

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/slantprism"
	"github.com/lestrrat-3d/decad/internal/slantstop"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// slantedSection is the recorded section that extrudeProfile hands to a slanted stop.
type slantedSection struct {
	profile momentinput.Profile
	frame   r3.Frame
	start   extent.Start
	walks   *momentinput.ProfileWalks
	work    *freeform.FreeformWork
}

// extrudeToSlantedFace extrudes the section up to a flat face tilted from the sweep whose plane and outline its record
// states exactly (agent-docs/orthogonal-design.md B22). declined is the refusal of the square stop. It stays the answer
// where the face is no such stop.
func (d *Document) extrudeToSlantedFace(ctx context.Context, s *sketch.Sketch, tf ToFace, section slantedSection, declined error) (*Body, error) {
	stop, err := d.resolveStopBody(tf.Body, "a to-face extent")
	if err != nil {
		return nil, err
	}
	face, err := selectImpliedOneFace(ctx, stop, tf.Face, "the stop")
	if err != nil {
		return nil, err
	}
	read, ok, err := slantstop.Of(faceNode(face), section.frame)
	if err != nil {
		return nil, err
	}
	if !ok {
		return nil, declined
	}
	offset, delta := new(big.Rat), 0.0
	if tf.Offset != (units.Value{}) {
		held, bound, err := extent.DisplacementIn(tf.Offset, units.Length, units.Millimeter, "the to-face offset")
		if err != nil {
			return nil, err
		}
		if offset = extent.ExactConversion(tf.Offset, units.Millimeter); offset == nil {
			offset, delta = new(big.Rat).SetFloat64(held), bound
		}
	}
	payload, err := read.Sweep(section.profile, section.start, offset, delta)
	if err != nil {
		return nil, err
	}
	payload.Prism.Walks = section.walks
	body, err := bodyResult(slantprism.Build(ctx, envOf(documentNode(d), d.producerID(ctx)), payload, section.work))
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.commitOperationIn(ctx, d.ContainerOfSketch(s), OperationExtrude,
		[]OperationInput{{Body: tf.Body, Role: operationRoleStop, Use: InputReferenced}}, body); err != nil {
		return nil, err
	}
	return body, nil
}
