package brepmodify

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/saddlecanal"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// exteriorCollarFillet reads the sealed source pair and builds a collar along
// the complete concave seam between two circular base walls and a swept
// capsule (modify-design Part E §4.10a).
func exteriorCollarFillet(ctx context.Context, env topo.Env, mesher verifiedmesh.Mesher,
	body *topo.Body, edges []*topo.Edge, record *facetedrecord.PrismUnionFilletRecord, radius, radiusError float64,
) (*topo.Body, bool, error) {
	source, matched, err := readExteriorSources(ctx, body, edges, record)
	if err != nil || !matched {
		return nil, matched, err
	}
	if radiusError != 0 {
		return nil, true, exteriorProofRefusal("the cap contacts need an exact radius reading")
	}
	spec, ok := source.exteriorShellSpec(radius)
	if !ok {
		return nil, true, exteriorProofRefusal("the supports or end planes are undecided")
	}
	shell, proofs, err := source.assembleExterior(ctx, mesher, spec, radiusError)
	if err != nil {
		return nil, true, fmt.Errorf("%w: exterior collar assembly: %w", decaderr.ErrUnsupported, err)
	}
	node, err := source.publishExterior(ctx, env, shell, proofs)
	if err != nil {
		return nil, true, fmt.Errorf("%w: exterior collar shell: %w", decaderr.ErrUnsupported, err)
	}
	return node, true, nil
}

func (s exteriorSources) exteriorShellSpec(radius float64) (saddlecanal.ExteriorShellSpec, bool) {
	var spec saddlecanal.ExteriorShellSpec
	c := &spec.Chart
	c.FilletRadius = radius
	for i, f := range s.baseWalls {
		t, ok := f.Surface.(surfacegeom.Cylinder)
		if !ok || t.Axis != (r3.Vec{Z: 1}) || f.Reversed || f.TagDeparture != 0 {
			return spec, false
		}
		c.WallOrigins[i], c.WallRadii[i] = t.Origin, t.Radius.Base()
		spec.WallStep[i] = math.Sqrt(t.Radius.Base() * radius / 196)
	}
	for i, f := range []*topo.Face{s.armWalls[3], s.armWalls[1]} {
		t, ok := f.Surface.(surfacegeom.Cylinder)
		if !ok || t.Axis != (r3.Vec{Y: -1}) || f.Reversed || f.TagDeparture != 0 {
			return spec, false
		}
		at := t.Origin
		at.Y = 0
		if i == 0 {
			c.SpineStart, c.CapsuleRadius = at, t.Radius.Base()
		} else {
			c.SpineEnd = at
		}
	}
	var ok bool
	spec.Caps.Bottom, ok = exteriorCapLevel(s.base, 0, r3.Vec{Z: -1})
	if !ok {
		return spec, false
	}
	spec.Caps.Top, ok = exteriorCapLevel(s.base, 1, r3.Vec{Z: 1})
	if !ok {
		return spec, false
	}
	spec.Caps.Front, ok = exteriorCapLevel(s.arm, 0, r3.Vec{Y: 1})
	if !ok {
		return spec, false
	}
	spec.Back, ok = exteriorCapLevel(s.arm, 1, r3.Vec{Y: -1})
	if !ok || spec.Back >= spec.Caps.Front {
		return spec, false
	}
	for i, f := range s.base.faces {
		for j := range s.base.caps {
			switch f {
			case s.base.caps[j]:
				spec.BaseCap[j] = i
			case s.baseWalls[j]:
				spec.BaseWall[j] = i
			}
		}
	}
	for i, f := range s.arm.faces {
		for j, wall := range s.armWalls {
			if f == wall {
				spec.ArmWall[j] = len(s.base.faces) + i
			}
		}
		for j, end := range s.arm.caps {
			if f == end {
				spec.ArmCap[j] = len(s.base.faces) + i
			}
		}
	}
	return spec, true
}

func exteriorCapLevel(op exteriorOperand, index int, normal r3.Vec) (float64, bool) {
	f := op.caps[index]
	tag, ok := f.Surface.(surfacegeom.Plane)
	if !ok || tag.Frame.N() != normal || f.TagDeparture != 0 || f.AxialDelta != 0 || f.ExtentDelta != 0 {
		return 0, false
	}
	o, n := op.prism.Frame.Origin(), op.prism.Frame.N()
	a := op.prism.DenotedZ0()
	if index == 1 {
		a = op.prism.DenotedZ1()
	}
	origin := tag.Frame.Origin()
	var local, axis, held float64
	if normal.Z != 0 {
		local, axis, held = o.Z, n.Z, origin.Z
	} else {
		local, axis, held = o.Y, n.Y, origin.Y
	}
	wanted := new(big.Rat).Mul(proofarith.FloatRat(axis), a)
	wanted.Add(wanted, proofarith.FloatRat(local))
	return held, wanted.Cmp(proofarith.FloatRat(held)) == 0
}

type exteriorMeshProof struct {
	base                                      *topo.Mesh
	spec                                      saddlecanal.ExteriorShellSpec
	pipe, section, baseWall, armWall, baseCap float64
	volume, pipeArea                          float64
}

func (s exteriorSources) assembleExterior(ctx context.Context, mesher verifiedmesh.Mesher,
	spec saddlecanal.ExteriorShellSpec, radiusError float64,
) (saddlecanal.ExteriorShell, exteriorMeshProof, error) {
	var empty saddlecanal.ExteriorShell
	var cert exteriorMeshProof
	chart, caps := spec.Chart, spec.Caps
	base, err := mesher.VerifyAll(ctx, s.base.node, chart.FilletRadius/512)
	if err != nil {
		return empty, cert, err
	}
	if !base.SymDiffOK || !base.BoundaryOK {
		return empty, cert, exteriorProofRefusal("the base tessellation has no occupied-volume proof")
	}
	spec.BaseRim, err = s.exteriorRim(ctx, base, caps.Bottom)
	if err != nil {
		return empty, cert, err
	}
	const stations, rows = 100, 32
	samples, err := chart.SampleExteriorCollar(ctx, caps, stations, rows)
	if err != nil {
		return empty, cert, err
	}
	grid := samples.Grid()
	origin := s.arm.prism.Frame.Origin()
	departure, err := chart.PairExteriorCapsule(s.armLoop, sectionrecord.Point2{U: origin.X, V: origin.Z})
	if err != nil {
		return empty, cert, err
	}
	if departure.Position > chart.CapsuleRadius*0x1p-30 || departure.Normal > 0x1p-30 {
		return empty, cert, exteriorProofRefusal("the arm does not have a tangent capsule section")
	}
	sourceMotion, err := chart.BoundExteriorPipeMotion(departure, radiusError)
	if err != nil {
		return empty, cert, err
	}
	patch, patchMotion, err := saddlecanal.ProveExteriorCollarSourceCaps(ctx, chart, grid, caps, sourceMotion)
	if err != nil {
		return empty, cert, err
	}
	feet, err := chart.ProveExteriorFeet(ctx, grid, caps.Top, proofbound.AbsSumUpper(patch.Station, sourceMotion))
	if err != nil {
		return empty, cert, err
	}
	lower, err := chart.BoundExteriorLowerContact(caps.Bottom, sourceMotion)
	if err != nil {
		return empty, cert, err
	}
	clipped, err := samples.ClipTop(ctx, caps.Top)
	if err != nil {
		return empty, cert, err
	}
	patchMotion = proofbound.AbsSumUpper(patchMotion, clipped.ClipDeparture, lower)
	shell, err := spec.AssembleExteriorShell(ctx, samples, clipped, patchMotion)
	if err != nil {
		return empty, cert, err
	}
	section := exteriorCapsuleSectionError(chart.CapsuleRadius, grid,
		departure.Position, patch.Station, clipped.ClipDeparture, shell.ArmMovement)
	lo, hi := shell.WindowLo, shell.WindowHi
	if err := chart.ProveExteriorWindow(lo, hi, section); err != nil {
		return empty, cert, err
	}
	attachmentArea, err := chart.ProveExteriorAttachmentWindow(departure, lo, hi)
	if err != nil {
		return empty, cert, err
	}
	if err := s.proveExteriorRim(base, spec, lo, hi); err != nil {
		return empty, cert, err
	}
	depthExact := new(big.Rat).Sub(proofarith.FloatRat(caps.Front), proofarith.FloatRat(spec.Back))
	depth := proofbound.RatFloatUp(depthExact)
	volume, err := chart.VolumeAllowance(lo, hi, depth, section, base.VolSymDiff)
	if err != nil {
		return empty, cert, err
	}
	// The arm's wall area alone is its true perimeter times the exact depth.
	// The full area upper therefore bounds the perimeter after division. Four
	// rounded joins add at most two position allowances each and at most pi
	// of normal turn each, in addition to the turns of the two arcs.
	perimeter := proofbound.AbsSumUpper(proofbound.DivUpper(exteriorArea(s.arm.node), proofbound.RatFloatDown(depthExact)),
		proofbound.ProductUpper(8, departure.Position))
	turn := proofbound.ProductUpper(8, proofbound.RatFloatUp(proofbound.PiUpper))
	sourceArea, err := chart.BoundExteriorSourceArea(departure, radiusError, perimeter, turn)
	if err != nil {
		return empty, cert, err
	}
	cert = exteriorMeshProof{
		base: base, spec: spec, volume: volume.Total, pipeArea: proofbound.AbsSumUpper(sourceArea, attachmentArea), section: section,
		pipe: proofbound.AbsSumUpper(patchMotion, shell.SeamMovement),
		baseWall: proofbound.AbsSumUpper(shell.WallDeparture,
			proofbound.ProductUpper(shell.WallStretch,
				proofbound.AbsSumUpper(feet[0].Trimmed, shell.SeamMovement, clipped.ClipDeparture, lower))),
		armWall: proofbound.AbsSumUpper(feet[1].Trimmed, section, clipped.ClipDeparture),
		baseCap: proofbound.AbsSumUpper(shell.WallDeparture, patchMotion, shell.SeamMovement, section),
	}
	return shell, cert, nil
}

func exteriorCapsuleSectionError(r float64, grid saddlecanal.ExteriorCollarGrid, extra ...float64) float64 {
	var step float64
	for _, i := range [2]int{1, 3} {
		span := grid.Spans[i]
		for j := 1; j < len(span); j++ {
			d := new(big.Rat).Sub(proofarith.FloatRat(span[j]), proofarith.FloatRat(span[j-1]))
			step = max(step, proofbound.RatFloatUp(d.Mul(d, proofbound.PiUpper)))
		}
	}
	chord := proofbound.ProductUpper(r, proofbound.DivUpper(proofbound.ProductUpper(step, step), 8))
	return proofbound.AbsSumUpper(chord, proofbound.AbsSumUpper(extra...))
}

func exteriorProofRefusal(reason string) error {
	return fmt.Errorf("%w: exterior collar: %s", decaderr.ErrUnsupported, reason)
}
