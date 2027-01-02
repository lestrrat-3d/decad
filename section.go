package decad

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/cavityrecord"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/sectioncert"
	"github.com/lestrrat-3d/decad/internal/sectionclip"
	"github.com/lestrrat-3d/decad/internal/sectionhistory"
	"github.com/lestrrat-3d/decad/internal/stackedshell"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

// Section returns the material profile where this solid meets plane. The
// returned Sketch uses plane and its profiles can enter another feature. The
// query is read-only, including when the body has been retired.
//
// One class is an exact straight prism cut strictly between its caps by a
// plane whose frame preserves the prism's recorded section coordinates.
// Other classes are a whole-circle prism cut by a cardinal plane with an exact
// chord, an authenticated sphere cut by a cardinal plane with an exact circle
// or bounded polygon or by a central oblique plane, an authenticated right cone
// cut by a cardinal plane with an exact circle or bounded polygon,
// a full Revolve with an exact cardinal axis cut by a cardinal plane holding
// that axis (the meridian and its mirror) or normal to it (one disk or annulus
// per material interval), each returned as one profile per region,
// a direct matching-profile, a Loft with one authenticated line-and-arc or D-shaped through-bore,
// full line-boundary or varying circular-boundary Loft
// cut by an exact world-XY interior plane,
// an original rectangular or homothetic LoftSections cut by an exact world-XY interior plane,
// a rectangular prism cut by an interior cardinal vertical plane, and
// a bounded oblique cut of an exact rectangular or whole-circle prism,
// including a certified crossing of one circle-prism cap. The
// exact slab profiles of a stack-backed BRep or of any stacked prism (a blind
// pocket, a boss, a cavity) can be cut strictly inside one
// slab by a plane preserving their recorded coordinates, one profile per region.
// A partial Revolve, or a Sweep along one arc, whose meridian holds only lines
// and circles is cut by a plane holding its axis that reaches the sweep in one
// half-plane clear of its ends; the profile is that meridian, bounded
// unless every coordinate is exact.
// A rounded slot or notch shell sections along any of its cardinal axes,
// with a bounded radius where a plane cuts through the rounded cavity transition.
// A rectangular-boss shell sections along those axes too. A vertical slice
// through a boss root carries a bound for the chords of the two root arcs.
// Where the recorded outline of a prism or slab lies a proven distance from the
// exact one, as after joining cylinders, the profiles carry that distance and are
// bounded. A mesh Union, Cut
// or Intersect result whose history proves it is exactly the operation over
// two such prism, slab or full Revolve bodies, or a Sweep of a circle along lines and
// bends that the plane misses or cuts square, sections as the planar operation
// of their sections, one profile per region with its holes, when every
// segment is a whole line, arc or circle, no arc or circle is cut, Sketch
// proves which operand each cell lies in, and every line junction Sketch
// certifies exact; a gap-shifted result is refused. A plate with a round handle
// sections this way wherever the plane meets no bend of the handle. A plate with countersunk
// holes sections the same way, so only after one Cut: Hole records no such two
// bodies, and a plate with such a hole is no operand of a second Cut here. The
// bounded result enters only straight solid Extrude with an independent Distance.
// An inward rectangular tube with rounded inset corners returns its
// recorded outer and inner polygons on a plane preserving its own axes.
// Only a straight solid Extrude with an independent Distance accepts
// this bounded profile. The Sketch reports the recorded coordinates.
// An original SolidFromMesh body also admits a plane that misses every mesh
// vertex and cuts at most 64 loops and 2048 edges. Its rounded profiles are
// bounded and enter only that Extrude path.
// A section cut from the body's own mesh, as of a SolidFromMesh body or a mesh
// solid square to the axes, is ErrUnsupported while a check left to
// [Document.Verify] is unrun, and that check's error once Verify has found it
// failing. A section read from a record does not wait.
// Other body or plane classes return [ErrUnsupported]. A nil body or context,
// or an invalid plane, returns [ErrDegenerate]. A sheet or unsound solid returns
// [ErrNotSolid]. See agent-docs/section-design.md.
func (b *Body) Section(ctx context.Context, plane r3.Frame) (*sketch.Sketch, []*sketch.Profile, error) {
	if b == nil || ctx == nil || !plane.IsValid() {
		return nil, nil, fmt.Errorf(`%w: a section needs a body, context and valid plane`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, nil, err
	}
	if b.Kind() != BodySolid || !b.IsSolid() {
		return nil, nil, fmt.Errorf(`%w: a section needs a sound solid`, ErrNotSolid)
	}
	b, err := b.chamferMesh(ctx)
	if err != nil {
		return nil, nil, err
	}
	node := ownNode(b) // a section of a thread reads no mesh, so neither shape is preferred
	payload := node.ReadPayload()
	if pl, ok := payload.(loftPayload); ok {
		profile, admitted := sectionclip.LoftThroughBoreSectionRecord(pl, plane)
		if !admitted {
			profile, admitted = sectionclip.LoftCircleSectionRecord(pl, plane)
		}
		if !admitted {
			profile, admitted = sectionclip.LoftMatchingSectionRecord(pl, plane)
		}
		if !admitted {
			profile, admitted = sectionclip.LoftVaryingCircularOuterSectionRecord(pl, plane)
		}
		if !admitted {
			profile, admitted = sectionclip.LoftRuledLineSectionRecord(pl, plane)
		}
		if !admitted {
			return nil, nil, fmt.Errorf(`%w: section needs an exact parallel loft`, ErrUnsupported)
		}
		return sectionclip.ReconstructExactSection(ctx, profile, plane)
	}
	if rp, ok := payload.(revolvePayload); ok {
		sphere, authenticated := contactround.SphereAtPose(node, r3.Identity())
		var (
			profile  profileRecord
			polygon  []planePoint
			delta    float64
			admitted bool
		)
		if authenticated {
			profile, polygon, delta, admitted = sectionclip.CardinalSphereSection(sphere.Center, sphere.Radius, plane)
		}
		if !admitted {
			faces := b.operand().Faces()
			if len(faces) == 2 && len(b.operand().Edges()) == 1 {
				cone, planar := 0, 0
				for _, face := range faces {
					switch face.n.Surface.Kind() {
					case surfacegeom.KindCone:
						cone++
					case surfacegeom.KindPlane:
						planar++
					}
				}
				if cone == 1 && planar == 1 {
					profile, polygon, delta, admitted = sectionclip.CardinalConeSection(rp, plane)
				}
			}
		}
		if !admitted {
			if authenticated {
				polygon, delta, admitted = sectionclip.ObliqueSpherePolygon(sphere.Center, sphere.Radius, plane)
			}
		}
		if !admitted {
			budget := proofbound.NewWorkBudget(ctx)
			records, exact, err := sectionclip.RevolveAxialSection(budget, rp, plane)
			if err == nil && !exact {
				records, exact, err = sectionclip.RevolveNormalSection(budget, rp, plane)
			}
			if err != nil {
				return nil, nil, err
			}
			if exact {
				return sectionclip.ReconstructExactSections(ctx, records, plane)
			}
			// Half a torus may be answered by the Cut's operands, which a mesh result read.
			if rp.HalfCut {
				if s, ps, err := booleanHistorySection(ctx, b, plane); err == nil || ctx.Err() != nil {
					return s, ps, err
				}
			}
			if s, ps, ok, err := halfPlaneSection(ctx, rp, plane); ok || err != nil {
				return s, ps, err
			}
			return nil, nil, fmt.Errorf(
				`%w: section needs an authenticated sphere or cone, or an exact meridian cut through or normal to the axis`,
				ErrUnsupported)
		}
		if polygon != nil {
			s, result, err := sectioncert.ReconstructBoundedSection(ctx, polygon, plane, delta)
			if err != nil {
				return nil, nil, err
			}
			return s, []*sketch.Profile{result}, nil
		}
		return sectionclip.ReconstructExactSection(ctx, profile, plane)
	}
	// The record of a cavity cut has no section of its own, so the mesh of the pair answers.
	if _, ok := payload.(cavityrecord.Payload); ok && b.spare != nil {
		if s, ps, ok, err := spareSection(ctx, b, plane); ok || err != nil {
			return s, ps, err
		}
	}
	if bp, ok := payload.(brepPayload); ok && (bp.SidePocket != nil || bp.BossShell != nil) {
		if regions, delta, matches := stackedshell.SectionAt(bp, plane); matches {
			if delta == 0 {
				s, profiles, err := sectionclip.ReconstructExactSections(ctx, regions, plane)
				if !errors.Is(err, ErrUnsupported) {
					return s, profiles, err
				}
			}
			level := sectionclip.LevelSection{Regions: regions, Delta: delta}
			whole, err := level.Whole(ctx)
			if err == nil {
				var s *sketch.Sketch
				var profiles []*sketch.Profile
				s, profiles, err = sectioncert.ReconstructBoundedRegions(ctx, whole.Regions, plane, whole.Delta)
				if err == nil {
					return s, profiles, nil
				}
			}
			if !errors.Is(err, ErrUnsupported) {
				return nil, nil, err
			}
		}
	}
	switch payload.(type) {
	case stackedPrismPayload, brepPayload:
		s, profiles, err := recordedStackSection(ctx, payload, plane)
		if !errors.Is(err, ErrUnsupported) {
			return s, profiles, err
		}
		// The record's slabs do not answer on this plane. The operands the
		// Boolean was built from may.
		if s, profiles, histErr := booleanHistorySection(ctx, b, plane); histErr == nil || ctx.Err() != nil {
			return s, profiles, histErr
		}
		// A moved body may have lost its Boolean history. Try its exact
		// rectilinear faces before reading the mesh beside the record.
		if b.spare != nil && b.cut == nil {
			if bp, ok := payload.(brepPayload); ok {
				if regions, hit := sectionclip.CardinalBRep(ctx, bp, plane); hit {
					if s, ps, err := sectionclip.ReconstructExactSections(ctx, regions, plane); err == nil || ctx.Err() != nil {
						return s, ps, err
					}
				}
			}
			if s, ps, ok, meshErr := spareSection(ctx, b, plane); ok || meshErr != nil {
				return s, ps, meshErr
			}
		}
		// A record of lines and quarter circles states its cardinal sections itself.
		if bp, ok := payload.(brepPayload); ok {
			if s, ps, hit := sectionclip.ExtrudedSection(ctx, bp, plane); hit || ctx.Err() != nil {
				return s, ps, ctx.Err()
			}
		}
		return nil, nil, err
	}
	if b.sewnRecord() || b.cut != nil && b.cut.exact { // no slab record, so the two operands answer
		s, profiles, err := booleanHistorySection(ctx, b, plane)
		if err == nil || ctx.Err() != nil || !b.apartSolids() && !b.boxBall() {
			return s, profiles, err
		}
		ordinary, readErr := b.operandIn(ctx)
		if readErr != nil {
			return nil, nil, readErr
		}
		if ordinary == b {
			return s, profiles, err
		}
		return ordinary.Section(ctx, plane)
	}
	if fp, ok := payload.(facetedPayload); ok {
		profile, admitted := sectionclip.SmoothRectangularSectionRecord(fp, plane)
		if !admitted {
			profile, admitted = sectionclip.SmoothHomotheticSectionRecord(fp, plane)
		}
		if !admitted {
			if s, ps, ok := orthogonalSection(ctx, fp, plane); ok {
				gate := topo.RequireHeldChecksPassed(ctx, node)
				if gate == nil {
					return s, ps, nil
				}
				// This section is cut from the held mesh. The operation history reads no mesh, so it may still answer.
				if s, ps, err := booleanHistorySection(ctx, b, plane); err == nil || ctx.Err() != nil {
					return s, ps, err
				}
				return nil, nil, gate
			}
			if d := b.Document(); d != nil {
				d.n.LiveMu.RLock()
				op := d.producers[b]
				d.n.LiveMu.RUnlock()
				if op != nil && op.Kind() == OperationSolidFromMesh {
					s, profiles, ok, err := sectioncert.MeshSection(ctx, fp.Verts, fp.Tris, plane)
					if err != nil {
						return nil, nil, err
					}
					if ok {
						if err := topo.RequireHeldChecksPassed(ctx, node); err != nil {
							return nil, nil, err
						}
						return s, profiles, nil
					}
				}
			}
			return booleanHistorySection(ctx, b, plane)
		}
		return sectionclip.ReconstructExactSection(ctx, profile, plane)
	}
	if rp, _, ok := sweeprecord.ArcReduction(payload); ok {
		if s, ps, ok, err := halfPlaneSection(ctx, rp, plane); ok || err != nil {
			return s, ps, err
		}
	}
	pp, ok := payload.(prismPayload)
	if ok && pp.SectionDelta != 0 {
		// OperandFromPayload admits every prism.
		operand, _ := stackedunion.OperandFromPayload(payload)
		s, profiles, err := sectionclip.StackSection(ctx, operand.Proxy, operand.Slabs, plane)
		return uprightSection(ctx, b, plane, s, profiles, err)
	}
	// A bore past its tool's ends has no section of its record. Its mesh Boolean reads one from the Cut's history,
	// which reads no mesh, so the mesh's held checks do not gate it.
	if bore, isBore := payload.(revolvebore.Payload); isBore && bore.Candidate.Overrun && b.spare != nil {
		mesh, err := b.shapeOf(ctx, b.spare)
		if err != nil {
			return nil, nil, err
		}
		if mesh != b {
			return booleanHistorySection(ctx, mesh, plane)
		}
	}
	if !ok || pp.Z0Delta != 0 || pp.Z1Delta != 0 {
		return nil, nil, fmt.Errorf(`%w: section needs an exact straight prism`, ErrUnsupported)
	}
	inset, err := pp.InsetSection(proofbound.NewWorkBudget(ctx))
	if err != nil {
		return nil, nil, err
	}
	if inset != nil {
		polygons, err := sectionclip.DisplacedPrismLoops(ctx, pp, plane)
		if err != nil {
			return nil, nil, err
		}
		return sectioncert.ReconstructBoundedLoops(ctx, polygons, plane, inset)
	}
	profile := pp.Profile
	if !pp.SectionPlaneInside(plane) {
		var admitted bool
		profile, admitted = sectionclip.CardinalCircleSectionRecord(pp, plane)
		if !admitted {
			profile, admitted = sectionclip.CardinalRectangleSectionRecord(pp, plane)
		}
		if !admitted {
			polygon, delta, clipped := sectionclip.ObliqueRectangleClip(pp, plane)
			if !clipped {
				polygon, delta, clipped = sectionclip.ObliqueCircleClip(pp, plane)
			}
			if !clipped {
				polygon, delta, clipped = sectionclip.ObliqueCircleCapClip(ctx, pp, plane)
			}
			if clipped {
				s, result, err := sectioncert.ReconstructBoundedSection(ctx, polygon, plane, delta)
				if err != nil {
					return nil, nil, err
				}
				return s, []*sketch.Profile{result}, nil
			}
			s, profiles, err := uprightSection(ctx, b, plane, nil, nil,
				fmt.Errorf(`%w: section plane does not cross an admitted exact prism section`, ErrUnsupported))
			if !errors.Is(err, ErrUnsupported) {
				return s, profiles, err
			}
			return fineEllipseSection(ctx, pp, plane, err)
		}
	}
	return sectionclip.ReconstructExactSection(ctx, profile, plane)
}

// fineEllipseSection retries a refused oblique cut of a whole-circle prism with
// finer sampling. It returns refusal where that cannot answer either.
func fineEllipseSection(ctx context.Context, pp prismPayload, plane r3.Frame, refusal error) (
	*sketch.Sketch, []*sketch.Profile, error,
) {
	polygon, delta, clipped := sectionclip.ObliqueCircleFineClip(pp, plane)
	if !clipped {
		// The clip takes no context, so read a deadline that passed during it.
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		return nil, nil, refusal
	}
	s, result, err := sectioncert.ReconstructBoundedSection(ctx, polygon, plane, delta)
	if err != nil {
		if ctx.Err() != nil {
			return nil, nil, err
		}
		return nil, nil, refusal
	}
	return s, []*sketch.Profile{result}, nil
}

// uprightSection answers for a prism whose own record gave err on this plane:
// from its mesh where that is the prism exactly, then from the operands of the
// Boolean that built it. It returns s, profiles and err where neither answers.
func uprightSection(ctx context.Context, b *Body, plane r3.Frame, s *sketch.Sketch, profiles []*sketch.Profile, err error) (
	*sketch.Sketch, []*sketch.Profile, error,
) {
	if !errors.Is(err, ErrUnsupported) {
		return s, profiles, err
	}
	if fp, ok := orthogonalMeshOf(ctx, b); ok {
		if s, ps, ok := orthogonalSection(ctx, fp, plane); ok {
			return s, ps, nil
		}
	}
	if s, ps, histErr := booleanHistorySection(ctx, b, plane); histErr == nil || ctx.Err() != nil {
		return s, ps, histErr
	}
	return nil, nil, err
}

// halfPlaneSection is Section of a partial Revolve, or of the Revolve a one-arc
// Sweep was built as, by a plane holding its axis. ok is false where the record
// does not answer.
func halfPlaneSection(ctx context.Context, rp revolvePayload, plane r3.Frame) (*sketch.Sketch, []*sketch.Profile, bool, error) {
	records, delta, ok, err := sectionclip.RevolveHalfPlaneSection(proofbound.NewWorkBudget(ctx), rp, plane)
	if err != nil || !ok {
		return nil, nil, false, err
	}
	var (
		s        *sketch.Sketch
		profiles []*sketch.Profile
	)
	if delta == 0 {
		s, profiles, err = sectionclip.ReconstructExactSections(ctx, records, plane)
	} else {
		s, profiles, err = sectioncert.ReconstructBoundedRegions(ctx, records, plane, delta)
	}
	if errors.Is(err, ErrUnsupported) {
		return nil, nil, false, nil
	}
	return s, profiles, err == nil, err
}

// recordedStackSection sections a stacked prism or a BRep through the slabs its
// record keeps.
func recordedStackSection(ctx context.Context, payload topo.Payload, plane r3.Frame) (*sketch.Sketch, []*sketch.Profile, error) {
	// OperandFromPayload admits every stacked prism.
	operand, admitted := stackedunion.OperandFromPayload(payload)
	if !admitted {
		return nil, nil, fmt.Errorf(`%w: section needs an authenticated BRep slab`, ErrUnsupported)
	}
	return sectionclip.StackSection(ctx, operand.Proxy, operand.Slabs, plane)
}

// booleanHistorySection sections a Union, Cut or Intersect result from
// the two operands its public record names, when that record proves the result
// denotes the operation over them exactly (agent-docs/section-design.md). It
// stays in root because it reads Document.producers.
func booleanHistorySection(ctx context.Context, b *Body, plane r3.Frame) (*sketch.Sketch, []*sketch.Profile, error) {
	d := b.Document()
	if d == nil {
		return nil, nil, fmt.Errorf(`%w: section needs an original certified smooth loft or an exact two-body Boolean history`,
			ErrUnsupported)
	}
	op, inputs, ok, err := boolchain.RecordedOperands(proofbound.NewWorkBudget(ctx), historySourceIn(ctx, d), ownNode(b))
	if err != nil {
		return nil, nil, err
	}
	if !ok || len(inputs) != 2 {
		return nil, nil, fmt.Errorf(`%w: section needs an original certified smooth loft or an exact two-body Boolean history`,
			ErrUnsupported)
	}
	return sectionhistory.Section(ctx, op, inputs[0].ReadPayload(), inputs[1].ReadPayload(), plane)
}

// Section is the sketch geometry a section-fed operation consumes: a closed
// [*sketch.Profile] or an open [*sketch.Chain]. An operation declared as
// func Op[S Section](..., sec S, ...) infers S from the argument, so callers
// pass either kind without naming the type argument. The operation decides
// what each kind builds and which options it accepts; a kind or option the
// operation cannot honour returns ErrUnsupported, and a nil section returns
// ErrDegenerate.
type Section interface {
	*sketch.Profile | *sketch.Chain
}

// spareSection is Section of the mesh result kept beside b's record. ok is false where b has no other shape.
func spareSection(ctx context.Context, b *Body, plane r3.Frame) (*sketch.Sketch, []*sketch.Profile, bool, error) {
	mesh, err := b.shapeOf(ctx, b.spare)
	if err != nil || mesh == b {
		return nil, nil, false, err
	}
	// Verify of b reads the record, not this mesh, so nothing else runs the mesh's checks. A cavity record's mesh is the
	// Boolean result a caller would hold without the record, and Section of that result runs none.
	if _, cavity := ownNode(b).ReadPayload().(cavityrecord.Payload); !cavity {
		if err := topo.SettleHeldChecks(topo.WithVerifying(ctx), ownNode(mesh)); err != nil {
			return nil, nil, false, err
		}
	}
	s, profiles, err := mesh.Section(ctx, plane)
	return s, profiles, true, err
}
