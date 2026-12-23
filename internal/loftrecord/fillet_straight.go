package loftrecord

import (
	"context"
	"fmt"
	"maps"
	"math"
	"reflect"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loftfillet"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// FilletStraight rounds recorded line/arc corners of a loft whose two
// sections lie on parallel planes with the same in-plane axes and an axial
// translation, and whose outer loops have the same segment kinds in the same
// order. Each section is rewritten on its own: the same corners receive a
// tangent arc of the radius in each section, and the loft of the two
// rewritten records is the result. Two identical sections are rewritten once
// and receive the same record. Spline segments remain the original records;
// only the analytic corner is trimmed. A short line that a line/circle
// corner's fillet consumes, ending at a fit spline, leaves the section. The
// corner is rounded against that fit spline by the fit-circle route, or, where
// the fit spline turns away from the fillet circle, by a connector that ends at
// the line's far end and leaves the fit spline whole (agent-docs/loft-design.md
// §17). Two different sections must give rewrites of the same segment kinds,
// connectors and dropped lines, or the call refuses.
func FilletStraight(ctx context.Context, env topo.Env, selector string, edges []*topo.Edge,
	pl Payload, radius float64) (*topo.Body, error) {
	if pl.ConstructionDelta > 0 || len(pl.ConstructionArcUpper) != 0 || len(pl.ConstructionLengthExtra) != 0 {
		return nil, fmt.Errorf(`%w: a certified fitted-spline loft fillet cannot be filleted again`, decaderr.ErrUnsupported)
	}
	if pl.SurfaceResult || len(pl.Profile0.Holes) != 0 || len(pl.Profile1.Holes) != 0 ||
		!sameSegmentKinds(pl.Profile0.Outer.Segments, pl.Profile1.Outer.Segments) ||
		pl.Plane0.U != pl.Plane1.U || pl.Plane0.V != pl.Plane1.V {
		return nil, fmt.Errorf(`%w: a loft fillet needs parallel solid sections without holes whose segments match in kind`,
			decaderr.ErrUnsupported)
	}
	for _, off := range pl.Alignment {
		if off != 0 {
			return nil, fmt.Errorf(`%w: a loft fillet needs the two sections in the same segment order`, decaderr.ErrUnsupported)
		}
	}
	shift := pl.Plane1.Origin.Sub(pl.Plane0.Origin)
	if shift.Dot(pl.Plane0.U) != 0 || shift.Dot(pl.Plane0.V) != 0 {
		return nil, fmt.Errorf(`%w: a loft fillet needs an axial section translation`, decaderr.ErrUnsupported)
	}
	segments0, segments1 := pl.Profile0.Outer.Segments, pl.Profile1.Outer.Segments
	n := len(segments0)
	if n < 2 {
		return nil, fmt.Errorf(`%w: a loft fillet needs an analytic section corner`, decaderr.ErrUnsupported)
	}
	identical := sectionrecord.IdenticalRecord(pl.Profile0, pl.Profile1)
	walkWork := freeform.NewFreeformWork()
	walkWork.RaiseLimit(loftmesh.StationWorkLimit(0, uint64(2*n)))
	walks0, err := sectionWalks(ctx, segments0, walkWork)
	if err != nil {
		return nil, err
	}
	walks1 := walks0
	if !identical {
		walks1, err = sectionWalks(ctx, segments1, walkWork)
		if err != nil {
			return nil, err
		}
	}
	corners, err := matchLoftCorners(edges, pl, segments0, segments1, walks0, walks1)
	if err != nil {
		return nil, err
	}
	section0, err := rewriteFilletSection(ctx, selector, segments0, walks0, corners, radius)
	if err != nil {
		return nil, err
	}
	section1 := section0
	if !identical {
		section1, err = rewriteFilletSection(ctx, selector, segments1, walks1, corners, radius)
		if err != nil {
			return nil, err
		}
		if err := section0.sameShape(section1); err != nil {
			return nil, fmt.Errorf(`%w; selector %s`, err, selector)
		}
	}
	// Each held station's construction displacement is its own section's;
	// the larger one bounds both, and each segment's arc-length and carrier
	// allowances take the larger of the two sections' values.
	constructionDelta := math.Max(section0.constructionDelta, section1.constructionDelta)
	constructionArcUpper := maxPerSegment(section0.arcUpper, section1.arcUpper)
	constructionLengthExtra := maxPerSegment(section0.lengthExtra, section1.lengthExtra)
	profile0 := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: section0.segments}}
	profile1 := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: section1.segments}}
	budget := proofbound.NewWorkBudget(ctx)
	work0, work1 := freeform.NewFreeformWork(), freeform.NewFreeformWork()
	pl.RaiseReconstructionLimit(work0, work1)
	limit := pl.RewriteWorkLimit(uint64(len(section0.segments)))
	work0.RaiseLimit(limit)
	work1.RaiseLimit(limit)
	if err := loftfillet.AuditProfile(ctx, budget, profile0, section0.changed, constructionDelta, work0); err != nil {
		return nil, err
	}
	if !identical {
		if err := loftfillet.AuditProfile(ctx, budget, profile1, section1.changed, constructionDelta, work1); err != nil {
			return nil, err
		}
	}
	spent, reconstruction := work0.Spent, work0.ReconstructionSpent
	area0, err := profile0.EvaluatorIntegralsContext(ctx, freeform.MomentAreaOrder, work0)
	if err != nil {
		return nil, err
	}
	area1 := area0
	if identical {
		// The two records are the same section, so the second integral is the
		// first: it gives the same area and costs the second counter the same.
		work1.Spent += work0.Spent - spent
		work1.ReconstructionSpent += work0.ReconstructionSpent - reconstruction
	} else if area1, err = profile1.EvaluatorIntegralsContext(ctx, freeform.MomentAreaOrder, work1); err != nil {
		return nil, err
	}
	if area0.Area <= 0 || area1.Area <= 0 {
		return nil, fmt.Errorf(`%w: the loft fillet consumes its section`, decaderr.ErrDegenerate)
	}
	next := pl
	next.Profile0, next.Profile1 = profile0, profile1
	next.BlendSegs = []map[int]struct{}{section0.blendSegs}
	next.ConstructionDelta = constructionDelta
	next.ConstructionArcUpper = constructionArcUpper
	next.ConstructionLengthExtra = constructionLengthExtra
	next.ConstructionPathGap = nil
	if identical {
		next.ConstructionPathGap = section0.pathGap
	}
	next.RecordArea = [2]float64{area0.Area, area1.Area}
	next.Verts, next.Tris, next.Walls = nil, nil, 0
	next.Cell, next.Side, next.CapStartCount = nil, nil, 0
	next.Proof = loftmesh.MeshProof{}
	return Build(ctx, env, next, budget, work0, work1)
}

// sameSegmentKinds reports two outer loops with the same number of segments
// and the same segment type at every index.
func sameSegmentKinds(a, b []sectionrecord.CurveSegment) bool {
	if len(a) != len(b) {
		return false
	}
	for i := range a {
		if reflect.TypeOf(a[i]) != reflect.TypeOf(b[i]) {
			return false
		}
	}
	return true
}

// sectionWalks walks every segment of one section's outer loop.
func sectionWalks(ctx context.Context, segments []sectionrecord.CurveSegment,
	work *freeform.FreeformWork) ([]survey2d.SideWalk, error) {
	walks := make([]survey2d.SideWalk, len(segments))
	for i, seg := range segments {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		w, err := boundarywalk.WalkOf(seg, work)
		if err != nil {
			return nil, err
		}
		walks[i] = survey2d.SideWalk{SegmentWalk: w, Segs: []int{i}}
	}
	return walks, nil
}

// analyticSeg reports a line or arc segment.
func analyticSeg(seg sectionrecord.CurveSegment) bool {
	switch seg.(type) {
	case sectionrecord.LineSeg, sectionrecord.ArcSeg:
		return true
	}
	return false
}

// filletCornerClass reports a corner the loft fillet rounds: two analytic
// segments, a fit spline and a circle fragment, or a line or arc and a circle
// fragment.
func filletCornerClass(prev, seg sectionrecord.CurveSegment) bool {
	return analyticSeg(prev) && analyticSeg(seg) || loftfillet.FitCirclePair(prev, seg) || lineCirclePair(prev, seg)
}

// matchLoftCorners maps each selected rung to the section corner it joins: the
// start of segment i lifted through the first section's frame at one end and
// the start of the same segment of the second section lifted through its frame
// at the other, compared without tolerance. Both sections must state a
// rounded corner class there.
func matchLoftCorners(edges []*topo.Edge, pl Payload, segments0, segments1 []sectionrecord.CurveSegment,
	walks0, walks1 []survey2d.SideWalk) ([]int, error) {
	n := len(segments0)
	corners := make([]int, 0, len(edges))
	selected := make(map[int]struct{}, len(edges))
	for _, edge := range edges {
		if _, ok := edge.Curve.(surfacegeom.Line3); !ok || edge.Start == nil || edge.End == nil {
			return nil, fmt.Errorf(`%w: the selected loft edge is not an axial corner`, decaderr.ErrUnsupported)
		}
		matched := -1
		for i := range segments0 {
			prev := (i + n - 1) % n
			if !filletCornerClass(segments0[prev], segments0[i]) || !filletCornerClass(segments1[prev], segments1[i]) {
				continue
			}
			bottom := pl.Xform.Apply(pl.Frame0.ToWorldUV(walks0[i].StartU, walks0[i].StartV))
			top := pl.Xform.Apply(pl.Frame1.ToWorldUV(walks1[i].StartU, walks1[i].StartV))
			if (edge.Start.Position == bottom && edge.End.Position == top) ||
				(edge.Start.Position == top && edge.End.Position == bottom) {
				if matched >= 0 {
					return nil, fmt.Errorf(`%w: a loft edge matches more than one section corner`, decaderr.ErrUnsupported)
				}
				matched = i
			}
		}
		if matched < 0 {
			return nil, fmt.Errorf(`%w: a selected loft edge has no analytic section corner`, decaderr.ErrUnsupported)
		}
		if _, exists := selected[matched]; exists {
			return nil, fmt.Errorf(`%w: a loft corner was selected twice`, decaderr.ErrDegenerate)
		}
		selected[matched] = struct{}{}
		corners = append(corners, matched)
	}
	return corners, nil
}

// filletSection is one section's rewrite: its new outer-loop segments, the
// changed pieces the audit checks, the connector segments, and the
// construction allowances keyed by rewritten segment index.
type filletSection struct {
	segments          []sectionrecord.CurveSegment
	changed           map[int]bool
	blendSegs         map[int]struct{}
	constructionDelta float64
	arcUpper          map[int]float64
	lengthExtra       map[int]float64
	pathGap           map[int]float64
}

// sameShape refuses two section rewrites that differ in segment count, in a
// segment's kind, or in which segments are connectors, since the loft pairs
// the two rewritten loops segment by segment.
func (s filletSection) sameShape(o filletSection) error {
	if !sameSegmentKinds(s.segments, o.segments) || len(s.blendSegs) != len(o.blendSegs) {
		return fmt.Errorf(`%w: the loft fillet rewrites the two sections differently`, decaderr.ErrUnsupported)
	}
	for i := range s.blendSegs {
		if _, ok := o.blendSegs[i]; !ok {
			return fmt.Errorf(`%w: the loft fillet rewrites the two sections differently`, decaderr.ErrUnsupported)
		}
	}
	return nil
}

// maxPerSegment merges two per-segment upper bounds into a new map, keeping
// the larger value of a segment both name. The bounds are nonnegative, so a
// segment only b names keeps b's value.
func maxPerSegment(a, b map[int]float64) map[int]float64 {
	out := make(map[int]float64, max(len(a), len(b)))
	maps.Copy(out, a)
	for k, v := range b {
		out[k] = math.Max(out[k], v)
	}
	return out
}

// loftCornerBlend is one selected corner's proposed connector and, for a
// fit-circle corner, its certificate and construction departures.
type loftCornerBlend struct {
	blend                 *offset2d.Blend
	fitParam, circleParam float64
	fitCircle             bool
	// lineCircle marks a corner between a line or arc and a trimmed circle
	// fragment: the connector is the ordinary tangent arc, and the fragment is
	// trimmed by the parameter of the blend's tangent foot.
	lineCircle bool
	// vertex marks a fit-circle corner left by a consumed line whose
	// fillet ball rests on the line/fit vertex: the circle is trimmed by
	// the foot's parameter, as for lineCircle, and the fit spline stays whole.
	vertex               bool
	certificate          loftfillet.RootCertificate
	constructionDelta    float64
	idealArcLength       float64
	arcPathGap           float64
	fitCarrierDeparture  float64
	rootCarrierDeparture float64
	circleIdealParam     proofbound.RatInterval
}

// rewriteFilletSection rounds the given corners of one section: it proposes
// each connector, certifies a fit-circle root, and trims the carriers.
func rewriteFilletSection(ctx context.Context, selector string, segments []sectionrecord.CurveSegment,
	walks []survey2d.SideWalk, corners []int, radius float64) (filletSection, error) {
	n := len(segments)
	// A line a selected corner's tangent arc consumes whole leaves the section,
	// and that corner's fillet touches the fit spline beyond the line instead.
	origin := make([]int, n)
	for i := range origin {
		origin[i] = i
	}
	sectionCorners, sectionLen := corners, n
	sectionSegments, sectionWalks := segments, walks
	rolled := rolledLines(segments, walks, corners, radius)
	if len(rolled) != 0 {
		segments, walks, origin, corners = dropSegments(segments, walks, corners, rolled)
		n = len(segments)
		if n < 2 {
			return filletSection{}, fmt.Errorf(`%w: the loft fillets consume the section`, decaderr.ErrDegenerate)
		}
	}
	blends := make(map[int]loftCornerBlend, len(corners))
	for k, matched := range corners {
		if _, exists := blends[matched]; exists {
			return filletSection{}, fmt.Errorf(`%w: a loft corner was selected twice`, decaderr.ErrDegenerate)
		}
		corner := sectionCorners[k]
		prev := (matched + n - 1) % n
		if loftfillet.FitCirclePair(segments[prev], segments[matched]) {
			_, leaves := rolled[corner]
			_, arrives := rolled[(corner+sectionLen-1)%sectionLen]
			if leaves || arrives {
				vb, onVertex, err := vertexBlend(sectionSegments, sectionWalks, corner, leaves, radius)
				if err != nil {
					return filletSection{}, fmt.Errorf(`%w; selector %s, section corner %d`, err, selector, corner)
				}
				if onVertex {
					blends[matched] = loftCornerBlend{blend: vb, vertex: true}
					continue
				}
			}
			cb, fitParam, circleParam, err := loftfillet.CircleBlend(segments, walks, matched, radius)
			if err != nil {
				if leaves || arrives {
					return filletSection{}, fmt.Errorf(`%w; the fillet consumes the line at selector %s, section corner %d, and cannot touch the fit spline beyond it`,
						err, selector, corner)
				}
				return filletSection{}, fmt.Errorf(`%w; selector %s, section corner %d`, err, selector, corner)
			}
			fitArrives := false
			fit, isFit := segments[prev].(sectionrecord.FitSplineSeg)
			circle, isCircle := segments[matched].(sectionrecord.CircleSeg)
			if isFit {
				fitArrives = true
			} else {
				circle, isCircle = segments[prev].(sectionrecord.CircleSeg)
				fit, isFit = segments[matched].(sectionrecord.FitSplineSeg)
			}
			if !isFit || !isCircle {
				return filletSection{}, fmt.Errorf(`%w: the loft fit-circle carrier changed kind`, decaderr.ErrUnsupported)
			}
			arrive, leave := walks[prev], walks[matched]
			cross := arrive.TanOutU*leave.TanInV - arrive.TanOutV*leave.TanInU
			if cross == 0 || math.IsNaN(cross) || math.IsInf(cross, 0) {
				return filletSection{}, fmt.Errorf(`%w: the loft fit-circle corner has no certified turn`, decaderr.ErrUnsupported)
			}
			connector, ok := cb.Connector.(sectionrecord.ArcSeg)
			if !ok {
				return filletSection{}, fmt.Errorf(`%w: the loft fit-circle connector is not an arc`, decaderr.ErrUnsupported)
			}
			cert, err := loftfillet.CertifyRoot(ctx, fit, circle, connector, fitParam, radius,
				fitArrives, math.Copysign(1, cross))
			if err != nil {
				return filletSection{}, fmt.Errorf(`%w; selector %s, section corner %d`, err, selector, corner)
			}
			departure, idealLength, pathGap, err := loftfillet.ArcDeparture(cert, connector, fitArrives, radius)
			if err != nil {
				return filletSection{}, fmt.Errorf(`%w; selector %s, section corner %d`, err, selector, corner)
			}
			fitCarrier, rootCarrier, circleIdealParam, err := loftfillet.CarrierDeparture(cert, circle,
				fitParam, circleParam, fitArrives)
			if err != nil {
				return filletSection{}, fmt.Errorf(`%w; selector %s, section corner %d`, err, selector, corner)
			}
			blends[matched] = loftCornerBlend{
				blend: cb, fitParam: fitParam, circleParam: circleParam, fitCircle: true,
				certificate: cert, constructionDelta: departure, idealArcLength: idealLength,
				arcPathGap:          pathGap,
				fitCarrierDeparture: fitCarrier, rootCarrierDeparture: rootCarrier,
				circleIdealParam: circleIdealParam,
			}
		} else {
			cb, err := offset2d.Fillet(walks, matched, radius, sectionaudit.Tolerance)
			if err != nil {
				return filletSection{}, fmt.Errorf(`%w; selector %s, section corner %d`, err, selector, corner)
			}
			blends[matched] = loftCornerBlend{blend: cb, lineCircle: lineCirclePair(segments[prev], segments[matched])}
		}
	}

	rewritten := make([]sectionrecord.CurveSegment, 0, n+len(blends))
	changed := make(map[int]bool, len(blends)*3)
	blendSegs := make(map[int]struct{}, len(blends))
	constructionDelta := 0.0
	constructionPathGap := make(map[int]float64, len(blends)*3)
	constructionArcUpper := make(map[int]float64, len(blends))
	constructionLengthExtra := make(map[int]float64, len(blends)*2)
	for i, original := range segments {
		if err := ctx.Err(); err != nil {
			return filletSection{}, err
		}
		start, hasStart := blends[i]
		end, hasEnd := blends[(i+1)%n]
		if hasStart && hasEnd && start.fitCircle && end.fitCircle {
			startParam, endParam := start.certificate.Param, end.certificate.Param
			if _, circle := original.(sectionrecord.CircleSeg); circle {
				startParam, endParam = start.circleIdealParam, end.circleIdealParam
			}
			increasing := false
			switch segment := original.(type) {
			case sectionrecord.FitSplineSeg:
				increasing = segment.TStart < segment.TEnd
			case sectionrecord.CircleSeg:
				increasing = segment.TStart < segment.TEnd
			default:
				return filletSection{}, fmt.Errorf(`%w: a two-ended loft fillet has no certified carrier`, decaderr.ErrUnsupported)
			}
			if increasing && startParam.Hi.Cmp(endParam.Lo) >= 0 ||
				!increasing && startParam.Lo.Cmp(endParam.Hi) <= 0 {
				return filletSection{}, fmt.Errorf(`%w: ideal loft fillets consume section segment %d`, decaderr.ErrUnsupported, origin[i])
			}
		}
		carrierDeparture := 0.0
		if _, fit := original.(sectionrecord.FitSplineSeg); fit {
			if hasStart && start.fitCircle {
				carrierDeparture = math.Max(carrierDeparture, start.fitCarrierDeparture)
			}
			if hasEnd && end.fitCircle {
				carrierDeparture = math.Max(carrierDeparture, end.fitCarrierDeparture)
			}
		} else if _, circle := original.(sectionrecord.CircleSeg); circle {
			if hasStart && start.fitCircle {
				carrierDeparture = math.Max(carrierDeparture, start.rootCarrierDeparture)
			}
			if hasEnd && end.fitCircle {
				carrierDeparture = math.Max(carrierDeparture, end.rootCarrierDeparture)
			}
		}
		if hasStart || hasEnd {
			switch original := original.(type) {
			case sectionrecord.FitSplineSeg:
				// A vertex fillet ends at the fit spline's own end.
				if hasStart && !start.vertex {
					if !start.fitCircle {
						return filletSection{}, fmt.Errorf(`%w: a loft fillet cannot trim this fit-spline carrier`, decaderr.ErrUnsupported)
					}
					original.TStart = start.fitParam
				}
				if hasEnd && !end.vertex {
					if !end.fitCircle {
						return filletSection{}, fmt.Errorf(`%w: a loft fillet cannot trim this fit-spline carrier`, decaderr.ErrUnsupported)
					}
					original.TEnd = end.fitParam
				}
				if original.TStart == original.TEnd {
					return filletSection{}, fmt.Errorf(`%w: loft fillets consume section segment %d`, decaderr.ErrUnsupported, origin[i])
				}
				rewritten = append(rewritten, original)
			case sectionrecord.CircleSeg:
				if hasStart {
					switch {
					case start.fitCircle:
						original.TStart = start.circleParam
					case start.lineCircle || start.vertex:
						t, ok := circleFootParameter(original, start.blend.FB)
						if !ok {
							return filletSection{}, fmt.Errorf(`%w: the loft fillet foot lies outside its circle fragment`, decaderr.ErrUnsupported)
						}
						original.TStart = t
					default:
						return filletSection{}, fmt.Errorf(`%w: a loft fillet cannot trim this circle carrier`, decaderr.ErrUnsupported)
					}
				}
				if hasEnd {
					switch {
					case end.fitCircle:
						original.TEnd = end.circleParam
					case end.lineCircle || end.vertex:
						t, ok := circleFootParameter(original, end.blend.FA)
						if !ok {
							return filletSection{}, fmt.Errorf(`%w: the loft fillet foot lies outside its circle fragment`, decaderr.ErrUnsupported)
						}
						original.TEnd = t
					default:
						return filletSection{}, fmt.Errorf(`%w: a loft fillet cannot trim this circle carrier`, decaderr.ErrUnsupported)
					}
				}
				if original.CCW != (original.TStart < original.TEnd) {
					return filletSection{}, fmt.Errorf(`%w: loft fillets consume section segment %d`, decaderr.ErrUnsupported, origin[i])
				}
				rewritten = append(rewritten, original)
			case sectionrecord.LineSeg, sectionrecord.ArcSeg:
				w := walks[i]
				from := sectionrecord.Point2{U: w.StartU, V: w.StartV}
				to := sectionrecord.Point2{U: w.EndU, V: w.EndV}
				if hasStart {
					from = start.blend.FB
				}
				if hasEnd {
					to = end.blend.FA
				}
				cut := 0.0
				if hasStart {
					cut += start.blend.CutbackB
				}
				if hasEnd {
					cut += end.blend.CutbackA
				}
				if cut >= w.Length-sectionaudit.Tolerance || offset2d.WalkConsumed(w, from, to, sectionaudit.Tolerance) {
					return filletSection{}, fmt.Errorf(`%w: loft fillets consume section segment %d`, decaderr.ErrUnsupported, origin[i])
				}
				rewritten = append(rewritten, offset2d.OriginalSegment(w, from.U, from.V, to.U, to.V))
			default:
				return filletSection{}, fmt.Errorf(`%w: a loft fillet cannot trim this section carrier`, decaderr.ErrUnsupported)
			}
			// A trimmed fit spline is a subset of its authenticated source.
			// Only newly made analytic pieces need the free-form contact audit.
			if _, fit := original.(sectionrecord.FitSplineSeg); !fit {
				changed[len(rewritten)-1] = true
			}
		} else {
			rewritten = append(rewritten, original)
		}
		if carrierDeparture > 0 {
			constructionDelta = math.Max(constructionDelta, carrierDeparture)
			constructionLengthExtra[len(rewritten)-1] = proofbound.ProductUpper(2, carrierDeparture)
			// The ideal and recorded trims cut one curve, so the walls differ by
			// the piece between the trims at each end.
			constructionPathGap[len(rewritten)-1] = constructionLengthExtra[len(rewritten)-1]
		}
		if hasEnd {
			rewritten = append(rewritten, end.blend.Connector)
			changed[len(rewritten)-1] = true
			blendSegs[len(rewritten)-1] = struct{}{}
			if end.fitCircle {
				constructionDelta = math.Max(constructionDelta, end.constructionDelta)
				constructionArcUpper[len(rewritten)-1] = end.idealArcLength
				constructionPathGap[len(rewritten)-1] = end.arcPathGap
			}
		}
	}
	return filletSection{segments: rewritten, changed: changed, blendSegs: blendSegs,
		constructionDelta: constructionDelta, arcUpper: constructionArcUpper, lengthExtra: constructionLengthExtra,
		pathGap: constructionPathGap}, nil
}

// rolledLines returns the LineSeg segments that a selected line/circle corner's
// tangent arc consumes whole and whose other end meets a FitSplineSeg. Such a
// corner is rounded against the fit spline or its end instead
// (agent-docs/loft-design.md §17): the line leaves the section, and the circle
// fragment and the fit spline meet at a fit-circle corner. The test only routes
// the corner; the fit-circle route's root certificate, or vertexBlend's limits,
// and the rewritten section's audit decide whether it is admitted.
func rolledLines(segments []sectionrecord.CurveSegment, walks []survey2d.SideWalk, corners []int,
	radius float64) map[int]struct{} {
	n := len(segments)
	rolled := make(map[int]struct{})
	for _, corner := range corners {
		prev := (corner + n - 1) % n
		if !lineCirclePair(segments[prev], segments[corner]) {
			continue
		}
		line, far := corner, (corner+1)%n
		if _, ok := segments[prev].(sectionrecord.LineSeg); ok {
			line, far = prev, (prev+n-1)%n
		}
		if _, ok := segments[line].(sectionrecord.LineSeg); !ok {
			continue
		}
		if _, ok := segments[far].(sectionrecord.FitSplineSeg); !ok {
			continue
		}
		cb, err := offset2d.Fillet(walks, corner, radius, sectionaudit.Tolerance)
		if err != nil {
			continue
		}
		w := walks[line]
		from := sectionrecord.Point2{U: w.StartU, V: w.StartV}
		to := sectionrecord.Point2{U: w.EndU, V: w.EndV}
		cut := cb.CutbackB
		if line == prev {
			to, cut = cb.FA, cb.CutbackA
		} else {
			from = cb.FB
		}
		if cut >= w.Length-sectionaudit.Tolerance || offset2d.WalkConsumed(w, from, to, sectionaudit.Tolerance) {
			rolled[line] = struct{}{}
		}
	}
	return rolled
}

// vertexBlend proposes the fillet at the original section corner whose line
// rolledLines dropped, when the fillet ball rests on the line/fit vertex
// (loftfillet.VertexBlend). leaves is true when the line leaves the corner, so
// the section runs circle, line, fit spline; otherwise it runs fit spline, line,
// circle. It reports false when the ball touches the fit spline instead.
func vertexBlend(segments []sectionrecord.CurveSegment, walks []survey2d.SideWalk, corner int, leaves bool,
	radius float64) (*offset2d.Blend, bool, error) {
	n := len(segments)
	circleAt, lineAt, fitAt := (corner+n-1)%n, corner, (corner+1)%n
	if !leaves {
		circleAt, lineAt, fitAt = corner, (corner+n-1)%n, (corner+n-2)%n
	}
	circle, ok := segments[circleAt].(sectionrecord.CircleSeg)
	if !ok {
		return nil, false, fmt.Errorf(`%w: the consumed loft line has no circle fragment`, decaderr.ErrUnsupported)
	}
	seed, err := offset2d.Fillet(walks, corner, radius, sectionaudit.Tolerance)
	if err != nil {
		return nil, false, err
	}
	return loftfillet.VertexBlend(loftfillet.VertexCorner{
		Circle: circle, CircleWalk: walks[circleAt].SegmentWalk, Line: walks[lineAt].SegmentWalk,
		Fit: walks[fitAt].SegmentWalk, Seed: seed, CircleArrives: leaves,
	}, radius)
}

// dropSegments removes the dropped segments from a section and its walks. It
// returns the remaining segments and walks, each remaining segment's index in
// the original section, and each corner moved to the first remaining segment at
// or after it, which starts the corner that the removal leaves.
func dropSegments(segments []sectionrecord.CurveSegment, walks []survey2d.SideWalk, corners []int,
	dropped map[int]struct{}) ([]sectionrecord.CurveSegment, []survey2d.SideWalk, []int, []int) {
	n := len(segments)
	keptSegments := make([]sectionrecord.CurveSegment, 0, n)
	keptWalks := make([]survey2d.SideWalk, 0, n)
	origin := make([]int, 0, n)
	index := make([]int, n)
	for i := range segments {
		index[i] = len(keptSegments)
		if _, ok := dropped[i]; ok {
			continue
		}
		keptSegments = append(keptSegments, segments[i])
		keptWalks = append(keptWalks, walks[i])
		origin = append(origin, i)
	}
	moved := make([]int, len(corners))
	for k, corner := range corners {
		// index[corner] is the next kept segment's slot; past the last kept
		// segment it wraps to the first.
		moved[k] = index[corner]
		if len(keptSegments) != 0 {
			moved[k] %= len(keptSegments)
		}
	}
	return keptSegments, keptWalks, origin, moved
}

// lineCirclePair reports a corner between a line or an arc and a trimmed circle
// fragment, in either order. A whole circle is a loop of its own and has no corner.
func lineCirclePair(a, b sectionrecord.CurveSegment) bool {
	analytic := func(seg sectionrecord.CurveSegment) bool {
		switch seg.(type) {
		case sectionrecord.LineSeg, sectionrecord.ArcSeg:
			return true
		}
		return false
	}
	circle := func(seg sectionrecord.CurveSegment) bool {
		c, ok := seg.(sectionrecord.CircleSeg)
		return ok && !(math.Min(c.TStart, c.TEnd) == 0 && math.Max(c.TStart, c.TEnd) == 1)
	}
	return analytic(a) && circle(b) || circle(a) && analytic(b)
}

// circleFootParameter is the parameter on the circle fragment seg of the point p
// near its circle: the angle of p about the centre over 2π, taken on the fragment's
// own side of its start. It reports false when that parameter lies outside the
// fragment's range. A circle point at angle 2π·t is C + R(cos, sin), so the point
// the trimmed record denotes at the returned parameter differs from p by the
// rounding of p's distance from the circle and of the angle, which the loft's
// junction charge carries (loftmesh.PairRecords).
func circleFootParameter(seg sectionrecord.CircleSeg, p sectionrecord.Point2) (float64, bool) {
	t0 := math.Atan2(p.V-seg.Center.V, p.U-seg.Center.U) / (2 * math.Pi)
	if t0 < 0 {
		t0++
	}
	a, b := seg.TStart, seg.TEnd
	var t float64
	if a < b {
		d := t0 - a
		t = a + (d - math.Floor(d))
		if t > b {
			return 0, false
		}
	} else {
		d := a - t0
		t = a - (d - math.Floor(d))
		if t < b {
			return 0, false
		}
	}
	return t, true
}
