// Package curvecells evaluates face-edge and edge-edge clearance cells.
// Candidates come from unbounded Line3, Circle3 and Arc3 carriers and are
// admitted by edge parameters and face trims. Line3 × Cone and Circle3 × Cone
// use coarse enclosures. Constant-distance families require the degeneracy
// oracle's DegYes; uncertain degeneracy contributes a bound or marks the cell
// unsure.
package curvecells

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/clearance/spine"
	"github.com/lestrrat-3d/decad/internal/freeform"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Kernel holds the per-call state shared by one curve cell.
type Kernel struct {
	ctx        context.Context //nolint:containedctx // A curve-cell kernel is per-call state.
	tol, slack float64
	err        error
	refused    bool
	// Beside proves that nearly parallel features do not meet (clearance/plane_side.go). Only a second reading of a
	// gap sets it: a first answer keeps the bounds of the routes that follow.
	Beside bool
}

func New(ctx context.Context, tol, slack float64) *Kernel {
	return &Kernel{ctx: ctx, tol: tol, slack: slack}
}
func (k *Kernel) Err() error               { return k.err }
func (k *Kernel) Refused() bool            { return k.refused }
func (k *Kernel) oracle() clearance.Oracle { return clearance.Oracle{Tol: k.tol} }

func (k *Kernel) spineEngine() *spine.Engine {
	return &spine.Engine{Context: k.ctx, Tolerance: k.tol, Slack: k.slack}
}

func (k *Kernel) captureSpine(e *spine.Engine) {
	if e.Err != nil {
		k.err = e.Err
	}
	k.refused = k.refused || e.Refused
}

func (k *Kernel) pointCircleCrits(p, c, axis, refU, refV r3.Vec, rad float64, win clearance.AngWindow) ([]clearance.SpineCrit, bool) {
	e := k.spineEngine()
	out, ok := e.PointCircleCrits(p, c, axis, refU, refV, rad, win)
	k.captureSpine(e)
	return out, ok
}

func (k *Kernel) lineCircleBracketCrits(cp spine.CircleParam, center, refU, refV, la, ld r3.Vec) ([]clearance.SpineCrit, bool) {
	e := k.spineEngine()
	out, ok := e.LineCircleBracketCrits(cp, center, refU, refV, la, ld)
	k.captureSpine(e)
	return out, ok
}

func (k *Kernel) circleCircleCrits(f, g *clearance.CFace) ([]clearance.SpineCrit, bool) {
	e := k.spineEngine()
	out, ok := e.CircleCircleCrits(f, g)
	k.captureSpine(e)
	return out, ok
}

// FaceEdge dispatches one face × edge pair through §4's curve-tier table.
func (k *Kernel) FaceEdge(f *clearance.CFace, e *clearance.CEdge, sink *clearance.CellSink) {
	switch f.Kind {
	case clearance.CkPlane:
		if e.Line {
			k.linePlaneFE(f, e, sink)
			return
		}
		k.circlePlaneFE(f, e, sink)
	case clearance.CkCone:
		// Line3 × Cone and Circle3 × Cone take the coarse enclosure here.
		sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
	default:
		if f.Kind == clearance.CkTorus && f.Spindle {
			sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
			return
		}
		if e.Line {
			k.lineOffsetFE(f, e, sink)
			return
		}
		k.circleOffsetFE(f, e, sink)
	}
}

// linePlaneFE: a line EXACTLY parallel to the plane carries a
// constant-distance family admitted through the projected segment; a line
// provenly crossing it is excluded through the trims or routed as a contact —
// its distance is affine along the segment, so the minimum sits at an endpoint
// and the vertex tier holds it exactly. A tilt the oracle cannot rule out gets
// neither reading: the plateau would be an Exact the true minimum undercuts.
func (k *Kernel) linePlaneFE(f *clearance.CFace, e *clearance.CEdge, sink *clearance.CellSink) {
	dir := e.B.Sub(e.A)
	l := dir.Len()
	u, ok := dir.Normalize()
	if !ok {
		return
	}
	s := f.N.Dot(u)
	switch k.oracle().PerpendicularSeg(e.A, e.B, f.N) {
	case clearance.DegYes:
		h := e.A.Sub(f.O).Dot(f.N)
		x0, y0 := f.PlaneCoords(e.A.Sub(f.N.Scale(h)))
		x1, y1 := f.PlaneCoords(e.B.Sub(f.N.Scale(h)))
		hit, w := f.Region.SegmentHits(x0, y0, x1, y1)
		if hit == -1 {
			return
		}
		if math.Abs(h) <= k.tol {
			sink.Unsure = true // the edge meets the face's own plane inside the trim (or ambiguously)
			return
		}
		pa := f.O.Add(f.U.Scale(w[0])).Add(f.V.Scale(w[1]))
		d := clearance.Height(e.A, f.O, f.N).Abs().Widen(clearance.DirCharge([]r3.Vec{f.N}, []r3.Vec{e.A, f.O}))
		sink.CandidateDist(k.tol, hit, d, pa, pa.Add(f.N.Scale(h)))
		return
	case clearance.DegUnknown:
		if clearance.ClrBoxDist(f.Box, e.Box) > k.tol || k.Beside && clearance.SegmentBesidePlane(f, e.A, e.B, k.tol) {
			return
		}
		sink.Unsure = true
		return
	}
	// The crossing point of the carrier with the plane.
	t := (f.PlaneOffset() - f.N.Dot(e.A)) / s
	if (clearance.LinWindow{Lo: 0, Hi: l}).Classify(t, k.tol) == -1 {
		return
	}
	pt := e.A.Add(u.Scale(t))
	x, y := f.PlaneCoords(pt)
	if f.Region.Classify(x, y, k.tol) == -1 {
		return
	}
	sink.Unsure = true
}

// circlePlaneFE: the circle's signed plane height is a first harmonic —
// closed-form criticals, closed-form crossing roots. The constant-height
// reading belongs to the circle whose own plane is EXACTLY parallel to the
// face's (its axis parallel to the normal); decided on an amplitude epsilon it
// would report abs(base) Exact where the true minimum is abs(base) − the
// amplitude.
func (k *Kernel) circlePlaneFE(f *clearance.CFace, e *clearance.CEdge, sink *clearance.CellSink) {
	base := e.Center.Sub(f.O).Dot(f.N)
	hu := e.Radius * f.N.Dot(e.RefU)
	hv := e.Radius * f.N.Dot(e.RefV)
	h := func(th float64) float64 { return base + hu*math.Cos(th) + hv*math.Sin(th) }
	// The published heights are read exactly: the centre's height, and the
	// circle's amplitude in it off the cross product of normal and axis, so
	// no cosine or sine of the float critical azimuth enters a value.
	charge := clearance.DirCharge([]r3.Vec{f.N, e.Axis}, []r3.Vec{e.Center, f.O}, e.Radius)
	baseD := clearance.Height(e.Center, f.O, f.N)
	parallel := k.oracle().Parallel(f.N, e.Axis)
	if parallel == clearance.DegUnknown {
		// A tilt too small to prove or disprove: the extremal azimuth the
		// criticals below rest on is not resolvable, and the plateau is not
		// certifiable. Undecided, never a guess.
		if clearance.ClrBoxDist(f.Box, e.Box) > k.tol {
			return
		}
		if lo, hi, ok := k.tiltedRimOverPlane(f, e); ok {
			sink.CoarseWith(lo, hi, f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
			return
		}
		sink.Unsure = true
		return
	}
	if parallel == clearance.DegYes {
		// The circle parallels the plane: constant height.
		if math.Abs(base) <= k.tol {
			// In the carrier plane itself: a contact exactly when the circle
			// meets the trim (the full circle is a sound superset of an arc).
			cx, cy := f.PlaneCoords(e.Center)
			if clearance.CircleRegionHits(f.Region, cx, cy, e.Radius) != -1 {
				sink.Unsure = true
			}
			return
		}
		mid := 0.0
		if !e.Ang.Full {
			mid = (e.Ang.Lo + e.Ang.Hi) / 2
		}
		d := baseD.Abs().Widen(charge)
		for _, th := range []float64{mid, mid + math.Pi/2, mid + math.Pi, mid + 3*math.Pi/2} {
			admit := clearance.CircleAngleAdmit(e, th, k.tol)
			if admit == -1 {
				continue
			}
			pe := e.At(th)
			foot := pe.Sub(f.N.Scale(base))
			x, y := f.PlaneCoords(foot)
			sink.CandidateDist(k.tol, clearance.AdmitState(admit, f.Region.Classify(x, y, k.tol)), d, foot, pe)
		}
		return
	}
	star := math.Atan2(hv, hu)
	ampD := clearance.Amplitude(f.N, e.Axis, e.Radius)
	// h(star) = base + amplitude, h(star + π) = base − amplitude.
	extremes := []clearance.Dist{baseD.Plus(ampD).Abs().Widen(charge), baseD.Minus(ampD).Abs().Widen(charge)}
	for i, th := range []float64{star, star + math.Pi} {
		admit := clearance.CircleAngleAdmit(e, th, k.tol)
		if admit == -1 {
			continue
		}
		pe := e.At(th)
		hh := h(th)
		foot := pe.Sub(f.N.Scale(hh))
		x, y := f.PlaneCoords(foot)
		admit = clearance.AdmitState(admit, f.Region.Classify(x, y, k.tol))
		sink.CandidateDist(k.tol, admit, extremes[i], foot, pe)
	}
	lo, hi := 0.0, 2*math.Pi
	if !e.Ang.Full {
		lo, hi = e.Ang.Lo, e.Ang.Hi
	}
	mn, mx := clearance.TrigRange(hu, hv, lo, hi)
	if base+mn > k.tol || base+mx < -k.tol {
		return // the arc never meets the carrier plane
	}
	// Crossing roots h(θ) = 0: excluded only when every root leaves a trim.
	amp := math.Hypot(hu, hv)
	if amp < 1e-30 {
		sink.Unsure = true
		return
	}
	dth := math.Acos(math.Max(-1, math.Min(1, -base/amp)))
	for _, th := range []float64{star + dth, star - dth} {
		if clearance.CircleAngleAdmit(e, th, k.tol) == -1 {
			continue
		}
		pt := e.At(th)
		x, y := f.PlaneCoords(pt)
		if f.Region.Classify(x, y, k.tol) == -1 {
			continue
		}
		sink.Unsure = true
		return
	}
}

// feOffsetEmit emits the ± offset combinations of one curve-to-spine
// critical against an offset face.
func (k *Kernel) feOffsetEmit(sink *clearance.CellSink, f *clearance.CFace, pe, spineFoot r3.Vec, dLo, dHi float64, exact bool, eAdmit int) {
	sep := pe.Sub(spineFoot)
	d := sep.Len()
	margin := k.tol + (dHi - dLo)
	if d <= k.tol {
		// The edge meets the spine, so no direction places the feet. On a
		// cylinder they all share the spine foot's axial station, and outside
		// the face's window, or off the edge, there are none. Elsewhere each
		// lies at least the radius less dHi from the edge point.
		if eAdmit == -1 || (f.Kind == clearance.CkCylinder &&
			f.ZWin.Classify(spineFoot.Sub(f.Anchor).Dot(f.Axis), margin) == -1) {
			return
		}
		if lo := freeform.DownRound(f.Radius - dHi); lo > k.tol {
			sink.LoOnly(lo)
			return
		}
		sink.Unsure = true
		return
	}
	dir := sep.Scale(1 / d)
	for _, sf := range []float64{1, -1} {
		pf := spineFoot.Add(dir.Scale(sf * f.Radius))
		raw := clearance.Dist{Lo: dLo, Hi: dHi}.Sub(sf * f.Radius)
		admit := clearance.AdmitState(eAdmit, f.AdmitPoint(pf, margin))
		if raw.Lo <= k.tol && raw.Hi >= -k.tol {
			if admit != -1 {
				sink.Unsure = true
			}
			continue
		}
		d := raw.Abs()
		sink.Candidate(k.tol, admit, d.Lo, d.Hi, exact && d.Exact(), pf, pe)
	}
}

// feCrossingExcluded proves the trimmed edge never meets the offset face's
// carrier, from a superset range of the edge's spine distance (criticals
// plus endpoints — conservative in the sound direction).
func (k *Kernel) feCrossingExcluded(f *clearance.CFace, e *clearance.CEdge, minLo, maxHi float64) bool {
	var pts []r3.Vec
	if e.Line {
		pts = []r3.Vec{e.A, e.B}
	} else if !e.Ang.Full {
		pts = []r3.Vec{e.At(e.Ang.Lo), e.At(e.Ang.Hi)}
	}
	for _, p := range pts {
		d, _ := clearance.SpineDistOf(f, p)
		minLo = math.Min(minLo, d)
		maxHi = math.Max(maxHi, d)
	}
	if minLo > f.Radius+k.tol || maxHi < f.Radius-k.tol {
		return true
	}
	if clearance.ClrBoxDist(f.Box, e.Box) > k.tol {
		return true
	}
	pieces := clearance.TrimPieces
	return e.Line && f.Kind == clearance.CkCylinder &&
		clearance.TrimReadable(k.tol, []r3.Vec{e.A, e.B}, 0, f) && k.lineMissesTrim(f, e.A, e.B, &pieces)
}

// lineMissesTrim proves that the segment meets the cylinder's carrier only
// outside the face's trim. A piece is done when its distances to the axis,
// which are convex along it, pass the radius by, or when its middle lies
// outside the trim by twice the piece's half length: a point of the piece on
// the carrier is then within that length of the middle, and so outside too.
// The piece is at most a quarter of the radius long there, which keeps its
// angle about the axis within that margin.
func (k *Kernel) lineMissesTrim(f *clearance.CFace, a, b r3.Vec, pieces *int) bool {
	*pieces--
	mid := a.Add(b).Scale(0.5)
	half := b.Sub(a).Len() / 2
	da, _ := clearance.SpineDistOf(f, a)
	db, _ := clearance.SpineDistOf(f, b)
	dm, _ := clearance.SpineDistOf(f, mid)
	if math.Max(da, db) < f.Radius-k.tol || dm-half > f.Radius+k.tol {
		return true
	}
	if half <= f.Radius/8 && f.AdmitPoint(mid, k.tol+2*half) == -1 {
		return true
	}
	if *pieces <= 0 || half <= k.tol {
		return false
	}
	return k.lineMissesTrim(f, a, mid, pieces) && k.lineMissesTrim(f, mid, b, pieces)
}

// lineOffsetFE: a segment against a cylinder, sphere or torus face — the
// line × spine criticals per §4's curve tiers (CF for line/point spines, P4
// for the torus spine).
func (k *Kernel) lineOffsetFE(f *clearance.CFace, e *clearance.CEdge, sink *clearance.CellSink) {
	dir := e.B.Sub(e.A)
	u, ok := dir.Normalize()
	if !ok {
		return
	}
	seg, okSeg := clearance.SegDir(e.A, e.B)
	if !okSeg {
		return
	}
	var crits []clearance.SpineCrit
	switch clearance.SpineOf(f) {
	case 0:
		foot := clearance.LinePoint(e.A, u, f.Anchor)
		crits = []clearance.SpineCrit{clearance.CritOf(clearance.PointLineDist(f.Anchor, e.A, seg), foot, f.Anchor)}
	case 1:
		switch k.oracle().ParallelSeg(e.A, e.B, f.Axis) {
		case clearance.DegYes:
			// EXACTLY parallel to the axis: constant distance, represented at
			// the axial-overlap midpoint.
			aOnF := e.A.Sub(f.Anchor).Dot(f.Axis)
			bOnF := e.B.Sub(f.Anchor).Dot(f.Axis)
			ew := clearance.NewLinWindow(aOnF, bOnF)
			lo := math.Max(ew.Lo, f.ZWin.Lo)
			hi := math.Min(ew.Hi, f.ZWin.Hi)
			z := (lo + hi) / 2
			if lo > hi {
				z = math.Max(ew.Lo, math.Min(ew.Hi, (f.ZWin.Lo+f.ZWin.Hi)/2))
			}
			axPt := f.Anchor.Add(f.Axis.Scale(z))
			pe := clearance.LinePoint(e.A, u, axPt)
			d := clearance.PointLineDist(e.A, f.Anchor, proofarith.DyVec(f.Axis)).
				Widen(clearance.DirCharge([]r3.Vec{f.Axis}, []r3.Vec{e.A, f.Anchor}))
			crits = []clearance.SpineCrit{clearance.CritOf(d, pe, clearance.LinePoint(f.Anchor, f.Axis, pe))}
		case clearance.DegNo:
			d := clearance.LineLineDist(e.A, seg, f.Anchor, proofarith.DyVec(f.Axis)).
				Widen(clearance.DirCharge([]r3.Vec{f.Axis}, []r3.Vec{e.A, e.B, f.Anchor}))
			cs, okp := k.lineLinePerp(e.A, u, f.Anchor, f.Axis, d)
			if !okp {
				sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
				return
			}
			crits = []clearance.SpineCrit{cs}
		default:
			sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
			return
		}
	default:
		cp := spine.CircleParam{
			C: [3]float64{f.Anchor.X, f.Anchor.Y, f.Anchor.Z},
			U: [3]float64{f.RefU.X, f.RefU.Y, f.RefU.Z},
			V: [3]float64{f.RefV.X, f.RefV.Y, f.RefV.Z},
			R: f.Major,
		}
		var okc bool
		// The bracket feet come back as (line foot, spine point) — exactly
		// the (edge point, spine foot) order the emit helper reads.
		crits, okc = k.lineCircleBracketCrits(cp, f.Anchor, f.RefU, f.RefV, e.A, u)
		if !okc {
			sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
			return
		}
	}
	minLo, maxHi := math.Inf(1), math.Inf(-1)
	for _, c := range crits {
		minLo = math.Min(minLo, c.Lo)
		maxHi = math.Max(maxHi, c.Hi)
		k.feOffsetEmit(sink, f, c.Fa, c.Fb, c.Lo, c.Hi, c.Exact, clearance.LineParamAdmit(e, c.Fa, k.tol))
	}
	if !k.feCrossingExcluded(f, e, minLo, maxHi) {
		sink.Unsure = true
	}
}

func (k *Kernel) lineLinePerp(a, u, b, v r3.Vec, d clearance.Dist) (clearance.SpineCrit, bool) {
	e := k.spineEngine()
	return e.LineLinePerp(a, u, b, v, d)
}

// circleOffsetFE: a circular edge against a cylinder, sphere or torus face —
// circle × point (CF), circle × axis (P4, with the perpendicular-plane and
// coaxial cases closed form), circle × spine circle (P8).
func (k *Kernel) circleOffsetFE(f *clearance.CFace, e *clearance.CEdge, sink *clearance.CellSink) {
	var crits []clearance.SpineCrit
	switch clearance.SpineOf(f) {
	case 0:
		cs, ok := k.pointCircleCrits(f.Anchor, e.Center, e.Axis, e.RefU, e.RefV, e.Radius, e.Ang)
		if !ok {
			k.windowedCircleOrCoarse(f, e, sink)
			return
		}
		for i := range cs {
			cs[i].Fa, cs[i].Fb = cs[i].Fb, cs[i].Fa // (edge point, spine foot)
		}
		crits = cs
	case 1:
		switch k.oracle().Parallel(e.Axis, f.Axis) {
		case clearance.DegYes:
			// The circle's plane is EXACTLY perpendicular to the axis:
			// in-plane point-to-circle geometry, closed form.
			switch k.oracle().OnAxis(e.Center, f.Anchor, f.Axis) {
			case clearance.DegYes:
				// Coaxial: constant distance — the peg-in-hole cap edge.
				th := 0.0
				if !e.Ang.Full {
					th = (e.Ang.Lo + e.Ang.Hi) / 2
				}
				pe := e.At(th)
				// Every point of a circle about the axis line itself lies its
				// radius from it.
				d := clearance.PointDist(e.Radius).
					Widen(clearance.DirCharge([]r3.Vec{e.Axis, f.Axis}, []r3.Vec{e.Center, f.Anchor}, e.Radius))
				crits = []clearance.SpineCrit{clearance.CritOf(d, pe, clearance.LinePoint(f.Anchor, f.Axis, pe))}
			case clearance.DegNo:
				rel := e.Center.Sub(f.Anchor)
				perp := rel.Sub(f.Axis.Scale(rel.Dot(f.Axis)))
				dir, okd := perp.Normalize()
				if !okd {
					sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
					return
				}
				near := clearance.AngleOf(e, dir.Scale(-1))
				far := clearance.AngleOf(e, dir)
				// In the circle's own plane the axis is one point ρ from the
				// centre: the near point reads |ρ − r|, the far one ρ + r.
				rho := clearance.PointLineDist(e.Center, f.Anchor, proofarith.DyVec(f.Axis))
				charge := clearance.DirCharge([]r3.Vec{e.Axis, f.Axis}, []r3.Vec{e.Center, f.Anchor}, e.Radius)
				dists := []clearance.Dist{rho.Sub(e.Radius).Abs().Widen(charge), rho.Add(e.Radius).Widen(charge)}
				for i, th := range []float64{near, far} {
					pe := e.At(th)
					crits = append(crits, clearance.CritOf(dists[i], pe, clearance.LinePoint(f.Anchor, f.Axis, pe)))
				}
			default:
				k.windowedCircleOrCoarse(f, e, sink)
				return
			}
		case clearance.DegNo:
			cp := spine.CircleParam{
				C: [3]float64{e.Center.X, e.Center.Y, e.Center.Z},
				U: [3]float64{e.RefU.X, e.RefU.Y, e.RefU.Z},
				V: [3]float64{e.RefV.X, e.RefV.Y, e.RefV.Z},
				R: e.Radius,
			}
			cs, ok := k.lineCircleBracketCrits(cp, e.Center, e.RefU, e.RefV, f.Anchor, f.Axis)
			if !ok {
				sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
				return
			}
			for i := range cs {
				cs[i].Fa, cs[i].Fb = cs[i].Fb, cs[i].Fa // (edge point, axis foot)
			}
			crits = cs
		default:
			k.windowedCircleOrCoarse(f, e, sink)
			return
		}
	default:
		ef := &clearance.CFace{Kind: clearance.CkTorus, Anchor: e.Center, Axis: e.Axis, RefU: e.RefU, RefV: e.RefV, Major: e.Radius}
		cs, ok := k.circleCircleCrits(ef, f)
		if !ok {
			sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
			return
		}
		crits = cs
	}
	minLo, maxHi := math.Inf(1), math.Inf(-1)
	for _, c := range crits {
		minLo = math.Min(minLo, c.Lo)
		maxHi = math.Max(maxHi, c.Hi)
		th := clearance.AngleOf(e, c.Fa.Sub(e.Center))
		k.feOffsetEmit(sink, f, c.Fa, c.Fb, c.Lo, c.Hi, c.Exact, clearance.CircleAngleAdmit(e, th, k.tol+(c.Hi-c.Lo)))
	}
	if !k.feCrossingExcluded(f, e, minLo, maxHi) {
		sink.Unsure = true
	}
}

// windowedCircleOrCoarse answers a circular edge against a sphere or cylinder
// face whose coaxiality the oracle cannot decide: the coarse enclosure,
// tightened by the windowed reading below when it certifies. The reading
// never replaces the enclosure: an edge axially outside the face's trim
// admits no witness, and the coarse box distance can prove more.
func (k *Kernel) windowedCircleOrCoarse(f *clearance.CFace, e *clearance.CEdge, sink *clearance.CellSink) {
	if lo, hi, ok := k.windowedCircleFE(f, e); ok {
		sink.CoarseWith(lo, hi, f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
		return
	}
	sink.Coarse(f.Box, e.Box, f.Witnesses(k.tol), e.Witnesses(k.tol))
}

// windowedCircleFE is the edge tier's twin of the windowed nested cell
// (agent-docs/clearance-design.md §4): a circular edge of radius ρ about centre c
// with unit axis n, against a sphere or cylinder face of radius r whose spine
// the oracle can place neither on the circle's axis nor provably off it — the
// bore's rim against a pin a rounding error off concentric. Every point of the
// circle is c + ρ·u for a unit u ⊥ n, so its distance to the face's spine lies
// in a band read from c alone:
//
//   - a point spine s: |p − s| differs by at most δ = dist(s, axis of the
//     circle) from |p − s'|, s' the foot of s on that axis, and |p − s'| is
//     the constant D = √(ρ² + h²), h the axial offset of s' from c;
//   - a line spine of unit direction a: dist(p, line) = |P(c − a₀) + ρ·P(u)|,
//     P the projection off a, so it lies in [ρ·cos α − δ, ρ + δ] with
//     δ = dist(c, line) and sin α ≤ |n × a|, since |u·a| ≤ sin α
//     (circleAxisBand).
//
// When the band clears r by more than tol on one side the whole edge lies
// strictly outside (or inside) the face's carrier: the two never meet, and
// every point pair is at least the band's distance from r apart. Each end of
// the band carries the charge windowedNested makes, AnalyticRoundBound over
// an envelope of every coordinate and radius read. The upper bound is the
// nearest admitted witness pair: an edge point at each azimuth of a uniform
// set and the edge's own window, and its radial image on the face's carrier,
// +Inf when none is admitted. ok is false when the band does not clear r.
func (k *Kernel) windowedCircleFE(f *clearance.CFace, e *clearance.CEdge) (float64, float64, bool) {
	spine := clearance.SpineOf(f)
	if spine > 1 {
		return 0, 0, false
	}
	rho, r := e.Radius, f.Radius
	charge := proofbound.AnalyticRoundBound(proofbound.AbsSumUpper(
		proofbound.VecMaxAbs(e.Center), proofbound.VecMaxAbs(f.Anchor), rho, r))
	var dLo, dHi float64
	if spine == 0 {
		rel := f.Anchor.Sub(e.Center)
		h := rel.Dot(e.Axis)
		delta := rel.Sub(e.Axis.Scale(h)).Len()
		d := math.Sqrt(rho*rho + h*h)
		dLo, dHi = d-delta, d+delta
	} else {
		dLo, dHi = circleAxisBand(rho, clearance.PointSpineDist(e.Center, f), clearance.TiltSine(e.Axis, f.Axis))
	}
	dLo, dHi = freeform.DownRound(dLo-charge), proofbound.AbsSumUpper(dHi, charge)
	var lo float64
	switch {
	case freeform.DownRound(dLo-r) > k.tol:
		lo = freeform.DownRound(dLo - r)
	case freeform.DownRound(r-dHi) > k.tol:
		lo = freeform.DownRound(r - dHi)
	default:
		return 0, 0, false
	}
	if proofbound.IsNonFinite(lo) {
		return 0, 0, false
	}
	const uniform = 16
	angles := make([]float64, 0, uniform+3)
	for i := range uniform {
		angles = append(angles, 2*math.Pi*float64(i)/uniform)
	}
	if !e.Ang.Full {
		angles = append(angles, e.Ang.Lo, (e.Ang.Lo+e.Ang.Hi)/2, e.Ang.Hi)
	}
	best := math.Inf(1)
	for _, th := range angles {
		if clearance.CircleAngleAdmit(e, th, k.tol) != 1 {
			continue
		}
		s, c := math.Sincos(th)
		radial, ok := e.RefU.Scale(c).Add(e.RefV.Scale(s)).Normalize()
		if !ok {
			continue
		}
		pe := e.Center.Add(radial.Scale(rho))
		_, foot := clearance.SpineDistOf(f, pe)
		out, ok := pe.Sub(foot).Normalize()
		if !ok {
			continue
		}
		q := foot.Add(out.Scale(r))
		if f.AdmitPoint(q, k.tol) == 1 {
			best = math.Min(best, pe.Sub(q).Len())
		}
	}
	if math.IsInf(best, 1) {
		return lo, best, true
	}
	return lo, proofbound.AbsSumUpper(best, charge), true
}

// EdgeEdge dispatches one edge pair through §4's curve tiers.
func (k *Kernel) EdgeEdge(ea, eb *clearance.CEdge, sink *clearance.CellSink) {
	switch {
	case ea.Line && eb.Line:
		k.lineLineEE(ea, eb, sink)
	case ea.Line:
		k.lineCircleEE(ea, eb, sink)
	case eb.Line:
		k.lineCircleEE(eb, ea, sink)
	default:
		k.circleCircleEE(ea, eb, sink)
	}
}

// lineLineEE: parallel segments carry a constant family represented at the
// overlap midpoint; otherwise the single common perpendicular.
func (k *Kernel) lineLineEE(ea, eb *clearance.CEdge, sink *clearance.CellSink) {
	da := ea.B.Sub(ea.A)
	db := eb.B.Sub(eb.A)
	ua, oka := da.Normalize()
	ub, okb := db.Normalize()
	if !oka || !okb {
		return
	}
	segA, okA := clearance.SegDir(ea.A, ea.B)
	segB, okB := clearance.SegDir(eb.A, eb.B)
	if !okA || !okB {
		return
	}
	switch k.oracle().ParallelSegs(ea.A, ea.B, eb.A, eb.B) {
	case clearance.DegYes:
		// EXACTLY parallel: the constant family over the overlap of eb's
		// parameter range projected onto ea.
		p0 := eb.A.Sub(ea.A).Dot(ua)
		p1 := eb.B.Sub(ea.A).Dot(ua)
		w := clearance.NewLinWindow(p0, p1)
		lo := math.Max(0, w.Lo)
		hi := math.Min(da.Len(), w.Hi)
		if hi-lo <= k.tol {
			return // endpoint tiers hold the minimum
		}
		t := (lo + hi) / 2
		pa := ea.A.Add(ua.Scale(t))
		pb := clearance.LinePoint(eb.A, ub, pa)
		// The family's value is the distance between the two exactly
		// parallel lines, read off eb's own end.
		sink.CandidateDist(k.tol, 1, clearance.PointLineDist(eb.A, ea.A, segA), pa, pb)
		return
	case clearance.DegUnknown:
		// A tilt too small to prove or disprove: the constant family is not
		// certifiable and the common perpendicular is not resolvable.
		if clearance.ClrBoxDist(ea.Box, eb.Box) > k.tol {
			return
		}
		if k.Beside {
			if clearance.SegmentsMeetAtEnds(ea.A, ea.B, eb.A, eb.B) {
				return
			}
			// Both segments hold the feet of the common perpendicular, so the lines' exact distance is taken.
			if d := clearance.LineLineDist(ea.A, segA, eb.A, segB); d.Lo > k.tol {
				sink.Contribs = append(sink.Contribs, clearance.GapContrib{Lo: d.Lo, Hi: d.Hi})
				return
			}
		}
		sink.Unsure = true
		return
	}
	// The feet do not depend on the distance, and the sink discards a
	// candidate whose foot leaves a segment before it reads the distance, so
	// the exact reading waits until both feet are known to be kept.
	c, ok := k.lineLinePerp(ea.A, ua, eb.A, ub, clearance.Dist{})
	if !ok {
		sink.Coarse(ea.Box, eb.Box, ea.Witnesses(k.tol), eb.Witnesses(k.tol))
		return
	}
	admit := clearance.AdmitState(clearance.LineParamAdmit(ea, c.Fa, k.tol), clearance.LineParamAdmit(eb, c.Fb, k.tol))
	if admit == -1 {
		return
	}
	c = clearance.CritOf(clearance.LineLineDist(ea.A, segA, eb.A, segB), c.Fa, c.Fb)
	sink.Candidate(k.tol, admit, c.Lo, c.Hi, c.Exact, c.Fa, c.Fb)
}

// parallelLineCircleCrits reads a segment parallel to the circle's plane in
// closed form. Where the segment's line crosses the circle, the crossing feet
// must both lie off the segment, so that the trim would discard them.
func (k *Kernel) parallelLineCircleCrits(el *clearance.CEdge, cp spine.CircleParam, ec *clearance.CEdge, u r3.Vec) ([]clearance.SpineCrit, bool) {
	crits, cross, ok := k.spineEngine().ParallelLineCircleCrits(cp, ec.Center, ec.RefU, ec.RefV, el.A, u)
	if !ok {
		return nil, false
	}
	for _, foot := range cross {
		if clearance.LineParamAdmit(el, foot, k.tol) != -1 {
			return nil, false
		}
	}
	return crits, true
}

// lineCircleEE: a segment parallel to the circle's axis or to its plane is
// closed form; the general case is the P4 bracket.
func (k *Kernel) lineCircleEE(el, ec *clearance.CEdge, sink *clearance.CellSink) {
	dir := el.B.Sub(el.A)
	u, ok := dir.Normalize()
	if !ok {
		return
	}
	switch k.oracle().ParallelSeg(el.A, el.B, ec.Axis) {
	case clearance.DegYes:
		// The segment is EXACTLY parallel to the circle's axis: in-plane
		// point-to-circle geometry, closed form.
		var ths []float64
		var dists []clearance.Dist
		charge := clearance.DirCharge([]r3.Vec{ec.Axis}, []r3.Vec{ec.Center, el.A}, ec.Radius)
		switch k.oracle().OnAxis(el.A, ec.Center, ec.Axis) {
		case clearance.DegYes:
			th := 0.0
			if !ec.Ang.Full {
				th = (ec.Ang.Lo + ec.Ang.Hi) / 2
			}
			// The segment lies on the axis: every circle point is its radius
			// from it.
			ths = []float64{th}
			dists = []clearance.Dist{clearance.PointDist(ec.Radius).Widen(charge)}
		case clearance.DegNo:
			rel := el.A.Sub(ec.Center)
			perp := rel.Sub(ec.Axis.Scale(rel.Dot(ec.Axis)))
			dirP, okd := perp.Normalize()
			if !okd {
				sink.Coarse(el.Box, ec.Box, el.Witnesses(k.tol), ec.Witnesses(k.tol))
				return
			}
			// In the circle's plane the segment is one point ρ from the
			// centre: the near point reads |ρ − r|, the far one ρ + r.
			segL, okL := clearance.SegDir(el.A, el.B)
			if !okL {
				return
			}
			rho := clearance.PointLineDist(ec.Center, el.A, segL)
			ths = []float64{clearance.AngleOf(ec, dirP), clearance.AngleOf(ec, dirP.Scale(-1))}
			dists = []clearance.Dist{rho.Sub(ec.Radius).Abs().Widen(charge), rho.Add(ec.Radius).Widen(charge)}
		default:
			sink.Coarse(el.Box, ec.Box, el.Witnesses(k.tol), ec.Witnesses(k.tol))
			return
		}
		for i, th := range ths {
			pc := ec.At(th)
			pl := clearance.LinePoint(el.A, u, pc)
			admit := clearance.AdmitState(clearance.CircleAngleAdmit(ec, th, k.tol), clearance.LineParamAdmit(el, pl, k.tol))
			sink.CandidateDist(k.tol, admit, dists[i], pl, pc)
		}
		return
	case clearance.DegUnknown:
		sink.Coarse(el.Box, ec.Box, el.Witnesses(k.tol), ec.Witnesses(k.tol))
		return
	}
	// The boxes of an arc and of a segment over it are as close as their planes,
	// however far the segment runs from the rim. The bound below reads that
	// distance too, so the search is left out where it cannot hold the minimum.
	if sink.Pruned(segmentCircleLower(el.A, el.B, ec)) {
		return
	}
	cp := spine.CircleParam{
		C: [3]float64{ec.Center.X, ec.Center.Y, ec.Center.Z},
		U: [3]float64{ec.RefU.X, ec.RefU.Y, ec.RefU.Z},
		V: [3]float64{ec.RefV.X, ec.RefV.Y, ec.RefV.Z},
		R: ec.Radius,
	}
	crits, ok := k.parallelLineCircleCrits(el, cp, ec, u)
	if !ok {
		crits, ok = k.lineCircleBracketCrits(cp, ec.Center, ec.RefU, ec.RefV, el.A, u)
	}
	if !ok {
		sink.Coarse(el.Box, ec.Box, el.Witnesses(k.tol), ec.Witnesses(k.tol))
		return
	}
	for _, c := range crits {
		th := clearance.AngleOf(ec, c.Fb.Sub(ec.Center))
		admit := clearance.AdmitState(clearance.LineParamAdmit(el, c.Fa, k.tol), clearance.CircleAngleAdmit(ec, th, k.tol+(c.Hi-c.Lo)))
		sink.Candidate(k.tol, admit, c.Lo, c.Hi, c.Exact, c.Fa, c.Fb)
	}
}

// segmentCircleLower bounds from below the distance from the segment a b to the
// circle of e. The height over the circle's plane is at least the lower of the
// two ends' heights where both ends lie on one side. Within the plane, a segment
// inside the circle is at least the radius less its farther end's distance from
// the axis, and one outside is at least its own distance from the axis less the
// radius. The two are square to each other. Each reading gives up the rounding
// of the coordinates, of the circle's float axis and of its reference axes. Where a product overflows
// the bound is zero.
func segmentCircleLower(a, b r3.Vec, e *clearance.CEdge) float64 {
	charge := clearance.EnvelopeCharge([]r3.Vec{e.Center, a, b}, e.Radius)
	ra, rb := a.Sub(e.Center), b.Sub(e.Center)
	// The search reads the arc as its centre plus the radius along its two held
	// reference axes. A placement that cancels a far drawing origin can leave
	// those axes off square, so the arc leaves the ideal circle by up to this.
	u, v := e.RefU, e.RefV
	off := math.Abs(u.Dot(e.Axis)) + math.Abs(v.Dot(e.Axis)) + math.Abs(u.Dot(u)-1) + math.Abs(v.Dot(v)-1) + math.Abs(u.Dot(v))
	charge += e.Radius*off + (e.Radius+ra.Len()+rb.Len())*math.Abs(e.Axis.Dot(e.Axis)-1)
	ha, hb := ra.Dot(e.Axis), rb.Dot(e.Axis)
	height := 0.0
	if (ha > 0) == (hb > 0) {
		height = math.Min(math.Abs(ha), math.Abs(hb))
	}
	qa, qb := ra.Sub(e.Axis.Scale(ha)), rb.Sub(e.Axis.Scale(hb))
	radial := e.Radius - math.Max(qa.Len(), qb.Len())
	if radial <= 0 {
		near := qa
		d := qb.Sub(qa)
		square, along := d.Dot(d), -qa.Dot(d)
		if proofbound.IsNonFinite(square) || proofbound.IsNonFinite(along) {
			return 0 // the nearest point is not readable
		}
		if square > 0 {
			near = qa.Add(d.Scale(math.Max(0, math.Min(1, along/square))))
		}
		radial = near.Len() - e.Radius
	}
	return math.Hypot(math.Max(0, height-charge), math.Max(0, radial-charge)) - charge
}

// PrincipalCircleEdgeGap proves the minimum over two complete circles whose
// axes are exactly vertical and whose centers differ along one horizontal
// principal axis. Their facing radial points attain the minimum. The points
// returned for the candidate are rounded representatives; the exact rational
// separation and directed square-root interval certify the distance.
func (k *Kernel) PrincipalCircleEdgeGap(ea, eb *clearance.CEdge, sink *clearance.CellSink) bool {
	if !ea.Ang.Full || !eb.Ang.Full || !proofbound.FiniteVec(ea.Center) || !proofbound.FiniteVec(eb.Center) ||
		proofbound.IsNonFinite(ea.Radius) || proofbound.IsNonFinite(eb.Radius) || ea.Radius <= 0 || eb.Radius <= 0 ||
		ea.Axis.X != 0 || ea.Axis.Y != 0 || math.Abs(ea.Axis.Z) != 1 ||
		eb.Axis.X != 0 || eb.Axis.Y != 0 || math.Abs(eb.Axis.Z) != 1 {
		return false
	}
	var offset big.Rat
	var radial r3.Vec
	switch {
	case ea.Center.Y == eb.Center.Y && ea.Center.X != eb.Center.X:
		offset.Sub(proofarith.FloatRat(eb.Center.X), proofarith.FloatRat(ea.Center.X))
		radial = r3.NewVec(1, 0, 0)
	case ea.Center.X == eb.Center.X && ea.Center.Y != eb.Center.Y:
		offset.Sub(proofarith.FloatRat(eb.Center.Y), proofarith.FloatRat(ea.Center.Y))
		radial = r3.NewVec(0, 1, 0)
	default:
		return false
	}
	sign := float64(offset.Sign())
	offset.Abs(&offset)
	gap := new(big.Rat).Sub(&offset, new(big.Rat).Add(proofarith.FloatRat(ea.Radius), proofarith.FloatRat(eb.Radius)))
	if gap.Sign() <= 0 {
		return false
	}
	dz := new(big.Rat).Sub(proofarith.FloatRat(ea.Center.Z), proofarith.FloatRat(eb.Center.Z))
	square := new(big.Rat).Mul(gap, gap)
	square.Add(square, new(big.Rat).Mul(dz, dz))
	lo, hi := proofbound.RatSqrtDown(square), proofbound.RatSqrtUp(square)
	if lo <= k.tol || proofbound.IsNonFinite(hi) {
		return false
	}
	pa := ea.Center.Add(radial.Scale(sign * ea.Radius))
	pb := eb.Center.Sub(radial.Scale(sign * eb.Radius))
	if !proofbound.FiniteVec(pa) || !proofbound.FiniteVec(pb) {
		return false
	}
	sink.Candidate(k.tol, 1, lo, hi, lo == hi, pa, pb)
	return true
}

// circleCircleEE: complete principal-axis exterior circles have a direct
// minimum; coaxial circles use their constant closed form; the rest use P8.
func (k *Kernel) circleCircleEE(ea, eb *clearance.CEdge, sink *clearance.CellSink) {
	if k.PrincipalCircleEdgeGap(ea, eb, sink) {
		return
	}
	fa := &clearance.CFace{Kind: clearance.CkTorus, Anchor: ea.Center, Axis: ea.Axis, RefU: ea.RefU, RefV: ea.RefV, Major: ea.Radius}
	fb := &clearance.CFace{Kind: clearance.CkTorus, Anchor: eb.Center, Axis: eb.Axis, RefU: eb.RefU, RefV: eb.RefV, Major: eb.Radius}
	crits, ok := k.circleCircleCrits(fa, fb)
	if !ok {
		// No closed form: the circle pair band tightens the coarse enclosure
		// when it clears the tolerance (agent-docs/clearance-band-design.md
		// §4.1).
		if lo, hi, ok := k.windowedCircleEE(ea, eb); ok {
			sink.CoarseWith(lo, hi, ea.Box, eb.Box, ea.Witnesses(k.tol), eb.Witnesses(k.tol))
			return
		}
		sink.Coarse(ea.Box, eb.Box, ea.Witnesses(k.tol), eb.Witnesses(k.tol))
		return
	}
	for _, c := range crits {
		tha := clearance.AngleOf(ea, c.Fa.Sub(ea.Center))
		thb := clearance.AngleOf(eb, c.Fb.Sub(eb.Center))
		admit := clearance.AdmitState(clearance.CircleAngleAdmit(ea, tha, k.tol+(c.Hi-c.Lo)), clearance.CircleAngleAdmit(eb, thb, k.tol+(c.Hi-c.Lo)))
		sink.Candidate(k.tol, admit, c.Lo, c.Hi, c.Exact, c.Fa, c.Fb)
	}
}
