package draftrecord

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cornerfamily"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file builds and measures a draft body whose section holds a corner
// where a line meets an arc at an angle (agent-docs/modify-design.md Part D
// §15). Its walls are the planes and cones of any draft body; the edge above
// such a corner is a parabola, which the straight-ruled band of build.go cannot
// hold, so the body has a payload of its own.

// ConicPayload is the record of a draft body with parabolic corner edges. It
// states the same inputs as Payload; draft.Far, D and FarDelta are filled by
// the build. It is a separate type so that no reader of a straight-ruled draft
// band mistakes it for one.
type ConicPayload struct {
	draft Payload
}

// Transform is the accumulated rigid placement.
func (cp ConicPayload) Transform() r3.Transform { return cp.draft.Xform }

// Placed re-evaluates the same record under the composed motion.
func (cp ConicPayload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	cp.draft.Xform = composed
	return Build(ctx, env, cp.draft)
}

// SurveyClass names the payload class a staged survey diagnostic reports.
func (ConicPayload) SurveyClass() string { return "conicDraftPayload" }

// AxialDelta is the larger sweep-level displacement.
func (cp ConicPayload) AxialDelta() float64 { return cp.draft.AxialDelta() }

// MoverRecordRadius bounds every point of the body from its record: the
// offset sections nest between the near and the far one.
func (cp ConicPayload) MoverRecordRadius() float64 { return cp.draft.MoverRecordRadius() }

// CapPrisms is the near and far sections as zero-height prisms.
func (cp ConicPayload) CapPrisms() ([]prismrecord.Payload, float64) { return cp.draft.CapPrisms() }

// ExtentAlong is the through-all stop's reading of the body.
func (cp ConicPayload) ExtentAlong(g r3.Vec) (float64, float64, float64, error) {
	family, d, t, err := cp.analysis(context.Background())
	if err != nil {
		return 0, 0, 0, err
	}
	return conicExtent(context.Background(), cp.draft, family, d, t, g)
}

// analysis re-derives the corners, the offset amount's enclosure d and the
// taper's tangent t from the record.
func (cp ConicPayload) analysis(ctx context.Context) (*cornerfamily.Family, iv, iv, error) {
	family, ok, err := analyzeConic(proofbound.NewWorkBudget(ctx), cp.draft.Profile, freeform.NewFreeformWork())
	if err == nil && !ok {
		err = errConicUnbounded
	}
	if err != nil {
		return nil, iv{}, iv{}, err
	}
	d, t, err := conicAmount(cp.draft)
	return family, d, t, err
}

// conicAmount encloses the offset amount d and the taper's tangent.
func conicAmount(dp Payload) (iv, iv, error) {
	d := proofbound.IntervalWiden(ivF(dp.D), new(big.Rat).SetFloat64(dp.DDelta))
	t, ok := proofbound.RadTanSpan(proofbound.IntervalWiden(ivF(dp.Taper), new(big.Rat).SetFloat64(dp.TaperDelta)))
	if !ok || (!above(t) && !below(t)) {
		return iv{}, iv{}, errOffsetUnbounded
	}
	return d, cornerfamily.Trim(t), nil
}

// conicExtent is the body's extent along g: the two end sections, and the
// vertex of each parabolic edge where it lies inside the edge.
func conicExtent(ctx context.Context, dp Payload, family *cornerfamily.Family, d, t iv, g r3.Vec) (float64, float64, float64, error) {
	nearZ, _, farZ, _ := dp.Levels()
	ends, _ := dp.CapPrisms()
	ends[1].SectionDelta = dp.FarDelta
	ends[0].Z0Delta, ends[0].Z1Delta = dp.AxialDelta(), dp.AxialDelta()
	ends[1].Z0Delta, ends[1].Z1Delta = dp.AxialDelta(), dp.AxialDelta()
	lo, hi, bound := math.Inf(1), math.Inf(-1), 0.0
	for _, end := range ends {
		l, h, b, err := end.ExtentBoundedAlong(ctx, g, freeform.NewFreeformWork(), nil)
		if err != nil {
			return 0, 0, 0, err
		}
		lo, hi, bound = math.Min(lo, l), math.Max(hi, h), math.Max(bound, b)
	}
	pl := prismrecord.Payload{Frame: dp.Frame, Xform: dp.Xform}
	gu, gv, gz := pl.Dir(1, 0, 0).Dot(g), pl.Dir(0, 1, 0).Dot(g), pl.Dir(0, 0, 1).Dot(g)
	dir := math.Copysign(1, farZ-nearZ)
	rise, err := quo(ivF(dir), t)
	if err != nil {
		return 0, 0, 0, err
	}
	for li := range family.Loops {
		for i := range family.Loops[li].Corners {
			turns, err := family.Loops[li].Corners[i].Turns(ivF(gu), ivF(gv), mul(ivF(gz), rise), d)
			if err != nil {
				return 0, 0, 0, conicError(err)
			}
			if len(turns) == 0 {
				continue
			}
			at := turns[0]
			u := proofbound.MeasuredScalar(floatOf(at[0]), errorOf(at[0]))
			v := proofbound.MeasuredScalar(floatOf(at[1]), errorOf(at[1]))
			zl := mul(at[2], rise)
			z := proofbound.BoundedAdd(proofbound.MeasuredScalar(nearZ, dp.AxialDelta()),
				proofbound.MeasuredScalar(floatOf(zl), errorOf(zl)))
			p := pl.Point(u.Value, v.Value, z.Value).Dot(g)
			b := pl.PointBound(u, v, z)
			lo, hi, bound = math.Min(lo, p), math.Max(hi, p), math.Max(bound, b)
		}
	}
	return lo, hi, bound, nil
}

// buildConic runs the gates and builds the body (agent-docs/modify-design.md
// Part D §15). dp already carries D and DDelta.
func buildConic(ctx context.Context, env topo.Env, dp Payload, family *cornerfamily.Family) (*topo.Body, error) {
	budget := proofbound.NewWorkBudget(ctx)
	d, tan, err := conicAmount(dp)
	if err != nil {
		return nil, err
	}
	lo, hi := new(big.Rat), d.Hi
	if d.Lo.Sign() < 0 {
		lo, hi = d.Lo, new(big.Rat)
	}
	if err := family.RequireWalls(budget, lo, hi, 24); err != nil {
		return nil, conicError(err)
	}
	// The audit runs at the held amount and at the far end of its span, as
	// stages 5 and 6 do for a straight-ruled draft.
	top := proofbound.AbsSumUpper(math.Abs(dp.D), dp.DDelta)
	for _, at := range []float64{math.Copysign(top, dp.D), dp.D} {
		far, delta, err := family.Section(ivF(at))
		if err != nil {
			return nil, conicError(err)
		}
		if err := offset2d.AuditOffsetSectionBudget(budget, dp.Profile, far); err != nil {
			return nil, offset2d.DraftAuditError(err)
		}
		dp.Far, dp.FarDelta = far, delta
	}
	// The rounded far corners stand within FarDelta of the amounts d spans.
	for li := range family.Loops {
		for i := range family.Loops[li].Corners {
			p, err := family.Loops[li].Corners[i].At(d)
			if err != nil {
				return nil, conicError(err)
			}
			dp.FarDelta = math.Max(dp.FarDelta, proofbound.UpRound(math.Hypot(errorOf(p[0]), errorOf(p[1]))))
		}
	}
	return assembleConic(ctx, env, dp, family, d, tan)
}

func assembleConic(ctx context.Context, env topo.Env, dp Payload, family *cornerfamily.Family, d, tan iv) (*topo.Body, error) {
	height := dp.height()
	nearZ, nearDelta, farZ, _ := dp.Levels()
	farDelta := dp.Z1Delta
	if !dp.NearStart {
		farDelta = dp.Z0Delta
	}
	sine, err := root(add(ivQ(1, 1), sq(tan)))
	if err != nil {
		return nil, err
	}
	sine, err = quo(tan, sine)
	if err != nil {
		return nil, err
	}
	reading, err := readConic(proofbound.NewWorkBudget(ctx), family, d, false)
	if err != nil {
		return nil, err
	}
	near, err := readConic(proofbound.NewWorkBudget(ctx), family, ivQ(0, 1), true)
	if err != nil {
		return nil, err
	}
	a0 := near.FarArea
	gap, perimeter, walkCount, err := family.JunctionGap()
	if err != nil {
		return nil, conicError(err)
	}
	gapArea := proofbound.SectionDisplacementArea(gap, walkCount, perimeter)

	ref := env.Ref
	body := env.Alloc.NewBody()
	body.Solid = true
	body.Origin = provenance.Ref{Producer: ref, Role: provenance.RoleBody}
	body.Doc = env.Doc
	pl := prismrecord.Payload{Frame: dp.Frame, Xform: dp.Xform, Z0: dp.Z0, Z1: dp.Z1, Z0Delta: dp.Z0Delta, Z1Delta: dp.Z1Delta}
	farRecords := append([]sectionrecord.LoopRecord{dp.Far.Outer}, dp.Far.Holes...)
	work := freeform.NewFreeformWork()

	var faces []*topo.Face
	var nearLoops, farLoops []*topo.Loop
	for li := range family.Loops {
		cl := &family.Loops[li]
		nearCo, err := prismrecord.RimLoop(ctx, env.Alloc, pl, li, cl.Record, nearZ, nearDelta, work)
		if err != nil {
			return nil, err
		}
		farCo, err := prismrecord.RimLoop(ctx, env.Alloc, pl, li, farRecords[li], farZ, farDelta, work)
		if err != nil {
			return nil, err
		}
		n := len(cl.Walks)
		if len(nearCo) != n || len(farCo) != n {
			return nil, fmt.Errorf(`%w: the far section of loop %d does not keep one wall per wall`, decaderr.ErrUnsupported, li)
		}
		for _, co := range farCo {
			co.Edge.LengthBound = proofbound.AbsSumUpper(co.Edge.LengthBound, proofbound.ProductUpper(8, dp.FarDelta))
		}
		ups := make([]*topo.Edge, len(cl.Corners))
		for i := range cl.Corners {
			bottom, topV := nearCo[i].Edge.Start, farCo[i].Edge.Start
			bottom.Bound = units.Millimeters(proofbound.AbsSumUpper(bottom.Bound.Base(), gap))
			topV.Bound = units.Millimeters(proofbound.AbsSumUpper(topV.Bound.Base(), dp.FarDelta, gap))
			edge, err := cornerEdge(env.Alloc, &cl.Corners[i], bottom, topV, height, d, tan)
			if err != nil {
				return nil, err
			}
			prev := cl.Walks[(i+n-1)%n]
			turn := float64(prev.TanOutU*cl.Walks[i].TanInV) - float64(prev.TanOutV*cl.Walks[i].TanInU)
			edge.Convex = turn > 0
			if cornerfamily.G1(prev.SideWalk, cl.Walks[i].SideWalk) {
				edge.Convex, edge.Tangent = false, true
			}
			ups[i] = edge
		}
		for i := range cl.Walks {
			w := &cl.Walks[i]
			origins, err := prismrecord.SideOrigins(ctx, ref, li, w.Segs)
			if err != nil {
				return nil, err
			}
			face, err := wallFace(env.Alloc, pl, body, origins, w, nearCo[i].Edge, farCo[i].Edge, ups, nearZ, farZ, dp.D)
			if err != nil {
				return nil, err
			}
			area, err := quo(reading.Lengths[li][i], sine)
			if err != nil {
				return nil, err
			}
			face.Area = floatOf(area)
			face.AreaBound = proofbound.AbsSumUpper(errorOf(area), proofbound.ProductUpper(gap, proofbound.AbsSumUpper(height.Value, w.Length)))
			face.NormalBound = capband.DenotedNormalAllow(proofbound.AbsSumUpper(dp.FarDelta, gap), dp.AxialDelta(), 0, height.Value, dp.D)
			faces = append(faces, face)
		}
		nearLoops = append(nearLoops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: li == 0, CoEdges: nearCo}))
		farLoops = append(farLoops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: li == 0, CoEdges: farCo}))
	}

	nearArea := proofbound.MeasuredScalar(floatOf(a0), proofbound.AbsSumUpper(errorOf(a0), gapArea))
	farArea := proofbound.MeasuredScalar(floatOf(reading.FarArea), proofbound.AbsSumUpper(errorOf(reading.FarArea), gapArea))
	startLoops, endLoops := farLoops, nearLoops
	startArea, endArea := farArea, nearArea
	if dp.NearStart {
		startLoops, endLoops, startArea, endArea = nearLoops, farLoops, nearArea, farArea
	}
	for _, c := range []struct {
		z, delta float64
		start    bool
		role     string
		loops    []*topo.Loop
		area     proofbound.BoundedScalar
	}{
		{dp.Z0, dp.Z0Delta, true, provenance.RoleCapStart, startLoops, startArea},
		{dp.Z1, dp.Z1Delta, false, provenance.RoleCapEnd, endLoops, endArea},
	} {
		frame, err := pl.CapFrame(c.z, c.start)
		if err != nil {
			return nil, err
		}
		face := topobuild.NewFace(env.Alloc, topo.Face{
			AxialDelta:    c.delta,
			HasAxialDelta: true,
			Surface:       surfacegeom.Plane{Frame: frame},
			CapRecord:     &topo.CapRecord{Frame: pl.Frame, Xform: pl.Xform, Z: c.z},
			Origins:       []provenance.Ref{{Producer: ref, Role: c.role}},
			Body:          body,
			Loops:         c.loops,
			Area:          c.area.Value,
			AreaBound:     c.area.Bound,
		})
		if err := topobuild.AttachFaceLoops(ctx, []*topo.Face{face}); err != nil {
			return nil, err
		}
		faces = append(faces, face)
	}
	shell := env.Alloc.NewFaceShell()
	shell.Faces = faces
	lump := env.Alloc.NewLump()
	lump.Shells = []*topo.FaceShell{shell}
	body.Lumps = []*topo.Lump{lump}

	// Volume and moments: z = t/tan α, so dz = dt/tan α.
	volume, err := quo(reading.Area, tan)
	if err != nil {
		return nil, err
	}
	volumeCharge := proofbound.ProductUpper(gapArea, proofbound.AbsSumUpper(height.Value, height.Bound))
	v := proofbound.MeasuredScalar(floatOf(volume), proofbound.AbsSumUpper(errorOf(volume), volumeCharge))
	if !(v.Value > v.Bound) {
		return nil, fmt.Errorf(`%w: this evaluator cannot prove the drafted body encloses a positive volume`, decaderr.ErrUnsupported)
	}
	body.Volume = measurement.Measurement{
		Value: units.CubicMillimeters(v.Value), Exactness: measurement.ExactnessOf(v.Bound), Bound: units.CubicMillimeters(v.Bound),
	}
	lateral, err := quo(sub(a0, reading.FarArea), sine)
	if err != nil {
		return nil, err
	}
	slantCharge := proofbound.ProductUpper(gap, proofbound.AbsSumUpper(perimeter, proofbound.ProductUpper(float64(walkCount), height.Value)))
	total := proofbound.BoundedAdd(proofbound.BoundedAdd(nearArea, farArea),
		proofbound.MeasuredScalar(floatOf(lateral), proofbound.AbsSumUpper(errorOf(lateral), slantCharge)))
	body.Area = measurement.Measurement{
		Value: units.SquareMillimeters(total.Value), Exactness: measurement.ExactnessOf(total.Bound), Bound: units.SquareMillimeters(total.Bound),
	}

	var box measurement.Box
	var minC, maxC [3]float64
	bound := 0.0
	for i, axis := range []r3.Vec{r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0), r3.NewVec(0, 0, 1)} {
		lo, hi, b, err := conicExtent(ctx, dp, family, d, tan, axis)
		if err != nil {
			return nil, err
		}
		minC[i], maxC[i], bound = lo, hi, math.Max(bound, proofbound.AbsSumUpper(b, gap))
	}
	box = measurement.Box{
		Min: r3.NewVec(minC[0], minC[1], minC[2]), Max: r3.NewVec(maxC[0], maxC[1], maxC[2]),
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound),
	}
	body.Bounds = box

	coordinate := func(moment iv, scale iv) (proofbound.BoundedScalar, error) {
		den := mul(reading.Area, scale)
		c, err := quo(moment, den)
		if err != nil {
			return proofbound.BoundedScalar{}, err
		}
		charge := proofbound.ProductUpper(volumeCharge, proofbound.DivUpper(proofbound.AbsSumUpper(perimeter, height.Value), v.Value-v.Bound))
		return proofbound.MeasuredScalar(floatOf(c), proofbound.AbsSumUpper(errorOf(c), charge)), nil
	}
	cu, err := coordinate(reading.Mu, ivQ(1, 1))
	if err != nil {
		return nil, err
	}
	cv, err := coordinate(reading.Mv, ivQ(1, 1))
	if err != nil {
		return nil, err
	}
	rise, err := coordinate(reading.AreaT, tan)
	if err != nil {
		return nil, err
	}
	if !dp.NearStart {
		rise.Value = -rise.Value
	}
	cz := proofbound.BoundedAdd(proofbound.MeasuredScalar(nearZ, nearDelta), rise)
	centroid := pl.Point(cu.Value, cv.Value, cz.Value)
	centroidBound := pl.PointBound(cu, cv, cz)
	body.Centroid = measurement.VecMeasurement{
		Value: centroid, Exactness: measurement.ExactnessOf(centroidBound), Bound: units.Millimeters(centroidBound),
	}
	if err := prismrecord.ChargeMap(body, dp.Frame, dp.Xform); err != nil {
		return nil, err
	}
	if err := topobuild.ValidateAnalyticMeasurements(body); err != nil {
		return nil, err
	}
	body.Payload = ConicPayload{draft: dp}
	return body, nil
}

// wallFace is one wall: a plane above a line, a cone above an arc, between
// its near edge, its far edge and the two corner edges.
func wallFace(alloc topo.Alloc, pl prismrecord.Payload, body *topo.Body, origins []provenance.Ref, w *cornerfamily.Walk,
	nearEdge, farEdge *topo.Edge, ups []*topo.Edge, nearZ, farZ, d float64) (*topo.Face, error) {
	var loops []*topo.Loop
	edges := []*topo.Edge{nearEdge, farEdge}
	if w.From < 0 {
		loops = []*topo.Loop{
			topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{{Edge: nearEdge, Forward: true}}}),
			topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{{Edge: farEdge, Forward: false}}}),
		}
	} else {
		loops = []*topo.Loop{topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
			{Edge: nearEdge, Forward: true}, {Edge: ups[w.To], Forward: true},
			{Edge: farEdge, Forward: false}, {Edge: ups[w.From], Forward: false},
		}})}
		edges = append(edges, ups[w.To], ups[w.From])
	}
	face := topobuild.NewFace(alloc, topo.Face{Origins: origins, Body: body, Loops: loops})
	var sample r3.Vec
	var refU, refV float64
	if w.IsCircular() {
		far, ok := offset2d.OffsetRadius(w.SideWalk, 1, d, offset2d.ShellTol)
		if !ok {
			return nil, errConicRange
		}
		face.Surface = capblend.ConeSurface(pl, w.CU, w.CV, w.Radius, far, nearZ, farZ)
		u, v := w.StartU, w.StartV
		if w.From < 0 {
			u, v = w.CU+w.Radius, w.CV
		}
		sample = pl.Point(u, v, nearZ)
		refU, refV = (u-w.CU)*float64(w.Sigma), (v-w.CV)*float64(w.Sigma)
	} else {
		plane, err := capblend.PlaneFromThree(nearEdge.Start.Position, nearEdge.End.Position, farEdge.Start.Position)
		if err != nil {
			return nil, err
		}
		face.Surface = plane
		sample = nearEdge.Start.Position
		refU, refV = -floatOf(w.N[0]), -floatOf(w.N[1])
	}
	if err := capblend.FixPatchOrientation(face, pl, sample, refU, refV, 0); err != nil {
		return nil, err
	}
	for _, e := range edges {
		e.Faces = append(e.Faces, face)
	}
	return face, nil
}

// cornerEdge is the edge above one corner: a straight segment, or a parabola
// with its arc length enclosed in closed form.
func cornerEdge(alloc topo.Alloc, c *cornerfamily.Corner, bottom, top *topo.Vertex, height proofbound.BoundedScalar, d, tan iv) (*topo.Edge, error) {
	edge := topobuild.NewEdge(alloc, topo.Edge{Curve: surfacegeom.Line3{}, Start: bottom, End: top})
	if !c.Curved() {
		edge.Length = top.Position.Sub(bottom.Position).Len()
		edge.LengthBound = proofbound.AbsSumUpper(bottom.Bound.Base(), top.Bound.Base(), height.Bound, proofbound.ProductUpper(4e-15, edge.Length))
		return edge, nil
	}
	rise, err := quo(ivQ(1, 1), tan)
	if err != nil {
		return nil, err
	}
	length, err := c.Length(d, rise)
	if err != nil {
		return nil, conicError(err)
	}
	edge.Curve = surfacegeom.NURBSCurve{}
	edge.Length = floatOf(length)
	edge.LengthBound = proofbound.AbsSumUpper(errorOf(length), bottom.Bound.Base(), top.Bound.Base())
	return edge, nil
}
