package runchamfer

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

// This file builds the body. The straight part, from the level the bevel leaves
// the walls at to the other cap, is the prism builder's own. The chamfered cap
// is replaced: a bevel below each moving wall, each other wall carried on down to
// the cap and trimmed by the corner curves, and a cap on the section at d.

// readings are the section's integrals and how far the held walls may part.
type readings struct {
	near, all cornerfamily.Reading // the section at 0, and the readings over 0 to d
	gap       float64              // how far the held walls may part at a corner
	perimeter float64
	walls     int
}

// solid is the record's family with the readings a build takes from it. The
// family remembers its last evaluations, so each caller resolves its own.
type solid struct {
	family *cornerfamily.Family
	d      cornerfamily.IV
	levels levels
	*readings
}

func (p Payload) solid(ctx context.Context) (solid, error) {
	budget := proofbound.NewWorkBudget(ctx)
	s := solid{d: cornerfamily.F(p.D), levels: p.levels(), readings: p.read}
	var err error
	if s.family, err = p.family(budget); err != nil || s.readings != nil {
		return s, err
	}
	s.readings, err = integrate(budget, s.family, s.d)
	return s, err
}

func integrate(budget *proofbound.WorkBudget, family *cornerfamily.Family, d cornerfamily.IV) (*readings, error) {
	var r readings
	var err error
	if r.near, err = family.Read(budget, cornerfamily.Q(0, 1), true); err != nil {
		return nil, err
	}
	if r.all, err = family.Read(budget, d, false); err != nil {
		return nil, err
	}
	gap, perimeter, walls, err := family.JunctionGap()
	if err != nil {
		return nil, err
	}
	slack, err := family.TangentSlack(d)
	if err != nil {
		return nil, err
	}
	r.gap, r.perimeter, r.walls = proofbound.AbsSumUpper(gap, slack), perimeter, walls
	return &r, nil
}

// scalar is the float and proven error of an enclosure, widened by charge.
func scalar(a cornerfamily.IV, charge float64) proofbound.BoundedScalar {
	return proofbound.MeasuredScalar(cornerfamily.FloatOf(a), proofbound.AbsSumUpper(cornerfamily.ErrorOf(a), charge))
}

// level is a level's float with the distance it stands from the exact level.
func level(q *big.Rat) (float64, float64) {
	iv := proofbound.PointInterval(q)
	return cornerfamily.FloatOf(iv), cornerfamily.ErrorOf(iv)
}

// lengthPieces encloses a hyperbolic corner edge's length to within its chords,
// about a millionth of it.
const lengthPieces = 16

// wall is one wall's faces and edges while the body is put together.
type wall struct {
	face      *topo.Face // the prism's wall face
	near, cut *topo.Edge // its edge at the wall level, and at the chamfered cap
}

// Build constructs the body of the record.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	s, err := p.solid(ctx)
	if err != nil {
		return nil, err
	}
	p.read = s.readings
	zd, zdDelta := level(s.levels.wall)
	zc, _ := level(s.levels.cap)
	straight := p.Prism
	if p.Start {
		straight.Z0, straight.Z0Delta, straight.Z0Denoted = zd, zdDelta, (prismrecord.Payload{}).Z0Denoted
	} else {
		straight.Z1, straight.Z1Delta, straight.Z1Denoted = zd, zdDelta, (prismrecord.Payload{}).Z1Denoted
	}
	prism, err := prismrecord.Build(ctx, env, straight, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	far, farDelta, err := s.family.Section(s.d)
	if err != nil {
		return nil, err
	}
	farDelta = proofbound.AbsSumUpper(farDelta, s.gap)
	farRecords := append([]sectionrecord.LoopRecord{far.Outer}, far.Holes...)

	body := env.Alloc.NewBody()
	body.Solid = true
	body.Doc = env.Doc
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	// The first build takes the last of the identities the chamfer reserves. A
	// placement takes one of its own, and the bevels keep theirs.
	if p.bevel == 0 {
		body.Origin.Producer = env.Ref + provenance.Producer(max(p.Span, 1)-1)
		p.bevel = body.Origin.Producer
	}
	byRole := topobuild.FacesByRole(prism)
	oldCap, farCap := byRole[provenance.RoleCapStart], byRole[provenance.RoleCapEnd]
	capOrigins, farOrigins, matSign := p.capStart, p.capEnd, 1.0
	if !p.Start {
		oldCap, farCap = farCap, oldCap
		capOrigins, farOrigins, matSign = p.capEnd, p.capStart, -1
	}
	if oldCap == nil || farCap == nil {
		return nil, fmt.Errorf(`%w: the straight part of a chamfer carries no caps`, decaderr.ErrDegenerate)
	}
	pl := prismrecord.Payload{Frame: p.Prism.Frame, Xform: p.Prism.Xform}
	work := freeform.NewFreeformWork()
	var faces []*topo.Face
	var capLoops []*topo.Loop
	var capEdges [][]topo.CoEdge
	root2, err := cornerfamily.Root(cornerfamily.Q(2, 1))
	if err != nil {
		return nil, err
	}

	for li := range s.family.Loops {
		cl := &s.family.Loops[li]
		n := len(cl.Walks)
		cut, err := prismrecord.RimLoop(ctx, env.Alloc, pl, li, farRecords[li], zc, 0, work)
		if err != nil {
			return nil, err
		}
		if len(cut) != n {
			return nil, fmt.Errorf(`%w: the section at the chamfered cap does not keep one wall per wall`, decaderr.ErrUnsupported)
		}
		walls := make([]wall, n)
		verticals := make([]*topo.Edge, n)
		for i := range cl.Walks {
			w := &cl.Walks[i]
			f := byRole[fmt.Sprintf("side(%d,%d)", li, w.Segs[0])]
			if f == nil {
				return nil, fmt.Errorf(`%w: the straight part of a chamfer is missing a wall`, decaderr.ErrDegenerate)
			}
			f.Body = body
			f.Origins = p.walls[li][i]
			at := 0
			if !p.Start {
				at = 1
			}
			walls[i] = wall{face: f, cut: cut[i].Edge}
			if w.From < 0 {
				walls[i].near = f.Loops[at].CoEdges[0].Edge
			} else {
				walls[i].near = f.Loops[0].CoEdges[2*at].Edge
				verticals[i] = f.Loops[0].CoEdges[3].Edge
			}
			cut[i].Edge.LengthBound = proofbound.AbsSumUpper(cut[i].Edge.LengthBound, proofbound.ProductUpper(8, farDelta))
		}
		// Corners: a curve from the cap to the wall level where either wall
		// moves, and the upright edge carried down where neither does.
		ups := make([]*topo.Edge, n)
		for i := range cl.Corners {
			prev, cur := &cl.Walks[(i+n-1)%n], &cl.Walks[i]
			bottom := walls[i].cut.Start
			bottom.Bound = units.Millimeters(proofbound.AbsSumUpper(bottom.Bound.Base(), farDelta))
			if !prev.Moving && !cur.Moving {
				v := verticals[i]
				if p.Start {
					v.Start = bottom
				} else {
					v.End = bottom
				}
				total := proofbound.BoundedSub(p.Prism.Z1Scalar(), p.Prism.Z0Scalar())
				v.Length, v.LengthBound = total.Value, proofbound.AbsSumUpper(total.Bound, s.gap)
				continue
			}
			top := walls[i].near.Start
			top.Bound = units.Millimeters(proofbound.AbsSumUpper(top.Bound.Base(), s.gap))
			c := &cl.Corners[i]
			length, err := c.LengthIn(s.d, cornerfamily.Q(1, 1), lengthPieces)
			if err != nil {
				return nil, err
			}
			edge := topobuild.NewEdge(env.Alloc, topo.Edge{Curve: surfacegeom.Line3{}, Start: bottom, End: top})
			if c.Curved() {
				edge.Curve = surfacegeom.NURBSCurve{}
			}
			edge.Length = cornerfamily.FloatOf(length)
			edge.LengthBound = proofbound.AbsSumUpper(cornerfamily.ErrorOf(length), bottom.Bound.Base(), top.Bound.Base())
			turn := float64(prev.TanOutU*cur.TanInV) - float64(prev.TanOutV*cur.TanInU)
			edge.Convex = turn > 0
			if cornerfamily.G1(prev.SideWalk, cur.SideWalk) {
				edge.Convex, edge.Tangent = false, true
			}
			ups[i] = edge
		}

		for i := range cl.Walks {
			w := &cl.Walks[i]
			wl := &walls[i]
			next := (i + 1) % n
			along := s.all.Lengths[li][i]
			extra := proofbound.ProductUpper(s.gap, proofbound.AbsSumUpper(p.D, w.Length))
			if !w.Moving {
				// The wall runs on down to the cap.
				area := proofbound.BoundedAdd(proofbound.MeasuredScalar(wl.face.Area, wl.face.AreaBound), scalar(along, extra))
				wl.face.Area, wl.face.AreaBound = area.Value, area.Bound
				if w.From < 0 {
					at := 0
					if !p.Start {
						at = 1
					}
					wl.face.Loops[at].CoEdges[0].Edge = wl.cut
				} else {
					old := wl.face.Loops[0].CoEdges
					var path []topo.CoEdge
					if p.Start {
						if ups[i] != nil {
							path = append(path, topo.CoEdge{Edge: ups[i]})
						}
						path = append(path, topo.CoEdge{Edge: wl.cut, Forward: true})
						if ups[next] != nil {
							path = append(path, topo.CoEdge{Edge: ups[next], Forward: true})
						}
						wl.face.Loops[0].CoEdges = append(path, old[1:]...)
					} else {
						if ups[next] != nil {
							path = append(path, topo.CoEdge{Edge: ups[next]})
						}
						path = append(path, topo.CoEdge{Edge: wl.cut})
						if ups[i] != nil {
							path = append(path, topo.CoEdge{Edge: ups[i], Forward: true})
						}
						wl.face.Loops[0].CoEdges = append(append(old[:2:2], path...), old[3])
					}
				}
				wl.cut.Faces = append(wl.cut.Faces, wl.face)
				for _, e := range []*topo.Edge{ups[i], ups[next]} {
					if e != nil && n > 1 {
						e.Faces = append(e.Faces, wl.face)
					}
				}
				faces = append(faces, wl.face)
				continue
			}
			bevel, err := p.bevelFace(env, pl, body, i, w, wl, ups, zc, zd)
			if err != nil {
				return nil, err
			}
			bevel.Origins = []provenance.Ref{{Producer: p.bevel,
				Role: bevelRole(capblend.CapNameOf(matSign), li, i)}}
			area := scalar(cornerfamily.Mul(root2, along), proofbound.ProductUpper(2, extra))
			bevel.Area, bevel.AreaBound = area.Value, area.Bound
			bevel.NormalBound = capband.DenotedNormalAllow(farDelta, 0, zdDelta, p.D, p.D)
			for k, e := range wl.near.Faces {
				if e == oldCap {
					wl.near.Faces[k] = bevel
				}
			}
			wl.cut.Faces = append(wl.cut.Faces, bevel)
			for _, e := range []*topo.Edge{ups[i], ups[next]} {
				if e != nil {
					e.Faces = append(e.Faces, bevel)
				}
			}
			faces = append(faces, wl.face, bevel)
		}
		co := make([]topo.CoEdge, n)
		for i := range walls {
			co[i] = topo.CoEdge{Edge: walls[i].cut, Forward: true}
		}
		capEdges = append(capEdges, co)
	}
	for li, co := range capEdges {
		capLoops = append(capLoops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: li == 0, CoEdges: co}))
	}

	// Caps.
	farCap.Body = body
	farCap.Origins = farOrigins
	frame, err := pl.CapFrame(zc, p.Start)
	if err != nil {
		return nil, err
	}
	capArea := scalar(s.all.FarArea, proofbound.SectionDisplacementArea(s.gap, s.walls, s.perimeter))
	newCap := topobuild.NewFace(env.Alloc, topo.Face{
		HasAxialDelta: true,
		Surface:       surfacegeom.Plane{Frame: frame},
		CapRecord:     &topo.CapRecord{Frame: pl.Frame, Xform: pl.Xform, Z: zc},
		Origins:       capOrigins,
		Body:          body,
		Loops:         capLoops,
		Area:          capArea.Value,
		AreaBound:     capArea.Bound,
	})
	for _, co := range capEdges {
		for _, c := range co {
			c.Edge.Faces = append(c.Edge.Faces, newCap)
		}
	}
	faces = append(faces, newCap, farCap)
	shell := env.Alloc.NewFaceShell()
	shell.Faces = faces
	lump := env.Alloc.NewLump()
	lump.Shells = []*topo.FaceShell{shell}
	body.Lumps = []*topo.Lump{lump}

	if err := p.measure(ctx, body, s, faces); err != nil {
		return nil, err
	}
	if err := prismrecord.ChargeMap(body, p.Prism.Frame, p.Prism.Xform); err != nil {
		return nil, err
	}
	if err := topobuild.ValidateAnalyticMeasurements(body); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}

// bevelFace is the face below moving wall i: a plane below a line, a cone below
// an arc, between its edge at the cap, its edge at the wall level and the two
// corner curves.
func (p Payload) bevelFace(env topo.Env, pl prismrecord.Payload, body *topo.Body, i int, w *cornerfamily.Walk,
	wl *wall, ups []*topo.Edge, zc, zd float64) (*topo.Face, error) {
	n := len(ups)
	if w.From < 0 {
		return nil, fmt.Errorf(`%w: a whole circle belongs to the loop chamfer`, decaderr.ErrUnsupported)
	}
	loop := topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
		{Edge: wl.cut, Forward: true}, {Edge: ups[(i+1)%n], Forward: true},
		{Edge: wl.near}, {Edge: ups[i]},
	}})
	face := topobuild.NewFace(env.Alloc, topo.Face{Body: body, Loops: []*topo.Loop{loop}})
	var sample r3.Vec
	var refU, refV float64
	if w.IsCircular() {
		radius := w.Radius - float64(w.Sigma)*p.D
		face.Surface = capblend.ConeSurface(pl, w.CU, w.CV, w.Radius, radius, zd, zc)
		sample = pl.Point(w.StartU, w.StartV, zd)
		refU, refV = (w.StartU-w.CU)*float64(w.Sigma), (w.StartV-w.CV)*float64(w.Sigma)
	} else {
		plane, err := capblend.PlaneFromThree(wl.near.Start.Position, wl.near.End.Position, wl.cut.Start.Position)
		if err != nil {
			return nil, err
		}
		face.Surface = plane
		sample = wl.near.Start.Position
		refU, refV = -cornerfamily.FloatOf(w.N[0]), -cornerfamily.FloatOf(w.N[1])
	}
	if err := capblend.FixPatchOrientation(face, pl, sample, refU, refV, 0); err != nil {
		return nil, err
	}
	return face, nil
}

// measure states the body's volume, area, centroid and box.
func (p Payload) measure(ctx context.Context, body *topo.Body, s solid, faces []*topo.Face) error {
	add, sub, mul := cornerfamily.Add, cornerfamily.Sub, cornerfamily.Mul
	at := proofbound.PointInterval
	zc, zd, zo := at(s.levels.cap), at(s.levels.wall), at(s.levels.far)
	// h is the straight part's height, and total the whole.
	h := mul(sub(zo, zd), cornerfamily.Q(s.levels.dir, 1))
	total := proofbound.RatFloatUp(proofbound.IntervalAbsUpper(sub(zo, zc)))
	volume := add(mul(s.near.FarArea, h), s.all.Area)
	charge := proofbound.ProductUpper(proofbound.SectionDisplacementArea(s.gap, s.walls, s.perimeter), total)
	v := scalar(volume, charge)
	if !(v.Value > v.Bound) {
		return fmt.Errorf(`%w: this evaluator cannot prove the chamfered body encloses a positive volume`, decaderr.ErrUnsupported)
	}
	body.Volume = measurement.Measurement{
		Value: units.CubicMillimeters(v.Value), Exactness: measurement.ExactnessOf(v.Bound), Bound: units.CubicMillimeters(v.Bound),
	}
	area := proofbound.MeasuredScalar(0, 0)
	for _, f := range faces {
		area = proofbound.BoundedAdd(area, proofbound.MeasuredScalar(f.Area, f.AreaBound))
	}
	body.Area = measurement.Measurement{
		Value: units.SquareMillimeters(area.Value), Exactness: measurement.ExactnessOf(area.Bound), Bound: units.SquareMillimeters(area.Bound),
	}

	var lo, hi [3]float64
	bound := 0.0
	for i, axis := range []r3.Vec{r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0), r3.NewVec(0, 0, 1)} {
		l, u, b, err := p.extent(ctx, s, axis)
		if err != nil {
			return err
		}
		lo[i], hi[i], bound = l, u, math.Max(bound, proofbound.AbsSumUpper(b, s.gap))
	}
	body.Bounds = measurement.Box{
		Min: r3.NewVec(lo[0], lo[1], lo[2]), Max: r3.NewVec(hi[0], hi[1], hi[2]),
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound),
	}

	// The level at amount t is zd − dir·t.
	middle := mul(add(zd, zo), cornerfamily.Q(1, 2))
	axial := add(mul(mul(s.near.FarArea, h), middle),
		sub(mul(zd, s.all.Area), mul(cornerfamily.Q(s.levels.dir, 1), s.all.AreaT)))
	coordinate := func(moment cornerfamily.IV) (proofbound.BoundedScalar, error) {
		c, err := cornerfamily.Quo(moment, volume)
		if err != nil {
			return proofbound.BoundedScalar{}, err
		}
		return scalar(c, proofbound.ProductUpper(charge,
			proofbound.DivUpper(proofbound.AbsSumUpper(s.perimeter, total), v.Value-v.Bound))), nil
	}
	cu, err := coordinate(add(mul(s.near.FarMu, h), s.all.Mu))
	if err != nil {
		return err
	}
	cv, err := coordinate(add(mul(s.near.FarMv, h), s.all.Mv))
	if err != nil {
		return err
	}
	cz, err := coordinate(axial)
	if err != nil {
		return err
	}
	pl := prismrecord.Payload{Frame: p.Prism.Frame, Xform: p.Prism.Xform}
	centroidBound := pl.PointBound(cu, cv, cz)
	body.Centroid = measurement.VecMeasurement{
		Value: pl.Point(cu.Value, cv.Value, cz.Value), Exactness: measurement.ExactnessOf(centroidBound),
		Bound: units.Millimeters(centroidBound),
	}
	return nil
}

// extent is the body's extent along g: the straight part, the section at the
// chamfered cap, and the points where a corner curve turns.
func (p Payload) extent(ctx context.Context, s solid, g r3.Vec) (float64, float64, float64, error) {
	zc, _ := level(s.levels.cap)
	zd, zdDelta := level(s.levels.wall)
	far, farDelta, err := s.family.Section(s.d)
	if err != nil {
		return 0, 0, 0, err
	}
	straight := p.Prism
	if p.Start {
		straight.Z0, straight.Z0Delta, straight.Z0Denoted = zd, zdDelta, (prismrecord.Payload{}).Z0Denoted
	} else {
		straight.Z1, straight.Z1Delta, straight.Z1Denoted = zd, zdDelta, (prismrecord.Payload{}).Z1Denoted
	}
	end := prismrecord.Payload{Frame: p.Prism.Frame, Xform: p.Prism.Xform, Profile: far, Z0: zc, Z1: zc, SectionDelta: farDelta}
	lo, hi, bound := math.Inf(1), math.Inf(-1), 0.0
	for _, part := range []prismrecord.Payload{straight, end} {
		l, h, b, err := part.ExtentBoundedAlong(ctx, g, freeform.NewFreeformWork(), nil)
		if err != nil {
			return 0, 0, 0, err
		}
		lo, hi, bound = math.Min(lo, l), math.Max(hi, h), math.Max(bound, b)
	}
	pl := prismrecord.Payload{Frame: p.Prism.Frame, Xform: p.Prism.Xform}
	gu, gv, gz := pl.Dir(1, 0, 0).Dot(g), pl.Dir(0, 1, 0).Dot(g), pl.Dir(0, 0, 1).Dot(g)
	// z = zd − dir·t.
	slope := cornerfamily.F(-float64(s.levels.dir) * gz)
	for li := range s.family.Loops {
		for i := range s.family.Loops[li].Corners {
			turns, err := s.family.Loops[li].Corners[i].Turns(cornerfamily.F(gu), cornerfamily.F(gv), slope, s.d)
			if err != nil {
				return 0, 0, 0, err
			}
			for _, turn := range turns {
				z := cornerfamily.Sub(proofbound.PointInterval(s.levels.wall),
					cornerfamily.Mul(cornerfamily.Q(s.levels.dir, 1), turn[2]))
				u, v, w := scalar(turn[0], 0), scalar(turn[1], 0), scalar(z, 0)
				at := pl.Point(u.Value, v.Value, w.Value).Dot(g)
				lo, hi, bound = math.Min(lo, at), math.Max(hi, at), math.Max(bound, pl.PointBound(u, v, w))
			}
		}
	}
	return lo, hi, bound, nil
}

// ExtentAlong is the through-all stop's reading of the body.
func (p Payload) ExtentAlong(g r3.Vec) (float64, float64, float64, error) {
	s, err := p.solid(context.Background())
	if err != nil {
		return 0, 0, 0, err
	}
	return p.extent(context.Background(), s, g)
}

// bevelRole names the face below wall i of loop li at the cap called name.
func bevelRole(name string, li, i int) string {
	return fmt.Sprintf("chamferCap(%s,%d,%d)", name, li, i)
}
