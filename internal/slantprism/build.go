package slantprism

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/denotation"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// builder holds what the steps of one build share.
type builder struct {
	Lifter
	up    slantend.End // the length of the sweep over a point
	m     slantend.Map
	whole slantend.Sums
}

// Build evaluates p into a new body allocated through env.Alloc. The walls and the flat cap are those of the prism; every
// corner, edge and area at the slanted cap comes from p.End.
func Build(ctx context.Context, env topo.Env, p Payload, work *freeform.FreeformWork) (*topo.Body, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	pp := p.Prism
	flatZ, flatDelta, farDelta := pp.Z0, pp.Z0Delta, pp.Z1Delta
	if p.Below {
		flatZ, flatDelta, farDelta = pp.Z1, pp.Z1Delta, pp.Z0Delta
	}
	if pp.SectionDelta != 0 || pp.SurfaceResult || farDelta != 0 || flatZ != p.Start.Z || flatDelta != p.Start.Delta {
		return nil, fmt.Errorf(`%w: a slanted end needs an exact section of a solid`, decaderr.ErrUnsupported)
	}
	pw := pp.Walks
	if pw.Reusable(pp.Profile) {
		if err := pw.Charge(work); err != nil {
			return nil, err
		}
	} else {
		var err error
		if pw, err = momentinput.ResolveProfileWalks(pp.Profile, work); err != nil {
			return nil, err
		}
	}
	m, err := slantend.MapOf(pp.Frame, pp.Xform)
	if err != nil {
		return nil, err
	}
	b := &builder{Lifter: p.Lifter(), up: p.Up(), m: m, whole: slantend.NewSums()}

	body := env.Alloc.NewBody()
	body.Solid, body.Kind, body.Doc = true, topo.BodySolid, env.Doc
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	flat, slanted, err := b.caps(env, body)
	if err != nil {
		return nil, err
	}
	var faces []*topo.Face
	for li, loop := range p.Loops() {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		sides, bottom, top, _, err := prismrecord.BuildLoopSides(ctx, env, body, pp, li, loop, work, pw, denotation.LevelToken{}, denotation.LevelToken{}, false)
		if err != nil {
			return nil, err
		}
		rim, base := top, bottom
		if p.Below {
			rim, base = bottom, top
		}
		if err := b.slant(ctx, loop, pw.LoopWalks(li), sides, rim); err != nil {
			return nil, err
		}
		faces = append(faces, sides...)
		flat.Loops = append(flat.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: li == 0, CoEdges: base}))
		slanted.Loops = append(slanted.Loops, topobuild.NewLoop(env.Alloc, topo.Loop{Outer: li == 0, CoEdges: rim}))
	}
	start, end := flat, slanted
	if p.Below {
		start, end = slanted, flat
	}
	faces = append(faces, start, end)
	if err := topobuild.AttachFaceLoops(ctx, []*topo.Face{start, end}); err != nil {
		return nil, err
	}
	body.Lumps = topobuild.SheetLumps(env.Alloc, faces)
	if err := b.measure(body, flat, slanted); err != nil {
		return nil, err
	}
	pp.Walks = pw
	p.Prism = pp
	body.Payload = p
	return body, nil
}

// caps makes the two cap faces, without loops and areas.
func (b *builder) caps(env topo.Env, body *topo.Body) (flat, slanted *topo.Face, err error) {
	pp := b.p.Prism
	flatRole, slantRole := provenance.RoleCapStart, provenance.RoleCapEnd
	if b.p.Below {
		flatRole, slantRole = slantRole, flatRole
	}
	flatFrame, err := pp.CapFrame(b.p.Start.Z, !b.p.Below)
	if err != nil {
		return nil, nil, err
	}
	flat = topobuild.NewFace(env.Alloc, topo.Face{AxialDelta: b.p.Start.Delta, HasAxialDelta: true, Surface: surfacegeom.Plane{Frame: flatFrame},
		CapRecord: &topo.CapRecord{Frame: pp.Frame, Xform: pp.Xform, Z: b.p.Start.Z, ZDenoted: b.p.Base()},
		Origins:   []provenance.Ref{{Producer: env.Ref, Role: flatRole}}, Body: body})

	corners, err := b.corners()
	if err != nil {
		return nil, nil, err
	}
	a, bb := b.gradient()
	u, v := pp.Dir(1, 0, a), pp.Dir(0, 1, bb)
	if b.p.Below != pp.Reflected() {
		u, v = v, u
	}
	frame, err := r3.NewFrame(corners[0].At, u, v)
	if err != nil {
		return nil, nil, fmt.Errorf(`%w: the slanted cap's frame is degenerate: %s`, decaderr.ErrDegenerate, err)
	}
	tag := surfacegeom.Plane{Frame: frame}
	turn, err := b.turn(frame.N())
	if err != nil {
		return nil, nil, err
	}
	slanted = topobuild.NewFace(env.Alloc, topo.Face{Surface: tag, TruePlane: facetedrecord.CornersTruePlane(tag, corners),
		NormalRecord: topo.RefNormalRecord(leaning(turn)),
		Origins:      []provenance.Ref{{Producer: env.Ref, Role: slantRole}}, Body: body})
	return flat, slanted, nil
}

// leaning is the distance between the unit normal of the slanted cap's tag and the true one.
type leaning float64

// Charge implements topo.NormalRecord.
func (l leaning) Charge() topo.NormalCharge { return topo.NormalCharge{Turn: float64(l)} }

// gradient is the end's slope along u and v in floats.
func (b *builder) gradient() (float64, float64) {
	x, _ := b.p.End.A.Float64()
	y, _ := b.p.End.B.Float64()
	return x, y
}

// corners are three points of the slanted cap's plane as far apart as the section is wide, each with its bound.
func (b *builder) corners() ([]topo.TrueCorner, error) {
	reach, middle, err := b.extent()
	if err != nil {
		return nil, err
	}
	var out []topo.TrueCorner
	for _, d := range [3][2]float64{{-1, -1}, {1, -1}, {0, 1}} {
		at, bound, err := b.End(middle[0]+d[0]*reach, middle[1]+d[1]*reach, 0)
		if err != nil {
			return nil, err
		}
		out = append(out, topo.TrueCorner{At: at, Bound: bound})
	}
	return out, nil
}

// extent is the half width of the outline's box in floats, and its middle.
func (b *builder) extent() (half float64, middle [2]float64, err error) {
	zero := new(big.Rat)
	for i, along := range [2]slantend.End{{A: big.NewRat(1, 1), B: zero, C: zero}, {A: zero, B: big.NewRat(1, 1), C: zero}} {
		low, ok := along.Least(b.p.Prism.Profile.Outer.Segments)
		if !ok {
			return 0, middle, errSegments()
		}
		high, ok := along.Greatest(b.p.Prism.Profile.Outer.Segments)
		if !ok {
			return 0, middle, errSegments()
		}
		lo, _ := low.Lo.Float64()
		hi, _ := high.Hi.Float64()
		half, middle[i] = max(half, (hi-lo)/2), (lo+hi)/2
	}
	return half, middle, nil
}

// turn bounds the distance from held to the unit normal of the end's exact plane on the body's outside.
func (b *builder) turn(held r3.Vec) (float64, error) {
	var x, y [3]*big.Rat
	for i := range x {
		x[i] = new(big.Rat).Add(b.m.L[i][0], new(big.Rat).Mul(b.p.End.A, b.m.L[i][2]))
		y[i] = new(big.Rat).Add(b.m.L[i][1], new(big.Rat).Mul(b.p.End.B, b.m.L[i][2]))
	}
	n, sum, along := [3]*big.Rat{}, new(big.Rat), new(big.Rat)
	h := [3]*big.Rat{proofarith.FloatRat(held.X), proofarith.FloatRat(held.Y), proofarith.FloatRat(held.Z)}
	for i := range n {
		j, k := (i+1)%3, (i+2)%3
		n[i] = new(big.Rat).Sub(new(big.Rat).Mul(x[j], y[k]), new(big.Rat).Mul(x[k], y[j]))
		if h[i] == nil {
			return 0, fmt.Errorf(`%w: the slanted cap has no finite normal`, decaderr.ErrUnsupported)
		}
		sum.Add(sum, new(big.Rat).Mul(n[i], n[i]))
		along.Add(along, new(big.Rat).Mul(n[i], h[i]))
	}
	size, ok := proofbound.IntervalSqrt(proofbound.PointInterval(sum))
	if !ok || size.Lo.Sign() <= 0 || along.Sign() == 0 {
		return 0, fmt.Errorf(`%w: the slanted cap's plane has no normal`, decaderr.ErrDegenerate)
	}
	// The frame was made to look outward, so its side of the plane is the outside.
	side := big.NewRat(int64(along.Sign()), 1)
	var gap [3]float64
	for i := range n {
		part, ok := proofbound.IntervalQuo(proofbound.PointInterval(new(big.Rat).Mul(n[i], side)), size)
		if !ok {
			return 0, fmt.Errorf(`%w: the slanted cap's plane has no normal`, decaderr.ErrDegenerate)
		}
		gap[i] = proofbound.RatFloatUp(proofbound.IntervalAbsUpper(proofbound.IntervalSub(part, proofbound.PointInterval(h[i]))))
	}
	return proofbound.Radius3D(max(gap[0], gap[1], gap[2])), nil
}

// slant moves one loop's rim onto the end: its corners, the edges up to them, the rim's curves and the walls' areas.
func (b *builder) slant(ctx context.Context, loop sectionrecord.LoopRecord, segments []survey2d.SegmentWalk, sides []*topo.Face, rim []topo.CoEdge) error {
	raw := make([]survey2d.SideWalk, len(segments))
	for i, w := range segments {
		raw[i] = survey2d.SideWalk{SegmentWalk: w, Segs: []int{i}}
	}
	walks, err := boundarywalk.CoalesceWalksContext(ctx, raw)
	if err != nil {
		return err
	}
	n := len(walks)
	if n != len(sides) || n != len(rim) {
		return momentinput.ErrResolvedWalksMismatch
	}
	closed := n == 1 && walks[0].Closed
	for i, w := range walks {
		u, v, off := boundarywalk.JunctionVertexAt(loop.Segments, walks[(i+n-1)%n], w)
		at, bound, err := b.End(u, v, off)
		if err != nil {
			return err
		}
		corner := rim[i].Edge.Start
		corner.Position, corner.Bound = at, units.Millimeters(bound)
		if !closed {
			level, round, _ := b.up.At(u, v)
			upright := sides[i].Loops[0].CoEdges[3].Edge
			upright.Length, upright.LengthBound = level, proofbound.AbsSumUpper(round, proofbound.ProductUpper(b.Steep, off))
		}
		sums := slantend.NewSums()
		length := proofbound.PointInterval(new(big.Rat))
		for _, j := range w.Segs {
			if !sums.Segment(b.up, loop.Segments[j]) || !b.whole.Segment(b.up, loop.Segments[j]) {
				return errSegments()
			}
			part, ok := b.p.End.Length(loop.Segments[j])
			if !ok {
				return errSegments()
			}
			length = proofbound.IntervalAdd(length, part)
		}
		var ok [2]bool
		rim[i].Edge.Length, rim[i].Edge.LengthBound, ok[0] = slantend.Middle(length)
		sides[i].Area, sides[i].AreaBound, ok[1] = slantend.Middle(sums.Wall)
		if !ok[0] || !ok[1] {
			return fmt.Errorf(`%w: a slanted wall is too large to measure`, decaderr.ErrUnsupported)
		}
		if w.Kind == survey2d.WalkCircular {
			rim[i].Edge.Curve = b.ellipse(w)
			rim[i].Edge.CurveBound, rim[i].Edge.CurveBounded = 0, false
		}
	}
	return nil
}

// ellipse is the end's curve over a circular walk. It runs counterclockwise about its axis from the edge's start to its
// end, as an Arc3 does.
func (b *builder) ellipse(w survey2d.SideWalk) surfacegeom.Ellipse3 {
	pp := b.p.Prism
	x, y := b.gradient()
	level, _, _ := b.p.End.At(w.CU, w.CV)
	axis := unit(pp.Dir(-x, -y, 1))
	if (w.Th1 < w.Th0) != pp.Reflected() {
		axis = axis.Scale(-1)
	}
	slope := x*x + y*y
	_, stretch := slantend.End{A: b.p.End.A, B: b.p.End.B}.Slope()
	major := w.Radius * r3.NewVec(1, stretch, 0).Len()
	return surfacegeom.Ellipse3{Center: pp.Point(w.CU, w.CV, level), Axis: axis, Major: unit(pp.Dir(x, y, slope)),
		SemiMajor: units.Millimeters(major), SemiMinor: units.Millimeters(w.Radius)}
}

func unit(v r3.Vec) r3.Vec {
	out, _ := v.Normalize()
	return out
}

// measure reads the volume, the areas, the centroid and the box from the closed forms.
func (b *builder) measure(body *topo.Body, flat, slanted *topo.Face) error {
	refuse := func(what string) error {
		return fmt.Errorf(`%w: the %s of a body with a slanted end cannot be proved`, decaderr.ErrUnsupported, what)
	}
	section := b.whole.Moments[0]
	if section.Lo.Sign() <= 0 {
		return fmt.Errorf(`%w: the recorded region encloses no area`, decaderr.ErrDegenerate)
	}
	stretch, ok := proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(big.NewRat(1, 1), b.p.End.SlopeSquared())))
	if !ok {
		return refuse("area")
	}
	end := proofbound.IntervalMul(section, stretch)
	if flat.Area, flat.AreaBound, ok = slantend.Middle(section); !ok {
		return refuse("area")
	}
	if slanted.Area, slanted.AreaBound, ok = slantend.Middle(end); !ok {
		return refuse("area")
	}
	if body.Area, ok = slantend.Measured(proofbound.IntervalAdd(proofbound.IntervalAdd(section, end), b.whole.Wall), units.SquareMillimeters); !ok {
		return refuse("area")
	}
	prismrecord.ChargeBodyAreas(body, b.m.Charge)

	half, middle, err := b.extent()
	if err != nil {
		return err
	}
	// Rounding in half and middle is far below their own size.
	reach := new(big.Rat).SetFloat64(2 * (half + max(abs(middle[0]), abs(middle[1]))))
	solid := b.whole.Solid(b.up, reach)
	if solid.Volume.Lo.Sign() <= 0 {
		return refuse("volume")
	}
	if body.Volume, ok = b.m.Volume(solid.Volume); !ok {
		return refuse("volume")
	}
	var local [3]proofbound.RatInterval
	for i := range local {
		if local[i], ok = proofbound.IntervalQuo(solid.First[i], solid.Volume); !ok {
			return refuse("centroid")
		}
	}
	if b.p.Below {
		local[2] = proofbound.IntervalNeg(local[2])
	}
	local[2] = proofbound.IntervalAdd(local[2], proofbound.PointInterval(b.p.Base()))
	if body.Centroid, ok = b.m.Centroid(local); !ok {
		return refuse("centroid")
	}
	if body.Bounds, ok = b.box(); !ok {
		return refuse("box")
	}
	return topobuild.ValidateAnalyticMeasurements(body)
}

func abs(x float64) float64 { return max(x, -x) }

// box reads the box from the two caps: the walls run straight from one to the other.
func (b *builder) box() (measurement.Box, bool) {
	outline := b.p.Prism.Profile.Outer.Segments
	delta := proofarith.FloatRat(b.p.End.Delta)
	var low, high [3]float64
	bound := 0.0
	for i := range 3 {
		l := b.m.L[i]
		flat := slantend.End{A: l[0], B: l[1], C: new(big.Rat).Add(b.m.O[i], new(big.Rat).Mul(l[2], b.p.Base()))}
		slant := slantend.End{A: new(big.Rat).Add(l[0], new(big.Rat).Mul(l[2], b.p.End.A)),
			B: new(big.Rat).Add(l[1], new(big.Rat).Mul(l[2], b.p.End.B)),
			C: new(big.Rat).Add(b.m.O[i], new(big.Rat).Mul(l[2], b.p.End.C))}
		slack := new(big.Rat).Mul(new(big.Rat).Abs(l[2]), delta)
		for side, out := range [2]*[3]float64{&low, &high} {
			read := func(e slantend.End) (proofbound.RatInterval, bool) {
				if side == 0 {
					return e.Least(outline)
				}
				return e.Greatest(outline)
			}
			x, ok := read(flat)
			if !ok {
				return measurement.Box{}, false
			}
			y, ok := read(slant)
			if !ok {
				return measurement.Box{}, false
			}
			y = proofbound.IntervalWiden(y, slack)
			if (x.Lo.Cmp(y.Lo) < 0) == (side == 1) {
				x.Lo, y.Lo = y.Lo, x.Lo
			}
			if (x.Hi.Cmp(y.Hi) < 0) == (side == 1) {
				x.Hi, y.Hi = y.Hi, x.Hi
			}
			at, off, ok := slantend.Middle(x)
			if !ok {
				return measurement.Box{}, false
			}
			out[i], bound = at, max(bound, off)
		}
	}
	return measurement.Box{Min: r3.NewVec(low[0], low[1], low[2]), Max: r3.NewVec(high[0], high[1], high[2]),
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound)}, true
}
