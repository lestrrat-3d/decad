package revolveseat

import (
	"context"
	"errors"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loopmotion"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// ChamferedCut removes a full Revolve from a disc or washer with chamfered or filleted rims, by reading it as the Revolve
// of its meridian and handing the pair to the common-axis reduction (agent-docs/coplanar-contact-design.md §29.16). ok is
// false where the pair is not admitted or the result has no exact record; another route must then answer. plain reports a
// chamfered disc with no bore, which decides the queries its result answers on the mesh Boolean (§29.16).
func ChamferedCut(ctx context.Context, target, tool *topo.Body) (revolveplan.Payload, bool, bool, error) {
	rp, ok := tool.Payload.(revolveplan.Payload)
	if !ok || !tool.Solid || tool.Kind != topo.BodySolid || !plainRevolve(rp) || rp.SectionDelta != 0 {
		return revolveplan.Payload{}, false, false, nil
	}
	stand, ok, err := rimmedRevolve(ctx, target, rp)
	if err != nil || !ok {
		return revolveplan.Payload{}, false, false, err
	}
	// The stand-in has no faces of its own: its record holds the target's names (revolveplan.SourceFace).
	host := &topo.Body{Solid: true, Kind: topo.BodySolid, Payload: stand}
	part, admitted, empty, err := revolveplan.PrepareCommonAxis(ctx, meshbool.OpCut, host, tool)
	if err == nil && !admitted {
		part, admitted, empty, err = TurnedPair(ctx, meshbool.OpCut, host, tool)
	}
	// A meridian that sketch cannot record exactly is a miss.
	if errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrUnrecordableProfile) {
		return revolveplan.Payload{}, false, false, ctx.Err()
	}
	if err != nil || !admitted || empty || part.SectionDelta != 0 || part.ArcShift != 0 {
		return revolveplan.Payload{}, false, false, err
	}
	cbp, plain := target.Payload.(capblend.Payload)
	return part, plain && len(cbp.Profile.Holes) == 0, true, nil
}

// rim is the chamfer or fillet of one rim: dc across the cap face and ds down the wall, equal for a fillet, beside the
// role of the face it made.
type rim struct {
	dc, ds float64
	fillet bool
	role   string
}

// discWall is one whole circular wall of a disc with the blends of its rims, at the low and the high cap; nil is a sharp
// rim.
type discWall struct {
	radius float64
	role   string
	rims   [2]*rim
}

// disc is a disc or washer between two flat caps, read from a record: the levels and roles of its caps, low one first,
// its outer wall and its coaxial bore, nil where it has none.
type disc struct {
	frame  r3.Frame
	xform  r3.Transform
	centre sectionrecord.Point2
	levels [2]float64
	caps   [2]string
	outer  discWall
	bore   *discWall
}

// rimmedRevolve is the Revolve that a disc or washer with blended rims is: the meridian of its axis or bore, caps,
// blends and outer wall, in a plane through its axis, swept as turn is. ok is false unless b's record states such a disc
// on a cardinal frame with no displacement and every meridian point is a float.
func rimmedRevolve(ctx context.Context, b *topo.Body, turn revolveplan.Payload) (revolveplan.Payload, bool, error) {
	var d disc
	var ok bool
	switch p := b.Payload.(type) {
	case capblend.Payload:
		d, ok = chamferedDisc(p)
	case breprecord.Payload:
		d, ok = bandedDisc(p)
	}
	if !ok || !b.Solid || b.Kind != topo.BodySolid || !box.CardinalBasis(d.frame.U(), d.frame.V(), d.frame.N()) {
		return revolveplan.Payload{}, false, ctx.Err()
	}
	return d.revolve(ctx, b, turn)
}

// wholeCircle reports the circle a loop is, where it is one whole circle.
func circleLoop(loop sectionrecord.LoopRecord) (sectionrecord.CircleSeg, bool) {
	if len(loop.Segments) != 1 {
		return sectionrecord.CircleSeg{}, false
	}
	c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
	return c, ok && isWhole(c)
}

func isWhole(c sectionrecord.CircleSeg) bool {
	return c.TStart == 0 && c.TEnd == 1 || c.TStart == 1 && c.TEnd == 0
}

// chamferedDisc reads a cap-loop chamfer of a round prism, with or without one coaxial bore.
func chamferedDisc(cbp capblend.Payload) (disc, bool) {
	if !cbp.PlainChamfer() || len(cbp.Upstream) != 0 || cbp.Z0Delta != 0 || cbp.Z1Delta != 0 ||
		cbp.Z1Denoted != (prismplacement.LevelDenotation{}) || len(cbp.Profile.Holes) > 1 {
		return disc{}, false
	}
	outer, ok := circleLoop(cbp.Profile.Outer)
	if !ok {
		return disc{}, false
	}
	d := disc{
		frame: cbp.Frame, xform: cbp.Xform, centre: outer.Center,
		levels: [2]float64{cbp.Z0, cbp.Z1}, caps: [2]string{provenance.RoleCapStart, provenance.RoleCapEnd},
	}
	wall := func(li int, radius float64) (discWall, bool) {
		w := discWall{radius: radius, role: fmt.Sprintf("side(%d,0)", li)}
		for i, end := range []struct {
			on   bool
			s    capblend.Setback
			name string
		}{
			{cbp.StartLoops[li], cbp.Start, capblend.CapNameStart},
			{cbp.EndLoops[li], cbp.End, capblend.CapNameEnd},
		} {
			if !end.on {
				continue
			}
			if end.s.DcDelta != 0 || end.s.DsDelta != 0 {
				return discWall{}, false
			}
			w.rims[i] = &rim{dc: end.s.Dc, ds: end.s.Ds, role: fmt.Sprintf("chamferCap(%s,%d,0)", end.name, li)}
		}
		return w, true
	}
	if d.outer, ok = wall(0, outer.Radius.Mag()); !ok {
		return disc{}, false
	}
	if len(cbp.Profile.Holes) == 1 {
		hole, isCircle := circleLoop(cbp.Profile.Holes[0])
		bore, stated := wall(1, hole.Radius.Mag())
		if !isCircle || !stated || hole.Center != outer.Center {
			return disc{}, false
		}
		d.bore = &bore
	}
	return d, true
}

// bandedDisc reads a BRep record of a round prism whose rims route L blended (agent-docs/modify-design.md Part L): two
// flat faces, one or two whole circular walls trimmed to the blends, and one band for each blended rim. Every level and
// radius the record holds must be exactly what its bands state of the wall.
func bandedDisc(bp breprecord.Payload) (disc, bool) {
	if bp.Stack != nil || bp.InsetRim || bp.MeshChord != 0 || bp.CarrierCharge != 0 || bp.SectionPair != nil ||
		bp.RoundedShell != nil || bp.BossShell != nil || bp.PocketShell != nil || bp.SidePocket != nil ||
		bp.BoxBevel != nil || bp.Junctions != nil || len(bp.Upstream) != 0 || len(bp.LoopBands) == 0 ||
		len(bp.Faces) < 3 || len(bp.Faces) > 4 {
		return disc{}, false
	}
	var flats, walls []int
	for i, f := range bp.Faces {
		if f.InsetWall || f.Delta != 0 || f.Z0Delta != 0 || f.Z1Delta != 0 || f.Frame != bp.Faces[0].Frame ||
			f.Side0 != nil || f.Side1 != nil || f.Blend != "" || f.WallLine != nil || f.CarrierDelta != 0 ||
			f.Rounded != nil || f.Rim0Cuts != nil || f.Rim1Cuts != nil || f.Joined != 0 {
			return disc{}, false
		}
		if f.Planar() {
			flats = append(flats, i)
		} else {
			walls = append(walls, i)
		}
	}
	if len(flats) != 2 || len(walls) == 0 || len(walls) > 2 {
		return disc{}, false
	}
	if bp.Faces[flats[0]].Z0 > bp.Faces[flats[1]].Z0 {
		flats[0], flats[1] = flats[1], flats[0]
	}
	low, high := bp.Faces[flats[0]], bp.Faces[flats[1]]
	if low.Outward || !high.Outward || low.Z0 != low.Z1 || high.Z0 != high.Z1 {
		return disc{}, false
	}
	circles := make([]sectionrecord.CircleSeg, len(walls))
	for i, fi := range walls {
		c, ok := bp.Faces[fi].Wall.(sectionrecord.CircleSeg)
		if !ok || !isWhole(c) {
			return disc{}, false
		}
		circles[i] = c
	}
	if len(walls) == 2 {
		if circles[0].Radius.Mag() < circles[1].Radius.Mag() {
			walls[0], walls[1], circles[0], circles[1] = walls[1], walls[0], circles[1], circles[0]
		}
	}
	d := disc{
		frame: low.Frame, xform: bp.Xform, centre: circles[0].Center,
		levels: [2]float64{low.Z0, high.Z0}, caps: [2]string{low.Role, high.Role},
	}
	read := make([]discWall, len(walls))
	for i, fi := range walls {
		if circles[i].Center != d.centre || circles[i].CCW != (i == 0) {
			return disc{}, false
		}
		read[i] = discWall{radius: circles[i].Radius.Mag(), role: bp.Faces[fi].Role}
	}
	for _, band := range bp.LoopBands {
		end := slices.Index(flats, band.Face)
		s := band.Setback
		orig, ok := circleLoop(band.Orig)
		if end < 0 || band.Loop < 0 || band.Loop >= len(read) || read[band.Loop].rims[end] != nil || !ok ||
			orig.Center != d.centre || orig.Radius.Mag() != read[band.Loop].radius ||
			band.Sigma != -1 || s.DcDelta != 0 || s.DsDelta != 0 || band.Selected != nil || band.Terminals != nil ||
			band.Restore != nil || band.Walks != nil || band.Corners != nil || band.SphereFaces != nil ||
			band.Motion != (loopmotion.Motion{}) || band.ConeCorners || band.ShortWall != nil {
			return disc{}, false
		}
		read[band.Loop].rims[end] = &rim{dc: s.Dc, ds: s.Ds, fillet: band.Kind == breprecord.BandFillet, role: band.PatchRole(0)}
	}
	// The caps and walls the record holds must be the ones the bands leave.
	for end, f := range []breprecord.Face{low, high} {
		if len(f.Region.Holes) != len(read)-1 {
			return disc{}, false
		}
		loops := append([]sectionrecord.LoopRecord{f.Region.Outer}, f.Region.Holes...)
		for li, loop := range loops {
			c, ok := circleLoop(loop)
			want := ratOf(read[li].radius)
			if r := read[li].rims[end]; r != nil && ratOf(r.dc) != nil && want != nil {
				// The outer rim draws in and the bore's rim opens out.
				if li == 0 {
					want.Sub(want, ratOf(r.dc))
				} else {
					want.Add(want, ratOf(r.dc))
				}
			}
			if !ok || c.Center != d.centre || want == nil || ratOf(c.Radius.Mag()) == nil || ratOf(c.Radius.Mag()).Cmp(want) != 0 {
				return disc{}, false
			}
		}
	}
	for li, fi := range walls {
		f := bp.Faces[fi]
		for end, level := range []float64{f.Z0, f.Z1} {
			want := ratOf(d.levels[end])
			if r := read[li].rims[end]; r != nil && ratOf(r.ds) != nil && want != nil {
				if end == 0 {
					want.Add(want, ratOf(r.ds))
				} else {
					want.Sub(want, ratOf(r.ds))
				}
			}
			if want == nil || ratOf(level) == nil || ratOf(level).Cmp(want) != 0 {
				return disc{}, false
			}
		}
	}
	d.outer = read[0]
	if len(read) == 2 {
		d.bore = &read[1]
	}
	return d, true
}

// rimCorner is a meridian point in (level, distance from the axis) and the segment that leaves it: the role of the face it
// sweeps, empty on the axis, and its centre where it is an arc.
type rimCorner struct {
	z, r   *big.Rat
	role   string
	centre *[2]*big.Rat
}

// corners walks the meridian counter-clockwise from the low end of the bore wall, or of the axis run.
func (d disc) corners() ([]rimCorner, bool) {
	low, high, radius := ratOf(d.levels[0]), ratOf(d.levels[1]), ratOf(d.outer.radius)
	if low == nil || high == nil || radius == nil {
		return nil, false
	}
	bore := discWall{}
	inner := new(big.Rat)
	if d.bore != nil {
		bore = *d.bore
		if inner = ratOf(bore.radius); inner == nil || inner.Sign() <= 0 {
			return nil, false
		}
	}
	levels := [2]*big.Rat{low, high}
	// ends reads a wall's rim at one cap: the radius the cap face reaches and the level where the wall starts. out is
	// -1 for the outer wall and +1 for the bore, the way a rim moves the cap's radius.
	type ends struct{ reach, level, dc *big.Rat }
	read := func(w discWall, at *big.Rat, out int64, end int) (ends, bool) {
		e := ends{reach: at, level: levels[end], dc: new(big.Rat)}
		r := w.rims[end]
		if r == nil {
			return e, true
		}
		dc, ds := ratOf(r.dc), ratOf(r.ds)
		if dc == nil || ds == nil || dc.Sign() <= 0 || ds.Sign() <= 0 || r.fillet && dc.Cmp(ds) != 0 {
			return ends{}, false
		}
		e.dc = dc
		e.reach = new(big.Rat).Add(at, new(big.Rat).Mul(dc, big.NewRat(out, 1)))
		e.level = new(big.Rat).Add(levels[end], new(big.Rat).Mul(ds, big.NewRat(int64(1-2*end), 1)))
		return e, true
	}
	var outer, in [2]ends
	for end := range 2 {
		var okOuter, okIn bool
		outer[end], okOuter = read(d.outer, radius, -1, end)
		in[end], okIn = read(bore, inner, 1, end)
		// The cap face keeps some width.
		if !okOuter || !okIn || outer[end].reach.Cmp(in[end].reach) <= 0 {
			return nil, false
		}
	}
	if outer[0].level.Cmp(outer[1].level) >= 0 || in[0].level.Cmp(in[1].level) >= 0 {
		return nil, false
	}
	// centre is the centre of a fillet's arc, dc in from its rim along both directions.
	centre := func(w discWall, e ends, end int, at *big.Rat, out int64) *[2]*big.Rat {
		if r := w.rims[end]; r == nil || !r.fillet {
			return nil
		}
		return &[2]*big.Rat{e.level, new(big.Rat).Add(at, new(big.Rat).Mul(e.dc, big.NewRat(out, 1)))}
	}

	at := []rimCorner{{z: in[0].level, r: inner, role: bore.role}}
	if r := bore.rims[1]; r != nil {
		at = append(at, rimCorner{z: in[1].level, r: inner, role: r.role, centre: centre(bore, in[1], 1, inner, 1)})
	}
	at = append(at, rimCorner{z: high, r: in[1].reach, role: d.caps[1]})
	if r := d.outer.rims[1]; r != nil {
		at = append(at, rimCorner{z: high, r: outer[1].reach, role: r.role, centre: centre(d.outer, outer[1], 1, radius, -1)})
	}
	at = append(at, rimCorner{z: outer[1].level, r: radius, role: d.outer.role})
	if r := d.outer.rims[0]; r != nil {
		at = append(at, rimCorner{z: outer[0].level, r: radius, role: r.role, centre: centre(d.outer, outer[0], 0, radius, -1)})
	}
	at = append(at, rimCorner{z: low, r: outer[0].reach, role: d.caps[0]})
	if r := bore.rims[0]; r != nil {
		at = append(at, rimCorner{z: low, r: in[0].reach, role: r.role, centre: centre(bore, in[0], 0, inner, 1)})
	}
	return at, true
}

// floatPoint is (z, r) as a section point, where both are floats.
func floatPoint(z, r *big.Rat) (sectionrecord.Point2, bool) {
	u, exactU := z.Float64()
	v, exactV := r.Float64()
	return sectionrecord.Point2{U: u, V: v}, exactU && exactV
}

// revolve states d's meridian as a Revolve about the prism's axis, its segments carrying the names of b's faces.
func (d disc) revolve(ctx context.Context, b *topo.Body, turn revolveplan.Payload) (revolveplan.Payload, bool, error) {
	miss := func() (revolveplan.Payload, bool, error) { return revolveplan.Payload{}, false, ctx.Err() }
	at, ok := d.corners()
	if !ok {
		return miss()
	}
	points := make([]sectionrecord.Point2, len(at))
	for i, c := range at {
		if points[i], ok = floatPoint(c.z, c.r); !ok {
			return miss()
		}
	}

	// The meridian's plane holds the prism's axis as its first direction.
	f := d.frame
	centre := proofarith.DvAdd(proofarith.DvAdd(proofarith.DyVec(f.Origin()),
		proofarith.DvScale(proofarith.DyVec(f.U()), proofarith.MustDyOf(d.centre.U))),
		proofarith.DvScale(proofarith.DyVec(f.V()), proofarith.MustDyOf(d.centre.V)))
	origin, exact := exactVec(centre)
	if !exact {
		return miss()
	}
	frame, err := r3.NewFrame(origin, f.N(), f.U())
	if err != nil || frame.Origin() != origin || frame.U() != f.N() || frame.V() != f.U() {
		return miss()
	}

	profile := momentinput.Profile{}
	names := topobuild.FacesByRole(b)
	sources := make([][]provenance.Ref, len(points))
	for i, p := range points {
		next := points[(i+1)%len(points)]
		s := seg(p, next)
		if c := at[i].centre; c != nil {
			o, exactCentre := floatPoint(c[0], c[1])
			if !exactCentre {
				return miss()
			}
			s = sectionrecord.ArcSeg{Center: o, Start: p, End: next, TEnd: 1}
		}
		profile.Outer.Segments = append(profile.Outer.Segments, s)
		if at[i].role == "" {
			continue // the axis run lies in no face
		}
		face := names[at[i].role]
		if face == nil || len(face.Upstream) != 0 {
			return miss()
		}
		sources[i] = face.Origins
	}
	ax, side, err := revolveplan.ResolveAxisSide(ctx, profile, revolveaxis.Line2{DU: 1}, freeform.NewFreeformWork())
	if err := ctx.Err(); err != nil {
		return revolveplan.Payload{}, false, err
	}
	if err != nil || side != 1 {
		//nolint:nilerr // An unresolved axis side is an admission miss; cancellation returned above.
		return revolveplan.Payload{}, false, nil
	}
	return revolveplan.Payload{
		Profile: profile, Frame: frame, Xform: d.xform, Ax: ax, RadialProof: ax.RadialProof,
		Phi0: turn.Phi0, Phi1: turn.Phi1, Full: turn.Full, Den: turn.Den,
		SourceSideOrigins: [][][]provenance.Ref{sources},
	}, true, nil
}
