package breprecord

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file measures a Payload (agent-docs/prism-boolean-design.md Part G §4.3): every
// reading is a sum over faces of a closed form in that face's own record. The
// divergence-theorem sums run in exact rational intervals in the reference
// frame (Embeds): a line contributes an exact rational, a circular wall or
// region its proven enclosure, and the published float is the sum rounded
// once. The terms may cancel in value, never in bound — every enclosure's
// width is carried through the sum.

// measureBody adapts the body's face records to brepgeom.IntegrateFaces
// and publishes its readings, topology bounds and final validation.
func measureBody(ctx context.Context, bp Payload, btopo *Topology, body *topo.Body, bands bandMass) error {
	read, err := bp.faceMeasures(ctx, btopo)
	if err != nil {
		return err
	}
	if bp.HasNetwork() {
		net, err := bp.networkMass(btopo)
		if err != nil {
			return err
		}
		bands.add(net)
	}
	readings, err := brepgeom.IntegrateFaces(ctx, len(bp.Faces), read, brepgeom.FaceMass{Vol3: bands.vol3, Moments: bands.moments, Area: bands.area},
		btopo.CoordUpper, bp.SectionDelta(), bp.AxialDelta())
	if err != nil {
		return err
	}
	body.Volume = measurement.Measurement{Value: units.CubicMillimeters(readings.Volume.Value),
		Exactness: measurement.ExactnessOf(readings.Volume.Bound), Bound: units.CubicMillimeters(readings.Volume.Bound)}
	body.Area = measurement.Measurement{Value: units.SquareMillimeters(readings.Area.Value),
		Exactness: measurement.ExactnessOf(readings.Area.Bound), Bound: units.SquareMillimeters(readings.Area.Bound)}
	refView := bp.RefView()
	c := readings.Centroid
	centroidBound := refView.PointBound(c[0], c[1], c[2])
	body.Centroid = measurement.VecMeasurement{Value: refView.Point(c[0].Value, c[1].Value, c[2].Value),
		Exactness: measurement.ExactnessOf(centroidBound), Bound: units.Millimeters(centroidBound)}

	box, err := Bounds(ctx, bp)
	if err != nil {
		return err
	}
	body.Bounds = box
	return topobuild.ValidateAnalyticMeasurements(body)
}

// faceMeasures reads one face of the record at a time as brepgeom sums it.
func (bp Payload) faceMeasures(ctx context.Context, btopo *Topology) (func(fi int) (brepgeom.FaceMeasure, error), error) {
	restored, trims, err := bp.restoredWithTrims(btopo)
	if err != nil {
		return nil, err
	}
	return func(fi int) (brepgeom.FaceMeasure, error) {
		f, rf := bp.Faces[fi], restored[fi]
		record := brepgeom.FaceMeasure{
			Embed: btopo.Embeds[fi], Planar: f.Planar(), Outward: f.Outward,
			Z0: f.Z0, Z1: f.Z1, RestoredZ0: rf.Z0, RestoredZ1: rf.Z1,
			Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta, Delta: f.Delta,
		}
		if !record.Planar {
			record.Wall, record.Walk = f.Wall, btopo.Walls[fi]
			return record, nil
		}
		region, err := btopo.Region(ctx, bp, fi)
		if err != nil {
			return brepgeom.FaceMeasure{}, err
		}
		record.Region, record.RestoredRegion = region, region
		if rf.Region == nil {
			// A later rewrite restated a swept wall as a plane, and the
			// band's copy of it still holds the wall, which has no region.
			return brepgeom.FaceMeasure{}, fmt.Errorf(`%w: a selected edge trims a wall a partial fillet band has rewritten`, decaderr.ErrUnsupported)
		}
		if rf.Region != f.Region {
			record.RestoredRegion, err = brepgeom.RestoredRegion(ctx, rf.Region, rf.Delta, bp.Walks.Of, bp.Walks.circles())
		}
		if trim, ok := trims[fi]; ok && err == nil {
			record.RestoredRegion, err = bp.keepTrim(ctx, record.RestoredRegion, trim)
		}
		return record, err
	}, nil
}

// keepTrim adds to a saved face's region what later chamfers cut from it: the area they left less the area they found.
func (bp Payload) keepTrim(ctx context.Context, saved brepgeom.Region, trim LaterTrim) (brepgeom.Region, error) {
	if trim.Current.Region == nil || trim.After.Region == nil {
		return brepgeom.Region{}, fmt.Errorf(`%w: a chamfered face has no region`, decaderr.ErrUnsupported)
	}
	read := func(f Face) (brepgeom.Region, error) {
		return brepgeom.RestoredRegion(ctx, f.Region, f.Delta, bp.Walks.Of, bp.Walks.circles())
	}
	current, err := read(trim.Current)
	if err != nil {
		return brepgeom.Region{}, err
	}
	after, err := read(trim.After)
	if err != nil {
		return brepgeom.Region{}, err
	}
	saved.Area = proofbound.IntervalAdd(saved.Area,
		proofbound.IntervalAdd(current.Area, proofbound.IntervalScale(after.Area, big.NewRat(-1, 1))))
	saved.Upper = proofbound.AbsSumUpper(saved.Upper, current.Upper, after.Upper)
	saved.Displacement = proofbound.AbsSumUpper(saved.Displacement, current.Displacement, after.Displacement)
	return saved, nil
}

// Bounds is the union of every face's own box (§4.3): each face's
// prism view read along the three world axes, composed with the largest
// section and level displacement as prismrecord.Bounds composes a prism's. A
// fillet band's patches bulge past their directrices along an oblique axis,
// so each adds its own extents (filletBandExtent) unless bandEndsOnFaces proves
// that the faces reach as far.
func Bounds(ctx context.Context, bp Payload) (measurement.Box, error) {
	minC, maxC, bound, err := brepgeom.Bounds(ctx, bp.extentItems(), bp.extentReader(),
		bp.SectionDelta(), bp.AxialDelta())
	if err != nil {
		return measurement.Box{}, err
	}
	return measurement.Box{
		Min:       minC,
		Max:       maxC,
		Exactness: measurement.ExactnessOf(bound),
		Bound:     units.Millimeters(bound),
	}, nil
}

// extentReader is ExtentAt for one walk over the items that asks for each
// item's axes in turn. It resolves a line, arc or circle face's walks on the
// face's first axis and reads them back on the others; it keeps one face at a
// time and nothing on the payload. A free-form face resolves at every reading,
// so its work charges stay per reading, and so does a face whose walks do not
// resolve, so the reading itself reports the error.
func (bp Payload) extentReader() brepgeom.ExtentReader {
	if bp.Reads == nil {
		bp.Reads = &LoopReads{}
	}
	held := -1
	var walks *momentinput.ProfileWalks
	return func(ctx context.Context, item int, axis r3.Vec, work *freeform.FreeformWork) (float64, float64, float64, bool, error) {
		if item != held {
			held, walks = item, nil
			if item < len(bp.Faces) {
				walks = analyticWalks(ctx, bp.Faces[item].View(bp.Xform).Profile, bp.Walks)
			}
		}
		if band := item - len(bp.Faces); band >= 0 && band < len(bp.LoopBands) {
			onFaces, err := bp.bandEndsOnFaces(ctx, bp.LoopBands[band], axis, work)
			if err != nil || onFaces {
				return 0, 0, 0, false, err
			}
		}
		return bp.extentWith(ctx, item, axis, work, walks)
	}
}

// analyticWalks resolves a profile of lines, arcs and circles, which charge no
// free-form work, polling ctx before each segment as the reading does. It
// answers nil where the reading must resolve the profile itself: for any other
// profile, for one whose walks do not resolve or whose record cannot be
// compared with itself, and once ctx is cancelled, which the reading reports.
func analyticWalks(ctx context.Context, profile momentinput.Profile, reads *WalkReads) *momentinput.ProfileWalks {
	loops := append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
	resolved := make([][]survey2d.SegmentWalk, len(loops))
	for li, loop := range loops {
		resolved[li] = make([]survey2d.SegmentWalk, len(loop.Segments))
		for si, seg := range loop.Segments {
			switch seg.(type) {
			case sectionrecord.LineSeg, sectionrecord.ArcSeg, sectionrecord.CircleSeg:
			default:
				return nil
			}
			if ctx.Err() != nil {
				return nil
			}
			w, err := reads.Of(seg, nil)
			if err != nil {
				return nil
			}
			resolved[li][si] = w
		}
	}
	walks := &momentinput.ProfileWalks{Profile: profile, Outer: resolved[0], Holes: resolved[1:]}
	if !walks.Matches(profile) {
		return nil
	}
	return walks
}

// extentItems counts the record's faces, its loop bands and the prisms over a
// bevelled box's own corners.
func (bp Payload) extentItems() int {
	n := len(bp.Faces) + len(bp.LoopBands)
	if bp.BoxBevel != nil {
		n += len(bp.BoxBevel.tipViews(bp))
	}
	return n
}

// ExtentAt adapts one face or band to the shared BRep extent reader.
func (bp Payload) ExtentAt(ctx context.Context, item int, axis r3.Vec,
	work *freeform.FreeformWork) (float64, float64, float64, bool, error) {
	return bp.extentWith(ctx, item, axis, work, nil)
}

// extentWith is ExtentAt over a face's resolved walks, or nil to resolve them.
func (bp Payload) extentWith(ctx context.Context, item int, axis r3.Vec,
	work *freeform.FreeformWork, walks *momentinput.ProfileWalks) (float64, float64, float64, bool, error) {
	if item < len(bp.Faces) {
		lo, hi, bound, err := bp.Faces[item].View(bp.Xform).ExtentBoundedAlong(ctx, axis, work, walks)
		return lo, hi, bound, true, err
	}
	if tip := item - len(bp.Faces) - len(bp.LoopBands); tip >= 0 {
		lo, hi, bound, err := bp.BoxBevel.tipViews(bp)[tip].ExtentBoundedAlong(ctx, axis, work, nil)
		return lo, hi, bound, true, err
	}
	band := bp.LoopBands[item-len(bp.Faces)]
	if band.Kind != BandFillet {
		return 0, 0, 0, false, nil
	}
	lo, hi, bound, err := filletBandExtent(ctx, bp.Reads, band, bp.Faces[band.Face], bp.Xform, axis, work)
	return lo, hi, bound, true, err
}

// ExtentAlong is the through-all stop's reading (root stops.go): the union of every
// face's own extent along g, and every fillet band's (filletBandExtent,
// agent-docs/modify-design.md Part L §5.4), beside the largest of their bounds. Like
// a prism's, it refuses a record carrying a section displacement, which moves
// a coordinate the interval is stated over.
func (bp Payload) ExtentAlong(g r3.Vec) (float64, float64, float64, error) {
	if bp.SectionDelta() != 0 {
		return 0, 0, 0, fmt.Errorf(`%w: a through-all stop cannot use a brep body with a proven section displacement`, decaderr.ErrUnsupported)
	}
	return brepgeom.ExtentAlong(context.Background(), bp.extentItems(), g, bp.ExtentAt)
}

// networkMass is the loop network's own terms in the body's sums
// (agent-docs/modify-design.md Part L §5.9): each shared edge's wedge added
// back and each sphere vertex's correction removed, at the network bands'
// one radius.
func (bp Payload) networkMass(btopo *Topology) (bandMass, error) {
	var setback *capblend.Setback
	for _, b := range bp.LoopBands {
		if b.Walks == nil {
			continue
		}
		if setback != nil && *setback != b.Setback {
			return bandMass{}, fmt.Errorf(`%w: a loop network's bands do not share one radius`, decaderr.ErrUnsupported)
		}
		s := b.Setback
		setback = &s
	}
	if setback == nil {
		// Only shifted terminals: their strips are the receiver's, and there
		// is no shared edge or sphere vertex to correct (Part V §7).
		return zeroBandMass(), nil
	}
	terms, err := bp.NetworkTerms(btopo)
	if err != nil {
		return bandMass{}, err
	}
	rIv, err := filletband.RadiusInterval(setback.Dc, setback.DcDelta)
	if err != nil {
		return bandMass{}, err
	}
	m, err := filletband.NetworkMass(terms, rIv)
	if err != nil {
		return bandMass{}, err
	}
	out := zeroBandMass()
	out.vol3, out.moments = m.Volume3, m.Moments
	return out, nil
}
