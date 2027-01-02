package breprecord

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Face is one face of a Payload. Exactly one of region and wall is
// set.
//
// A planar face (region set) lies in frame's plane at level z0 along
// frame.N(); z1 equals z0 and z1Delta equals z0Delta. Its region is stated in
// frame coordinates with the material on the left of every loop's walk (outer
// counter-clockwise, holes clockwise, as a section records them), and outward
// is true when its outward normal is +frame.N(). sweep is nonzero exactly
// when the face restates a straight wall as a plane: the direction, along a
// reference axis, that wall sweeps along. Two walls of one sweep meet at a
// junction, which reads the walk's turn (§4.2); a cap's lines read its loop
// role. A swept face leaves it zero: its own frame normal is its sweep.
//
// A swept face (wall set) is the wall segment, stated in frame coordinates and
// walked with the material on its left, swept along frame.N() over [z0, z1].
//
// side0 and side1 are a swept face's side-line splits (§4.2): the levels
// strictly inside (z0, z1), ascending, at which the wall's start and end
// lines are vertices of the body, so each side line is one edge per piece
// between consecutive levels.
//
// delta is the face's own section displacement and z0Delta/z1Delta its levels'
// displacements (agent-docs/prism-boolean-design.md §7); role is the face's role,
// face(k) or wall(k) for its index k in the record.
//
// blend is "fillet" or "chamfer" on a swept face a modify op's route E built
// (agent-docs/modify-design.md Part B §5.3, Table BB's BB4), and empty on every other
// face. The body build gives such a face a second role, fillet(k) or
// chamfer(k) for its index k, so a placement re-mints it with the record.
//
// wallCarrier is set on a swept circular face a class-B crossing build or a
// stacked build made (agent-docs/prism-boolean-design.md Part G §4.1): the operand
// circle the wall lies on, in the face's own frame. The recorded wall denotes
// that circle only to within delta. It is zero on every other face, and on a
// stacked face whose circle no operand states exactly. Route P's displaced
// reading (agent-docs/modify-design.md Part B §4.4) and the stacked view
// (Part B §2.3) read it.
type Face struct {
	// InsetWall identifies an untouched displaced wall below a rim fillet.
	InsetWall        bool
	Frame            r3.Frame
	Region           *momentinput.Profile
	Outward          bool
	Sweep            r3.Vec
	Wall             sectionrecord.CurveSegment
	Z0, Z1           float64
	Z0Delta, Z1Delta float64
	// Denoted is the exact level a planar face at a displaced Z0 denotes, where
	// the source record states it (agent-docs/prism-boolean-design.md Part G §3
	// "Flush cap contact"). It answers only for the Z0 and Z0Delta it was
	// recorded with, so a copy that moves the level loses it. A swept face has none.
	Denoted      prismplacement.LevelDenotation
	Side0, Side1 []brepgeom.Split
	Delta        float64
	Role         string
	Blend        string
	WallCarrier  brepgeom.CircleCarrier
	// WallLine is the recorded line a straight Wall restates through moved ends
	// (JoinProfile, a route E trim), walked the way Wall is. The wall's
	// direction is read from it. nil for a wall that is its own record.
	WallLine *sectionrecord.LineSeg
	// CarrierKnown states that the denoted wall stands on a line within
	// CarrierDelta of the one this swept face records, or on a circle whose
	// centre is within it of the recorded one, whatever Delta moves the wall's
	// ends by. The source record states it: a section with no displacement
	// whose joined ends added Delta, a carrier record's entry (KeepCarriers),
	// or operands whose circles a build cut short without moving (KeepCentre).
	// A step that moves the wall itself clears it. Both are zero where Delta is.
	CarrierKnown bool
	CarrierDelta float64
	// Rounded is the prism's own Rounded record. Only the wall's normal record
	// reads it.
	Rounded *prismrecord.Rounding
	// Rim0Cuts and Rim1Cuts are the vertices of the body strictly inside a
	// circular wall's rim at Z0 and at Z1, in the wall's walk order: the rim is
	// one edge between each two of them (Part G §4.2 "Rim pieces"). A whole
	// circle's rim holds two or more, and its first piece starts at the first.
	// Empty is the whole rim as one edge.
	Rim0Cuts, Rim1Cuts []sectionrecord.Point2
	// Joined, when nonzero, marks a swept face as one part of a surface: the body publishes the swept faces of one
	// number that share edges as one face (joinFaces).
	Joined int
}

// HasRimCuts reports whether a rim of the face is more than one edge.
func (f Face) HasRimCuts() bool { return len(f.Rim0Cuts) != 0 || len(f.Rim1Cuts) != 0 }

// rimPieces is the edges cuts make of the rim of the wall walked by w, each with
// its walk. Every cut must lie further along the walk than the one before it,
// and inside an open wall's sweep.
func (f Face) rimPieces(w survey2d.SegmentWalk, cuts []sectionrecord.Point2, walk func(sectionrecord.CurveSegment) (survey2d.SegmentWalk, error)) ([]brepgeom.RimPiece, error) {
	if len(cuts) == 0 {
		return nil, nil
	}
	if !w.IsCircular() || (w.Closed && len(cuts) < 2) {
		return nil, fmt.Errorf(`%w: a brep face's rim is cut where its wall states no arc between the cuts`, decaderr.ErrDegenerate)
	}
	points := slices.Clone(cuts)
	if w.Closed {
		points = append(points, cuts[0])
	} else {
		points = append(append([]sectionrecord.Point2{{U: w.StartU, V: w.StartV}}, points...), sectionrecord.Point2{U: w.EndU, V: w.EndV})
	}
	last := 0.0
	for i, p := range cuts {
		at := brepgeom.WalkSweep(w, p)
		if (i > 0 || !w.Closed) && !(at > last) || (!w.Closed && !(at < math.Abs(w.Th1-w.Th0))) {
			return nil, fmt.Errorf(`%w: a brep face's rim cuts are out of order or outside its wall`, decaderr.ErrDegenerate)
		}
		last = at
	}
	center := sectionrecord.Point2{U: w.CU, V: w.CV}
	out := make([]brepgeom.RimPiece, len(points)-1)
	for i := range out {
		seg := brepgeom.ArcPiece(center, points[i], points[i+1], w.Th1 > w.Th0)
		pw, err := walk(seg)
		if err != nil {
			return nil, err
		}
		out[i] = brepgeom.RimPiece{Seg: seg, Walk: pw}
	}
	return out, nil
}

// WallCells is the wall walked by w cut at every cut of both its rims, in walk
// order, a whole circle's from its walk's start: the pieces a mesh chords one by
// one, so that each rim edge is a run of the wall's own vertices. nil where no
// rim is cut.
func (f Face) WallCells(w survey2d.SegmentWalk) []sectionrecord.CurveSegment {
	points := f.cellPoints(w)
	if points == nil {
		return nil
	}
	center := sectionrecord.Point2{U: w.CU, V: w.CV}
	out := make([]sectionrecord.CurveSegment, len(points)-1)
	for i := range out {
		out[i] = brepgeom.ArcPiece(center, points[i], points[i+1], w.Th1 > w.Th0)
	}
	return out
}

// cellPoints lists the ends of WallCells' pieces in walk order, a whole
// circle's start at both ends.
func (f Face) cellPoints(w survey2d.SegmentWalk) []sectionrecord.Point2 {
	if !f.HasRimCuts() {
		return nil
	}
	start := sectionrecord.Point2{U: w.StartU, V: w.StartV}
	points := []sectionrecord.Point2{start}
	for _, p := range append(slices.Clone(f.Rim0Cuts), f.Rim1Cuts...) {
		if !slices.Contains(points, p) {
			points = append(points, p)
		}
	}
	slices.SortFunc(points[1:], func(a, b sectionrecord.Point2) int {
		return cmp.Compare(brepgeom.WalkSweep(w, a), brepgeom.WalkSweep(w, b))
	})
	if w.Closed {
		points = append(points, start)
	} else {
		points = append(points, sectionrecord.Point2{U: w.EndU, V: w.EndV})
	}
	return points
}

// MeshFace is swept face fi as a mesh chords it: with every cut that
// CylinderCuts gives it.
func (bp Payload) MeshFace(fi int, walls map[int]survey2d.SegmentWalk) Face {
	f := bp.Faces[fi]
	if cuts := bp.CylinderCuts(fi, walls); len(cuts) != 0 {
		f.Rim0Cuts = append(slices.Clone(f.Rim0Cuts), cuts...)
	}
	return f
}

// sharedArcsAgree refuses a record in which two walls would chord an arc they
// share from different points: over each edge that two rims pair on, the two
// walls' pieces (MeshFace, WallCells) must have the same ends in the same order
// about one centre in one sense. The pieces are then the same arcs bit for bit,
// and a mesh that chords each wall piece by piece gives both the same run.
func (bp Payload) sharedArcsAgree(built *brepgeom.Topology) error {
	if !slices.ContainsFunc(bp.Faces, Face.HasRimCuts) {
		return nil
	}
	run := func(u brepgeom.Use) ([]sectionrecord.Point2, survey2d.SegmentWalk) {
		w := built.Walls[u.Face]
		points := bp.MeshFace(u.Face, built.Walls).cellPoints(w)
		if points == nil {
			return []sectionrecord.Point2{{U: w.StartU, V: w.StartV}, {U: w.EndU, V: w.EndV}}, w
		}
		if u.Piece == 0 {
			return points, w
		}
		from := slices.Index(points, sectionrecord.Point2{U: u.Walk.StartU, V: u.Walk.StartV})
		to := slices.Index(points, sectionrecord.Point2{U: u.Walk.EndU, V: u.Walk.EndV})
		switch {
		case from < 0 || to < 0:
			return nil, w
		case to > from:
			return points[from : to+1], w
		}
		return append(slices.Clone(points[from:len(points)-1]), points[:to+1]...), w
	}
	// Two stations at one angle have no cell between them.
	for fi, w := range built.Walls {
		points := bp.MeshFace(fi, built.Walls).cellPoints(w)
		for i := 2; i < len(points)-1; i++ {
			if !(brepgeom.WalkSweep(w, points[i]) > brepgeom.WalkSweep(w, points[i-1])) {
				return fmt.Errorf(`%w: brep face %d is cut twice at the same angle`, decaderr.ErrUnsupported, fi)
			}
		}
		n := len(points)
		if n > 2 && (!(brepgeom.WalkSweep(w, points[1]) > 0) ||
			!w.Closed && !(brepgeom.WalkSweep(w, points[n-2]) < brepgeom.WalkSweep(w, points[n-1]))) {
			return fmt.Errorf(`%w: brep face %d is cut twice at the same angle`, decaderr.ErrUnsupported, fi)
		}
	}
	for _, pair := range built.Edges {
		a, b := built.Uses[pair[0]], built.Uses[pair[1]]
		if !brepgeom.IsRim(a.Part) || !brepgeom.IsRim(b.Part) {
			continue
		}
		ra, wa := run(a)
		rb, wb := run(b)
		ca, _ := CircleCentre(bp.Faces[a.Face].Wall)
		cb, _ := CircleCentre(bp.Faces[b.Face].Wall)
		if ra == nil || !slices.Equal(ra, rb) || ca != cb || (wa.Th1 > wa.Th0) != (wb.Th1 > wb.Th0) {
			return fmt.Errorf(`%w: brep faces %d and %d would chord the arc they share from different points`, decaderr.ErrUnsupported, a.Face, b.Face)
		}
	}
	return nil
}

// recordedRadius2 is the square of the radius a circular wall records, exactly:
// a circle's own, or the distance of an arc's start from its centre. Two walk
// radii can round to one float where these differ.
func recordedRadius2(seg sectionrecord.CurveSegment) (*big.Rat, bool) {
	rat := func(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
	sq := func(x *big.Rat) *big.Rat { return new(big.Rat).Mul(x, x) }
	switch s := seg.(type) {
	case sectionrecord.CircleSeg:
		r := rat(s.Radius.Base()) // millimetres
		if r == nil {
			return nil, false
		}
		return sq(r), true
	case sectionrecord.ArcSeg:
		var d [2]*big.Rat
		for i, x := range [2][2]float64{{s.Start.U, s.Center.U}, {s.Start.V, s.Center.V}} {
			a, b := rat(x[0]), rat(x[1])
			if a == nil || b == nil {
				return nil, false
			}
			d[i] = sq(a.Sub(a, b))
		}
		return d[0].Add(d[0], d[1]), true
	}
	return nil, false
}

// CylinderCuts lists the points strictly inside swept face fi's walk at which
// a wall of the same circle is cut or ends, where walls holds every swept
// face's walk, a whole circle's walk start among them. A mesh cuts the wall at
// each (MeshFace), so two walls chord an arc they share from the same ends
// whatever cuts each one's far rim has; sharedArcsAgree refuses the record
// where they still would not. nil for a record without rim cuts.
func (bp Payload) CylinderCuts(fi int, walls map[int]survey2d.SegmentWalk) []sectionrecord.Point2 {
	w := walls[fi]
	if !w.IsCircular() || !slices.ContainsFunc(bp.Faces, Face.HasRimCuts) {
		return nil
	}
	end := 2 * math.Pi
	if !w.Closed {
		end = brepgeom.WalkSweep(w, sectionrecord.Point2{U: w.EndU, V: w.EndV})
	}
	own, known := recordedRadius2(bp.Faces[fi].Wall)
	centre, _ := CircleCentre(bp.Faces[fi].Wall)
	var out []sectionrecord.Point2
	for j, f := range bp.Faces {
		o := walls[j]
		// Only a wall that records the very same radius is on this wall's
		// cylinder for certain. An arc records the distance of its start from
		// its centre, so two walls of one circle can record different radii;
		// such a pair shares no cut, and sharedArcsAgree declines the record.
		if f.Planar() || !o.IsCircular() || f.Frame != bp.Faces[fi].Frame {
			continue
		}
		c, hasCentre := CircleCentre(f.Wall)
		if r, ok := recordedRadius2(f.Wall); !ok || !known || !hasCentre || c != centre || r.Cmp(own) != 0 {
			continue
		}
		// A whole circle's wall is cut at its walk's start too.
		points := append(slices.Clone(f.Rim0Cuts), f.Rim1Cuts...)
		points = append(points, sectionrecord.Point2{U: o.StartU, V: o.StartV})
		if !o.Closed {
			points = append(points, sectionrecord.Point2{U: o.EndU, V: o.EndV})
		}
		for _, p := range points {
			if at := brepgeom.WalkSweep(w, p); at > 0 && at < end && !slices.Contains(out, p) {
				out = append(out, p)
			}
		}
	}
	return out
}

// KeepCentre states that the wall stands on a circle about centre exactly, so
// that Delta moves its ends alone. It states nothing for a wall that records
// another centre or none.
func (f *Face) KeepCentre(centre sectionrecord.Point2) {
	if held, ok := CircleCentre(f.Wall); ok && held == centre && f.Delta != 0 {
		f.CarrierKnown, f.CarrierDelta = true, 0
	}
}

// normalRecord is the record of the swept face's wall, whose tag is surf and
// whose view is pp.
func (f Face) normalRecord(pp prismrecord.Payload, surf surfacegeom.Surface) *topo.NormalRef {
	var entries []float64
	if f.CarrierKnown {
		entries = []float64{f.CarrierDelta}
	}
	return topo.RefNormalRecord(pp.NewWallLift().Record(surf, []sectionrecord.CurveSegment{f.recordedWall()}, []int{0}, entries))
}

// recordedWall is the segment the swept face's wall records: WallLine where the
// face has one, else Wall.
func (f Face) recordedWall() sectionrecord.CurveSegment {
	if f.WallLine != nil {
		return *f.WallLine
	}
	return f.Wall
}

// DirectionWall is a segment with the direction of the swept face's wall: its
// recorded segment, a cut line taken whole. A whole line's recorded ends state
// its direction exactly, and a cut line's held ends do not.
func (f Face) DirectionWall() sectionrecord.CurveSegment {
	line, ok := f.recordedWall().(sectionrecord.LineSeg)
	if !ok {
		return f.Wall
	}
	if line.TStart < line.TEnd {
		line.TStart, line.TEnd = 0, 1
	} else {
		line.TStart, line.TEnd = 1, 0
	}
	return line
}

// Stack is the slabs an A1 result was built from
// (agent-docs/prism-boolean-design.md Part G §3 "A1 as a brep", §4.1): each slab's
// hole-free regions in the reference frame, and the section displacement
// every region carries. A further co-directional Union reads it as its
// operand's slabs (stackedunion.OperandFromPayload), and Section reads it to
// reconstruct planar profiles. Placement leaves it unchanged because it
// moves xform alone.
type Stack struct {
	Slabs []stackedrecord.Slab
	Delta float64
	// ExactCircles reports that every circle and arc of Slabs lies on the
	// circle of the wall it denotes: Delta displaces their ends alone.
	ExactCircles bool
	// Joined marks slabs that a later one-face Union added a region to
	// (prismboolean.KeepStack). They are no A1 operand: such a body joins the next one
	// through that route again, or from its remembered sources.
	Joined bool
	// Verbatim reports that every region of Slabs is an operand's own record
	// of an undisplaced section, so a further Union reads it without Delta
	// (stackedunion.OperandFromPayload), and so do the section and history
	// readers of that operand's slabs. Every other reader keeps Delta.
	Verbatim bool
}

// CutOperands are the exact prism records whose regularized Cut an eligible
// A7 BRep denotes for point queries. They do not make the BRep a Boolean
// operand; generic rebuilds discard them.
type CutOperands struct {
	Target prismrecord.Payload
	Tool   prismrecord.Payload
}

// Payload is the evaluator's record of an analytically trimmed body. Every
// face frame is stated in the payload's unplaced coordinates and xform places
// the whole body, as every payload does. stack is nil for every record but
// an A1 result's and a one-face Union's of one. loopBands holds a route L chamfer's or fillet's bands
// (agent-docs/modify-design.md Part G §4.2 step 5, agent-docs/modify-design.md Part L §4):
// each band's patches are faces of the body and no face of the record, and
// the body build attaches them (band.go, fillet.go). It
// is nil for every record route L did not build.
type Payload struct {
	// InsetRim requires world-space displacement charges after each placement.
	InsetRim bool
	Faces    []Face
	Xform    r3.Transform
	Stack    *Stack
	// MeshChord, when nonzero, is the coarsest chord in millimetres any mesh of
	// the body takes. The build sets it on a record with joined faces
	// (holdMeshChord), so no mesh or point reading of the body is looser than the
	// mesh Boolean of the same pair gives.
	MeshChord float64
	// PointQueryCut keeps the exact source prisms of a line-only crossing blind
	// cut for point queries. Generic rebuilds drop it.
	PointQueryCut *CutOperands
	// PointQueryBlend keeps the receiver of a Fillet or Chamfer and the wedges it
	// took or filled, for point queries. Generic rebuilds drop it.
	PointQueryBlend *BlendSource
	// SlabCut marks a record a blind Cut built through stackedunion's BRep build
	// (general-boolean §3 A7, A9). Like Stack, it admits the record to the
	// faceted-view fillet that runs after the receiver routes refuse
	// (agent-docs/modify-design.md Part T T3).
	SlabCut bool
	// OpenedSides marks an opened shell whose side is several rectangles
	// (OpenSide). A Fillet or Chamfer its exact routes refuse takes the faceted
	// view.
	OpenedSides bool
	// GridEdgeBlend has the ordinary edge blend beside this exact result
	// for verification questions the result leaves open.
	GridEdgeBlend bool
	// RoundedTubeSlot admits the ordinary Cut for open pair verification and
	// broad axial blend selection. The body digest includes this read flag.
	RoundedTubeSlot bool
	// CarrierCharge is the carrier alias charge a holed A1 union records
	// (general-boolean §3 "A1 as a brep", width band): the shared span width
	// that one circle carrier merging near-equal circles may lie from the walls
	// it stands for, or the scene's crossing charge where no class merges. It is
	// zero for every other record.
	CarrierCharge float64
	// SectionPair bounds both directions between a displaced record's boundary
	// and the denoted one, and admits the record to clearance (PairedCharge).
	SectionPair *SectionPair
	// RoundedShell states a rounded shell of a block, which the wall survey and
	// the mass properties read in closed form (ProvenShell).
	RoundedShell *RoundedShell
	LoopBands    []LoopBand
	// Junctions are the edges two band patches share, each minted once at
	// body build (agent-docs/modify-design.md Part V §6–§7); nil outside a
	// loop network.
	Junctions   []BandJunction
	BossShell   *prismshell.BossShellBand
	PocketShell *prismshell.PocketShellBand
	SidePocket  *SidePocketSection
	// BoxBevel is the chamfer of a box's outer edges
	// (agent-docs/modify-design.md Part G §4.3d and §4.3e); nil for every other record.
	BoxBevel *BoxBevel
	// loopPatches is each band's patch geometry, beside its role
	// chamferLoop(f,l,p), in band order, nil for a fillet band, whose
	// patches the readers take from the band record and the body's faces
	// (internal/brepfilletmesh/, brepFilletUndercuts). The body build fills it
	// (attachLoopBands); a record handed to the build carries none, and
	// the tessellator and the surveys read it from the payload the build
	// left on the body, as capblend.Payload.patches is read.
	LoopPatches [][]capblend.Patch
	// Upstream is the operand roles an analytic Boolean attributed to this
	// result's faces (topo.UpstreamRoles). Build stores the payload without
	// it, so a record derived from this one by copying it carries none; only
	// the Boolean's own attach and Placed set it on a body.
	Upstream topo.UpstreamRoles
	// Reads is the loop reads a rewrite hands to the build that follows it.
	// Build drops it, so no body's payload carries one.
	Reads *LoopReads
	// Walks is the segment walks shared the same way, and dropped the same way.
	Walks *WalkReads
	// ellipses are the corner ellipse lengths earlier builds worked out, read
	// by the build of a moved copy and never written.
	ellipses []ellipseRead
	// lengths is one build's view of them; Build drops it.
	lengths *ellipseKeeper
}

// SurveyClass names the payload class a staged survey diagnostic reports
// (internal/verifypublish), the name the evaluator has always published for it.
func (Payload) SurveyClass() string { return "brepPayload" }

func (f Face) Planar() bool { return f.Region != nil }

// reversed is the face with its outward side exchanged, the rule a record
// applies to a face of a cavity (agent-docs/modify-design.md Part G §3.3 step 5):
// a planar face flips outward, and a swept face walks its wall the other way
// and exchanges its start-line and end-line splits. Levels, frame and
// displacements are unchanged.
func (f Face) Reversed() Face {
	if f.Planar() {
		f.Outward = !f.Outward
		return f
	}
	f.Wall = brepgeom.ReverseSegment(f.Wall)
	if f.WallLine != nil {
		back := *f.WallLine
		back.TStart, back.TEnd = back.TEnd, back.TStart
		f.WallLine = &back
	}
	f.Side0, f.Side1 = f.Side1, f.Side0
	f.Rim0Cuts, f.Rim1Cuts = slices.Clone(f.Rim0Cuts), slices.Clone(f.Rim1Cuts)
	slices.Reverse(f.Rim0Cuts)
	slices.Reverse(f.Rim1Cuts)
	return f
}

// view is the prism the face's own frame, levels and displacements describe.
// A planar face's view carries its whole region at a zero height; a swept
// face's carries its one wall segment as an open single-segment loop, which
// only the per-segment readings (extents, witnesses) consume.
func (f Face) View(xform r3.Transform) prismrecord.Payload {
	pp := prismrecord.Payload{
		Frame: f.Frame, Xform: xform,
		Z0: f.Z0, Z1: f.Z1, Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta,
		SectionDelta: f.Delta, Rounded: f.Rounded,
	}
	if f.Planar() {
		pp.Profile = *f.Region
	} else {
		pp.Profile = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{f.Wall}}}
	}
	return pp
}

func (bp Payload) Transform() r3.Transform { return bp.Xform }

// Placed re-evaluates the record under the composed motion. A reflection is
// read at build time, as prismrecord.Payload.reflected() is, so the record itself is
// unchanged.
func (bp Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	bp.Xform = composed
	bp.PointQueryCut, bp.PointQueryBlend = nil, nil
	up := bp.Upstream
	body, err := build(ctx, env, bp)
	if err != nil || len(up) == 0 {
		return body, err
	}
	built, ok := body.Payload.(Payload)
	if !ok {
		return nil, fmt.Errorf("%w: the BRep build did not retain its payload", decaderr.ErrUnsupported)
	}
	built.Upstream = up
	body.Payload = built
	up.Apply(body)
	return body, nil
}

// AxialDelta is the largest level displacement over every face.
func (bp Payload) AxialDelta() float64 {
	var out float64
	for _, f := range bp.Faces {
		out = max(out, f.Z0Delta, f.Z1Delta)
	}
	return out
}

// sectionDelta is the largest section displacement over every face.
func (bp Payload) SectionDelta() float64 {
	var out float64
	for _, f := range bp.Faces {
		out = max(out, f.Delta)
	}
	return out
}

// assignRoles names every face by its index in the record: face(k) for a
// planar face and wall(k) for a swept one (§4.2).
func (bp Payload) AssignRoles() {
	for k := range bp.Faces {
		if bp.Faces[k].Planar() {
			bp.Faces[k].Role = fmt.Sprintf("face(%d)", k)
			continue
		}
		bp.Faces[k].Role = fmt.Sprintf("wall(%d)", k)
	}
}

// Embeds states every face frame in the first face's frame, the reference
// every reading is taken in. A face frame must share the reference origin bit
// for bit and carry each reference axis, or its negation, bit for bit as one of
// its own, with the map keeping handedness. Such a map is a signed permutation,
// so every coordinate and level carries over exactly and the record's records
// compare by identity (§4.2). Any other frame is decaderr.ErrUnsupported: this build has
// no exact map for it.
func Embeds(faces []Face) ([]brepgeom.Embed, error) {
	frames := make([]r3.Frame, len(faces))
	for fi, f := range faces {
		frames[fi] = f.Frame
	}
	return brepgeom.Embeds(frames, decaderr.ErrUnsupported)
}

// Falsify refuses a record no brep body matches (ErrDegenerate) or
// one this evaluator does not build (decaderr.ErrUnsupported): a face with neither or
// both of a region and a wall, a non-finite level or displacement, an empty
// sweep interval, a planar face whose two levels differ, a role that is empty
// or repeated, or a segment other than a line, a circle or an arc (§3 B2). It
// runs before topology and before chording, and repairs nothing.
func Falsify(ctx context.Context, bp Payload) error {
	return brepgeom.ValidateFaces(ctx, len(bp.Faces), func(i int) brepgeom.FaceRecord {
		f := bp.Faces[i]
		var region *brepgeom.Profile
		if f.Region != nil {
			region = &brepgeom.Profile{Outer: f.Region.Outer, Holes: f.Region.Holes}
		}
		return brepgeom.FaceRecord{
			Frame: f.Frame, Region: region, Wall: f.Wall,
			Z0: f.Z0, Z1: f.Z1, Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta,
			Side0: f.Side0, Side1: f.Side1,
			Delta: f.Delta, Role: f.Role,
		}
	})
}

// refView is the prism view of the reference frame (the first face's) under
// the placement: the one map every vertex, centroid and mesh point is lifted
// through.
func (bp Payload) RefView() prismrecord.Payload {
	return prismrecord.Payload{Frame: bp.Faces[0].Frame, Xform: bp.Xform}
}

// PrismFaceRecord is the face as the prism-read geometry takes it.
func PrismFaceRecord(f Face) brepgeom.PrismRectFace {
	return brepgeom.PrismRectFace{
		Frame: f.Frame, Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1,
		Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta, Split0: len(f.Side0) != 0,
		Split1: len(f.Side1) != 0, Outward: f.Outward, Role: f.Role,
		Carrier: f.WallCarrier,
	}
}

// PrismFaceRecords is every face of bp as the prism-read geometry takes it.
func (bp Payload) PrismFaceRecords() []brepgeom.PrismRectFace {
	faces := make([]brepgeom.PrismRectFace, len(bp.Faces))
	for i, f := range bp.Faces {
		faces[i] = PrismFaceRecord(f)
	}
	return faces
}

// NetworkTerms reads the record's loop network for its measurement terms
// (agent-docs/modify-design.md Part L §5.9): one shared edge per guest walk,
// its ends from the guest band's orig at its face's level, its inward axes
// the guest face's inward normal and the guest walk's inward normal in that
// face; and one sphere vertex per sphere junction, at the owner's corner, its
// inward axes the owner face's inward normal and the two walks' directions
// away from the corner, each marked touched where a band on the face normal
// to it has a role at that corner. Every coordinate is exact.
func (bp Payload) NetworkTerms(btopo *Topology) (filletband.NetworkTerms, error) {
	work := freeform.NewFreeformWork()
	walkOf := func(seg sectionrecord.CurveSegment) (survey2d.SegmentWalk, error) {
		return boundarywalk.WalkOf(seg, work)
	}
	var out filletband.NetworkTerms
	rat := func(c [3]float64) [3]*big.Rat {
		var q [3]*big.Rat
		for i, x := range c {
			q[i] = new(big.Rat).SetFloat64(x)
		}
		return q
	}
	inwardNormal := func(fi int) [3]int8 {
		e := btopo.Embeds[fi]
		var v [3]int8
		v[e.Axis[2]] = int8(e.Sign[2])
		if bp.Faces[fi].Outward {
			v[e.Axis[2]] = -v[e.Axis[2]]
		}
		return v
	}
	planeDir := func(fi int, d [2]float64) [3]int8 {
		e := btopo.Embeds[fi]
		var v [3]int8
		for i := range 2 {
			v[e.Axis[i]] = int8(e.Sign[i] * d[i])
		}
		return v
	}
	for _, b := range bp.LoopBands {
		for i, role := range b.Walks {
			if role != WalkGuest {
				continue
			}
			w, err := walkOf(b.Orig.Segments[i])
			if err != nil {
				return filletband.NetworkTerms{}, err
			}
			in, err := lineInward(w)
			if err != nil {
				return filletband.NetworkTerms{}, err
			}
			e, z := btopo.Embeds[b.Face], bp.Faces[b.Face].Z0
			out.Shared = append(out.Shared, filletband.SharedEdge{
				P: rat(e.Canon(w.StartU, w.StartV, z)), Q: rat(e.Canon(w.EndU, w.EndV, z)),
				Inward: [2][3]int8{inwardNormal(b.Face), planeDir(b.Face, in)},
			})
		}
	}
	for _, j := range bp.Junctions {
		if j.Kind != JunctionSphere {
			continue
		}
		ob := bp.LoopBands[j.Side.Band]
		k, n := j.Side.Corner, len(ob.Orig.Segments)
		prev, err := walkOf(ob.Orig.Segments[(k+n-1)%n])
		if err != nil {
			return filletband.NetworkTerms{}, err
		}
		cur, err := walkOf(ob.Orig.Segments[k])
		if err != nil {
			return filletband.NetworkTerms{}, err
		}
		e := btopo.Embeds[ob.Face]
		v := e.Canon(cur.StartU, cur.StartV, bp.Faces[ob.Face].Z0)
		// LB7's walks lie along axes, so each direction's sign is its unit.
		unitOf := func(du, dv float64) [2]float64 { return [2]float64{signOf(du), signOf(dv)} }
		away := [3][3]int8{inwardNormal(ob.Face),
			planeDir(ob.Face, unitOf(prev.StartU-prev.EndU, prev.StartV-prev.EndV)),
			planeDir(ob.Face, unitOf(cur.EndU-cur.StartU, cur.EndV-cur.StartV))}
		sv := filletband.SphereVertex{V: rat(v), Axes: away}
		for i, axis := range away {
			ai := -1
			for c := range 3 {
				if axis[c] != 0 {
					ai = c
				}
			}
			for _, b := range bp.LoopBands {
				if btopo.Embeds[b.Face].Axis[2] != ai || b.Corners == nil {
					continue
				}
				for kk, role := range b.Corners {
					seg := b.Orig.Segments[kk]
					sw, err := walkOf(seg)
					if err != nil {
						return filletband.NetworkTerms{}, err
					}
					if role != CornerPlain && btopo.Embeds[b.Face].Canon(sw.StartU, sw.StartV, bp.Faces[b.Face].Z0) == v {
						sv.Touched[i] = true
					}
				}
			}
		}
		out.Spheres = append(out.Spheres, sv)
	}
	return out, nil
}

// signOf is −1, 0 or +1 by the sign of x.
func signOf(x float64) float64 {
	switch {
	case x > 0:
		return 1
	case x < 0:
		return -1
	}
	return 0
}
