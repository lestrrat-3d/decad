package breploop

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// State owns one route-L record reading and its shared work budget.
type State struct {
	// cones keeps every reflex corner's cone (capblend.Payload.ConeCorners).
	cones        bool
	Payload      breprecord.Payload
	Topology     *breprecord.Topology
	Budget       *proofbound.WorkBudget
	LoopUse      map[[3]int]int
	Matched      []int
	Op           string
	Kind         breprecord.BandKind
	Setback      *capblend.Setback
	Selector     string
	SelectedText string
	// Touched holds (face, loop) of every touched loop of a loop network,
	// set by Selection.AdmitNetwork and read by classifyLoop; nil outside
	// one (agent-docs/modify-design.md Part V §6).
	Touched map[[2]int]struct{}
	// MatchedOpen maps a selected ordinal that matched no record edge to
	// the open terminal use of an earlier partial fillet band it matched
	// (agent-docs/modify-design.md Part V §7); −2 for two matches.
	MatchedOpen map[int]int
	// Displaced is set when the record's outline stands within a proven
	// distance of the one it denotes; every touched loop then passes
	// loopmotion.Prove (agent-docs/modify-design.md Part L §5.11).
	Displaced *Displaced
	// OwnDisplacement reads that distance from the record's own faces instead, for
	// a brep whose touched faces state one (faceDisplacement).
	OwnDisplacement bool
	// SplitArcs admits consecutive arcs on one circle: the state only reads the
	// selection, and the blend reads the outline with those arcs joined
	// (DisplacedOf).
	SplitArcs bool
	// Retry is a second attempt: it also boxes a selected arc's strip over its own angle for the clearance check, and
	// lets a partial chamfer along arcs take a hole loop.
	Retry bool
	// terminalOf maps an open use to the band terminal it bounds.
	terminalOf map[int]breprecord.TerminalRef
	// natural holds the budget steps naturalFaceLoops counted on each planar
	// face it passed, under the SplitArcs it read.
	natural map[naturalFace]uint64
	// reads keeps the fillet loops this state has read, for its own later
	// readers and for the build of the record it rewrites.
	reads breprecord.LoopReads
}

// naturalFace names one passed naturalFaceLoops reading.
type naturalFace struct {
	face      int
	splitArcs bool
}

// Sel is one touched planar loop and its classified neighbouring faces.
type Sel struct {
	Face, Loop int
	Beside     []Beside
	Sigma      float64
	Setback    capblend.Setback
	// Walks, Corners and SphereFaces are the loop network roles
	// ClassifyNetwork assigns (breprecord.LoopBand's fields of the same
	// names); nil outside a network.
	Walks       []breprecord.WalkRole
	Corners     []breprecord.CornerRole
	SphereFaces []uint8
}

// Beside is the use and far levels of one face beside a touched loop.
// FarDelta bounds how far each far level lies from the one it denotes.
// Touched marks a (pl) face whose loop there is itself a touched loop of the
// network: the band neither trims nor moves it.
// Terminal marks a (bt) segment, the terminal arc of an earlier partial
// fillet band, whose beside face is that band's cylinder (Part V §7).
type Beside struct {
	Use      int
	Planar   bool
	Far      []float64
	FarDelta []float64
	Nb       [2]int
	Touched  bool
	Terminal *breprecord.TerminalRef
}

// New builds one topology and budget, in the existing admission order.
func New(ctx context.Context, bp breprecord.Payload, op string, kind breprecord.BandKind,
	setback *capblend.Setback) (*State, error) {
	topo, err := breprecord.TopologyContext(ctx, bp)
	if err != nil {
		return nil, err
	}
	r := &State{Payload: bp, Topology: topo, Budget: proofbound.NewWorkBudget(ctx),
		LoopUse: map[[3]int]int{}, Op: op, Kind: kind, Setback: setback, natural: map[naturalFace]uint64{}}
	for ui, u := range topo.Uses {
		if u.Part == brepgeom.LoopSeg {
			r.LoopUse[[3]int{u.Face, u.Loop, u.Seg}] = ui
		}
	}
	r.terminalOf = map[int]breprecord.TerminalRef{}
	for bi, b := range bp.LoopBands {
		for k, t := range b.Terminals {
			if ui, ok := r.LoopUse[[3]int{t.Face, t.Loop, t.Seg}]; ok && topo.EdgeOf[ui] < 0 {
				r.terminalOf[ui] = breprecord.TerminalRef{Band: bi, Terminal: k}
			}
		}
	}
	return r, nil
}

// Refuse names a route-L refusal and its original complete selection.
func (r *State) Refuse(row, reason string) error {
	return r.RefuseWithSelection(row, reason, r.SelectedText)
}

// RefuseWithSelection names only an ordered subset of the original selection.
func (r *State) RefuseWithSelection(row, reason, selectedText string) error {
	return fmt.Errorf(`%w: this evaluator %s complete loops of planar brep faces through route L only where Table LB admits them; %s (modify-general %s); selector %s matched [%s]`,
		decaderr.ErrUnsupported, r.Op, reason, row, r.Selector, selectedText)
}

// partner is the other use of use ui's edge.
func (r *State) partner(ui int) int {
	pair := r.Topology.Edges[r.Topology.EdgeOf[ui]]
	if pair[0] == ui {
		return pair[1]
	}
	return pair[0]
}

// naturalFaceLoops is LB4 over one face: every segment runs over its natural
// range, and no loop of a planar face holds two consecutive segments on one
// carrier (route E's EB5). It returns the reason a face fails, or "".
//
// Every selected loop asks for its own face, so a planar face that passed is
// not read again: the repeat reports a cancelled budget and counts the same
// steps as the reading did. A budget that does not count its steps reads the
// face again.
func (r *State) naturalFaceLoops(fi int) (string, error) {
	f := r.Payload.Faces[fi]
	if !f.Planar() {
		if !brepgeom.NaturalRange(f.Wall) {
			return fmt.Sprintf(`brep face %s's wall runs over a narrowed range`, f.Role), nil
		}
		return "", nil
	}
	key := naturalFace{face: fi, splitArcs: r.SplitArcs}
	if steps, ok := r.natural[key]; ok {
		if err := r.Budget.Err(); err != nil {
			return "", err
		}
		_, err := r.Budget.StepN(steps)
		return "", err
	}
	before, counted := r.Budget.CountedSteps()
	loops, err := offset2d.ProfileCornerLoopsBudget(r.Budget, *f.Region)
	if err != nil {
		return "", err
	}
	for li, loop := range append([]sectionrecord.LoopRecord{f.Region.Outer}, f.Region.Holes...) {
		for _, seg := range loop.Segments {
			if !brepgeom.NaturalRange(seg) {
				return fmt.Sprintf(`brep face %s holds a segment over a narrowed range`, f.Role), nil
			}
		}
		walks := loops[li].Walks
		if len(walks) != len(loop.Segments) {
			return fmt.Sprintf(`brep face %s holds two consecutive segments on one line`, f.Role), nil
		}
		n := len(walks)
		for i, w := range walks {
			next := walks[(i+1)%n]
			if !r.SplitArcs && n > 1 && w.IsCircular() && next.IsCircular() && !w.Closed && !next.Closed &&
				w.CU == next.CU && w.CV == next.CV && w.Radius == next.Radius && (w.Th1 > w.Th0) == (next.Th1 > next.Th0) {
				return fmt.Sprintf(`brep face %s holds two consecutive arcs on one circle`, f.Role), nil
			}
		}
	}
	if after, _ := r.Budget.CountedSteps(); counted {
		r.natural[key] = after - before
	}
	return "", nil
}

// classifyLoop is LB3, LB4 and LB6 (SL2) on one touched loop of face F,
// whose normal runs along reference axis n. Each segment's edge pairs with a
// face that is (sw), swept along n with the segment as a rim over its natural
// range and no side-line split, or (pl), planar across another axis, holding
// the segment as a loop segment whose two neighbours are lines along n. Every
// such face, and F, passes LB4. The faces' far ends must all lie on one side
// of F (LB6): against F's outward normal the walls descend into the body
// (sigma −1), along it they rise off F (sigma +1).
func (r *State) ClassifyLoop(sel *Sel) error { return r.classifyLoop(sel, nil) }

// ClassifyPartialLoop is ClassifyLoop over the selected segments of a partial
// loop alone. A partial band moves only the selected walls; an unselected
// segment keeps its face, so that face neither needs a reading nor takes part
// in LB6, and its Beside stays zero. A chain end's terminal face is read and
// rewritten by route E's gates instead.
func (r *State) ClassifyPartialLoop(sel *Sel, selected []bool) error {
	if len(selected) != len(r.Topology.Planar[sel.Face][sel.Loop]) {
		return r.Refuse("SL1", `the partial selection does not match its loop`)
	}
	return r.classifyLoop(sel, selected)
}

// classifyLoop reads every segment of the loop, or with a non-nil selected
// only the selected ones.
func (r *State) classifyLoop(sel *Sel, selected []bool) error {
	f := r.Payload.Faces[sel.Face]
	eF := r.Topology.Embeds[sel.Face]
	n := eF.Axis[2]
	level := eF.Canon(0, 0, f.Z0)[n]
	outward := -eF.Sign[2]
	if f.Outward {
		outward = eF.Sign[2]
	}
	refuse := func(reason string) error { return r.Refuse("SL2", reason) }
	why, err := r.naturalFaceLoops(sel.Face)
	if err != nil {
		return err
	}
	if why != "" {
		return refuse(why)
	}
	segs := len(r.Topology.Planar[sel.Face][sel.Loop])
	sel.Beside = make([]Beside, segs)
	for s := range segs {
		if selected != nil && !selected[s] {
			continue
		}
		if err := survey2d.WallBudgetStep(r.Budget); err != nil {
			return err
		}
		if lu := r.LoopUse[[3]int{sel.Face, sel.Loop, s}]; r.Topology.EdgeOf[lu] < 0 {
			// An open use: an earlier band's terminal arc, read before the
			// partner, which an open use does not have (class (bt)).
			b, err := r.terminalBeside(sel, s, lu, n, level)
			if err != nil {
				return err
			}
			for _, far := range b.Far {
				sense := -1.0
				if (far > level) == (outward > 0) {
					sense = 1
				}
				if sel.Sigma == 0 {
					sel.Sigma = sense
				}
				if sel.Sigma != sense {
					return refuse(fmt.Sprintf(`the faces beside brep face %s's loop leave it on both sides`, f.Role))
				}
			}
			sel.Beside[s] = b
			continue
		}
		pu := r.Topology.Uses[r.partner(r.LoopUse[[3]int{sel.Face, sel.Loop, s}])]
		a := r.Payload.Faces[pu.Face]
		eA := r.Topology.Embeds[pu.Face]
		b := Beside{Use: r.partner(r.LoopUse[[3]int{sel.Face, sel.Loop, s}])}
		switch {
		case !a.Planar() && eA.Axis[2] == n && brepgeom.IsRim(pu.Part):
			if selected != nil && len(a.Side0)+len(a.Side1) > 0 {
				return refuse(fmt.Sprintf(`brep face %s beside the loop has a split side line`, a.Role))
			}
			// The band moves the rim, so it ends before the first split. The
			// largest bound of the end and the splits holds for whichever of
			// them the denoted wall reaches first.
			far, farDelta := a.Z1, a.Z1Delta
			if pu.Part == brepgeom.Rim1 {
				far, farDelta = a.Z0, a.Z0Delta
			}
			for _, split := range slices.Concat(a.Side0, a.Side1) {
				if pu.Part == brepgeom.Rim1 {
					far = max(far, split.Z)
				} else {
					far = min(far, split.Z)
				}
				farDelta = max(farDelta, split.ZDelta)
			}
			b.FarDelta = []float64{farDelta}
			b.Far = []float64{eA.Sign[2]*far + 0}
		case a.Planar() && eA.Axis[2] != n && pu.Part == brepgeom.LoopSeg:
			b.Planar = true
			_, b.Touched = r.Touched[[2]int{pu.Face, pu.Loop}]
			nA := len(r.Topology.Planar[pu.Face][pu.Loop])
			for k, s2 := range [2]int{(pu.Seg + nA - 1) % nA, (pu.Seg + 1) % nA} {
				ui := r.LoopUse[[3]int{pu.Face, pu.Loop, s2}]
				nu := r.Topology.Uses[ui]
				far, ok := brepLineAlong(nu, n, level)
				if !ok {
					return refuse(fmt.Sprintf(`brep face %s beside the loop continues past the loop's vertex on a segment that is not a straight line along the face's normal`, a.Role))
				}
				b.Far = append(b.Far, far)
				b.FarDelta = append(b.FarDelta, a.Delta)
				b.Nb[k] = ui
				// At a reflex corner the neighbour line runs away from the face, as the sides of an opening do below which
				// the face goes on: the line then says nothing of which side of brep face F the face lies on.
				if inward := brepgeom.PlanarInwardAlong(pu, r.Topology.Embeds, n); inward*(far-level) <= 0 {
					return refuse(fmt.Sprintf(`the faces beside brep face %s's loop leave it on both sides`, f.Role))
				}
			}
		default:
			return refuse(fmt.Sprintf(`brep face %s beside the loop neither sweeps along brep face %s's normal nor holds the loop's edge as a plane across another axis`, a.Role, f.Role))
		}
		why, err := r.naturalFaceLoops(pu.Face)
		if err != nil {
			return err
		}
		if why != "" {
			return refuse(why)
		}
		for _, far := range b.Far {
			sense := -1.0
			if (far > level) == (outward > 0) {
				sense = 1
			}
			if sel.Sigma == 0 {
				sel.Sigma = sense
			}
			if sel.Sigma != sense {
				return refuse(fmt.Sprintf(`the faces beside brep face %s's loop leave it on both sides`, f.Role))
			}
		}
		sel.Beside[s] = b
	}
	return nil
}

// brepLineAlong reads one neighbouring segment of a (pl) face: a straight
// line whose ends differ only in reference coordinate n, one end at level.
// It returns the other end's coordinate along n.
func brepLineAlong(u brepgeom.Use, n int, level float64) (float64, bool) {
	if !u.Walk.IsLine() {
		return 0, false
	}
	for i := range 3 {
		if i != n && u.From[i] != u.To[i] {
			return 0, false
		}
	}
	switch {
	case u.From[n] == level && u.To[n] != level:
		return u.To[n], true
	case u.To[n] == level && u.From[n] != level:
		return u.From[n], true
	default:
		return 0, false
	}
}

func (r *State) RefuseAsymmetricLoop(row, reason string) error {
	return fmt.Errorf(`%w: %s (modify-reach %s); selector %s matched [%s]`, decaderr.ErrUnsupported,
		reason, row, r.Selector, r.SelectedText)
}

// requireBandReach is LB5 (reach SX7): the band reaches ds along every face
// beside its loop and must stop short of that face's far end. The reach is
// summed per face end: a (sw) face trimmed from both ends, or a (pl) face's
// neighbouring line claimed from both, must keep a part of its own. The sum
// rounds up and takes in the bounds of both levels, so the denoted band stops
// short of the denoted end.
func (r *State) RequireBandReach(sels []Sel) error {
	type piece struct{ face, use int }
	reach := map[piece]float64{}
	slack := 0.0
	if r.OwnDisplacement {
		slack = r.displacementMargin()
	}
	for _, sel := range sels {
		f := r.Payload.Faces[sel.Face]
		eF := r.Topology.Embeds[sel.Face]
		level := eF.Canon(0, 0, f.Z0)[eF.Axis[2]]
		for _, b := range sel.Beside {
			// A touched beside face is not trimmed, so the band claims no
			// reach on it; its own cap contour refuses SX6 where it is too
			// narrow for the radius.
			if b.Touched {
				continue
			}
			a := r.Payload.Faces[r.Topology.Uses[b.Use].Face]
			if b.Terminal != nil {
				a = r.Payload.Faces[r.Payload.LoopBands[b.Terminal.Band].Face]
			}
			for k, far := range b.Far {
				key := piece{face: r.Topology.Uses[b.Use].Face, use: -1}
				height := math.Abs(far - level)
				switch {
				case b.Terminal != nil:
					// A (bt) wall is the earlier band's cylinder along its
					// terminal walk (Part V §7).
					key = piece{face: -1 - b.Terminal.Band, use: r.Payload.LoopBands[b.Terminal.Band].Terminals[b.Terminal.Terminal].Walk}
				case b.Planar:
					key.use = b.Nb[k]
				}
				reach[key] = proofbound.AbsSumUpper(reach[key], sel.Setback.AxialUpper(), slack)
				if proofbound.AbsSumUpper(reach[key], b.FarDelta[k], f.Z0Delta, proofarith.AddRoundError(far, -level, far-level)) >= height {
					return fmt.Errorf(`%w: the %s band on brep face %s's loop reaches or passes the far end of brep face %s beside it (%.6g mm of %.6g mm); a merging kernel is not available (modify-reach SX7); selector %s matched [%s]`,
						decaderr.ErrUnsupported, r.Kind, f.Role, a.Role, reach[key], height, r.Selector, r.SelectedText)
				}
			}
		}
	}
	return nil
}

// loopFaceView is the cap blend view of one face F and its touched loops:
// F's region and level, each loop chamfered on the cap its band's material
// sense names, both caps at the call's setbacks. The shipped cap-loop gates
// read F's loops through it exactly as they read a prism's cap loops.
func (r *State) loopFaceView(fi int, sels []Sel) capblend.Payload {
	f := r.Payload.Faces[fi]
	cbp := capblend.Payload{
		Profile: *f.Region, Frame: f.Frame, Xform: r.Payload.Xform,
		Z0: f.Z0, Z1: f.Z0, Z0Delta: f.Z0Delta, Z1Delta: f.Z0Delta,
		Start: *r.Setback, End: *r.Setback,
		StartLoops: map[int]bool{}, EndLoops: map[int]bool{},
		Fillet: r.Kind == breprecord.BandFillet, ConeCorners: r.cones,
	}
	for _, sel := range sels {
		if sel.Face != fi {
			continue
		}
		band := breprecord.LoopBand{Sigma: sel.Sigma, Setback: sel.Setback}
		if band.MatSign(f) > 0 {
			cbp.StartLoops[sel.Loop] = true
			cbp.Start = sel.Setback
		} else {
			cbp.EndLoops[sel.Loop] = true
			cbp.End = sel.Setback
		}
	}
	return cbp
}

// rewriteLoopFaces is modify-general §4.2 steps 1 to 5 over every touched
// loop, after Table LB's topology gates (stage 3: LB3, LB4, LB6, then LB5). Per
// face F holding touched loops, stage 4 builds each cap contour (SX6) and
// decides SX13's axial and radial halves, and a fillet's corners take Table
// LF's classes (loop-fillet SF1); stage 5 runs SX14, then F's
// rewritten region faces modify §5's audit (S8, S7 — the contour against F's
// other loops, read as SX7/SX12 — and S9) at the setback and at the top of its
// conversion span. In a loop network (net non-nil) a face beside a walk that
// is itself touched is neither trimmed nor moved, a corner two bands claim at
// a sphere vertex merges (TrimPlanar), each band records its roles, and the
// payload records net's junctions (agent-docs/modify-design.md Part V §6).
// Each (sw) face's level at F moves to the side level, and
// each (pl) face's segment on the loop moves there along F's normal with its
// two neighbouring lines shortened by d, the connector-free trim route E
// applies, and the (pl) face then faces the same audit (S8, S6, S7, S9). F's
// section displacement takes every touched loop's contour displacement
// (modify-general §7). The result keeps the receiver's bands and records one
// more per touched loop.
func (r *State) RewriteLoopFaces(ctx context.Context, sels []Sel, net *Network) (breprecord.Payload, error) {
	return r.mitredLoopFaces(ctx, sels, net, true)
}

// RewriteAuditedLoopFaces builds a component of a composed rewrite. The caller
// must already prove that the component's sweep and all other faces form the
// denoted result together. The component still runs its section and wall audits.
func (r *State) RewriteAuditedLoopFaces(ctx context.Context, sels []Sel, net *Network) (breprecord.Payload, error) {
	return r.mitredLoopFaces(ctx, sels, net, false)
}

// mitredLoopFaces is rewriteLoopFaces with reflex corners of straight walls
// mitred, and where that refuses, again with their cones, whose refusal stands.
// A displaced outline keeps the cones: loopmotion.Prove bounds a reflex corner
// as the arc about it, and has no term for a miter there, which moves by up to
// 1/sin of the walls' angle times what one wall moves.
func (r *State) mitredLoopFaces(ctx context.Context, sels []Sel, net *Network, checkClearance bool) (breprecord.Payload, error) {
	r.cones = r.Displaced != nil || r.OwnDisplacement
	out, err := r.rewriteLoopFaces(ctx, sels, net, checkClearance)
	if err == nil || ctx.Err() != nil || r.Kind != breprecord.BandChamfer || r.cones {
		return out, err
	}
	r.cones = true
	return r.rewriteLoopFaces(ctx, sels, net, checkClearance)
}

func (r *State) rewriteLoopFaces(ctx context.Context, sels []Sel, net *Network, checkClearance bool) (breprecord.Payload, error) {
	var faceOrder []int
	for _, sel := range sels {
		if !slices.Contains(faceOrder, sel.Face) {
			faceOrder = append(faceOrder, sel.Face)
		}
	}

	// Stage 4: the contours exist (SX6), and the setback survives float64 at
	// each side level (SX13's axial half) and each circular wall's radius
	// (its radial half).
	mixed := make(map[int]momentinput.Profile, len(faceOrder))
	views := make(map[int]capblend.Payload, len(faceOrder))
	for _, fi := range faceOrder {
		cbp := r.loopFaceView(fi, sels)
		views[fi] = cbp
		profile, err := capblend.MixedOffsetProfile(r.Budget, cbp)
		if err != nil {
			return breprecord.Payload{}, r.WrapFace(fi, capband.ChamferDropError(err))
		}
		mixed[fi] = profile
		if err := capblend.RequireLevelsSeparate(cbp); err != nil {
			return breprecord.Payload{}, r.WrapFace(fi, err)
		}
	}
	work := freeform.NewFreeformWork()
	for _, sel := range sels {
		setback := sel.Setback
		cl, err := capblend.OneLoopCornerLoop(r.Budget, r.Payload.Faces[sel.Face].RegionLoop(sel.Loop), work)
		if err != nil {
			return breprecord.Payload{}, err
		}
		if len(cl.Walks) == 1 && cl.Walks[0].Closed {
			_, err = capband.BandRadius(cl.Walks[0], setback.Dc, offset2d.ShellTol)
		} else {
			_, err = views[sel.Face].OffsetJoins(r.Budget, sel.Loop, cl, setback.Dc)
		}
		if err != nil {
			return breprecord.Payload{}, r.WrapFace(sel.Face, err)
		}
		// SF1 (loop-fillet §6): every corner of a fillet's loop takes a class of
		// Table LF.
		if r.Kind == breprecord.BandFillet {
			f := r.Payload.Faces[sel.Face]
			if _, err := r.reads.Of(r.Budget, f.RegionLoop(sel.Loop), setback.Dc, setback.DcDelta, f.Role, work); err != nil {
				return breprecord.Payload{}, r.WrapFace(sel.Face, err)
			}
		}
	}

	// Stage 5: SX14 at every miter corner beside a circular wall, then each
	// face's rewritten region.
	for _, fi := range faceOrder {
		if err := capblend.RequireCornerLoci(r.Budget, views[fi]); err != nil {
			return breprecord.Payload{}, r.WrapFace(fi, err)
		}
		region := *r.Payload.Faces[fi].Region
		if err := offset2d.AuditOffsetSectionBudget(r.Budget, region, mixed[fi]); err != nil {
			return breprecord.Payload{}, r.WrapFace(fi, capband.ChamferAuditError(err))
		}
		if err := capblend.AuditSetbackSpan(r.Budget, region, views[fi]); err != nil { //nolint:contextcheck // the span audit reads no context-bound contour displacement; r.Budget carries the cancellation
			return breprecord.Payload{}, r.WrapFace(fi, err)
		}
	}

	faces := slices.Clone(r.Payload.Faces)
	for _, fi := range faceOrder {
		region := mixed[fi]
		faces[fi].Region = &region
	}
	trims := map[int][]map[int]*offset2d.Blend{}
	bands := slices.Clone(r.Payload.LoopBands)
	junctions := slices.Clone(r.Payload.Junctions)
	var sphere map[[3]float64]struct{}
	if net != nil {
		sphere = net.sphere
		for _, j := range net.Junctions {
			j.Side.Band += len(bands)
			j.End.Band += len(bands)
			junctions = append(junctions, j)
		}
	}
	var strips []blendStrip
	read, reach := map[int]struct{}{}, 0.0
	// A loop network's vertex, and a corner beside an earlier blend, can take a sphere, which changes more than the
	// two strips' circles: only the whole corner square is read there.
	round := r.Kind == breprecord.BandFillet && net == nil && len(r.Payload.LoopBands) == 0
	for _, sel := range sels {
		setback := sel.Setback
		f := r.Payload.Faces[sel.Face]
		eF := r.Topology.Embeds[sel.Face]
		n := eF.Axis[2]
		band := breprecord.LoopBand{Face: sel.Face, Loop: sel.Loop, Orig: sectionrecord.CloneLoopRecord(f.RegionLoop(sel.Loop)), Setback: setback, Sigma: sel.Sigma, Kind: r.Kind, ConeCorners: r.cones,
			Walks: slices.Clone(sel.Walks), Corners: slices.Clone(sel.Corners), SphereFaces: slices.Clone(sel.SphereFaces)}
		r.reads.Carry(f.RegionLoop(sel.Loop), band.Orig, setback.Dc, setback.DcDelta)
		delta, err := views[sel.Face].LoopContourDelta(ctx, sel.Loop, band.Orig, setback.Dc, setback.DcDelta)
		if err != nil {
			return breprecord.Payload{}, r.WrapFace(sel.Face, err)
		}
		if r.Displaced != nil || r.OwnDisplacement {
			if band.Motion, err = r.proveMotion(sel); err != nil {
				return breprecord.Payload{}, err
			}
			delta = proofbound.AbsSumUpper(delta, band.Motion.Shift)
		}
		faces[sel.Face].Delta = math.Max(faces[sel.Face].Delta, delta)
		sideZ, sideDelta := band.SideLevel(f)
		sideRef := eF.Canon(0, 0, sideZ)[n]
		if checkClearance {
			cl, err := capblend.OneLoopCornerLoop(r.Budget, f.RegionLoop(sel.Loop), work)
			if err != nil {
				return breprecord.Payload{}, err
			}
			var joins []offset2d.Join
			if len(cl.Walks) != 1 || !cl.Walks[0].Closed {
				if joins, err = views[sel.Face].OffsetJoins(r.Budget, sel.Loop, cl, setback.Dc); err != nil {
					return breprecord.Payload{}, r.WrapFace(sel.Face, err)
				}
			}
			own, ok := r.stripsOf(sel, nil, cl.Walks, joins, setback, sideRef, round)
			if !ok {
				return breprecord.Payload{}, r.Refuse("SL1", `a blended loop takes a free-form walk`)
			}
			strips, reach = append(strips, own...), max(reach, proofbound.AbsSumUpper(faces[sel.Face].Delta, sideDelta))
			read[sel.Face] = struct{}{}
		}
		for s, b := range sel.Beside {
			if checkClearance && b.Terminal == nil {
				read[r.Topology.Uses[b.Use].Face] = struct{}{}
			}
			if b.Terminal != nil {
				// A (bt) segment changes no record face: the earlier band's
				// terminal moves the radius into the body and becomes a
				// junction with this band's side (Part V §7).
				k := b.Terminal.Terminal
				bt := &bands[b.Terminal.Band]
				bt.Terminals = slices.Clone(bt.Terminals)
				bt.Terminals[k].Shift, bt.Terminals[k].ShiftDelta = setback.Ds, sideDelta
				none := breprecord.BandPlace{Band: -1, Walk: -1, Corner: -1, End: -1, Terminal: -1}
				side, end := none, none
				side.Band, side.Walk = len(bands), s
				end.Band, end.Terminal = b.Terminal.Band, k
				junctions = append(junctions, breprecord.BandJunction{Kind: breprecord.JunctionTerminal, Side: side, End: end})
				continue
			}
			if b.Touched {
				continue
			}
			pu := r.Topology.Uses[b.Use]
			eA := r.Topology.Embeds[pu.Face]
			a := &faces[pu.Face]
			if !b.Planar {
				local := eA.Sign[2]*sideRef + 0
				if pu.Part == brepgeom.Rim0 {
					a.Z0, a.Z0Delta = local, proofbound.AbsSumUpper(math.Max(a.Z0Delta, f.Z0Delta), sideDelta)
				} else {
					a.Z1, a.Z1Delta = local, proofbound.AbsSumUpper(math.Max(a.Z1Delta, f.Z0Delta), sideDelta)
				}
				continue
			}
			if err := r.TrimPlanar(trims, pu, n, sideRef, setback.Ds, sphere); err != nil {
				return breprecord.Payload{}, err
			}
			if r.OwnDisplacement {
				a.Delta = proofbound.AbsSumUpper(a.Delta, sideDelta)
			} else {
				a.Delta = math.Max(a.Delta, sideDelta)
			}
		}
		bands = append(bands, band)
	}

	// A face no audit here reads can still cross a blend in space.
	if checkClearance {
		if err := r.requireBlendClear(strips, read, reach, false); err != nil {
			return breprecord.Payload{}, err
		}
	}

	// The (pl) faces' audit, after every face F's.
	var planarOrder []int
	for fi := range trims {
		planarOrder = append(planarOrder, fi)
	}
	slices.Sort(planarOrder)
	for _, fi := range planarOrder {
		f := r.Payload.Faces[fi]
		loops, err := offset2d.ProfileCornerLoopsBudget(r.Budget, *f.Region)
		if err != nil {
			return breprecord.Payload{}, err
		}
		profile, _, err := offset2d.RewriteProfileBudget(r.Budget, *f.Region, loops, trims[fi])
		if err != nil {
			return breprecord.Payload{}, err
		}
		if err := offset2d.AuditRewriteBudget(r.Budget, *f.Region, profile, loops, trims[fi]); err != nil {
			return breprecord.Payload{}, r.WrapFace(fi, sectionaudit.RenderCoordinates(err))
		}
		faces[fi].Region = &profile
	}
	out := breprecord.Payload{Faces: faces, Xform: r.Payload.Xform, LoopBands: bands, Junctions: junctions, BoxBevel: r.Payload.BoxBevel, Reads: &r.reads, Walks: r.Payload.Walks}
	out.AssignRoles()
	return out, nil
}

// trimPlanar marks one (pl) face's trim: the segment use pu walks moves to
// the side level along reference axis n, as a connector-free blend at each
// of its two corners whose foot is the moved end and whose cutback on the
// neighbouring line is d. A corner two bands claim is SL2, except a sphere
// vertex of a loop network (sphere holds its reference coordinates; nil
// outside one): there the corner keeps one blend whose feet are the corner
// moved along both bands' axes, an exact sum of two axis offsets, with both
// cutbacks set (agent-docs/modify-design.md Part V §6).
func (r *State) TrimPlanar(trims map[int][]map[int]*offset2d.Blend, pu brepgeom.Use, n int, sideRef, d float64,
	sphere map[[3]float64]struct{}) error {
	f := r.Payload.Faces[pu.Face]
	loops, err := offset2d.ProfileCornerLoopsBudget(r.Budget, *f.Region)
	if err != nil {
		return err
	}
	if trims[pu.Face] == nil {
		trims[pu.Face] = make([]map[int]*offset2d.Blend, len(loops))
		for i := range trims[pu.Face] {
			trims[pu.Face][i] = map[int]*offset2d.Blend{}
		}
	}
	e := r.Topology.Embeds[pu.Face]
	walks := loops[pu.Loop].Walks
	count := len(walks)
	seg := walks[pu.Seg]
	for c, at := range [2][2]float64{{seg.StartU, seg.StartV}, {seg.EndU, seg.EndV}} {
		moved := e.Canon(at[0], at[1], f.Z0)
		moved[n] = sideRef
		local := e.Local(moved)
		p := sectionrecord.Point2{U: local[0], V: local[1]}
		trim := &offset2d.Blend{FA: p, FB: p}
		ci := pu.Seg
		if c == 0 {
			trim.CutbackA = d
		} else {
			trim.CutbackB = d
			ci = (pu.Seg + 1) % count
		}
		if old := trims[pu.Face][pu.Loop][ci]; old != nil {
			_, atSphere := sphere[e.Canon(at[0], at[1], f.Z0)]
			if !atSphere || old.Connector != nil || (c == 0 && old.CutbackA != 0) || (c == 1 && old.CutbackB != 0) {
				return r.Refuse("SL2", fmt.Sprintf(`a corner of brep face %s beside the loop is claimed by two bands`, f.Role))
			}
			foot := e.Canon(old.FA.U, old.FA.V, f.Z0)
			foot[n] = sideRef
			l := e.Local(foot)
			merged := sectionrecord.Point2{U: l[0], V: l[1]}
			old.FA, old.FB = merged, merged
			if c == 0 {
				old.CutbackA = d
			} else {
				old.CutbackB = d
			}
			continue
		}
		trims[pu.Face][pu.Loop][ci] = trim
	}
	return nil
}

// wrapFace names the face a refusal of one face's rewrite came from and the
// selection, passing a context error through unwrapped.
func (r *State) WrapFace(fi int, err error) error {
	if errors.Is(err, context.Canceled) {
		return context.Canceled
	}
	if errors.Is(err, context.DeadlineExceeded) {
		return context.DeadlineExceeded
	}
	return fmt.Errorf(`%w; in brep face %s; selector %s matched [%s]`,
		err, r.Payload.Faces[fi].Role, r.Selector, r.SelectedText)
}

// terminalBeside is Table LB's class (bt) (agent-docs/modify-design.md Part V
// §7) for segment s of sel's loop, whose use lu is open: the terminal arc of
// an earlier partial fillet band bt, terminal k. It is admitted, else SL6,
// when bt is a fillet band that removes material; its terminal walk w is a
// straight line whose recorded ends differ only along F's normal axis n; the
// segment is an arc of radius exactly bt's radius centred exactly on w's
// offset axis; w's other end, at a distance H > 0 along n, is a G1 meridian
// (LF5, or an LF9 sphere's) or another terminal; and the terminal has not
// been shifted. The face beside the segment is bt's cylinder, swept along n
// to w's other end.
func (r *State) terminalBeside(sel *Sel, s, lu, n int, level float64) (Beside, error) {
	refuse := func(reason string) error { return r.Refuse("SL6", reason) }
	f := r.Payload.Faces[sel.Face]
	ref, ok := r.terminalOf[lu]
	if r.Kind != breprecord.BandFillet {
		return Beside{}, refuse(fmt.Sprintf(`brep face %s's loop holds an earlier band's terminal, which only a later fillet rounds`, f.Role))
	}
	if !ok {
		return Beside{}, refuse(fmt.Sprintf(`a segment of brep face %s's loop is a band boundary edge that is no earlier fillet band's terminal arc`, f.Role))
	}
	bt := r.Payload.LoopBands[ref.Band]
	t := bt.Terminals[ref.Terminal]
	switch {
	case bt.Kind != breprecord.BandFillet || bt.Selected == nil || bt.Sigma != -1:
		return Beside{}, refuse(fmt.Sprintf(`brep face %s's loop holds a terminal of an earlier band that is no partial fillet removing material`, f.Role))
	case t.Shift != 0:
		return Beside{}, refuse(fmt.Sprintf(`brep face %s's loop holds a terminal an earlier loop fillet already moved`, f.Role))
	}
	bf := r.Payload.Faces[bt.Face]
	be := r.Topology.Embeds[bt.Face]
	line, ok := bt.Orig.Segments[t.Walk].(sectionrecord.LineSeg)
	if !ok {
		return Beside{}, refuse(`an earlier band's terminal walk is not straight`)
	}
	// A line drawn against its loop walks from End to Start.
	if line.TStart > line.TEnd {
		line.Start, line.End = line.End, line.Start
	}
	from, to := be.Canon(line.Start.U, line.Start.V, bf.Z0), be.Canon(line.End.U, line.End.V, bf.Z0)
	for i := range 3 {
		if i != n && from[i] != to[i] {
			return Beside{}, refuse(`an earlier band's terminal walk does not run along the face's normal`)
		}
	}
	atEnd := 0
	switch {
	case from[n] == level && to[n] != level:
	case to[n] == level && from[n] != level:
		atEnd = 1
	default:
		return Beside{}, refuse(`an earlier band's terminal walk does not end on the face`)
	}
	far := to[n]
	if atEnd == 1 {
		far = from[n]
	}
	w := r.Topology.Planar[sel.Face][sel.Loop][s]
	du, dv := line.End.U-line.Start.U, line.End.V-line.Start.V
	dc := bt.Setback.Dc
	sideZ, _ := bt.SideLevel(bf)
	// The walk runs along one axis (rule 2), so its offset axis is its line
	// moved exactly dc along the inward normal (−dv, du), by sign.
	axis := be.Canon(line.Start.U-math.Copysign(dc, dv)*nonZero(dv), line.Start.V+math.Copysign(dc, du)*nonZero(du), sideZ)
	centre := r.Topology.Embeds[sel.Face].Canon(w.CU, w.CV, r.Payload.Faces[sel.Face].Z0)
	if !w.IsCircular() || w.Closed || w.Radius != dc {
		return Beside{}, refuse(`an earlier band's terminal arc is no open arc of that band's radius`)
	}
	for i := range 3 {
		if i != n && centre[i] != axis[i] {
			return Beside{}, refuse(`an earlier band's terminal arc is not centred on its walk's axis`)
		}
	}
	// w's other end: the corner at its start or after its end in bt's loop.
	nw := len(bt.Orig.Segments)
	other := t.Walk
	if atEnd == 0 {
		other = (t.Walk + 1) % nw
	}
	neighbour := (other + nw - 1) % nw
	if neighbour == t.Walk {
		neighbour = other
	}
	terminalThere := !bt.Selected[neighbour]
	if !terminalThere {
		fr, err := r.reads.Of(r.Budget, bt.Orig, dc, bt.Setback.DcDelta, bf.Role, freeform.NewFreeformWork())
		if err != nil {
			return Beside{}, r.WrapFace(bt.Face, err)
		}
		if fr.Loop.Corners[other] != filletband.Tangent {
			return Beside{}, refuse(`an earlier band's terminal walk ends at a corner other than a G1 meridian or another terminal`)
		}
	}
	return Beside{Use: lu, Far: []float64{far}, FarDelta: []float64{bf.Delta}, Terminal: &ref}, nil
}

// nonZero is 1 for a nonzero x and 0 for zero.
func nonZero(x float64) float64 {
	if x == 0 {
		return 0
	}
	return 1
}
