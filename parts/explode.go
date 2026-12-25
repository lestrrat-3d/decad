package parts

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/explodeplan"
	"github.com/lestrrat-3d/decad/internal/heldproof"
	"github.com/lestrrat-3d/decad/internal/jointinfer"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// PullSource says where the direction a part was pulled in came from.
type PullSource int

const (
	PullNone         PullSource = iota // the ground, or a part no joint reaches
	AxisFromFaces                      // the axis of the matched cylinder faces
	AxisDeclared                       // the joint's declared Axis
	FaceNormal                         // the normal of the matched contact faces
	BoxCentres                         // the line between the two parts' box centres
	PullDeclared                       // the joint's declared Pull
	StageDirection                     // the direction its stage stated
	WorldAxis                          // derived: a world axis, or a direction another part's WithRemoval stated
	RemovalDirection                   // derived: the direction its own WithRemoval stated
)

// String returns the lower-case words for the source.
func (p PullSource) String() string {
	switch p {
	case AxisFromFaces:
		return "axis from faces"
	case AxisDeclared:
		return "axis declared"
	case FaceNormal:
		return "face normal"
	case BoxCentres:
		return "box centres"
	case PullDeclared:
		return "pull declared"
	case StageDirection:
		return "stage direction"
	case WorldAxis:
		return "world axis"
	case RemovalDirection:
		return "removal direction"
	}
	return "none"
}

// Exploded is the layout of a Set pulled apart along its joints.
type Exploded struct {
	Ground   string
	Parts    []ExplodedPart // in Set order, body-less parts omitted
	Leaders  []Leader
	Overlaps [][2]string // part pairs whose exploded boxes still meet
	Stages   []string    // the stage names in the order they ran; "" is the last, implicit stage
	Scale    units.Value // the WithExplodeScale multiplier, Dimensionless
	Short    []string    // parts whose Clearance is below their Gap, in Set order
	// Guides lists one line per moved part, from where it assembles on its joint partner to its Anchor,
	// in Parts order (agent-docs/parts-design.md §5.10). decad draws nothing: the caller draws them as
	// segments.
	Guides []Guide
	// Spread reports the layer spread of a derived explode (§5.9). It is nil without WithDerivedExplode
	// and when no derived part leaves along a world axis.
	Spread *Spread

	// Derived is true when WithDerivedExplode ran. The removal order of the parts no explicit stage
	// names was then read from tessellations, so the layout is layout-grade: a picture, not a proof
	// (agent-docs/parts-design.md §5.8). Its rounds run last-removed first, so the part removed last
	// sits nearest the assembly and Stages lists the rounds in that order. Blocked and Undecided are
	// empty without it.
	Derived bool
	// Blocked lists, in removal order, each pair that forced the order: a part that leaves along a
	// direction and the part that stood in the way along it, which therefore left earlier.
	Blocked []BlockedPair
	// Undecided lists the pairs whose verdict the tessellation could not settle and the layout read
	// as free: a part, a part still present when it leaves and the direction it leaves by. These are
	// the places where the layout is not certain.
	Undecided []UndecidedPair

	// Unproven names, in Set order, the parts whose body carries a check that
	// Document.Verify has not run. While it is not empty, the layout is drawn from
	// the bodies as built and no field is a finding: every Path
	// of a part that a stage tried to move is PathUnproven, every Blocker is empty,
	// and every Clearance, Leader.Separation and BlockedPair.Height is the zero Value,
	// which is not a Length. Overlaps, Short, Blocked and Undecided still say
	// where the drawn boxes and meshes meet, and a pair missing from them proves nothing.
	// Hidden refuses until Document.Verify has run the checks.
	// Spread.View is then where the drawing hides least, not a proof.
	Unproven []string `json:",omitempty"`

	from   record
	boxes  []explodeplan.Box // the exploded boxes, in Parts order, for Hidden
	bodies []*decad.Body     // the bodies they bound, in Parts order
}

// ExplodedPart is one part's place in the exploded layout.
type ExplodedPart struct {
	Name      string
	Offset    r3.Vec       // translation after the assembled pose
	Placement r3.Transform // the same, as a transform
	Depth     int          // joint steps from the ground; -1 when no joint reaches it
	Anchor    r3.Vec       // label anchor: exploded box centre
	Pull      PullSource
	Stage     string      // the last stage that moved it; "" for the ground and the implicit last stage
	Dir       r3.Vec      // the unit direction of that stage's move; zero when it did not move
	Travel    units.Value // the distance that stage's clearing rule needed, before the gap and scale
	Gap       units.Value // the gap asked for there: its WithPartGap, else its stage's, else WithExplodeGap
	Moved     units.Value // the length of that move, scale included
	Clearance units.Value // after the last stage and the scale: the least box distance to any part it is not joined to; the zero Value while Exploded.Unproven names a part
	Path      PathState
	Blocker   string // the part that blocked or enclosed the path, or that Clearance was read against
	// Order is the 1-based position in the derived removal order, and Round the 1-based round the
	// part left in. Both are 0 for the ground, for a part an explicit stage moved, and without
	// WithDerivedExplode. For a derived part Pull is AxisFromFaces, AxisDeclared, PullDeclared,
	// WorldAxis or RemovalDirection.
	Order, Round int
	// Layer is the part's layer in the spread (agent-docs/parts-design.md §5.9 L2): +k or -k for the
	// k-th layer from the base on the +Spread.Axis or -Spread.Axis side, the layers of explicit stages
	// first, then the derived rounds, the round removed last first; 0 for the base. It is 0 when Spread
	// is nil.
	Layer int
	// Slide is what the spread added to Offset: the push of a stacked group's member (L4a), the layer's
	// step across Spread.Axis (L4) and its settling push along it (L5), after WithExplodeScale. It is
	// zero when the spread did not run. Moved does not include it.
	Slide r3.Vec
	// Stack is the part's 1-based place in a stacked group (§5.9 L4a): 1 for the member that stays where
	// its round placed the group, 2 and up for the members stacked outward along Spread.Axis. It is 0
	// for a part in no stacked group and when the spread did not run.
	Stack int
}

// Guide is a dotted guide line from the place one part assembles to on its joint partner, as the
// partner sits in the exploded layout, to the part's own exploded place
// (agent-docs/parts-design.md §5.10). Partner is the part's parent in the joint walk, else the ground,
// and Joint the joint that made it the parent, empty when no joint reaches the part. From is the centre
// of the part's assembled box moved by the partner's Offset; To is the part's Anchor. Both are in
// millimetres, after the layer spread and WithExplodeScale. Size is the longest edge of the part's box,
// so a caller can leave out the guides of small parts, and Inline says whether the part sits on the line
// it left its partner by, so a caller can leave out the guides a reader does not need.
type Guide struct {
	Part, Partner string
	Joint         string
	From, To      r3.Vec
	Size          units.Value // Length
	// Inline is true when To - From lies along the part's Dir, or along its partner's Dir when the
	// part's is zero, within WithAxisTolerance.
	Inline bool
}

// BlockedPair is one pair that forced the derived removal order: Blocker stood ahead of Mover
// along Dir, so Blocker left first. Point is a point on Mover's surface under Blocker, in
// millimetres, and Height how far Blocker's surface stands ahead of it along Dir, the zero
// Value while Exploded.Unproven names a part.
type BlockedPair struct {
	Mover, Blocker string
	Dir            r3.Vec
	Point          r3.Vec
	Height         units.Value
}

// UndecidedPair is a pair the tessellation could not settle: Other may stand ahead of Mover along
// Dir only inside the mesh bounds' uncertainty, and the layout read it as free.
type UndecidedPair struct {
	Mover, Other string
	Dir          r3.Vec
}

// Leader is the dotted line one joint draws in the exploded view.
type Leader struct {
	Joint    string
	From, To r3.Vec // exploded coordinates: the port on A, the port on B
	// Separation is the distance between the two parts' exploded boxes, zero
	// when they meet. It is the zero Value while Exploded.Unproven names a part.
	Separation units.Value
}

// reading is what the faces and the declaration say about one joint.
type reading struct {
	src    PullSource
	mode   explodeplan.Mode
	dir    r3.Vec
	axis   *Axis   // PinInBore and PinInSlot: the axis used
	length float64 // axial engagement, millimetres
	port   r3.Vec  // where the joint attaches, assembled coordinates
	portD  r3.Vec  // the axis or face normal at the port; zero when none
	facesA []*decad.Face
	facesB []*decad.Face
	// measured is the clearance read from the faces, when they matched.
	measured, bound float64
	matched         bool
	faceted         bool // a face that would have taken part reads as neither plane nor cylinder
}

func (s *Set) matchParams(c config) jointinfer.Params {
	return jointinfer.Params{MaxFit: c.maxFit, FitTol: c.fitTol, AxisTol: c.axisTol}
}

// readJoint reads joint j against the faces of its two parts (agent-docs/parts-design.md §7.1).
func (s *Set) readJoint(ctx context.Context, j Joint, fc *faceCache, c config) (reading, error) {
	pa, pb := s.parts[s.index[j.A]], s.parts[s.index[j.B]]
	var r reading
	for _, b := range [2]*decad.Body{pa.Body, pb.Body} {
		if err := heldproof.ReadSurface(ctx, b); err != nil {
			return r, err
		}
	}
	boxA, boxB := toBox(pa.Body), toBox(pb.Body)
	if pa.Body != nil && pb.Body != nil {
		a, err := fc.get(ctx, pa.Body)
		if err != nil {
			return r, err
		}
		b, err := fc.get(ctx, pb.Body)
		if err != nil {
			return r, err
		}
		boxA, boxB = fromDecad(a.box), fromDecad(b.box)
		r.faceted = len(a.unread)+len(b.unread) > 0 || a.unmeshed || b.unmeshed
		s.matchFaces(&r, j, a, b, c)
	}
	if r.matched {
		return r, nil
	}
	r.port = explodeplan.Port(boxA, boxB)
	if j.Axis != nil && (j.Kind == PinInBore || j.Kind == PinInSlot) {
		ax := *j.Axis
		ax.Point = ax.Point.Add(ax.Dir.Scale(r.port.Sub(ax.Point).Dot(ax.Dir)))
		r.src, r.mode, r.dir, r.axis, r.port, r.portD = AxisDeclared, explodeplan.ModeAxis, ax.Dir, &ax, ax.Point, ax.Dir
		return r, nil
	}
	r.src, r.mode = BoxCentres, explodeplan.ModeCentres
	return r, nil
}

func (s *Set) matchFaces(r *reading, j Joint, a, b *bodyFaces, c config) {
	p := s.matchParams(c)
	switch j.Kind {
	case PinInBore:
		ms := jointinfer.MatchBore(a.cyls, b.cyls, p)
		if len(ms) == 0 {
			return
		}
		m := ms[0]
		for _, i := range m.Pin {
			r.facesA = append(r.facesA, a.cylFaces[i])
		}
		for _, i := range m.Bore {
			r.facesB = append(r.facesB, b.cylFaces[i])
		}
		r.setAxis(m.Axis, m.Length, m.Clearance, m.Bound)
	case PinInSlot:
		ms := jointinfer.MatchSlot(a.cyls, b.planes, p)
		if len(ms) == 0 {
			return
		}
		m := ms[0]
		r.facesA = []*decad.Face{a.cylFaces[m.Pin]}
		r.facesB = []*decad.Face{b.planeFaces[m.Walls[0]], b.planeFaces[m.Walls[1]]}
		r.setAxis(m.Axis, m.Length, m.Clearance, m.Bound)
	case FaceContact:
		ms := jointinfer.MatchFace(a.planes, b.planes, p)
		if len(ms) == 0 {
			return
		}
		m := ms[0]
		r.facesA, r.facesB = []*decad.Face{a.planeFaces[m.A]}, []*decad.Face{b.planeFaces[m.B]}
		r.src, r.mode, r.dir = FaceNormal, explodeplan.ModeAway, m.Normal.Scale(-1)
		r.port, r.portD, r.measured, r.bound, r.matched = m.Centre, m.Normal, m.Gap, a.planes[m.A].Bound+b.planes[m.B].Bound, true
	}
}

func (r *reading) setAxis(l jointinfer.Line, length, clearance, bound float64) {
	ax := Axis{Point: l.Point, Dir: l.Dir}
	r.src, r.mode, r.dir, r.axis = AxisFromFaces, explodeplan.ModeAxis, l.Dir, &ax
	r.port, r.portD, r.length = l.Point, l.Dir, length
	r.measured, r.bound, r.matched = clearance, bound, true
}

func toBox(b *decad.Body) explodeplan.Box {
	if b == nil {
		return explodeplan.Box{}
	}
	box, err := b.Bounds()
	if err != nil {
		return explodeplan.Box{}
	}
	return fromDecad(box)
}

func fromDecad(b decad.Box) explodeplan.Box {
	g := b.Bound.Base()
	grow := r3.Vec{X: g, Y: g, Z: g}
	return explodeplan.Box{Min: b.Min.Sub(grow), Max: b.Max.Add(grow)}
}

// Explode places every part along its joints for an exploded view. It reads the
// joints' axes from the faces and needs no Check. The joint graph is walked
// breadth-first from the ground, joints in Join order, so each part has one
// parent joint; a part reached twice keeps its first parent. Parts no joint
// reaches keep a zero offset and Depth -1. Each part moves along its parent
// joint's direction, in the sense whose swept box along the travel is strictly
// disjoint from every other part's box except those joined to it, else the
// shorter travel, then the sense with a positive largest component; the offset
// is the travel that clears the parent plus WithExplodeGap.
//
// WithExplodeStages runs that in ordered stages, WithPartGap and
// WithExplodeScale tune the distances, and Joint.Pull states a direction
// (agent-docs/parts-design.md §5.3). WithDerivedExplode derives the order and
// direction of the parts no stage names from their tessellations (§5.8); for a
// thin assembly whose layers are not coaxial it also lays the layers out compactly: rigid groups stacked
// along their shaft, a layer stepped sideways where a part joined to it would be covered, and the layers
// settled along their axis (§5.9). Guides gives each moved part a line to its joint partner (§5.10).
//
// Explode runs no check. The place of each part depends on the boxes of all of
// them, so while any body has a check that Document.Verify has not run, Explode draws
// the layout and states no path or distance for any part (Exploded.Unproven). Once Verify has
// found a check failing, Explode returns that check's error.
func (s *Set) Explode(ctx context.Context, opts ...ExplodeOption) (*Exploded, error) {
	c, err := foldOptions(opts)
	if err != nil {
		return nil, err
	}
	if len(c.removals) > 0 && !c.derived {
		return nil, fmt.Errorf("parts: %w: WithRemoval needs WithDerivedExplode", decad.ErrDegenerate)
	}
	if c.noSpread && !c.derived {
		return nil, fmt.Errorf("parts: %w: WithoutExplodeSpread needs WithDerivedExplode", decad.ErrDegenerate)
	}
	if ctx == nil || s == nil || s.doc == nil {
		return nil, fmt.Errorf("parts: %w: nil context or set", decad.ErrDegenerate)
	}
	if err := s.live(); err != nil {
		return nil, err
	}
	// Index the parts that have a body.
	var idx []int // plan index -> part index
	plan := map[int]int{}
	for i, p := range s.parts {
		if p.Body != nil {
			plan[i] = len(idx)
			idx = append(idx, i)
		}
	}
	if len(idx) == 0 {
		return nil, fmt.Errorf("parts: %w: no part has a body", decad.ErrDegenerate)
	}
	ground, err := s.pickGround(c.ground, idx, plan)
	if err != nil {
		return nil, err
	}
	stages, err := s.resolveStages(c, ground, idx, plan)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	fc := newFaceCache(false)
	boxes := make([]explodeplan.Box, len(idx))
	for k, i := range idx {
		bf, err := fc.get(ctx, s.parts[i].Body)
		if err != nil {
			return nil, fmt.Errorf("parts: part %q: %w", s.parts[i].Name, err)
		}
		boxes[k] = fromDecad(bf.box)
	}
	var joints []explodeplan.Joint
	var jointAxes []jointAxis // the axes and pulls the derived search tries first
	var readings []reading
	var jointOf []int
	for ji, j := range s.joints {
		a, oka := plan[s.index[j.A]]
		b, okb := plan[s.index[j.B]]
		if !oka || !okb {
			continue
		}
		r, err := s.readJoint(ctx, j, fc, c)
		if err != nil {
			return nil, err
		}
		if err := applyPull(&r, j, c); err != nil {
			return nil, err
		}
		if r.axis != nil {
			jointAxes = append(jointAxes, jointAxis{dir: r.axis.Dir, src: r.src})
		}
		if _, ok := j.Pull.Normalize(); ok {
			jointAxes = append(jointAxes, jointAxis{dir: j.Pull, src: PullDeclared})
		}
		joints = append(joints, explodeplan.Joint{A: a, B: b, Mode: r.mode, Dir: r.dir, Source: int(r.src)})
		readings = append(readings, r)
		jointOf = append(jointOf, ji)
	}
	blk := &sweptBlocker{
		doc: s.doc, bodies: make([]*decad.Body, len(idx)), still: make([]stationarySweep, len(idx)),
		built: boxes, unproven: make([]bool, len(idx)),
	}
	from := record{set: s}
	for k, i := range idx {
		blk.bodies[k] = s.parts[i].Body
		bf, err := fc.get(ctx, blk.bodies[k])
		if err != nil {
			return nil, err
		}
		// A box that is not finite places nothing, so Document.SweptBox reports it.
		span := boxes[k].Max.Sub(boxes[k].Min).Len()
		blk.unproven[k] = bf.unproven && !math.IsInf(span, 0) && !math.IsNaN(span)
		from.read(s.parts[i].Name, !bf.unproven)
	}
	order, nodes := explodeplan.Walk(len(idx), joints, ground)
	runNodes := nodes
	var rep *derivedReport
	var copies []int
	if c.derived {
		d, err := s.deriveStages(ctx, c, derivedInput{ground: ground, idx: idx, plan: plan, boxes: boxes, stages: stages,
			walk: order, nodes: nodes, faces: fc, jointAxes: jointAxes})
		if err != nil {
			return nil, err
		}
		stages.stages, stages.names, order, runNodes, rep, copies = d.stages, d.names, d.order, d.nodes, &d.report, d.copies
	}
	var spreadReq *spreadPlan
	if rep != nil {
		axes := make([]*Axis, len(readings))
		for n := range readings {
			axes[n] = readings[n].axis
		}
		spreadReq = planSpread(c, boxes, rep, stages.stages, joints, axes)
	}
	in := explodeplan.Input{Boxes: boxes, Joints: joints, Ground: ground, Order: order, Nodes: runNodes,
		Stages: stages.stages, DefaultGap: c.gap, PartGap: stages.partGap, Scale: c.scale, Blocker: blk, Copies: copies}
	if spreadReq != nil {
		in.Spread = &spreadReq.req
	}
	out, err := explodeplan.Run(ctx, in)
	if err != nil {
		return nil, err
	}
	ex, err := s.buildExploded(idx, ground, boxes, out.Parts, out.Overlaps, nodes, joints, readings, jointOf, stages.names, c.scale, math.Cos(c.axisTol), rep)
	if err != nil {
		return nil, err
	}
	ex.from, ex.Unproven = from, slices.Clone(from.unproven)
	if len(from.unproven) > 0 {
		ex.withholdFindings()
	}
	if spreadReq != nil {
		ex.Spread = spreadReq.report(out.Spread, ex.boxes)
		for k := range ex.Parts {
			ex.Parts[k].Layer, ex.Parts[k].Stack = out.Spread.Layer[k], out.Spread.Stack[k]
		}
	}
	return ex, nil
}

// withholdFindings is S10's gate: it removes from the layout what it states as a
// finding about the parts, because the bodies of the parts in Unproven carry checks that
// Document.Verify has not run.
func (e *Exploded) withholdFindings() {
	for k := range e.Parts {
		p := &e.Parts[k]
		p.Blocker, p.Clearance = "", units.Value{}
		if p.Path != PathNone {
			p.Path = PathUnproven
		}
	}
	for k := range e.Leaders {
		e.Leaders[k].Separation = units.Value{}
	}
	for k := range e.Blocked {
		e.Blocked[k].Height = units.Value{}
	}
}

// applyPull folds a joint's declared Pull into its reading: it replaces the face
// normal and the box-centre line, and on an axis it picks the sense. A Pull at
// right angles to the axis names no sense and is refused.
func applyPull(r *reading, j Joint, c config) error {
	u, ok := j.Pull.Normalize()
	if !ok {
		return nil
	}
	if r.mode == explodeplan.ModeAxis && r.axis != nil {
		along := r.dir.Dot(u)
		if math.Abs(along) <= math.Sin(c.axisTol) {
			return fmt.Errorf("parts: %w: the pull of joint %q is at right angles to its axis", decad.ErrDegenerate, j.Name)
		}
		r.dir = r.dir.Scale(math.Copysign(1, along))
	} else {
		r.dir = u
	}
	r.src, r.mode = PullDeclared, explodeplan.ModeAway
	return nil
}

func (s *Set) buildExploded(idx []int, ground int, boxes []explodeplan.Box, res []explodeplan.Result, overlaps [][2]int, nodes []explodeplan.Node,
	joints []explodeplan.Joint, readings []reading, jointOf []int, stageNames []string, scale, cosTol float64, rep *derivedReport) (*Exploded, error) {
	ex := &Exploded{Ground: s.parts[idx[ground]].Name, Stages: stageNames, Scale: units.Scalar(scale)}
	if rep != nil {
		ex.Derived, ex.Blocked, ex.Undecided = true, rep.blocked, rep.undecided
	}
	moved := make([]explodeplan.Box, len(boxes))
	mm := units.Millimeters
	for k, i := range idx {
		off := res[k].Offset
		t, err := r3.Translation(off)
		if err != nil {
			return nil, fmt.Errorf("parts: part %q: %w", s.parts[i].Name, err)
		}
		moved[k] = explodeplan.Box{Min: boxes[k].Min.Add(off), Max: boxes[k].Max.Add(off)}
		pull := PullNone
		switch {
		case res[k].Source == explodeplan.StageDirection:
			pull = StageDirection
		case nodes[k].Joint >= 0:
			pull = PullSource(res[k].Source)
		}
		order, round := 0, 0
		if rep != nil && rep.order[k] > 0 {
			pull, order, round = rep.src[k], rep.order[k], rep.round[k]
		}
		stage := ""
		if res[k].Stage >= 0 {
			stage = stageNames[res[k].Stage]
		}
		blocker := ""
		if res[k].Blocker >= 0 {
			blocker = s.parts[idx[res[k].Blocker]].Name
		}
		ex.Parts = append(ex.Parts, ExplodedPart{Name: s.parts[i].Name, Offset: off, Placement: t,
			Depth: nodes[k].Depth, Anchor: moved[k].Centre(), Pull: pull, Stage: stage, Dir: res[k].Dir,
			Travel: mm(res[k].Travel), Gap: mm(res[k].Gap), Moved: mm(res[k].Moved), Clearance: mm(res[k].Clearance),
			Path: PathState(res[k].Path), Blocker: blocker, Order: order, Round: round, Slide: res[k].Slide})
		if res[k].Short {
			ex.Short = append(ex.Short, s.parts[i].Name)
		}
	}
	for n, j := range joints {
		ex.Leaders = append(ex.Leaders, Leader{Joint: s.joints[jointOf[n]].Name,
			From: readings[n].port.Add(res[j.A].Offset), To: readings[n].port.Add(res[j.B].Offset),
			Separation: mm(explodeplan.BoxDistance(moved[j.A], moved[j.B]))})
	}
	for _, pair := range overlaps {
		ex.Overlaps = append(ex.Overlaps, [2]string{s.parts[idx[pair[0]]].Name, s.parts[idx[pair[1]]].Name})
	}
	for k, i := range idx {
		if k == ground {
			continue
		}
		p, joint := ground, ""
		if nodes[k].Parent >= 0 {
			p = nodes[k].Parent
		}
		if nodes[k].Joint >= 0 {
			joint = s.joints[jointOf[nodes[k].Joint]].Name
		}
		from := explodeplan.Box{Min: boxes[k].Min.Add(res[p].Offset), Max: boxes[k].Max.Add(res[p].Offset)}.Centre()
		to := moved[k].Centre()
		if from == to {
			continue
		}
		d := boxes[k].Max.Sub(boxes[k].Min)
		dir := res[k].Dir
		if dir == (r3.Vec{}) {
			dir = res[p].Dir
		}
		v := to.Sub(from)
		ex.Guides = append(ex.Guides, Guide{Part: s.parts[i].Name, Partner: s.parts[idx[p]].Name, Joint: joint,
			From: from, To: to, Size: mm(math.Max(d.X, math.Max(d.Y, d.Z))),
			Inline: dir != (r3.Vec{}) && math.Abs(v.Dot(dir)) >= cosTol*v.Len()})
	}
	ex.boxes, ex.bodies = moved, make([]*decad.Body, len(idx))
	for k, i := range idx {
		ex.bodies[k] = s.parts[i].Body
	}
	return ex, nil
}

// pickGround resolves WithExplodeGround, defaulting to the manufactured part
// of largest volume.
func (s *Set) pickGround(name string, idx []int, plan map[int]int) (int, error) {
	if name != "" {
		i, ok := s.index[name]
		k, bodied := plan[i]
		if !ok || !bodied {
			return 0, fmt.Errorf("parts: %w: ground %q is unknown or has no body", decad.ErrDegenerate, name)
		}
		return k, nil
	}
	best, bestVol := -1, -1.0
	for k, i := range idx {
		if s.parts[i].Kind != Manufactured {
			continue
		}
		v, err := s.parts[i].Body.Volume()
		if err != nil {
			return 0, fmt.Errorf("parts: part %q: %w", s.parts[i].Name, err)
		}
		if vol := v.Value.Base(); vol > bestVol {
			best, bestVol = k, vol
		}
	}
	if best < 0 {
		return 0, fmt.Errorf("parts: %w: no manufactured part has a body", decad.ErrDegenerate)
	}
	return best, nil
}

// sweptBlocker answers explodeplan's path question with Document.SweptBox. A
// body with a check that Document.Verify has not run, which Document.SweptBox refuses,
// is placed by its box as built. Its answers place parts; Exploded.withholdFindings
// keeps them from being published while a body is unproven.
type sweptBlocker struct {
	doc      *decad.Document
	bodies   []*decad.Body
	built    []explodeplan.Box // the bodies' boxes as built
	unproven []bool            // nil when every body is proven
	still    []stationarySweep
	index    *explodeplan.BoxIndex
	dirty    []int
	noIndex  bool
}

type stationarySweep struct {
	offset r3.Vec
	box    pathBox
	valid  bool
}

// pathBox is a body's box along a path: Document.SweptBox's, or the hull of the
// box as built when the body is unproven.
type pathBox struct {
	swept   decad.SweptBox
	built   explodeplan.Box
	asBuilt bool
}

func (p pathBox) outer() explodeplan.Box {
	if p.asBuilt {
		return p.built
	}
	return fromDecad(p.swept.Box())
}

func (p pathBox) disjoint(o pathBox) bool {
	if !p.asBuilt && !o.asBuilt {
		return p.swept.StrictlyDisjoint(o.swept)
	}
	a, b := p.outer(), o.outer()
	return a.Max.X < b.Min.X || b.Max.X < a.Min.X || a.Max.Y < b.Min.Y || b.Max.Y < a.Min.Y ||
		a.Max.Z < b.Min.Z || b.Max.Z < a.Min.Z
}

func (b *sweptBlocker) isUnproven(part int) bool { return b.unproven != nil && b.unproven[part] }

func (b *sweptBlocker) at(ctx context.Context, part int, from, to r3.Vec) (pathBox, error) {
	f, err := r3.Translation(from)
	if err != nil {
		return pathBox{}, err
	}
	t, err := r3.Translation(to)
	if err != nil {
		return pathBox{}, err
	}
	if b.isUnproven(part) {
		box := b.built[part]
		return pathBox{asBuilt: true, built: explodeplan.Box{
			Min: r3.Vec{X: box.Min.X + min(from.X, to.X), Y: box.Min.Y + min(from.Y, to.Y), Z: box.Min.Z + min(from.Z, to.Z)},
			Max: r3.Vec{X: box.Max.X + max(from.X, to.X), Y: box.Max.Y + max(from.Y, to.Y), Z: box.Max.Z + max(from.Z, to.Z)},
		}}, nil
	}
	swept, err := b.doc.SweptBox(ctx, b.bodies[part], decad.PoseSegment{From: f, To: t, Duration: units.Seconds(1)})
	return pathBox{swept: swept}, err
}

// stationary reuses exact stationary bounds while a part keeps its offset.
func (b *sweptBlocker) stationary(ctx context.Context, part int, offset r3.Vec) (pathBox, error) {
	entry := &b.still[part]
	if entry.valid && entry.offset == offset {
		return entry.box, ctx.Err()
	}
	box, err := b.at(ctx, part, offset, offset)
	if err == nil {
		*entry = stationarySweep{offset: offset, box: box, valid: true}
	}
	return box, err
}

// OffsetChanged records a move. The next path refreshes that leaf at its new offset.
func (b *sweptBlocker) OffsetChanged(part int) {
	if b.index != nil {
		b.dirty = append(b.dirty, part)
	}
}

func (b *sweptBlocker) refreshIndex(ctx context.Context, offsets []r3.Vec) bool {
	if b.noIndex {
		return false
	}
	if b.index == nil {
		boxes := make([]explodeplan.Box, len(offsets))
		for part, offset := range offsets {
			still, err := b.stationary(ctx, part, offset)
			if err != nil {
				b.noIndex = true
				return false
			}
			boxes[part] = still.outer()
		}
		b.index = explodeplan.NewBoxIndex(boxes)
		b.noIndex = b.index == nil
		return !b.noIndex
	}
	for _, part := range b.dirty {
		still, err := b.stationary(ctx, part, offsets[part])
		if err != nil || !b.index.Update(part, still.outer()) {
			b.index, b.noIndex = nil, true
			return false
		}
	}
	b.dirty = b.dirty[:0]
	return true
}

func (b *sweptBlocker) Path(ctx context.Context, part int, from, to r3.Vec, offsets []r3.Vec, ignore []int) (explodeplan.PathState,
	int, error) {
	moving, err := b.at(ctx, part, from, to)
	if err != nil {
		return 0, -1, err
	}
	start, err := b.at(ctx, part, from, from)
	if err != nil {
		return 0, -1, err
	}
	if b.refreshIndex(ctx, offsets) {
		enclosed, blocked := -1, -1
		b.index.VisitOverlaps(moving.outer(), func(k int) {
			if k == part || slices.Contains(ignore, k) {
				return
			}
			still := b.still[k].box
			if moving.disjoint(still) {
				return
			}
			if !start.disjoint(still) {
				if enclosed < 0 || k < enclosed {
					enclosed = k
				}
			} else if blocked < 0 || k < blocked {
				blocked = k
			}
		})
		if ctx.Err() == nil {
			return sweptPathResult(enclosed, blocked)
		}
	}
	// If the index cannot be built, read the eligible parts in their original order.
	enclosed, blocked := -1, -1
	for k := range b.bodies {
		if k == part || slices.Contains(ignore, k) {
			continue
		}
		still, err := b.stationary(ctx, k, offsets[k])
		if err != nil {
			return 0, -1, err
		}
		if moving.disjoint(still) {
			continue
		}
		if !start.disjoint(still) {
			if enclosed < 0 {
				enclosed = k
			}
		} else if blocked < 0 {
			blocked = k
		}
	}
	return sweptPathResult(enclosed, blocked)
}

func sweptPathResult(enclosed, blocked int) (explodeplan.PathState, int, error) {
	switch {
	case enclosed >= 0:
		return explodeplan.PathEnclosed, enclosed, nil
	case blocked >= 0:
		return explodeplan.PathBlocked, blocked, nil
	}
	return explodeplan.PathClear, -1, nil
}
