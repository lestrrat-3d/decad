package brepmodify

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedshell"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/throughshell"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// This file is the receiver dispatch of agent-docs/modify-design.md Part B
// ("brep-modify §N" below): which record Fillet, Chamfer and Shell hand to the
// brep route (§2, Table RB), the gates every brep or stacked receiver passes
// before any route runs (Table SB's SB1 and SB2), and the order of the
// routes: route P (prism_route.go), then, for a Fillet or Chamfer,
// route E (edge_route.go) or route L
// (agent-docs/modify-design.md Part G §4, loop_route.go), which
// brepLoopRoute picks.

// Request is what one modify op hands the brep route
// (brep-modify §2): the verb its refusals name ("fillets", "chamfers" or
// "shells"), whether the op is Shell, and admits, the op's own prism
// classification of its selection (§4.2). admits returns nil when the
// selection classifies against the prism pp with caps as its two cap faces,
// and the op's own refusal otherwise. sel, edges and blend are a Fillet's or
// Chamfer's selector, its resolved edges and its per-corner construction
// (computeFillet or computeChamfer, bound to the op's magnitude), which route
// E (§5) reads; a Shell leaves them nil. shellCall is a Shell's removed faces,
// sense and thickness, which route S (internal/throughshell) reads. loop is a
// Chamfer's setbacks, or a Fillet's radius stated as both setbacks, which
// route L bands each complete loop with (agent-docs/modify-design.md Part G §4,
// agent-docs/modify-design.md Part L §4), and loopKind the band's kind; a Shell
// leaves them unset.
type Request struct {
	Op        string
	Shell     bool
	Admits    func(pp prismrecord.Payload, caps PrismCaps) error
	Sel       string
	Edges     []*topo.Edge
	Blend     *BlendOp
	Asym      *Asymmetric
	ShellCall throughshell.Call
	Loop      *capblend.Setback
	LoopKind  breprecord.BandKind
	// ArcSectors lets the clearance check read an arc's strip over its own angle alone (breploop.State.ArcSectors). Only
	// a second attempt sets it, after every route has refused, so it changes no answer another route gives.
	ArcSectors bool
	// CurveName names a curve in the public API's vocabulary, for the
	// refusal that prints it.
	CurveName func(surfacegeom.Curve) string
}

// BlendOp names one modify op's part in the shared rewrite: the role kind its
// blend wall carries ("fillet" or "chamfer", also the noun its refusals use),
// and the per-corner construction, bound to the op's magnitudes. Corner reads
// corner ci of loop, whose index in the recorded section is li, and the
// selected edge e that mapped to it; an asymmetric chamfer reads li and e to
// assign its two setbacks (agent-docs/modify-design.md Part R §6), and every other
// construction ignores them. AtCorner, where set, is Corner read the same way
// in every face that holds one solid corner, with the corner's walks exchanged
// when swap is true (offset2d.FilletAtCorner); route E reads each end face's
// corner through it (agent-docs/modify-design.md Part B §5.3 step 2). A
// construction that is already independent of the walks' roles and far ends,
// as a chamfer's setbacks from the corner are, leaves it nil.
type BlendOp struct {
	Kind     string
	Corner   func(loop survey2d.CornerLoop, li, ci int, e *topo.Edge) (*offset2d.Blend, error)
	AtCorner func(loop survey2d.CornerLoop, ci int, swap bool) (*offset2d.Blend, error)
	// Size is a fillet's radius, zero for a chamfer, whose blends state their setbacks. SizeDelta is how far a size
	// may be from the one asked for. Only blendRounding reads them.
	Size, SizeDelta float64
	// Even is the one size every blend of the call has: a fillet's radius or an even chamfer's distance. It is zero for a
	// chamfer with two distances.
	Even float64
}

// Route is what the brep route hands back to the op. It is empty for a
// receiver the brep route does not take, and the op continues on its own
// path. Route P sets prism, the recognised prism (never stored; the op's
// receiver for the rest of the call), and caps, its two cap faces on the
// receiver body: the op continues on its prism path with them. Route E and
// route S set body, the result they built, which the op commits
// (commitModifyResult). Carriers is set only by route P's displaced reading
// (brep-modify §4.4): the prism then carries the receiver's section
// displacement, and the op takes its displaced arm with these carriers.
type Route struct {
	Prism    *prismrecord.Payload
	Caps     PrismCaps
	Body     *topo.Body
	Carriers *SectionCarriers
}

// Receiver is the brep route for one modify op (brep-modify §2).
// It returns an empty route when the receiver is neither a breprecord.Payload nor a
// stackedrecord.Payload. Otherwise it runs gate stage 2a (§6) in order — the
// stacked receiver's face view (SB2), then the whole-record displacement
// rule (SB1) — and then route P (§4): the first reference axis along which
// the record reads as a prism the op's classification admits. When none
// admits, a Shell takes route S (agent-docs/modify-design.md Part G §3), which
// builds the result or refuses, and a Fillet or Chamfer takes route E (§5) or
// route L (agent-docs/modify-design.md Part G §4), as brepLoopRoute picks, which
// builds the result or refuses with a Table SB or Table SL row.
//
// A receiver whose record carries a section displacement takes route P's
// displaced reading (§4.4) instead: a symmetric Fillet or Chamfer of lateral
// edges whose reading passes Table PD's record gates. One of complete planar
// loops takes route L (agent-docs/modify-design.md Part L §5.11). Every other
// call is SB1.
func Receiver(ctx context.Context, env topo.Env, b *topo.Body, req Request) (Route, error) {
	bp, sourceRoles, ok, err := brepModifyRecord(ctx, receiverPayload(b.Payload, req), req.Op)
	if err != nil || !ok {
		return Route{}, err
	}
	if bp.SectionDelta() != 0 {
		return displacedReceiver(ctx, env, b, bp, req)
	}
	if req.Asym != nil {
		req.Asym.RecordRoles = sourceRoles
		// Routes E and L map public reference faces to their record faces.
		// Route P has no reference-face mapping for this option.
		body, err := brepLoopRoute(ctx, env, b.Payload, bp, req)
		if err != nil {
			return Route{}, err
		}
		return Route{Body: body}, nil
	}
	route, refusal, err := prismRoute(ctx, b, bp, req)
	switch {
	case err != nil:
		return Route{}, err
	case route.Prism != nil:
		return route, nil
	case req.Shell:
		body, err := shellThroughCut(ctx, env, b, bp, sourceRoles, req, refusal)
		if err != nil {
			// Only the refusal of a record that route S does not take carries route P's own one.
			if refusal != nil && errors.Is(err, refusal) {
				if side, ok, sideErr := prismSideRoute(ctx, b, bp); ok || sideErr != nil {
					return side, sideErr
				}
			}
			return Route{}, err
		}
		return Route{Body: body}, nil
	default:
		body, err := brepLoopRoute(ctx, env, b.Payload, bp, req)
		if err != nil {
			return Route{}, err
		}
		return Route{Body: body}, nil
	}
}

// shellThroughCut is route S's arm (agent-docs/modify-design.md Part G §3): the
// shell of a brep or stacked receiver that reads as no prism whose caps are
// the removed faces. refusal is route P's classification refusal where some
// axis read as a prism (brep-modify SB3), and nil where none did (SB10);
// throughshell.ShellCut names it when the record reads as no through-cut record
// either (SG3), unless one of the bounded stacked routes matches first.
func shellThroughCut(ctx context.Context, env topo.Env, b *topo.Body, bp breprecord.Payload, sourceRoles []string, req Request,
	refusal error) (*topo.Body, error) {
	if sp, ok := b.Payload.(stackedrecord.Payload); ok {
		n, matched, err := stackedshell.Build(ctx, env, sp, bp, stackedShellCall(b, sourceRoles, req.ShellCall))
		if matched || err != nil {
			return n, err
		}
	} else if sp, ok := unionStack(bp); ok {
		n, matched, err := stackedshell.Bosses(ctx, env, sp, bp, unionShellCall(b, bp, req.ShellCall))
		if matched || err != nil {
			return n, err
		}
	}
	return throughshell.ShellCut(ctx, env, b, bp, req.ShellCall, refusal)
}

// receiverPayload is payload, or the stack of a one-cap shell for a Fillet or a symmetric Chamfer (brep-modify RB7). The
// shell charges its offset walls alone, and the stack takes that displacement for its whole section. An asymmetric Chamfer
// finds its reference face by the stack's roles, which name other faces on a shell.
func receiverPayload(payload topo.Payload, req Request) topo.Payload {
	cup, ok := payload.(cupwall.Payload)
	if !ok || req.Shell || req.Asym != nil {
		return payload
	}
	cup.Stack.SectionDelta = max(cup.Stack.SectionDelta, cup.OffsetDelta)
	return cup.Stack
}

// brepModifyRecord is brep-modify §2's dispatch table: a breprecord.Payload is
// handed over as itself, and a stackedrecord.Payload as its face view
// (breprecord.OfStacked). The second result is false for every other payload, which
// the brep route does not take. A stacked receiver with no face view (a
// prism group, or a record its own audit refuses) is SB2: breprecord.OfStacked's
// error, naming the op.
func brepModifyRecord(ctx context.Context, payload topo.Payload, op string) (breprecord.Payload, []string, bool, error) {
	switch p := payload.(type) {
	case breprecord.Payload:
		if p.BossShell != nil || p.PocketShell != nil {
			return breprecord.Payload{}, nil, true, fmt.Errorf(`%w: this evaluator does not modify a stacked shell's rounded cavity`, decaderr.ErrUnsupported)
		}
		return p, nil, true, nil
	case stackedrecord.Payload:
		bp, sourceRoles, err := breprecord.OfStackedWithRoles(ctx, p)
		if err == nil {
			return bp, sourceRoles, true, nil
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return breprecord.Payload{}, nil, true, ctxErr
		}
		return breprecord.Payload{}, nil, true, fmt.Errorf(`%w; this evaluator %s a stacked receiver through its face view only, and this one has none (brep-modify SB2)`, err, op)
	default:
		return breprecord.Payload{}, nil, false, nil
	}
}

// This file is route P of agent-docs/modify-design.md Part B ("brep-modify §N"): a
// brep or stacked receiver that reads as a prism along a reference axis
// (§4.1, P1–P5) is handed to the op's own prism path as that prism (§4.2).
// Every test below is an exact comparison of recorded floats and records,
// moved between face frames by signed permutations; nothing is sampled,
// solved or admitted on a residual.

// PrismCaps names the two cap faces a modify op classifies a prism selection
// against (brep-modify §4.2): start at the prism's z0 level, end at its z1
// level. startLoop and endLoop map a cap face's loop index to the section
// loop it bounds (0 the outer, 1+i hole i); nil reads as the identity. A nil
// face names no cap, and a selection on it classifies as no cap edge.
//
// Sides is set only for a Shell that removes a wall of a brep receiver: the
// outer-loop segment each wall of the prism claims, or -1 for the wall of a hole.
type PrismCaps struct {
	Start, End         *topo.Face
	StartLoop, EndLoop []int
	Sides              map[*topo.Face]int
}

// CapsOf names a prism body's own capStart and capEnd faces.
func CapsOf(b *topo.Body) PrismCaps {
	roles := topobuild.FacesByRole(b)
	return PrismCaps{Start: roles[provenance.RoleCapStart], End: roles[provenance.RoleCapEnd]}
}

// SectionLoop maps one cap face's loop index to its section loop index.
func (c PrismCaps) SectionLoop(start bool, li int) int {
	loops := c.EndLoop
	if start {
		loops = c.StartLoop
	}
	if loops == nil {
		return li
	}
	return loops[li]
}

// prismRoute is brep-modify §4.2: axes 0, 1, 2 in order, the first whose
// prism reading (§4.1) the op's own classification admits is taken. The
// returned route carries that prism and its caps. When no axis admits, the
// route is empty and refusal is the first axis's classification refusal, or
// nil when no axis reads as a prism at all. err is a context error, or the
// refusal of a Shell of a record carrying route L chamfer bands.
//
// A record carrying route L bands (agent-docs/modify-design.md Part G §4) reads as
// no prism: a prism reading would read its faces alone and drop the band
// patches the body also holds, so a Fillet or Chamfer goes on to route E or
// route L over the record. A Shell of it refuses, since its erosion meets the
// band patches, which no through-cut record holds (modify-general SG3). The
// shapes roundedFloorShell builds never arrive here.
func prismRoute(ctx context.Context, b *topo.Body, bp breprecord.Payload, req Request) (Route, error, error) {
	if len(bp.LoopBands) > 0 || bp.BoxBevel != nil {
		if req.Shell {
			return Route{}, nil, fmt.Errorf(`%w: this evaluator shells no brep body carrying route L loop bands or a bevelled box; their patches are oblique planes, cones, cylinders and tori no through-cut record holds (modify-general SG3)`, decaderr.ErrUnsupported)
		}
		return Route{}, nil, nil
	}
	embeds, err := breprecord.Embeds(bp.Faces)
	if err != nil {
		// A record the build took has embeds; one that has none reads as no
		// prism, and the caller's own refusal follows.
		return Route{}, nil, nil //nolint:nilerr // no embeds is no prism reading
	}
	var refusal error
	for k := range 3 {
		read, ok, err := recognisePrism(ctx, bp, embeds, k)
		if err != nil {
			return Route{}, nil, err
		}
		if !ok {
			continue
		}
		caps := read.caps(b, bp)
		admitErr := req.Admits(read.pp, caps)
		if admitErr == nil {
			pp := read.pp
			return Route{Prism: &pp, Caps: caps}, nil, nil
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return Route{}, nil, ctxErr
		}
		if errors.Is(admitErr, context.Canceled) || errors.Is(admitErr, context.DeadlineExceeded) {
			return Route{}, nil, admitErr
		}
		if refusal == nil {
			refusal = admitErr
		}
	}
	return Route{}, refusal, nil
}

// prismSideRoute is the route of an inward Shell that removes walls of a brep receiver (agent-docs/modify-design.md Part B §4.2):
// the first prism reading, with the section segment of each wall. Every reading denotes the same solid, and so the same cavity.
func prismSideRoute(ctx context.Context, b *topo.Body, bp breprecord.Payload) (Route, bool, error) {
	if _, ok := b.Payload.(breprecord.Payload); !ok {
		return Route{}, false, nil // a stacked receiver's roles name no face of its view
	}
	embeds, err := breprecord.Embeds(bp.Faces)
	if err != nil {
		return Route{}, false, nil //nolint:nilerr // no embeds is no prism reading
	}
	for k := range 3 {
		read, ok, err := recognisePrism(ctx, bp, embeds, k)
		if err != nil {
			return Route{}, false, err
		}
		if !ok {
			continue
		}
		faces, ok := read.walls.SegmentFaces(read.pp.Profile, freeform.NewFreeformWork())
		if !ok {
			return Route{}, false, nil
		}
		caps := read.caps(b, bp)
		caps.Sides = make(map[*topo.Face]int, len(faces))
		roles := topobuild.FacesByRole(b)
		for i, fi := range faces {
			if i >= len(read.pp.Profile.Outer.Segments) {
				i = -1
			}
			caps.Sides[roles[bp.Faces[fi].Role]] = i
		}
		pp := read.pp
		return Route{Prism: &pp, Caps: caps}, true, nil
	}
	return Route{}, false, nil
}

// closedShellPrismReading is route P for a closed shell
// (agent-docs/modify-design.md Part G §3.2): a reference axis along which
// the brep record reads as a prism (brep-modify §4.1). A closed shell removes
// no face, so there is no cap classification to admit. Inward, every reading
// denotes the same solid, and the first one is taken. Outward, the dilation
// rounds the convex edges along the reading axis only and keeps the cap edges
// sharp, so two readings denote different solids: the record must read along
// exactly one axis, and one that reads along several is ErrUnsupported (SG2).
// A record carrying a stacked shell's rounded cavity or route L bands reads
// as no prism. The reading must pass SB1's whole-record displacement rule
// before it is used.
func closedShellPrismReading(ctx context.Context, bp breprecord.Payload, inward bool) (prismrecord.Payload, bool, error) {
	if bp.HasPatches() {
		return prismrecord.Payload{}, false, nil
	}
	readings, err := prismReadings(ctx, bp)
	if err != nil || len(readings) == 0 {
		return prismrecord.Payload{}, false, err
	}
	if !inward && len(readings) > 1 {
		return prismrecord.Payload{}, false, errOutwardReadings(len(readings))
	}
	if err := breprecord.RequireExactSection(bp, "shells"); err != nil {
		return prismrecord.Payload{}, false, err
	}
	return readings[0], true, nil
}

// errOutwardReadings is SG2 for an outward closed shell of a brep record that
// reads as a prism along n > 1 reference axes.
func errOutwardReadings(n int) error {
	return fmt.Errorf(`%w: this brep record reads as a prism along %d reference axes, and an outward closed shell rounds only the edges along its reading axis, so the readings denote different solids (modify-general SG2)`,
		decaderr.ErrUnsupported, n)
}

// prismReadings lists the prism reading of the record along each reference
// axis that has one (brep-modify §4.1), in axis order. A record with no
// embeds reads as no prism. The error is a context error only.
func prismReadings(ctx context.Context, bp breprecord.Payload) ([]prismrecord.Payload, error) {
	embeds, err := breprecord.Embeds(bp.Faces)
	if err != nil {
		return nil, nil //nolint:nilerr // no embeds is no prism reading
	}
	var out []prismrecord.Payload
	for k := range 3 {
		read, ok, err := recognisePrism(ctx, bp, embeds, k)
		if err != nil {
			return nil, err
		}
		if ok {
			out = append(out, read.pp)
		}
	}
	return out, nil
}

// brepPrismRead is one prism reading of a brep record along a reference axis
// (brep-modify §4.1): the recognised prism, the indices of the record's
// bottom and top faces, which section loop each of bottom's region loops
// is (top's region is the section, loop for loop), and the P2 faces that
// claim the section (P5), which the displaced reading (§4.4) reads.
type brepPrismRead struct {
	pp          prismrecord.Payload
	bottom, top int
	bottomLoop  []int
	walls       brepgeom.PrismWallSet
}

// caps names the reading's cap faces on the receiver body: bottom is the
// prism's start cap and top its end cap. A stacked receiver's faces carry the
// stacked body's roles, not its face view's, so it names no cap face.
func (r brepPrismRead) caps(b *topo.Body, bp breprecord.Payload) PrismCaps {
	if _, ok := b.Payload.(breprecord.Payload); !ok {
		return PrismCaps{}
	}
	roles := topobuild.FacesByRole(b)
	return PrismCaps{
		Start:     roles[bp.Faces[r.bottom].Role],
		End:       roles[bp.Faces[r.top].Role],
		StartLoop: r.bottomLoop,
	}
}

// recognisePrism reads the record as a prism along reference axis k, or
// reports false (brep-modify §4.1, P1–P5): brepgeom.ReadPrismCaps for P1, P3 and P4,
// then brepgeom.ClassifyPrismWalls for P2 and P5. The error is a context error only.
func recognisePrism(ctx context.Context, bp breprecord.Payload, embeds []brepgeom.Embed, k int) (brepPrismRead, bool, error) {
	faces := bp.PrismFaceRecords()
	caps, ok := brepgeom.ReadPrismCaps(faces, embeds, k)
	if !ok {
		return brepPrismRead{}, false, nil
	}
	walls, ok, err := brepgeom.ClassifyPrismWalls(ctx, faces, embeds, k, caps)
	if err != nil || !ok {
		return brepPrismRead{}, false, err
	}
	return brepPrismRead{
		pp: prismrecord.Payload{
			Profile: caps.Section, Frame: caps.Frame, Xform: bp.Xform,
			Z0: caps.Zlo, Z1: caps.Zhi,
			Z0Delta: max(bp.Faces[caps.Bottom].Z0Delta, walls.ZloDelta),
			Z1Delta: max(bp.Faces[caps.Top].Z0Delta, walls.ZhiDelta),
			Rounded: prismrecord.JoinRounding(caps.Frame, bp.Xform, boolupstream.RoundingOf(bp)),
		},
		bottom: caps.Bottom, top: caps.Top, bottomLoop: caps.BottomLoop, walls: walls,
	}, true, nil
}

// stackedShellCall is call as the plain data internal/stackedshell reads: it
// matches the removed face against source's cap-end and cap-start faces, and
// names any other one by its index in source's face view, whose roles on source
// are sourceRoles.
func stackedShellCall(source *topo.Body, sourceRoles []string, call throughshell.Call) stackedshell.Call {
	sc := stackedshell.Call{Inward: call.Inward, Removed: len(call.Removed), T: call.Tmm, TDelta: call.TDelta}
	if len(call.Removed) == 1 {
		roles := topobuild.FacesByRole(source)
		sc.CapEnd = call.Removed[0] == roles[provenance.RoleCapEnd]
		sc.CapStart = call.Removed[0] == roles[provenance.RoleCapStart]
		if !sc.CapEnd && !sc.CapStart {
			sc.Side = slices.IndexFunc(sourceRoles, func(role string) bool { return roles[role] == call.Removed[0] })
			sc.HasSide = sc.Side >= 0
		}
	}
	return sc
}

// unionStack is the slabs a Union's record keeps, as a stack in the record's
// reference frame. The second result is false for a record that keeps none.
func unionStack(bp breprecord.Payload) (stackedrecord.Payload, bool) {
	if bp.Stack == nil || len(bp.Faces) == 0 {
		return stackedrecord.Payload{}, false
	}
	return stackedrecord.Payload{Slabs: bp.Stack.Slabs, Frame: bp.Faces[0].Frame, Xform: bp.Xform,
		SectionDelta: bp.Stack.Delta}, true
}

// unionShellCall is stackedShellCall for a Union's record, whose faces have no
// cap roles. The call opens a cap where the removed faces are exactly the record's planar faces at
// the bottom of its first slab, one face, or at the top of its last, one for each region there.
func unionShellCall(source *topo.Body, bp breprecord.Payload, call throughshell.Call) stackedshell.Call {
	sc := stackedshell.Call{Inward: call.Inward, Removed: len(call.Removed), T: call.Tmm, TDelta: call.TDelta}
	roles, slabs := topobuild.FacesByRole(source), bp.Stack.Slabs
	opens := func(outward bool, z float64) bool {
		n := 0
		for _, f := range bp.Faces {
			// A side wall stated in another frame may hold z as its own level.
			if f.Planar() && f.Frame == bp.Faces[0].Frame && f.Outward == outward && f.Z0 == z {
				if !slices.Contains(call.Removed, roles[f.Role]) {
					return false
				}
				n++
			}
		}
		return n > 0 && n == len(call.Removed)
	}
	sc.CapStart = len(call.Removed) == 1 && opens(false, slabs[0].Z0)
	sc.CapEnd = opens(true, slabs[len(slabs)-1].Z1)
	if len(call.Removed) == 1 && !sc.CapStart && !sc.CapEnd {
		sc.Side = slices.IndexFunc(bp.Faces, func(f breprecord.Face) bool { return roles[f.Role] == call.Removed[0] })
		sc.HasSide = sc.Side >= 0
	}
	return sc
}
