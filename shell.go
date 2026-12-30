package decad

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/modifyoption"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is the shell of agent-docs/modify-design.md §8: Shell removes the
// selected cap faces of a straight prism or a certified one-line Sweep prism
// reduction and lines what remains with a wall of the given thickness.
// On a prism the whole construction is the recorded
// section's own exact offset (§7): P ⊖ t inward, P ⊕ t outward, per-feature and
// topology-preserving. A both-caps shell of a hole-free section is a TUBE — a
// plain prismPayload over the annular section {Outer, Hole} (Table B, B2/B3),
// so nothing downstream needs a new case for it (§12). A both-caps shell of a
// section with k holes is 1 + k disjoint bands, one stacked slab with one
// region per band (agent-docs/modify-design.md Part R BX8). A one-cap shell is a CUP
// — cupPayload, a floor slab under a slab of wall bands (B5/B6).
//
// The gate order is §4's, and the sentinel of each refusal follows the §1
// existence test. Staged, never a wrong body: a topology-changing offset is
// S11, ErrUnsupported. Removing side faces of a prism is a side opening,
// agent-docs/modify-design.md Part O's (shell_opening.go).

// ShellSense is the wall sense of a shell (agent-docs/modify-design.md §8): the
// thickness is a magnitude and carries no sign (core §8.1), so which way the
// wall grows is enumerated, not signed.
type ShellSense int

const (
	// Inward grows the wall into the original solid; the outer skin does not
	// move. It is the default — what "shell this box" means everywhere.
	Inward ShellSense = iota
	// Outward grows the wall off the original solid; the original solid becomes
	// the cavity.
	Outward
	// Centered straddles the original surface, half the thickness each side. Only
	// a faceted solid whose faces all square to a world axis takes it
	// (agent-docs/orthogonal-design.md); any other body is ErrUnsupported.
	Centered
)

// String renders the sense for diagnostics.
func (s ShellSense) String() string {
	switch s {
	case Inward:
		return "Inward"
	case Outward:
		return "Outward"
	case Centered:
		return "Centered"
	default:
		return fmt.Sprintf("ShellSense(%d)", int(s))
	}
}

// shellSettings holds the methods Shell and ShellClosed share: the wall sense
// with the error validating it, and the per-direction wall thicknesses.
type shellSettings struct {
	sense      opcommand.Slot[ShellSense]
	thickness  []modifyoption.FaceThickness
	noOpenings bool
}

func (s *shellSettings) setSense(sense ShellSense) {
	s.sense.Set(sense, modifyoption.ValidateShellSense(int(sense)))
}

// addFaceThickness records the thickness for one direction. A direction named
// again takes the later thickness. A normal that is no world axis direction
// is recorded with axis -1 and refused at Do.
func (s *shellSettings) addFaceThickness(normal r3.Vec, t units.Value) {
	axis, sign, ok := unitAxis(normal)
	if !ok {
		axis, sign = -1, 0
	}
	f := modifyoption.FaceThickness{Axis: axis, Sign: int(sign), T: t}
	for i, have := range s.thickness {
		if have.Axis == f.Axis && have.Sign == f.Sign {
			s.thickness[i] = f
			return
		}
	}
	s.thickness = append(s.thickness, f)
}

// config folds the settings into the shell configuration. The returned error
// is the fault of the Sense call, refused where today's option decode
// refused it.
func (s *shellSettings) config() (modifyoption.ShellConfig, error) {
	sense, err := s.sense.Get()
	return modifyoption.ShellConfig{
		Sense:         int(sense),
		NoOpenings:    s.noOpenings,
		FaceThickness: slices.Clone(s.thickness),
	}, err
}

// Shell returns the command that removes the faces of b that sel selects and lines the rest
// with a wall of thickness t, returning the new body and retiring b on Do
// (agent-docs/modify-design.md §8, core §8). A nil b is ErrDegenerate. sel names the
// faces to REMOVE — the openings — resolved against the live b; a query matching nothing is
// loud (ErrNoMatch / ErrCardinality, S16). t is a length magnitude, gated like
// every other (S15); a zero t is S14 (the wall is the empty region). A
// receiver outside the admitted prism, straight Sweep, revolve, brep and draft routes is S3,
// ErrUnsupported. A straight prism's offset
// section faces the §5 audit before anything is built, so no unproven body is
// ever made. Removing both caps of a section with k holes returns 1 + k
// lumps: the band inside the outer loop, then one band lining each hole
// (agent-docs/modify-design.md Part R BX8).
//
// A solid Sweep of one circle along an arc or several spans, shelled inward
// with both caps removed, is the tube on the same path (agent-docs/modify-design.md
// §8, "A bent round bar"); with one cap removed it is ErrUnsupported.
//
// A prism or one-line solid Sweep also takes a side opening
// (agent-docs/modify-design.md Part O): one
// connected run of its outer side faces removed, with or without its caps, on
// a hole-free section whose every walk is a line, along a section axis or
// oblique, or a circular arc. Each end of the kept walks closes on the removed
// face's own plane or cylinder, cut by the kept wall's offset. With both caps
// removed the result is a prism over the wall section; otherwise it is an
// analytic face record with face(k)/wall(k) roles, an axis-aligned removed
// face's plane holding the opening as its hole and an oblique one stated as
// coplanar pieces. A removed hole wall, two runs, every side face, or a holed
// section is ErrUnsupported (SO6); so are a kept arc meeting a removed arc at
// an end corner, an oblique removed end face recorded as several segments,
// and, under a kept cap, a rim cut on a removed arc at a point that is not
// exactly on the arc's circle (SO5). Inward, the kept caps must leave a
// cavity height (SO3, ErrDegenerate).
//
// A partial revolve is shelled when sel removes both of its angular caps: the
// wall is its meridian's offset swept over the same angle, and a meridian walk
// on the axis grows no wall (agent-docs/modify-design.md Part R §9.3). A revolve
// also takes a side opening — one connected run of its generated side faces,
// on a full turn or beside both removed angular caps — where the kept chain is
// one piece; the rim at each opening end is the removed face's own cut
// through the wall (agent-docs/modify-design.md Part O §8). Any
// other side selection, a kept angular cap, a holed meridian, a meridian
// meeting the axis along more than one walk and an offset reaching the axis
// are ErrUnsupported.
//
// A faceted solid whose every face squares to a world axis and whose held vertices carry no bound,
// such as a part read from STL and made a solid by SolidFromMesh, shells inward on a grid:
// the cavity is the solid eroded by a cube of side twice t, so the walls are mitered at
// every edge, the removed faces open it, and the result is a mesh solid whose axis faces keep
// their planes (agent-docs/orthogonal-design.md). A wall is t thick to the rounding
// of x ± t; walls that meet are ErrDegenerate. An Outward shell of such a solid wraps it
// instead, the solid dilated by a cube less itself, ending flush with a removed face's plane.
//
// A positive-taper one-sided full-circle draft with its far cap removed
// inward builds a conical cup through draft §10.6's bounded meridian.
//
// An analytic boolean result (a brep or stacked body) that reads as a prism
// along a reference axis is shelled as that prism
// (agent-docs/modify-design.md Part B route P) when the removed faces are its caps.
// A brep that reads as a prism along one reference axis cut by through tools
// along others is shelled inward with one or both of that prism's caps, one
// connected run of its straight side walls along section axes, or both
// removed (agent-docs/modify-design.md Part G route S): the cavity is the eroded
// prism — with a wall run, the side opening's cavity section
// (agent-docs/modify-design.md Part O) — cut by each tool dilated by t, and the
// result is a brep holding the receiver's kept faces, the cavity's faces and
// the rim at each removed face. One whole-circle tool wall through a rectangular
// box builds a three-section shell (modify-general §3.1d). On other records,
// an outward shell (SG1), a removed tool or hole wall (SG4), a removed curved
// outer wall or a wall run ending at a reflex corner (SG5), and dilated tools
// that meet, reach a cap of the cavity or the material past the walls they pierce (SG6) are
// ErrUnsupported, and a wall run refuses as a prism side opening does
// (SO1–SO6, with their sentinels). A brep or
// stacked result that reads as neither is ErrUnsupported: SB3, the prism's own
// S2, where it reads as a prism, and SB10 where it does not, each naming the
// first face route S does not take (SG3). One exact exception is a pair of
// nested rectangular slabs, or round bosses of one height on a rectangular plate: removing the
// boss top or the plate bottom inward builds the plate and boss cavity with
// rounded root patches (modify-general §3.1a, §3.1c).
// A coaxial two-level counterbore has a separate inward route (§3.1e).
// A rectangular block with a top slot or corner notch can shell inward with
// rounded inner corners when the cap opposite the cut is removed (§3.1g).
func Shell(b *Body, sel FaceSelector, t units.Value) *ShellCommand {
	c := &ShellCommand{b: b, sel: copyFaceSelector(sel), t: t}
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// ShellCommand hollows a body and removes the faces its selector names. Build
// it with [Shell].
type ShellCommand struct {
	state    opcommand.State // consumed flag and first recorded fault
	b        *Body           // stored as given
	sel      FaceSelector    // copied at Shell
	t        units.Value     // the wall thickness, gated at Do
	settings shellSettings   // set by Sense and FaceThickness
}

// Sense sets the wall sense (Inward, Outward or Centered). Without it the sense
// is Inward (agent-docs/modify-design.md §8). A value that names no sense is
// ErrDegenerate, returned by Do. A second call replaces the first.
func (c *ShellCommand) Sense(s ShellSense) *ShellCommand { c.settings.setSense(s); return c }

// FaceThickness gives the walls whose outward normal is the world axis direction normal (+X, +Y, +Z or a
// negative one) the thickness t in place of Shell's own, so a part can have a heavy floor and thin sides
// (agent-docs/orthogonal-design.md). It applies to an Inward shell of a faceted solid whose faces all square to a
// world axis; any other body, a sense other than Inward and a normal that is not exactly a world axis direction
// (ErrDegenerate) are refused. t is a positive length. Directions no call names take Shell's thickness, and the
// walls of two directions meet in a mitred corner. Each call names one direction; calling the method again for
// a direction replaces that direction's thickness.
func (c *ShellCommand) FaceThickness(normal r3.Vec, t units.Value) *ShellCommand {
	c.settings.addFaceThickness(normal, t)
	return c
}

// Do hollows the body and retires it, or returns the error of the first gate
// that refuses, leaving the body live. A nil ctx is ErrDegenerate, and a
// second call returns ErrConsumed.
//
//go:noinline
func (c *ShellCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationShell, c.run)
}

func (c *ShellCommand) run(ctx context.Context) (*Body, error) {
	o, err := c.settings.config()
	return shell(ctx, c.b, c.sel, c.t, o, err)
}

// ShellClosed returns the command that keeps every face of b and builds a
// closed hollow body with a wall of thickness t, retiring b on Do. It takes no
// face selector, because no face is removed (agent-docs/modify-design.md Part
// R §2, SX1). A full-turn revolve
// builds it: the meridian's wall region swept a whole turn, an outer shell
// around one void shell (FaceShell.IsVoid) that is the cavity. So does a
// straight prism: both caps keep a floor t thick, so an inward wall needs t
// below half the sweep (SX11, ErrDegenerate). A holed section builds too, its
// cavity a ring round each hole's lining; outward the cavity is the section
// itself and each lining grows into its hole, so a hole whose radius or
// half-width is at most t fills in, which is ErrUnsupported (S11a). So does a
// brep result that reads as a prism along some reference axis, such as a
// drilled bar (modify-general §3.2); outward it must read along one axis
// only. A rectangular plate with rectangular bosses of one height, rectangular
// blind pockets of one depth more than 2t apart, or round bosses of one height
// builds an inward cavity (modify-general §3.1a–§3.1c).
// A rectangular block with a top slot or corner
// notch can also build an inward cavity with rounded inner corners (§3.1g).
// Other receivers return ErrUnsupported after the
// stage-1 gates pass — a partial revolve, and brep or stacked results outside
// those classes (SG2). A convex mesh Boolean result whose faces all keep an
// exact plane tag and whose edges all meet at valence-3 vertices, such as the
// 45 degree bevelled plate of a tilted Cut, builds the closed inward shell
// through the trim graph: each face's plane moved in by t and the cavity
// corners found as exact three-plane meets (agent-docs/trim-graph-design.md,
// Component 6). The cavity is one void shell with a plane face per outer face;
// a thickness that drops a face, or a receiver with a concave edge, keeps the
// ErrUnsupported refusal.
// It has the methods Sense and FaceThickness of [ShellCommand].
//
// A mesh Boolean result that its history names as a box with cylinders cut right through it along world axes is
// hollowed inward too: the cavity is the box shrunk by t with each cylinder widened by t, and the result is faceted
// (agent-docs/modify-design.md Part S, "Closed shell of a bored box").
func ShellClosed(b *Body, t units.Value) *ShellClosedCommand {
	c := &ShellClosedCommand{b: b, t: t}
	c.settings.noOpenings = true
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// ShellClosedCommand hollows a body and keeps every face. Build it with
// [ShellClosed].
type ShellClosedCommand struct {
	state    opcommand.State // consumed flag and first recorded fault
	b        *Body           // stored as given
	t        units.Value     // the wall thickness, gated at Do
	settings shellSettings   // set by Sense and FaceThickness
}

// Sense sets the wall sense as [ShellCommand.Sense] does.
func (c *ShellClosedCommand) Sense(s ShellSense) *ShellClosedCommand {
	c.settings.setSense(s)
	return c
}

// FaceThickness gives the walls facing one world axis direction their own
// thickness as [ShellCommand.FaceThickness] does.
func (c *ShellClosedCommand) FaceThickness(normal r3.Vec, t units.Value) *ShellClosedCommand {
	c.settings.addFaceThickness(normal, t)
	return c
}

// Do hollows the body and retires it, or returns the error of the first gate
// that refuses, leaving the body live. A nil ctx is ErrDegenerate, and a
// second call returns ErrConsumed. Its errors carry [OperationShell].
//
//go:noinline
func (c *ShellClosedCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationShell, c.run)
}

func (c *ShellClosedCommand) run(ctx context.Context) (*Body, error) {
	o, err := c.settings.config()
	return shell(ctx, c.b, nil, c.t, o, err)
}

// shell is the implementation of Shell and ShellClosed. ctx is not nil, and
// the errors it returns carry no operation tag
// (agent-docs/command-api-design.md §11). senseErr is the fault of the Sense
// call. A nil sel is legal only with o.NoOpenings.
func shell(ctx context.Context, b *Body, sel FaceSelector, t units.Value, o modifyoption.ShellConfig,
	senseErr error) (*Body, error) {
	out, err := buildShellBody(ctx, b, sel, t, o, senseErr)
	// A wall that grows outward and was not rounded keeps sharp outer corners (agent-docs/modify-design.md §8).
	if err == nil && ShellSense(o.Sense) != Inward {
		node := bodyNode(out)
		node.SharpOuter = node.SharpOuter || !node.RoundOuter
	}
	return out, err
}

// buildShellBody is shell before the sharp outer corner mark.
func buildShellBody(ctx context.Context, b *Body, sel FaceSelector, t units.Value, o modifyoption.ShellConfig,
	senseErr error) (*Body, error) {
	if b == nil || b.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	d := documentHandle(b.n.Doc)

	// Stage 1 pre-gates (§4): a live receiver (S17), the options, a valid
	// magnitude (S15), a non-zero one (S14), then a selector that matches (S16).
	if err := d.requireLive(b); err != nil {
		return nil, err
	}
	// Table X (agent-docs/surface-design.md §11): refused ahead of the selector gate
	// so the answer does not depend on what the selector matched.
	if err := refuseSheetOperand(b, "Shell"); err != nil {
		return nil, err
	}
	if senseErr != nil {
		return nil, subjectError(OperationShell, "Sense", senseErr)
	}
	sense := ShellSense(o.Sense)
	// decad owns the selector vocabulary, so only the built-in query can be
	// resolved and recorded. A typed nil query reads as an untyped nil.
	q, isQuery := sel.(*FaceQuery)
	nilSel := sel == nil || (isQuery && q == nil)
	tmm, tDelta, err := extent.MagnitudeInBounded(t, units.Length, units.Millimeter, "the shell thickness")
	if err != nil {
		return nil, err
	}
	if tmm == 0 {
		// S14: a face is removed and the wall is P \ P — the empty region, no
		// solid at all.
		return nil, fmt.Errorf(`%w: a zero-thickness shell leaves no wall`, ErrDegenerate)
	}
	call := brepmodify.ShellCall{NoOpenings: o.NoOpenings, Inward: sense == Inward, T: t, Tmm: tmm, TDelta: tDelta,
		CurveName: publicCurveName, Hooks: modifyHooks()}
	// Reject foreign implementations before invoking their callback.
	switch {
	case o.NoOpenings:
	case nilSel:
		return nil, errNilSelector
	case !isQuery:
		return nil, fmt.Errorf(`%w: the shell's face selector is not a decad face query (%T)`, ErrDegenerate, sel)
	}
	// A plate with a bent bar standing on it keeps its exact shell, opened from below (agent-docs/coplanar-contact-design.md
	// §29.7). It is read from the body's own record, ahead of the mesh that other operations read.
	if !o.NoOpenings && sense == Inward && tDelta == 0 && len(o.FaceThickness) == 0 && b.joinedPipe() {
		if removed, err := selectFaces(q, b); err == nil {
			env := envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx))
			node, taken, err := pipejoin.Line(ctx, env, ownNode(b), faceNodes(removed), tmm)
			if err != nil {
				return nil, err
			}
			if taken {
				return commitModifyResult(ctx, OperationShell, b, bodyHandle(node))
			}
		}
	}
	if err := readOperands(ctx, &b); err != nil {
		return nil, err
	}
	if !o.NoOpenings {
		removed, err := selectFaces(q, b)
		if err != nil {
			return nil, err
		}
		call.Removed = faceNodes(removed)
	}
	if len(o.FaceThickness) > 0 {
		out, ok, err := shellOrthogonalPerDirection(ctx, d, b, call, o.FaceThickness, sense)
		if err == nil && !ok {
			return nil, fmt.Errorf(`%w: a thickness for each direction takes a faceted solid whose faces all square to a world axis`, ErrUnsupported)
		}
		return out, err
	}
	if sense == Centered {
		out, ok, err := shellOrthogonalCentered(ctx, d, b, call)
		if err == nil && !ok {
			out, ok, err = shellUnmoved(ctx, d, b, call, true)
		}
		if err == nil && !ok {
			return nil, fmt.Errorf(`%w: a centered shell takes a faceted solid whose faces all square to a world axis`, ErrUnsupported)
		}
		return out, err
	}
	if out, ok, err := shellOrthogonal(ctx, d, b, call); ok || err != nil {
		return out, err
	}
	node, err := brepmodify.Shell(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), bodyNode(b), call)
	if errors.Is(err, ErrUnsupported) {
		// A moved faceted solid's own route reads it along the world axes; its unmoved mesh still squares to them.
		if out, ok, uerr := shellUnmoved(ctx, d, b, call, false); ok || uerr != nil {
			return out, uerr
		}
	}
	if errors.Is(err, ErrUnsupported) && call.NoOpenings && call.Inward && call.TDelta == 0 {
		if out, ok, herr := shellBoredBox(ctx, b, call.Tmm); ok || herr != nil {
			return out, herr
		}
	}
	if err != nil {
		return nil, err
	}
	return commitModifyResult(ctx, OperationShell, b, bodyHandle(node))
}

// shellTol is the closed-form degeneracy tolerance for the shell's own gates
// and for the exact section offset of agent-docs/modify-design.md §7
// (offset2d.OffsetProfile and offset2d.OffsetSectionDelta, which hold the
// construction, its S11a/S11 refusals and the §5 audit): offset2d.ShellTol,
// the value the cap-band builder reads too.
const shellTol = offset2d.ShellTol
