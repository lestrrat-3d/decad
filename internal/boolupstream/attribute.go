// Package boolupstream attributes an analytic Boolean result's faces to the
// operand faces they lie inside, so the operands' origin roles survive the
// Boolean (agent-docs/prism-boolean-design.md §11). A face it cannot decide
// inherits nothing.
package boolupstream

import (
	"context"
	"fmt"
	"math/big"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Attach records on result, which op built from operands a and b, the
// operand roles each of its faces inherits (Attribute), in the result
// payload's Upstream field and on the faces themselves. A result whose
// payload is not a prism, stacked, brep or rim chamfer record carries no Upstream field
// and attaches nothing. It returns ctx.Err() when ctx is canceled.
func Attach(ctx context.Context, op meshbool.OperationKind, result, a, b *topo.Body) error {
	if !carries(result.Payload) {
		return nil
	}
	CarryRounding(result, a, b)
	table, err := Attribute(ctx, op, result, a, b)
	if err != nil {
		return err
	}
	attach(result, table)
	return nil
}

// AttachUnion is Attach for a Union built from three or more operands at once:
// a face inherits the roles of the one face of any operand it lies inside.
func AttachUnion(ctx context.Context, result *topo.Body, operands []*topo.Body) error {
	if !carries(result.Payload) {
		return nil
	}
	CarryRounding(result, operands...)
	read := make([]operand, len(operands))
	for i, body := range operands {
		read[i] = readOperand(body, false)
	}
	table, err := attributeAll(ctx, result, read, nil)
	if err != nil {
		return err
	}
	attach(result, table)
	return nil
}

// AttachCut is Attach for a Cut of target by several tools at once.
func AttachCut(ctx context.Context, result, target *topo.Body, tools []*topo.Body) error {
	if !carries(result.Payload) {
		return nil
	}
	CarryRounding(result, append([]*topo.Body{target}, tools...)...)
	read := []operand{readOperand(target, false)}
	for _, tool := range tools {
		read = append(read, readOperand(tool, true))
	}
	table, err := attributeAll(ctx, result, read, nil)
	if err != nil {
		return err
	}
	attach(result, table)
	return nil
}

// AttachBlended is Attach for result, source with some edges filleted or chamfered.
// Each face but the blends' own is a face of source cut back or extended on its own
// surface, and inherits that face's names. The blends' own faces lie in no face of
// source and inherit none (madeByBlend). A source none of whose faces inherited a name hands none on, and a result that holds its faces' names without a table, such
// as a faceted one, is left as it is.
func AttachBlended(ctx context.Context, result, source *topo.Body) error {
	if !carries(result.Payload) {
		return nil
	}
	if !slices.ContainsFunc(facesOf(source), func(f *topo.Face) bool { return len(f.Upstream) != 0 }) {
		return nil
	}
	table, err := attributeAll(ctx, result, []operand{readOperand(source, false)}, madeByBlend(result, source))
	if err != nil {
		return err
	}
	attach(result, table)
	return nil
}

// attach records a table on result's payload and faces; an empty one changes
// nothing.
func attach(result *topo.Body, table topo.UpstreamRoles) {
	if len(table) == 0 {
		return
	}
	switch p := result.Payload.(type) {
	case prismrecord.Payload:
		p.Upstream = table
		result.Payload = p
	case stackedrecord.Payload:
		p.Upstream = table
		result.Payload = p
	case breprecord.Payload:
		p.Upstream = table
		result.Payload = p
	case capblend.Payload, capblend.DisplacedPayload:
		capblend.WithUpstream(result, table)
	}
	table.Apply(result)
}

func carries(p topo.Payload) bool {
	switch p.(type) {
	case prismrecord.Payload, stackedrecord.Payload, breprecord.Payload, capblend.Payload, capblend.DisplacedPayload:
		return true
	default:
		return false
	}
}

// Attribute returns the upstream roles of result's faces. Every other face than
// the ones placed here, and a face left undecided here, goes to sourceFace. A
// result face F
// whose CapRecord gives it an exact plane P (capplane.OfFace) and an outward
// side s inherits the origins, own and upstream, of operand face G when G is
// the ONLY operand face lying on P with the side F's points need: s for a
// Union or Intersect operand and for a Cut's target, -s for a Cut's tool. A
// result's boundary lies in its operands' boundaries, and a face on P can
// meet any face off P only in a set of zero area, so F then lies inside G.
//
// An operand face counts as off P only by an exact argument: a CapRecord face
// with a Plane tag whose record normal is not parallel to P's, or whose exact
// plane is another plane; or a swept wall of a prism, stacked or brep record
// whose sweep direction crosses P. Any operand face it cannot place that way —
// a displaced face with no denoted level, a Faceted or retained tag, a wall
// parallel to P, a band patch, a face of another payload class with no
// CapRecord — leaves F to sourceFace. Faces sharing one own-role list must all
// inherit the same roles, or none of them does, since the table is keyed by
// role.
func Attribute(ctx context.Context, op meshbool.OperationKind, result, a, b *topo.Body) (topo.UpstreamRoles, error) {
	return attributeAll(ctx, result, []operand{readOperand(a, false), readOperand(b, op == meshbool.OpCut)}, nil)
}

func readOperand(body *topo.Body, flip bool) operand {
	out := operand{body: body, flip: flip}
	for _, g := range facesOf(body) {
		out.faces = append(out.faces, readFace(g))
		mark := markOf(g)
		out.marks = append(out.marks, mark)
		out.size = max(out.size, mark.size)
	}
	out.axis, out.axisOK = recordAxis(body.Payload)
	return out
}

// attributeAll is Attribute over any number of read operands. made reports the faces
// that lie in no operand's and inherit nothing (AttachBlended); it is nil where
// result has none.
func attributeAll(ctx context.Context, result *topo.Body, operands []operand, made func(*topo.Face) bool) (topo.UpstreamRoles, error) {
	type row struct {
		roles   []string
		origins []provenance.Ref
		ok      bool
	}
	var rows []*row
	byKey := map[string]*row{}
	// A blind Cut by a group of separate prisms proves its faces' names from a
	// group whose faces hold only their own (prismboolean.ReplayPublishBlindUpstream).
	sp, stacked := result.Payload.(stackedrecord.Payload)
	group := stacked && sp.IsGroup()
	for _, f := range facesOf(result) {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if len(f.Origins) == 0 {
			continue
		}
		roles := make([]string, len(f.Origins))
		for i, o := range f.Origins {
			roles[i] = o.Role
		}
		key := strings.Join(roles, "\x00")
		var origins []provenance.Ref
		ok, fresh := false, made != nil && made(f)
		if !fresh {
			origins, ok = attribute(f, operands)
		}
		if !ok && !fresh && !group {
			var err error
			if origins, ok, err = sourceFace(ctx, f, operands, made != nil); err != nil {
				return nil, err
			}
		}
		r, seen := byKey[key]
		if !seen {
			r = &row{roles: roles, origins: origins, ok: ok}
			byKey[key] = r
			rows = append(rows, r)
			continue
		}
		if !ok || !r.ok || !slices.Equal(origins, r.origins) {
			r.ok = false
		}
	}
	var table topo.UpstreamRoles
	for _, r := range rows {
		if r.ok {
			table = append(table, topo.UpstreamEntry{Roles: r.roles, Origins: r.origins})
		}
	}
	return table, nil
}

// operand is one Boolean operand: its body, its faces, whether its faces
// bound the result from the other side (a Cut's tool), and the one sweep axis
// of a prism or stacked record (axisOK false for any other).
type operand struct {
	body   *topo.Body
	faces  []operandFace
	flip   bool
	axis   [3]*big.Rat
	axisOK bool
	// marks holds each face's surfaceMark, in the order of faces, and size the
	// largest size of one.
	marks []surfaceMark
	size  float64
}

// operandFace is an operand face with its exact planes read once: rec is its
// CapRecord's plane at the held level (recOK false when the face has no
// CapRecord with a Plane tag and no retained tag, or the record does not
// read), and plane the plane the face lies on (capplane.OfFace).
type operandFace struct {
	face    *topo.Face
	rec     capplane.Plane
	recOK   bool
	plane   capplane.Plane
	planeOK bool
}

func readFace(g *topo.Face) operandFace {
	out := operandFace{face: g}
	if g.CapRecord == nil {
		return out
	}
	if _, ok := g.Surface.(surfacegeom.Plane); !ok || g.RetainedTag {
		return out
	}
	out.rec, out.recOK = capplane.OfRecord(g.CapRecord)
	if g.CapRecord.ZDenoted == nil && g.HasAxialDelta && g.AxialDelta == 0 {
		out.plane, out.planeOK = out.rec, out.recOK // what capplane.OfFace reads here
		return out
	}
	out.plane, out.planeOK = capplane.OfFace(g)
	return out
}

// attribute returns the roles F inherits, ok=false when it inherits none.
func attribute(f *topo.Face, operands []operand) ([]provenance.Ref, bool) {
	plane, ok := capplane.OfFace(f)
	if !ok {
		return nil, false
	}
	side, ok := outwardSense(plane, f)
	if !ok {
		return nil, false
	}
	var found *topo.Face
	for _, o := range operands {
		want := side
		if o.flip {
			want = -side
		}
		// Every wall of a prism or stacked record is swept along the one axis.
		crosses := o.axisOK && plane.Crosses(o.axis)
		for _, g := range o.faces {
			if crosses && g.face.CapRecord == nil {
				continue
			}
			on, ok := onPlane(plane, want, o, g)
			if !ok {
				return nil, false
			}
			if !on {
				continue
			}
			if found != nil {
				return nil, false
			}
			found = g.face
		}
	}
	if found == nil {
		return nil, false
	}
	return originsOf(found)
}

// onPlane decides whether operand face g lies on plane with outward side
// want. ok=false means the question is undecided.
func onPlane(plane capplane.Plane, want int, o operand, of operandFace) (bool, bool) {
	g := of.face
	if g.CapRecord != nil {
		if !of.recOK {
			return false, false
		}
		// The face lies on its record's plane up to a displacement along
		// that plane's normal, so a record not parallel to P never meets
		// P in an area.
		if !of.rec.ParallelTo(plane) {
			return false, true
		}
		if !of.planeOK {
			return false, false
		}
		if !of.plane.Same(plane) {
			return false, true
		}
		side, ok := outwardSense(plane, g)
		if !ok {
			return false, false
		}
		return side == want, true
	}
	axis, ok := o.axis, o.axisOK
	if !ok {
		axis, ok = brepWallAxis(o.body.Payload, g)
	}
	if !ok || !plane.Crosses(axis) {
		return false, false
	}
	return false, true
}

// outwardSense is the side of plane f's outward normal points to: +1 or -1.
// ok is false for a face with no Plane tag or a normal in the plane.
func outwardSense(plane capplane.Plane, f *topo.Face) (int, bool) {
	tag, ok := f.Surface.(surfacegeom.Plane)
	if !ok {
		return 0, false
	}
	side := plane.Sense(tag.Frame.N())
	if f.Reversed {
		side = -side
	}
	return side, side != 0
}

// recordAxis is the exact direction every face with no CapRecord of a prism
// or stacked record is swept along. ok is false for any other payload.
func recordAxis(payload topo.Payload) ([3]*big.Rat, bool) {
	switch p := payload.(type) {
	case prismrecord.Payload:
		return capplane.Axis(p.Frame, p.Xform)
	case stackedrecord.Payload:
		return capplane.Axis(p.Frame, p.Xform)
	default:
		return [3]*big.Rat{}, false
	}
}

// brepWallAxis is the exact direction a brep wall(k) face is swept along: its
// own record face's axis. ok is false for any other face, for any other
// payload, and for every face of a brep record carrying band patches, which
// are neither caps nor walls. It reads no band, so a loop network's roles and
// junctions (agent-docs/modify-design.md Part V §6) need no refusal here: any
// band record already answers ok=false.
func brepWallAxis(payload topo.Payload, g *topo.Face) ([3]*big.Rat, bool) {
	p, ok := payload.(breprecord.Payload)
	if !ok || len(p.LoopBands) > 0 || p.BossShell != nil || p.PocketShell != nil || len(g.Origins) == 0 {
		return [3]*big.Rat{}, false
	}
	var k int
	if _, err := fmt.Sscanf(g.Origins[0].Role, "wall(%d)", &k); err != nil ||
		g.Origins[0].Role != fmt.Sprintf("wall(%d)", k) || k < 0 || k >= len(p.Faces) || p.Faces[k].Planar() {
		return [3]*big.Rat{}, false
	}
	return capplane.Axis(p.Faces[k].Frame, p.Xform)
}

func facesOf(b *topo.Body) []*topo.Face {
	var out []*topo.Face
	for _, l := range b.Lumps {
		for _, s := range l.Shells {
			out = append(out, s.Faces...)
		}
	}
	return out
}
