package revolvebore

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Candidate holds the source records and certified cap regions. It holds no
// topology handles and is not a built result.
type Candidate struct {
	Revolve      revolveplan.Payload
	Tool         prismrecord.Payload
	OriginalTool prismrecord.Payload
	ToolReversed bool
	Meridian     Meridian
	Caps         [2]momentinput.Profile
	// Overrun says that the tool ran past both ends of the meridian, so the pair has a mesh Boolean that selectors and
	// sections read (agent-docs/coplanar-contact-design.md §29.18).
	Overrun       bool
	TargetOrigins map[string][]provenance.Ref
	ToolOrigins   map[string][]provenance.Ref
	// Through is set for a bore off the axis (PrepareThrough). Tool and OriginalTool are then one record, in its own
	// frame, cut to the two flat faces; Meridian holds those faces alone.
	Through *Through
	// Pocket is set for a blind pocket along the axis (PreparePocket). Tool and OriginalTool are then one record, the part
	// of the prism from the floor to the end it enters; Meridian and Caps are unset.
	Pocket *Pocket
}

// wallLoop is the loop index the bore's faces are named with: the first one past the meridian's own loops.
func (c Candidate) wallLoop() int {
	if c.Through == nil {
		return 1
	}
	return 1 + len(c.Revolve.Profile.Holes)
}

// WallRole is the role of the bore wall that stands for segment of the tool's section.
func (c Candidate) WallRole(segment int) string {
	return fmt.Sprintf("side(%d,%d)", c.wallLoop(), len(c.OriginalTool.Profile.Outer.Segments)-1-segment)
}

// Prepare applies the current admission gates without building a result.
func Prepare(ctx context.Context, target, tool *topo.Body) (Candidate, bool, error) {
	return prepare(ctx, target, tool, false)
}

// PrepareOverrun is Prepare for a tool that runs strictly past both of the meridian's ends
// (agent-docs/coplanar-contact-design.md §29.18). The part past an end meets no material, so the record is that of the
// tool cut off at the ends, and both tool records of the Candidate are cut off there. ok is false for a tool with an end
// on or short of the meridian's: the mesh Boolean of a pair with one flush end moves a face, so it cannot stand beside
// the record.
func PrepareOverrun(ctx context.Context, target, tool *topo.Body) (Candidate, bool, error) {
	return prepare(ctx, target, tool, true)
}

func prepare(ctx context.Context, target, tool *topo.Body, overrun bool) (Candidate, bool, error) {
	if err := ctx.Err(); err != nil {
		return Candidate{}, false, err
	}
	rp, pp, ok := Operands(target, tool)
	if !ok {
		return Candidate{}, false, nil
	}
	if !rp.ProvesSimple(ctx) {
		return Candidate{}, false, ctx.Err()
	}
	mer, ok := LinearMeridian(rp)
	if !ok || !mer.HasSlopedWall {
		return Candidate{}, false, nil
	}
	original := pp
	if overrun {
		cut, ok, err := cutAtEnds(ctx, rp, mer, pp)
		if err != nil || !ok {
			return Candidate{}, false, err
		}
		original, pp = cut, cut
	}
	pp, ok, err := MapTool(ctx, rp, mer, pp)
	if err != nil || !ok {
		return Candidate{}, false, err
	}
	if !InsideRadius(pp.Profile.Outer, mer.MinRadius) {
		return Candidate{}, false, nil
	}
	caps, ok, err := CapProfiles(ctx, mer, pp)
	if err != nil || !ok {
		return Candidate{}, false, err
	}
	pa, pb := pp.PlacementOperand(), original.PlacementOperand()
	if pa.Xform == pb.Xform {
		pa.Xform, pb.Xform = r3.Identity(), r3.Identity()
	}
	relative, err := prismplacement.Compose(pa, pb)
	if err != nil {
		return Candidate{}, false, err
	}
	reversed := !relative.Identity && relative.Map.Basis().EZ.Z < 0
	return Candidate{Revolve: rp, Tool: pp, OriginalTool: original, ToolReversed: reversed,
		Meridian: mer, Caps: caps, Overrun: overrun, TargetOrigins: sourceOrigins(target), ToolOrigins: sourceOrigins(tool)}, true, nil
}

// cutAtEnds is tool, in its own frame, cut off at the meridian's ends. ok is false when the tool does not run past both
// ends, or when a level of the result is no float.
func cutAtEnds(ctx context.Context, rp revolveplan.Payload, mer Meridian, tool prismrecord.Payload) (prismrecord.Payload, bool, error) {
	var none prismrecord.Payload
	mapped, ok, err := MapAxial(ctx, rp, mer.Low, mer.High, tool)
	if err != nil || !ok || mapped.Z0 >= mer.Low || mapped.Z1 <= mer.High {
		return none, false, err
	}
	rat := proofarith.FloatRat
	low, high, start, end := rat(mer.Low), rat(mer.High), rat(mapped.Z0), rat(mapped.Z1)
	if low == nil || high == nil || start == nil || end == nil {
		return none, false, nil
	}
	// The map keeps lengths along the axis, so the levels move by what the ends move, turned over where the tool's
	// normal runs against the axis.
	atLow, atHigh := new(big.Rat).Sub(low, start), new(big.Rat).Sub(end, high)
	if mapped.reversed {
		atLow, atHigh = atHigh, atLow
	}
	z0, exact0 := atLow.Add(atLow, rat(tool.Z0)).Float64()
	z1, exact1 := atHigh.Sub(rat(tool.Z1), atHigh).Float64()
	if !exact0 || !exact1 {
		return none, false, nil
	}
	tool.Z0, tool.Z1 = z0, z1
	tool.Z0Denoted, tool.Z1Denoted = prismplacement.LevelDenotation{}, prismplacement.LevelDenotation{}
	return tool, true, nil
}

func sourceOrigins(body *topo.Body) map[string][]provenance.Ref {
	faces := topobuild.FacesByRole(body)
	result := make(map[string][]provenance.Ref, len(faces))
	for role, face := range faces {
		result[role] = slices.Clone(face.Origins)
	}
	return result
}

// Overrun reports whether n is the record of a bore whose tool ran past both ends (PrepareOverrun). Later operations
// read the mesh Boolean of its pair, except the Cut that ReadsRecord names.
func Overrun(n *topo.Body) bool {
	p, ok := n.Payload.(Payload)
	return ok && p.Candidate.Overrun
}

// ReadsRecord reports whether a Cut of tool from target reads target's Overrun record: tool is a full Revolve in the
// frame and about the axis of the bored Revolve, as a relief at one end is, and neither has moved. The record's chord is
// fine enough for such a Cut to state bounds no wider than on the mesh. A tool off the axis reads a wider centroid bound
// from the record, so it reads the mesh.
func ReadsRecord(target, tool *topo.Body) bool {
	p, ok := target.Payload.(Payload)
	if !ok || !p.Candidate.Overrun || p.Transform() != r3.Identity() {
		return false
	}
	rp, ok := tool.Payload.(revolveplan.Payload)
	return ok && revolveplan.CommonAxisPair(p.Candidate.Revolve, rp)
}
