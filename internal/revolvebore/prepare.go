package revolvebore

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Candidate holds the source records and certified cap regions. It holds no
// topology handles and is not a built result.
type Candidate struct {
	Revolve       revolveplan.Payload
	Tool          prismrecord.Payload
	OriginalTool  prismrecord.Payload
	ToolReversed  bool
	Meridian      Meridian
	Caps          [2]momentinput.Profile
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
		Meridian: mer, Caps: caps, TargetOrigins: sourceOrigins(target), ToolOrigins: sourceOrigins(tool)}, true, nil
}

func sourceOrigins(body *topo.Body) map[string][]provenance.Ref {
	faces := topobuild.FacesByRole(body)
	result := make(map[string][]provenance.Ref, len(faces))
	for role, face := range faces {
		result[role] = slices.Clone(face.Origins)
	}
	return result
}
