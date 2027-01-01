package boolupstream

import (
	"fmt"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// MadeByBlend tells the faces of result that the Fillet or Chamfer of source made
// itself from the faces source had. A new face may lie on the surface of a source
// face, as a fillet about the axis of a round wall of the same radius does, so its
// surface does not tell. result's record does: a prism and a rim chamfer record mark
// this blend's faces alone. A brep record also keeps the marks of earlier blends, and
// holds those faces and bands under the numbers they have in source. The grid edge blend renumbers; it takes only a
// source with no round wall, so no older mark reaches it, and one at a coinciding number only makes a face count as
// carried.
func MadeByBlend(result, source *topo.Body) func(*topo.Face) bool {
	src, fromBrep := source.Payload.(breprecord.Payload)
	switch result.Payload.(type) {
	case prismrecord.Payload, capblend.Payload, capblend.DisplacedPayload:
		return blendFace
	case breprecord.Payload:
	default:
		return func(*topo.Face) bool { return false }
	}
	return func(f *topo.Face) bool {
		for _, o := range f.Origins {
			kind, numbers, ok := strings.Cut(o.Role, "(")
			if !ok || !blendRole(o.Role) {
				continue
			}
			var face, loop int
			if strings.HasSuffix(kind, "Loop") {
				// Only a brep record's bands keep their numbers.
				n, _ := fmt.Sscanf(numbers, "%d,%d,", &face, &loop)
				return n == 2 && fromBrep && !slices.ContainsFunc(src.LoopBands, func(b breprecord.LoopBand) bool {
					return b.Face == face && b.Loop == loop
				})
			}
			n, _ := fmt.Sscanf(numbers, "%d)", &face)
			return n == 1 && (!fromBrep || face >= len(src.Faces) || src.Faces[face].Blend == "")
		}
		return false
	}
}
