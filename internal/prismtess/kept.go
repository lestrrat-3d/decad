package prismtess

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/keptmesh"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// unplaced is the Mesh.Kept of a piece of a composite sweep: its vertices before the placement. Its proofs read the section
// alone, so it has no facet check.
type unplaced []r3.Vec

// Parts implements compositemesh.Piece.
func (u unplaced) Parts() ([]r3.Vec, *keptmesh.Room) { return u, nil }

// keptPrism is the Mesh.Kept of any other prism (agent-docs/tessellation-design.md §1.1): what the mesher reads off the section
// alone. The vertices, the checks and every figure are computed anew under each placement. It names faces by role, holds no body
// and is immutable.
type keptPrism struct {
	record                   prismrecord.Payload // its section, levels and displacements; the placement is not read
	chord                    float64
	loops                    []tessellation.PrismLoop[string]
	slivers, sagittas, walls [][]float64
	shapes                   []tessellation.LoopShape // before the vertices add their own rounding to each Slack
	caps                     [][3]int
}

func newKept(pp prismrecord.Payload, chord float64) *keptPrism {
	return &keptPrism{chord: chord, record: prismrecord.Payload{Profile: pp.Profile, Frame: pp.Frame, Z0: pp.Z0, Z1: pp.Z1,
		Z0Delta: pp.Z0Delta, Z1Delta: pp.Z1Delta, SectionDelta: pp.SectionDelta, SurfaceResult: pp.SurfaceResult}}
}

// fits reports whether k was read off pp's section at chord. A placement keeps the section's own segments.
func (k *keptPrism) fits(pp prismrecord.Payload, chord float64) bool {
	r := k.record
	return k.chord == chord && r.SurfaceResult == pp.SurfaceResult && r.Frame == pp.Frame && r.SectionDelta == pp.SectionDelta &&
		r.Z0 == pp.Z0 && r.Z1 == pp.Z1 && r.Z0Delta == pp.Z0Delta && r.Z1Delta == pp.Z1Delta &&
		sameLoop(r.Profile.Outer, pp.Profile.Outer) && slices.EqualFunc(r.Profile.Holes, pp.Profile.Holes, sameLoop)
}

func sameLoop(a, b sectionrecord.LoopRecord) bool {
	return len(a.Segments) == len(b.Segments) && len(a.Segments) > 0 && &a.Segments[0] == &b.Segments[0]
}

// chorded returns k's loops over the faces of byRole, false where one is missing.
func (k *keptPrism) chorded(byRole map[string]*topo.Face) ([]tessellation.PrismLoop[*topo.Face], bool) {
	loops := make([]tessellation.PrismLoop[*topo.Face], len(k.loops))
	for i, l := range k.loops {
		faces := make([]*topo.Face, len(l.FaceOf))
		for j, role := range l.FaceOf {
			if j > 0 && role == l.FaceOf[j-1] {
				faces[j] = faces[j-1]
				continue
			}
			f, ok := byRole[role]
			if !ok {
				return nil, false
			}
			faces[j] = f
		}
		loops[i] = withFaces(l, faces)
	}
	return loops, true
}

// withFaces is l with other names for its faces.
func withFaces[F, G comparable](l tessellation.PrismLoop[F], faces []G) tessellation.PrismLoop[G] {
	return tessellation.PrismLoop[G]{Samples: l.Samples, FaceOf: faces, SagOf: l.SagOf, BoundOf: l.BoundOf, MaxSag: l.MaxSag,
		WallSlack: l.WallSlack, CapSlack: l.CapSlack, SegmentArea: l.SegmentArea, PerimeterUpper: l.PerimeterUpper, Walks: l.Walks}
}

// add records one chorded loop, whose faces roleOf names.
func (k *keptPrism) add(l tessellation.PrismLoop[*topo.Face], roleOf map[*topo.Face]string) {
	roles := make([]string, len(l.FaceOf))
	for j, f := range l.FaceOf {
		roles[j] = roleOf[f]
	}
	k.loops = append(k.loops, withFaces(l, roles))
}

// triangulate is the caps' triangulation, which k keeps.
func (k *keptPrism) triangulate(ctx context.Context, pts []sectionrecord.Point2, loops [][]int) ([][3]int, error) {
	if k.caps != nil {
		return k.caps, ctx.Err()
	}
	caps, err := triangulation.Triangulate(ctx, pts, loops)
	if err == nil {
		k.caps = caps
	}
	return caps, err
}
