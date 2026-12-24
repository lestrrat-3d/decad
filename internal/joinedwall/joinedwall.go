// Package joinedwall reads the circular walls of a stacked BRep as the cylinders
// they were cut from. A level at which another body met a cylinder splits its
// wall into several record faces; the package names each face's own cylinder and
// joins the pieces in a mesh that keeps one source group per face
// (agent-docs/modify-design.md Part B §2.3).
package joinedwall

import (
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/units"
)

// Walls states, by index in topobuild.Faces order, the circular walls of
// a stacked BRep whose operand circle the record holds
// (breprecord.Face.WallCarrier). Tags maps each to that circle's cylinder,
// which is the surface the wall denotes: a crossing displaces where the wall
// ends, not the circle it lies on. The pieces of one cylinder share one tag. Joined, when non-nil, maps every face of the
// body to the face whose group its facets take, so the pieces that levels cut
// from one cylinder make one wall. The zero value restates nothing.
type Walls struct {
	Tags   map[int]surfacegeom.Cylinder
	Joined []int
	// built holds the tags the body build gave the same faces.
	built map[int]surfacegeom.Cylinder
	// same[i] is the first face on i's cylinder.
	same []int
}

// Of reads Walls' Tags from the record bp of b. A wall is
// left out where its built surface is not the record's wall as it stands: a
// recorded centre or radius the placement changed, or a circle the wall's own
// reading disproves.
func Of(b *topo.Body, bp breprecord.Payload) Walls {
	faces := topobuild.Faces(b)
	if len(faces) != len(bp.Faces) {
		return Walls{}
	}
	// A body of several lumps lists its faces lump by lump, not in record order.
	byRole := make(map[string]breprecord.Face, len(bp.Faces))
	for _, record := range bp.Faces {
		byRole[record.Role] = record
	}
	out := Walls{Tags: map[int]surfacegeom.Cylinder{}, built: map[int]surfacegeom.Cylinder{}, same: make([]int, len(faces))}
	records := make([]breprecord.Face, len(faces))
	for i, f := range faces {
		out.same[i] = i
		record := recordOf(b, f, byRole)
		records[i] = record
		circle := record.WallCarrier
		tag, ok := f.Surface.(surfacegeom.Cylinder)
		if !ok || !(circle.Radius > 0) || record.Wall == nil {
			continue
		}
		w, err := boundarywalk.WalkOf(record.Wall, nil)
		if err != nil || !w.IsCircular() || w.CU != circle.Center.U || w.CV != circle.Center.V || w.Radius != tag.Radius.Base() {
			continue
		}
		if off := w.Radius - circle.Radius; off > record.Delta+w.RadiusBound || -off > record.Delta+w.RadiusBound {
			continue
		}
		out.built[i] = tag
		tag.Radius = units.Millimeters(circle.Radius)
		out.Tags[i] = tag
		for j := range i {
			other := records[j]
			if _, tagged := out.Tags[j]; tagged && other.WallCarrier == circle && other.Frame == record.Frame &&
				faces[j].Reversed == f.Reversed {
				out.same[i] = out.same[j]
				out.Tags[i] = out.Tags[out.same[j]]
				break
			}
		}
	}
	return out
}

// OfRetained reads the walls of a mesh body that are walls of one stacked BRep
// operand and state the cylinder they were cut from (topo.TrueCylinder), with a
// retained tag that has no departure and no displacement. A face's NormalBound is
// then only what its facets are held by. Two such faces of one cylinder are joined
// by Join. A wall split some other way, as a drawn circle is at its seam, stays
// split.
func OfRetained(b *topo.Body) Walls {
	faces := topobuild.Faces(b)
	out := Walls{Tags: map[int]surfacegeom.Cylinder{}, built: map[int]surfacegeom.Cylinder{}, same: make([]int, len(faces))}
	first := map[wallKey]int{}
	for i, f := range faces {
		out.same[i] = i
		tag, ok := f.TrueCylinder().Of(f.Surface)
		producer, stacked := stackedWall(f)
		if !ok || !stacked || !f.RetainedTag || f.TagDeparture != 0 || f.HasAxialDelta || f.ExtentDelta != 0 || f.Denoted != nil {
			continue
		}
		out.Tags[i], out.built[i] = tag, f.TrueCylinder().Tag
		key := wallKey{producer, tag, f.Reversed}
		if j, seen := first[key]; seen {
			out.same[i] = j
		} else {
			first[key] = i
		}
	}
	return out
}

// State returns groups with the cylinder of each wall of c recorded beside its
// tag (facetedrecord.Group.TrueCylinder), where group offset+i is the group of face
// i. Tags and sources stay as they are, and so do its arguments. A group that no
// longer states its face's built tag alone gets no cylinder.
func (c Walls) State(groups []facetedrecord.Group, offset int) []facetedrecord.Group {
	if offset < 0 || offset+len(c.same) > len(groups) || len(c.Tags) == 0 {
		return groups
	}
	out := slices.Clone(groups)
	for i, cylinder := range c.Tags {
		if g := &out[offset+i]; plainWall(*g, c.built[i]) {
			g.TrueCylinder = &topo.TrueCylinder{Tag: c.built[i], Cylinder: cylinder}
		}
	}
	return out
}

// stackedWall is the producer of the BRep that f is a swept wall of.
func stackedWall(f *topo.Face) (provenance.Producer, bool) {
	for _, o := range f.Origins {
		if strings.HasPrefix(o.Role, "wall(") {
			return o.Producer, true
		}
	}
	return 0, false
}

// wallKey names the side of one body's cylinder that a wall is.
type wallKey struct {
	producer provenance.Producer
	cylinder surfacegeom.Cylinder
	reversed bool
}

// Joins reports whether c would join the wall f of the body it was read from,
// f's position in topobuild.Faces order, to another.
func (c Walls) Joins(f int) bool {
	for i, first := range c.same {
		if i != first && (i == f || first == c.same[f]) {
			return true
		}
	}
	return false
}

// recordOf is the record face that f was built from: the one whose role f carries
// under b's own producer. It is the zero Face where f carries none, or several.
func recordOf(b *topo.Body, f *topo.Face, byRole map[string]breprecord.Face) breprecord.Face {
	var found breprecord.Face
	for _, o := range f.Origins {
		record, ok := byRole[o.Role]
		if !ok || o.Producer != b.Origin.Producer || o.Role == "" || o.Role == found.Role {
			continue
		}
		if found.Role != "" {
			return breprecord.Face{}
		}
		found = record
	}
	return found
}

// Join returns c with the walls of one cylinder joined, and whether it joins
// any.
func (c Walls) Join() (Walls, bool) {
	joins := false
	for i, first := range c.same {
		joins = joins || i != first
	}
	if joins {
		c.Joined = c.same
	}
	return c, joins
}

// Apply restates a mesh's source groups and facet sources under c, where group
// offset+i is the group of face i. It never modifies its arguments. A group that
// no longer states its face's built tag alone keeps its own tag. ok is false,
// and nothing is restated, when c joins such a group.
func (c Walls) Apply(groups []facetedrecord.Group, src []int, offset int) ([]facetedrecord.Group, []int, bool) {
	if offset < 0 || offset+len(c.same) > len(groups) {
		return groups, src, false
	}
	if len(c.Tags) == 0 {
		return groups, src, true
	}
	out := slices.Clone(groups)
	restated := map[int]bool{}
	for i, tag := range c.Tags {
		if g := &out[offset+i]; plainWall(*g, c.built[i]) {
			g.Surface, g.TrueCylinder, restated[i] = tag, nil, true
		}
	}
	if c.Joined == nil {
		return out, src, true
	}
	for i, first := range c.Joined {
		if i == first {
			continue
		}
		if !restated[i] || !restated[first] {
			return groups, src, false
		}
		g, from := &out[offset+first], out[offset+i]
		g.Origins = union(g.Origins, from.Origins)
		g.Upstream = union(g.Upstream, from.Upstream)
	}
	src = slices.Clone(src)
	for t, g := range src {
		if i := g - offset; i >= 0 && i < len(c.Joined) {
			src[t] = offset + c.Joined[i]
		}
	}
	return out, src, true
}

// plainWall reports whether g is a retained group that states the cylinder tag
// and no other claim of its face.
func plainWall(g facetedrecord.Group, tag surfacegeom.Cylinder) bool {
	return g.Retained && g.Surface == surfacegeom.Surface(tag) && !g.HasAxialDelta && !g.ViewCharge &&
		g.NormalBound == 0 && g.ExtentDelta == 0 && g.Denoted == nil && g.FilletCarrier == nil && g.PlaneRim == nil
}

func union(a, b []provenance.Ref) []provenance.Ref {
	out := slices.Clone(a)
	for _, ref := range b {
		if !slices.Contains(out, ref) {
			out = append(out, ref)
		}
	}
	return out
}
