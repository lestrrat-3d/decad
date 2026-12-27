package facetedrecord

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

type sectionWallCutKey struct{}

func WithSectionWallCut(ctx context.Context, a, b *topo.Body) context.Context {
	return context.WithValue(ctx, sectionWallCutKey{}, [2]*topo.Body{a, b})
}

type SectionWalls struct {
	Faces map[int][][3]r3.Vec
	Reach float64
	Above float64
	Edits []meshbool.BoxTree
	v     []r3.Vec
	t     [][3]int
	src   []int
}

func (p Payload) SectionWallRecord() *SectionWalls {
	w := p.SectionWalls
	if w != nil && slices.Equal(w.v, p.Verts) && slices.Equal(w.t, p.Tris) && slices.Equal(w.src, p.Src) {
		return w
	}
	return nil
}

func (p *Payload) BindSectionWalls(w SectionWalls) {
	w.v, w.t, w.src = p.Verts, p.Tris, p.Src
	p.SectionWalls = &w
}

func SectionWallBox(b [2]r3.Vec, d float64) [2]r3.Vec {
	low := func(v float64) float64 { return math.Nextafter(v-d, math.Inf(-1)) }
	high := func(v float64) float64 { return math.Nextafter(v+d, math.Inf(1)) }
	return [2]r3.Vec{{X: low(min(b[0].X, b[1].X)), Y: low(min(b[0].Y, b[1].Y)), Z: low(min(b[0].Z, b[1].Z))},
		{X: high(max(b[0].X, b[1].X)), Y: high(max(b[0].Y, b[1].Y)), Z: high(max(b[0].Z, b[1].Z))}}
}

// CarrySectionWalls records ownership and edit guards for a section read. It does not feed the Cut.
func (p *Payload) CarrySectionWalls(ctx context.Context, a, b *topo.Body, ma, mb *topo.Mesh, x, y *meshbool.BoolMesh) {
	if !ma.BoundaryOK || !mb.BoundaryOK || len(ma.Surface)+len(mb.Surface) != 0 ||
		proofbound.IsNonFinite(ma.Bound) || proofbound.IsNonFinite(mb.Bound) || a.AssumesCorner() || b.AssumesCorner() {
		return
	}
	if pair, _ := ctx.Value(sectionWallCutKey{}).([2]*topo.Body); pair == ([2]*topo.Body{a, b}) {
		w := SectionWalls{Faces: make(map[int][][3]r3.Vec), Reach: ma.Bound, Above: math.Inf(-1)}
		for _, v := range mb.Vertices {
			w.Above = max(w.Above, v.Z)
		}
		w.Above = math.Nextafter(w.Above+mb.Bound, math.Inf(1))
		for i, src := range x.Src {
			if ma.Source[i] == nil || ma.Source[i].Body != a || x.Norms[i].Z.Sign() != 0 ||
				x.PlanarChords != nil && len(x.PlanarChords[i]) != 0 {
				w.Faces[src] = nil
			} else if fs, seen := w.Faces[src]; !seen || fs != nil {
				w.Faces[src] = append(fs, meshbool.TriCorners(x, i))
			}
		}
		p.BindSectionWalls(w)
		return
	}
	for k, owner := range [2]*topo.Body{a, b} {
		in, _ := owner.Payload.(Payload)
		m, other := [2]*topo.Mesh{ma, mb}[k], [2]*topo.Mesh{mb, ma}[k]
		host, opposite := [2]*meshbool.BoolMesh{x, y}[k], [2]*meshbool.BoolMesh{y, x}[k]
		w := in.SectionWallRecord()
		if w == nil || len(w.Edits) != 1-k || !slices.Equal(in.Verts, m.Vertices) || !slices.Equal(in.Tris, m.Triangles) {
			continue
		}
		ids := make(map[int]int)
		for i, dst := range host.Src {
			if old, seen := ids[dst]; m.Source[i] == nil || m.Source[i].Body != owner || seen && old != in.Src[i] {
				ids[dst] = -1
			} else {
				ids[dst] = in.Src[i]
			}
		}
		next := *w
		next.Faces = make(map[int][][3]r3.Vec)
		for dst, src := range ids {
			if fs := w.Faces[src]; len(fs) > 0 {
				next.Faces[dst] = fs
			}
		}
		boxes := make([][2]r3.Vec, len(opposite.Boxes))
		for i, box := range opposite.Boxes {
			boxes[i] = SectionWallBox(box, other.Bound)
		}
		next.Edits = append(slices.Clone(w.Edits), meshbool.NewBoxTree(boxes))
		p.BindSectionWalls(next)
		return
	}
}
