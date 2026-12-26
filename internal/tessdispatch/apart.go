package tessdispatch

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// apartMesh puts the meshes of the solids of p side by side. They are made at the chord asked for where their held corners
// prove that no two of them meet. Else the chord is lowered: each mesh lies within its bound of its own solid, so two of
// them cannot meet where the solids are further apart than both bounds together. It is lowered too where a solid has no
// mesh at the chord asked for but may have one at a finer chord.
func apartMesh(ctx context.Context, b *topo.Body, p apartrecord.Payload, chord float64, verify Verify, opts Options) (*topo.Mesh, error) {
	parts, err := p.Bodies(ctx, topo.Env{Doc: &topo.Document{}, Alloc: revolveboretess.ScratchAlloc{}}, false)
	if err != nil {
		return nil, err
	}
	return meshApart(chord, p.Gap/4, func(chord float64) (*topo.Mesh, bool, error) {
		return meshesBeside(ctx, b, p, parts, chord, verify, opts)
	})
}

// meshApart builds at chord, and at finer where that proves nothing or is too coarse for a solid.
func meshApart(chord, finer float64, build func(chord float64) (*topo.Mesh, bool, error)) (*topo.Mesh, error) {
	out, apart, first := build(chord)
	err, coarse := first, tooCoarse(first)
	if finer < chord && (coarse || err == nil && !apart) {
		out, apart, err = build(finer)
		if coarse && tooCoarse(err) {
			err = first // it names the gate at the chord asked for
		}
	}
	if err == nil && !apart {
		err = fmt.Errorf("%w: the meshes of two solids of this body are not proven apart", decaderr.ErrUnsupported)
	}
	if err != nil {
		return nil, err
	}
	return out, nil
}

// meshesBeside joins the meshes of parts at chord, and reports whether every two of them are proven apart.
func meshesBeside(ctx context.Context, b *topo.Body, p apartrecord.Payload, parts []*topo.Body, chord float64, verify Verify,
	opts Options) (*topo.Mesh, bool, error) {
	faces := topobuild.Faces(b)
	out := &topo.Mesh{SymDiffOK: true, BoundaryOK: true, FaceBound: make(map[*topo.Face]float64, len(faces))}
	first, second := 0.0, 0.0 // the two largest bounds
	turned := p.Xform.Basis() // the solids were first proven apart along these
	axes := [6]r3.Vec{{X: 1}, {Y: 1}, {Z: 1}, turned.EX, turned.EY, turned.EZ}
	spans := make([]span, 0, len(parts))
	for _, part := range parts {
		mesh, err := Body(ctx, part, chord, verify, opts)
		if err != nil {
			return nil, false, err
		}
		own := topobuild.Faces(part)
		if len(own) > len(faces) {
			return nil, false, fmt.Errorf("%w: the faces of a body do not match its parts", decaderr.ErrUnsupported)
		}
		image := make(map[*topo.Face]*topo.Face, len(own))
		for i, face := range own {
			image[face] = faces[i]
		}
		faces = faces[len(own):]
		bounds, err := topobuild.VertexBounds(mesh)
		if err != nil {
			return nil, false, err
		}
		spans = append(spans, spanOf(mesh.Vertices, axes))
		base := len(out.Vertices)
		out.Vertices = append(out.Vertices, mesh.Vertices...)
		out.VertexBound = append(out.VertexBound, bounds...)
		for i, t := range mesh.Triangles {
			out.Triangles = append(out.Triangles, [3]int{t[0] + base, t[1] + base, t[2] + base})
			out.Source = append(out.Source, image[mesh.Source[i]])
		}
		for face, bound := range mesh.FaceBound {
			out.FaceBound[image[face]] = bound
		}
		out.CoordBound = math.Max(out.CoordBound, mesh.CoordBound)
		out.AreaSlack = proofbound.AbsSumUpper(out.AreaSlack, mesh.AreaSlack)
		out.VolSymDiff = proofbound.AbsSumUpper(out.VolSymDiff, mesh.VolSymDiff)
		out.SymDiffOK, out.BoundaryOK = out.SymDiffOK && mesh.SymDiffOK, out.BoundaryOK && mesh.BoundaryOK
		if mesh.Bound > first {
			first, second = mesh.Bound, first
		} else {
			second = math.Max(second, mesh.Bound)
		}
	}
	if len(faces) != 0 {
		return nil, false, fmt.Errorf("%w: the faces of a body do not match its parts", decaderr.ErrUnsupported)
	}
	out.Bound = first
	return out, p.Gap > proofbound.AbsSumUpper(first, second) || spansApart(spans), nil
}

// span is the least and the greatest value of the corners of a mesh along each axis.
type span [6][2]float64

// spanOf rounds each end outward. A dot product of held numbers is within 2^-50 of the sum of its terms' sizes.
func spanOf(corners []r3.Vec, axes [6]r3.Vec) span {
	var out span
	for i, axis := range axes {
		lo, hi := math.Inf(1), math.Inf(-1)
		for _, v := range corners {
			at, off := v.Dot(axis), 0.0
			if i >= 3 { // the world's own axes read a coordinate as it is held
				off = proofbound.ProductUpper(0x1p-50, proofbound.AbsSumUpper(v.X*axis.X, v.Y*axis.Y, v.Z*axis.Z))
			}
			lo, hi = min(lo, at-off), max(hi, at+off)
		}
		out[i] = [2]float64{lo, hi}
	}
	return out
}

// spansApart reports whether every two meshes are parted by a plane square to one of the axes. Each lies between its ends
// there, since its facets lie between their corners.
func spansApart(spans []span) bool {
	for i, a := range spans {
		for _, b := range spans[:i] {
			parted := false
			for k := range a {
				parted = parted || a[k][1] < b[k][0] || b[k][1] < a[k][0]
			}
			if !parted {
				return false
			}
		}
	}
	return true
}
