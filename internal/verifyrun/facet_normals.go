package verifyrun

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// facetNormals answers meshthick.Pairs.Normal from what is certain of each facet's face (agent-docs/mesh-wall-survey-
// design.md W1b): the face's recorded surface, or the facet itself where the face is flat or the mesh is the solid.
// face is the face of each triangle, bound how far in millimetres the mesh may lie from the body, and rounding how far a
// contact's computed point may lie from the one on the mesh.
func facetNormals(verts []r3.Vec, tris [][3]int, face func(int) *topo.Face, bound, rounding float64) func(int, r3.Vec) (r3.Vec, float64, bool) {
	return func(i int, at r3.Vec) (r3.Vec, float64, bool) {
		f := face(i)
		if f == nil {
			return r3.Vec{}, 0, false
		}
		if m, err := topobuild.NormalAt(f, at); err == nil {
			tag := m.Bound.Base()
			if tag >= 2 {
				return r3.Vec{}, 0, false
			}
			moved, ok := contactTurn(f.Surface, at, proofbound.AbsSumUpper(bound, rounding))
			return m.Value, 2*math.Asin(tag/2) + moved, ok
		}
		if bound != 0 && !f.HeldPlanar {
			return r3.Vec{}, 0, false
		}
		a, b, c := verts[tris[i][0]], verts[tris[i][1]], verts[tris[i][2]]
		ab, ac := b.Sub(a), c.Sub(a)
		cross := ab.Cross(ac)
		n, ok := cross.Normalize()
		if !ok {
			return r3.Vec{}, 0, false
		}
		// The cross product and its length round off by less than 2⁻⁴⁹ of the sides' product.
		off := 0x1p-49 * ab.Len() * ac.Len() / cross.Len()
		if !(off <= skinny) {
			return r3.Vec{}, 0, false
		}
		// Its sign is then certain, so a facet that squares to an axis has that axis exactly.
		if a.X == b.X && a.X == c.X || a.Y == b.Y && a.Y == c.Y || a.Z == b.Z && a.Z == c.Z {
			off = 0
		}
		if bound == 0 {
			return n, off, true
		}
		// A flat face within bound of all three corners tilts from the facet by no more than this, the facet's least
		// height being twice its area over its longest side.
		height := cross.Len() / max(ab.Len(), c.Sub(b).Len(), ac.Len())
		turn, ok := arcsine(2*proofbound.AbsSumUpper(bound, rounding), height)
		return n, turn + off, ok
	}
}

// costlyNormals answers meshthick.Pairs.Costly: a face of a revolve proves its normal against the surface its record
// denotes, which costs far more than a ball does.
func costlyNormals(face func(int) *topo.Face) func(int) bool {
	return func(i int) bool {
		f := face(i)
		return f != nil && f.Denoted != nil
	}
}

// skinny is the most a facet's rounded normal may be off, in radians, for the facet to give one.
const skinny = 1e-6

// contactTurn bounds how far the normal of s turns between at and a point within bound of it.
func contactTurn(s surfacegeom.Surface, at r3.Vec, bound float64) (float64, bool) {
	if bound == 0 {
		return 0, true
	}
	radial := func(origin, axis r3.Vec) (r3.Vec, float64) {
		rel := at.Sub(origin)
		out := rel.Sub(axis.Scale(rel.Dot(axis)))
		return out, out.Len()
	}
	switch s := s.(type) {
	case surfacegeom.Plane:
		return 0, true
	case surfacegeom.Cylinder:
		_, r := radial(s.Origin, s.Axis)
		return arcsine(bound, r)
	case surfacegeom.Cone:
		_, r := radial(s.Origin, s.Axis)
		return arcsine(bound, r)
	case surfacegeom.Sphere:
		return arcsine(bound, at.Sub(s.Center).Len())
	case surfacegeom.Torus:
		out, r := radial(s.Center, s.Axis)
		major, err := s.Major.In(units.Millimeter)
		dir, ok := out.Normalize()
		if err != nil || !ok {
			return 0, false
		}
		tube, ok := arcsine(bound, at.Sub(s.Center.Add(dir.Scale(major))).Len())
		if !ok {
			return 0, false
		}
		around, ok := arcsine(bound, r)
		return tube + around, ok
	default:
		return 0, false
	}
}

// arcsine is the angle a displacement of d subtends at distance r, and false where d reaches r.
func arcsine(d, r float64) (float64, bool) {
	if !(d < r) {
		return 0, false
	}
	return math.Asin(d / r), true
}

// bodyFaces lists b's faces in the order a faceted payload's FaceOf names them.
func bodyFaces(b *topo.Body) []*topo.Face {
	var out []*topo.Face
	for _, l := range b.ReadLumps() {
		for _, shell := range l.Shells {
			out = append(out, shell.Faces...)
		}
	}
	return out
}
