package boxball

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// Tessellate samples the sphere octants and the planar notches at shared rim points.
func Tessellate(ctx context.Context, b *topo.Body, p Payload, chord float64, proofs bool) (*topo.Mesh, error) {
	n := math.Ceil(2 * math.Sqrt(p.radius/chord))
	if !(n >= 1 && n <= 512) {
		return nil, fmt.Errorf("%w: the spherical patch needs more than 512 subdivisions", decaderr.ErrUnsupported)
	}
	// Normalising each point of the cardinal simplex has Lipschitz constant √3.
	// A facet diameter is at most √6·r/n. Its least squared radius is at least
	// r²−D²/3, so the radial error is at most 2·r/n². The rim chord has the
	// same bound. The integer grid's squared lengths are exactly representable;
	// square root, division, scaling and addition need less than 16 ulps at
	// the greatest coordinate scale, including a subnormal allowance.
	magnitude := p.radius
	for _, c := range p.center {
		magnitude = max(magnitude, math.Abs(c))
	}
	coord := math.Ldexp(magnitude, -47) + 16*math.SmallestNonzeroFloat64
	sag := proofbound.BoundedDiv(proofbound.BoundedMul(exact(p.radius), exact(2)), exact(n*n))
	bound := proofbound.AbsSumUpper(coord, sag.Value, sag.Bound)
	if !(bound <= chord && coord < p.radius/(16*n*n)) {
		return nil, fmt.Errorf("%w: the box and ball cannot hold this mesh chord", decaderr.ErrUnsupported)
	}
	rows := int(n)
	m := &topo.Mesh{CoordBound: coord}
	indices := map[r3.Vec]int{}
	add := func(q r3.Vec) int {
		index, ok := indices[q]
		if !ok {
			index = len(m.Vertices)
			indices[q] = index
			m.Vertices = append(m.Vertices, q)
		}
		return index
	}
	onSphere := func(q r3.Vec) r3.Vec {
		u, _ := q.Normalize()
		return xyz(p.center).Add(u.Scale(p.radius))
	}
	faces := b.Lumps[0].Shells[0].Faces
	patches := p.patches()
	for index, patch := range patches {
		var projected []triangulation.Point2
		var loop []int
		u, v := patch.u, patch.v
		push := func(q r3.Vec) {
			a := [3]float64{q.X, q.Y, q.Z}
			projected = append(projected, triangulation.Point2{U: a[u], V: a[v]})
			loop = append(loop, add(q))
		}
		points, dirs := patch.points, patch.directions
		for j, a := range points {
			d, e := dirs[a], dirs[points[(j+1)%len(points)]]
			push(xyz(a))
			if arc(d, e) {
				for k := 1; k < rows; k++ {
					push(onSphere(d.Scale(n - float64(k)).Add(e.Scale(float64(k)))))
				}
			}
		}
		ix := make([]int, len(loop))
		for j := range ix {
			ix[j] = j
		}
		tris, err := triangulation.Triangulate(ctx, projected, [][]int{ix})
		if err != nil {
			return nil, err
		}
		f := faces[index]
		for _, t := range tris {
			topobuild.AddTriangle(m, [3]int{loop[t[0]], loop[t[1]], loop[t[2]]}, f)
		}
		topobuild.SetFaceBound(m, f, bound)
	}
	sphere := faces[len(patches)]
	first := len(m.Triangles)
	// Each octant adds rows² triangles.
	octants := p.octants()
	m.Triangles = slices.Grow(m.Triangles, len(octants)*rows*rows)
	m.Source = slices.Grow(m.Source, len(octants)*rows*rows)
	m.Vertices = slices.Grow(m.Vertices, len(octants)*(rows+1)*(rows+2)/2)
	// seen holds, for each grid point of the current octant, one more than its vertex index.
	seen := make([]int, (rows+1)*(rows+1))
	for _, oct := range octants {
		sx, sy, sz := oct[0], oct[1], oct[2]
		clear(seen)
		at := func(i, j int) int {
			slot := &seen[i*(rows+1)+j]
			if *slot != 0 {
				return *slot - 1
			}
			q := onSphere(r3.NewVec(float64(sx*i), float64(sy*j), float64(sz*(rows-i-j))))
			var index int
			if i > 0 && j > 0 && i+j < rows {
				// A point off all three planes through the centre belongs to this octant alone, and no planar patch
				// holds it: the spacing bound above keeps it apart from every other sample, and no box corner lies on
				// the sphere. So it needs no lookup.
				index = len(m.Vertices)
				m.Vertices = append(m.Vertices, q)
			} else {
				index = add(q)
			}
			*slot = index + 1
			return index
		}
		triangle := func(a, b, c int) {
			if (sx*sy*sz < 0) != (p.kind == notched) {
				b, c = c, b
			}
			topobuild.AddTriangle(m, [3]int{a, b, c}, sphere)
		}
		for i := range rows {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			for j := range rows - i {
				a, b, c := at(i, j), at(i+1, j), at(i, j+1)
				triangle(a, b, c)
				if i+j+1 < rows {
					triangle(b, at(i+1, j+1), c)
				}
			}
		}
	}
	for i, t := range m.Triangles[first:] {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		// A facet faces away from the ball's centre, or towards it on the wall of a notch.
		side := proof.OrientSign(m.Vertices[t[0]], m.Vertices[t[1]], m.Vertices[t[2]], xyz(p.center))
		if p.kind == notched {
			side = -side
		}
		if side >= 0 {
			return nil, fmt.Errorf("%w: a spherical facet does not face outwards", decaderr.ErrUnsupported)
		}
	}
	topobuild.SetFaceBound(m, sphere, bound)
	if err := topobuild.RequireClosedMesh(m); err != nil {
		return nil, err
	}
	if proofs {
		// The sphere facets and the planar polygons enclose the same octants.
		// The solid and its mesh can differ only in the radial shell of width 2·bound.
		mul := proofbound.BoundedMul
		r := proofbound.BoundedAdd(exact(p.radius), exact(bound))
		shell := mul(mul(exact(8*bound), piScalar()), mul(r, r))
		m.VolSymDiff = proofbound.AbsSumUpper(shell.Value, shell.Bound)
		m.AreaSlack = proofbound.AbsSumUpper(b.Area.Value.Base(), b.Area.Bound.Base())
		for _, t := range m.Triangles {
			a, b, c := m.Vertices[t[0]], m.Vertices[t[1]], m.Vertices[t[2]]
			m.AreaSlack = proofbound.AbsSumUpper(m.AreaSlack, proofbound.PerturbedTriangleAreaUpper(a, b, c, 0))
		}
		if !proofbound.FiniteVec(r3.Vec{X: m.VolSymDiff, Y: m.AreaSlack}) {
			return nil, fmt.Errorf("%w: the box and ball mesh proofs are not finite", decaderr.ErrUnsupported)
		}
		m.SymDiffOK = true
	}
	return m, nil
}

// octants are the signs of the sphere octants the record's sphere face covers.
func (p Payload) octants() [][3]int {
	out := make([][3]int, 0, 8)
	for oct := range 8 {
		sx, sy, sz := 1-2*(oct&1), 1-2*((oct>>1)&1), 1-2*(oct>>2)
		inside := (p.inward[0] == 0 || p.inward[0] == sx) && (p.inward[1] == 0 || p.inward[1] == sy) &&
			(p.inward[2] == 0 || p.inward[2] == sz)
		if inside == p.covered() {
			out = append(out, [3]int{sx, sy, sz})
		}
	}
	return out
}
