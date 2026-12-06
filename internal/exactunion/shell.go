// Package exactunion builds private candidate shells from exact prism scenes.
package exactunion

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/exactcut"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch/geom"
)

// Prism describes a caller-authenticated directed section and exact extent.
type Prism struct {
	Source    geom.RationalSource
	Low, High *big.Rat
}

// Candidate is an exact triangle shell, before solid and source certification.
type Candidate struct {
	Vertices  []proof.Xpt
	Triangles [][3]int
	Volume    *big.Rat
}

type face struct {
	id        geom.RationalFaceID
	exterior  bool
	area      *big.Rat
	members   []bool
	vertices  []geom.RationalPointID
	triangles [][3]int
}
type edge struct {
	a, b        geom.RationalPointID
	left, right int
}
type vertexKey struct {
	point geom.RationalPointID
	level int
}

const maxSectionEdges = 4096

func exactRat(r geom.Rational) *big.Rat {
	v := new(big.Rat).SetFrac(new(big.Int).SetBytes(r.Numerator), new(big.Int).SetBytes(r.Denominator))
	if r.Negative {
		v.Neg(v)
	}
	return v
}
func finiteVec(v r3.Vec) bool {
	return !math.IsNaN(v.X) && !math.IsNaN(v.Y) && !math.IsNaN(v.Z) && !math.IsInf(v.X, 0) && !math.IsInf(v.Y, 0) && !math.IsInf(v.Z, 0)
}

// worldPoint maps exact section coordinates and a level through the caller's
// frame. The caller must authenticate that this frame is the source frame.
func worldPoint(frame r3.Frame, x, y, z *big.Rat) proof.Xpt {
	o, u, v, w := frame.Origin(), frame.U(), frame.V(), frame.N()
	columns := [3][4]float64{{o.X, u.X, v.X, w.X}, {o.Y, u.Y, v.Y, w.Y}, {o.Z, u.Z, v.Z, w.Z}}
	var coords [3]*big.Rat
	for i, c := range columns {
		coords[i] = proof.FloatRat(c[0])
		for j, q := range []*big.Rat{x, y, z} {
			coords[i].Add(coords[i], new(big.Rat).Mul(proof.FloatRat(c[j+1]), q))
		}
	}
	return proof.XptFromRats(coords[0], coords[1], coords[2])
}

// Build constructs the oriented candidate boundary from the sealed Sketch
// graph and exact levels. It does not authenticate live source producers or
// prove shell embedding, manifoldness, or correspondence to a held body.
func Build(ctx context.Context, op *geom.ExactOperation, prisms []Prism, frame r3.Frame) (*Candidate, error) {
	return build(ctx, op, prisms, frame, nil)
}

// AuditCoverage compares a candidate in Build's facet order with the complete
// boundary of the selected Sketch cells. The caller authenticates the prism
// records and frame. The candidate must stay stable during the audit.
func AuditCoverage(ctx context.Context, op *geom.ExactOperation, prisms []Prism, frame r3.Frame, candidate *Candidate) error {
	if candidate == nil || len(candidate.Triangles) > 500000 || len(candidate.Vertices) > 1500000 {
		return fmt.Errorf("%w: invalid union coverage candidate", decaderr.ErrUnsupported)
	}
	_, err := build(ctx, op, prisms, frame, candidate)
	return err
}

func build(ctx context.Context, op *geom.ExactOperation, prisms []Prism, frame r3.Frame, audit *Candidate) (*Candidate, error) {
	if ctx == nil || op == nil || len(prisms) == 0 || len(prisms) > 256 {
		return nil, fmt.Errorf("%w: invalid exact prism scene", decaderr.ErrUnsupported)
	}
	for _, v := range []r3.Vec{frame.Origin(), frame.U(), frame.V(), frame.N()} {
		if !finiteVec(v) {
			return nil, fmt.Errorf("%w: nonfinite frame", decaderr.ErrUnsupported)
		}
	}
	u, v, w := proof.XptOf(frame.U()), proof.XptOf(frame.V()), proof.XptOf(frame.N())
	det := proof.XdotRat(proof.Xcross(u, v), w)
	if det.Sign() <= 0 {
		return nil, fmt.Errorf("%w: invalid exact frame orientation", decaderr.ErrUnsupported)
	}
	scene := geom.RationalScene{}
	var levels []*big.Rat
	for _, p := range prisms {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if p.Low == nil || p.High == nil || p.Low.Cmp(p.High) >= 0 || p.Low.Num().BitLen() > 4096 || p.Low.Denom().BitLen() > 4096 || p.High.Num().BitLen() > 4096 || p.High.Denom().BitLen() > 4096 {
			return nil, fmt.Errorf("%w: invalid prism levels", decaderr.ErrUnsupported)
		}
		scene.Sources = append(scene.Sources, p.Source)
		levels = append(levels, new(big.Rat).Set(p.Low), new(big.Rat).Set(p.High))
	}
	slices.SortFunc(levels, func(a, b *big.Rat) int { return a.Cmp(b) })
	levels = slices.CompactFunc(levels, func(a, b *big.Rat) bool { return a.Cmp(b) == 0 })
	snapshot, err := op.NewRationalSnapshot(scene)
	if err != nil {
		return nil, err
	}
	defer snapshot.Close()
	if err := snapshot.Authenticate(scene); err != nil {
		return nil, err
	}
	graph, err := snapshot.Subdivide()
	if err != nil {
		return nil, err
	}
	defer graph.Close()
	_, edgeCount, _, err := graph.Counts()
	if err != nil {
		return nil, err
	}
	if edgeCount > maxSectionEdges {
		return nil, fmt.Errorf("%w: exact union section edge limit", decaderr.ErrUnsupported)
	}
	walks, err := graph.WalkFaces()
	if err != nil {
		return nil, err
	}
	defer walks.Close()
	membership, err := walks.Classify()
	if err != nil {
		return nil, err
	}
	defer membership.Close()
	count, err := walks.Count()
	if err != nil {
		return nil, err
	}
	faces := make([]face, count)
	faceIDs := make(map[geom.RationalFaceID]int, count)
	for i := range faces {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		id, info, err := walks.Face(i)
		if err != nil {
			return nil, err
		}
		faceIDs[id] = i
		f := &faces[i]
		f.id = id
		f.exterior = info.Exterior
		f.area = exactRat(info.Area)
		f.members = make([]bool, len(prisms))
		for j, p := range prisms {
			f.members[j], err = membership.Inside(id, p.Source.ID)
			if err != nil {
				return nil, err
			}
		}
		if info.Exterior {
			continue
		}
		var cycles [][]exactcut.PlanePoint
		for k := 0; k < info.Cycles; k++ {
			cycle, err := walks.Boundary(id, k)
			if err != nil {
				return nil, err
			}
			var points []exactcut.PlanePoint
			for j := 0; j < cycle.Edges; j++ {
				a, _, err := walks.BoundaryEdge(id, k, j)
				if err != nil {
					return nil, err
				}
				p, err := graph.Point(a)
				if err != nil {
					return nil, err
				}
				f.vertices = append(f.vertices, a)
				points = append(points, exactcut.PlanePoint{X: exactRat(p.X), Y: exactRat(p.Y)})
			}
			cycles = append(cycles, points)
		}
		_, f.triangles, err = exactcut.TriangulateHoles(ctx, cycles)
		if err != nil {
			return nil, err
		}
	}
	edges := make([]edge, edgeCount)
	for i := range edges {
		e, err := graph.Edge(i)
		if err != nil {
			return nil, err
		}
		l, r, err := walks.EdgeFaces(i)
		if err != nil {
			return nil, err
		}
		li, lok := faceIDs[l]
		ri, rok := faceIDs[r]
		if !lok || !rok {
			return nil, fmt.Errorf("%w: foreign face adjacency", decaderr.ErrUnsupported)
		}
		edges[i] = edge{e.Start, e.End, li, ri}
	}
	point := func(key vertexKey) (proof.Xpt, error) {
		p, err := graph.Point(key.point)
		if err != nil {
			return proof.Xpt{}, err
		}
		world := worldPoint(frame, exactRat(p.X), exactRat(p.Y), levels[key.level])
		for _, n := range []*big.Int{world.X, world.Y, world.Z, world.W} {
			if n.BitLen() > 4096 {
				return proof.Xpt{}, fmt.Errorf("%w: shell coordinate width", decaderr.ErrUnsupported)
			}
		}
		return world, nil
	}
	boundary := slabBoundary{prisms: prisms, levels: levels, faces: faces, edges: edges}
	if audit != nil {
		return nil, boundary.audit(ctx, point, audit)
	}
	selected := make([][]bool, len(levels)-1)
	volume := new(big.Rat)
	for i := range selected {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		selected[i] = make([]bool, len(faces))
		mid := new(big.Rat).Quo(new(big.Rat).Add(levels[i], levels[i+1]), big.NewRat(2, 1))
		height := new(big.Rat).Sub(levels[i+1], levels[i])
		for j, f := range faces {
			for k, p := range prisms {
				if f.members[k] && p.Low.Cmp(mid) < 0 && mid.Cmp(p.High) < 0 {
					selected[i][j] = true
					break
				}
			}
			if selected[i][j] && !f.exterior {
				volume.Add(volume, new(big.Rat).Mul(f.area, height))
			}
		}
	}
	volume.Mul(volume, det)
	result := &Candidate{Volume: volume}
	vertices := map[vertexKey]int{}
	vertex := func(id geom.RationalPointID, level int) (int, error) {
		key := vertexKey{id, level}
		if v, ok := vertices[key]; ok {
			return v, nil
		}
		world, err := point(key)
		if err != nil {
			return 0, err
		}
		idn := len(result.Vertices)
		vertices[key] = idn
		result.Vertices = append(result.Vertices, world)
		return idn, nil
	}
	emit := func(t [3]int) error {
		if len(result.Triangles) >= 500000 {
			return fmt.Errorf("%w: shell triangle limit", decaderr.ErrUnsupported)
		}
		result.Triangles = append(result.Triangles, t)
		return nil
	}
	for level := range levels {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		for i, f := range faces {
			if f.exterior {
				continue
			}
			below, above := false, false
			if level > 0 {
				below = selected[level-1][i]
			}
			if level < len(selected) {
				above = selected[level][i]
			}
			if below == above {
				continue
			}
			for _, t := range f.triangles {
				a, err := vertex(f.vertices[t[0]], level)
				if err != nil {
					return nil, err
				}
				b, err := vertex(f.vertices[t[1]], level)
				if err != nil {
					return nil, err
				}
				c, err := vertex(f.vertices[t[2]], level)
				if err != nil {
					return nil, err
				}
				if above {
					b, c = c, b
				}
				if err := emit([3]int{a, b, c}); err != nil {
					return nil, err
				}
			}
		}
		if level == len(selected) {
			continue
		}
		for _, e := range edges {
			left, right := selected[level][e.left], selected[level][e.right]
			if left == right {
				continue
			}
			a, b := e.a, e.b
			if !left {
				a, b = b, a
			}
			al, err := vertex(a, level)
			if err != nil {
				return nil, err
			}
			bl, err := vertex(b, level)
			if err != nil {
				return nil, err
			}
			ah, err := vertex(a, level+1)
			if err != nil {
				return nil, err
			}
			bh, err := vertex(b, level+1)
			if err != nil {
				return nil, err
			}
			if err := emit([3]int{al, bl, bh}); err != nil {
				return nil, err
			}
			if err := emit([3]int{al, bh, ah}); err != nil {
				return nil, err
			}
		}
	}
	if err := boundary.audit(ctx, point, result); err != nil {
		return nil, err
	}
	sum := new(big.Rat)
	for i, t := range result.Triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		sum.Add(sum, proof.XdotRat(result.Vertices[t[0]], proof.Xcross(result.Vertices[t[1]], result.Vertices[t[2]])))
	}
	sum.Quo(sum, big.NewRat(6, 1))
	if sum.Cmp(volume) != 0 {
		return nil, fmt.Errorf("%w: shell and slab volumes disagree", decaderr.ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return result, nil
}
