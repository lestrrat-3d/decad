package exactcut

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/r3"
)

// HeldCandidate is an independently audited held mesh and its exact corner
// correspondence. Collapsed names exact triangles whose held images are edges
// or points on the published held boundary. The caller must still authenticate
// the exact input and prove that it denotes the intended occupied set.
type HeldCandidate struct {
	Mesh        *meshbool.StitchedMesh
	ExactToHeld []int
	Collapsed   []bool
	// ComponentToHeld maps each exact shell to its matching held shell.
	ComponentToHeld []int
	// SweptVolume bounds the oriented triangle homotopy's swept volume.
	// Its use as a set-difference bound needs the caller's solid proofs.
	SweptVolume float64
	DroppedArea float64
}

// RoundCandidate welds identical nearest float positions, checks every exact
// triangle against its held image, and audits held closure and contacts. It
// refuses a stitch that changes the exact triangle chain or moves a vertex
// away from its nearest rounded position. Its exact shell audit and area and
// volume terms do not authenticate the input or prove the requested Cut.
func RoundCandidate(ctx context.Context, candidate *Candidate) (*HeldCandidate, error) {
	if ctx == nil || candidate == nil || len(candidate.Triangles) == 0 || len(candidate.Triangles) > 500000 || len(candidate.Vertices) > 1500000 {
		return nil, fmt.Errorf("%w: invalid held candidate", decaderr.ErrUnsupported)
	}
	shell, err := copyShellLimit(ctx, Shell{Vertices: candidate.Vertices, Triangles: candidate.Triangles}, 500000)
	if err != nil {
		return nil, err
	}
	if err = AuditCandidateShell(ctx, &Candidate{Vertices: shell.Vertices, Triangles: shell.Triangles}); err != nil {
		return nil, err
	}
	return roundAuditedShell(ctx, shell)
}

func roundAuditedShell(ctx context.Context, shell Shell) (*HeldCandidate, error) {
	kept := make([]meshbool.KeptFacet, len(shell.Triangles))
	for i, triangle := range shell.Triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		// Distinct private labels prevent source-group rewrites; the exact
		// correspondence check below also rejects any changed triangle chain.
		kept[i].Src = i
		for j, id := range triangle {
			kept[i].V[j] = shell.Vertices[id]
		}
	}
	mesh, err := meshbool.StitchFacetsContext(ctx, kept)
	if err != nil {
		return nil, err
	}
	if mesh == nil || math.IsNaN(mesh.Round) || math.IsInf(mesh.Round, 0) || mesh.Round < 0 ||
		proofbound.IsNonFinite(mesh.PreArea) || proofbound.IsNonFinite(mesh.DropArea) ||
		proofbound.IsNonFinite(mesh.RoundingVolumeBound()) {
		return nil, fmt.Errorf("%w: invalid held bounds", decaderr.ErrUnsupported)
	}
	result, err := matchHeldCandidate(ctx, shell, mesh)
	if err != nil {
		return nil, err
	}
	// Charge the original exact triangle chain, not a triangulation the stitch
	// may have produced during its exact conforming and flip passes.
	mapped := make([][3]int, len(shell.Triangles))
	var dropped [][3]int
	for i, tri := range shell.Triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		mapped[i] = [3]int{result.ExactToHeld[tri[0]], result.ExactToHeld[tri[1]], result.ExactToHeld[tri[2]]}
		if result.Collapsed[i] {
			dropped = append(dropped, mapped[i])
		}
	}
	area, err := proofbound.PerturbedAreaUpperContext(ctx, mesh.Verts, mapped, mesh.Round)
	if err != nil {
		return nil, err
	}
	result.DroppedArea, err = proofbound.PerturbedAreaUpperContext(ctx, mesh.Verts, dropped, mesh.Round)
	if err != nil {
		return nil, err
	}
	result.SweptVolume = proofbound.SweptVolumeAllow(mesh.Round, area)
	if proofbound.IsNonFinite(result.DroppedArea) || proofbound.IsNonFinite(result.SweptVolume) {
		return nil, fmt.Errorf("%w: nonfinite held correspondence bound", decaderr.ErrUnsupported)
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Verts), mesh.Tris); err != nil {
		return nil, err
	}
	if err := loftmesh.LoftCrossingAuditBounded(proofbound.NewWorkBudget(ctx), mesh.Verts, mesh.Tris, 500000, 256000000); err != nil {
		return nil, err
	}
	result.ComponentToHeld, err = verifyHeldComponents(ctx, shell, result)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return result, nil
}

type heldEdge struct{ a, b int }
type heldTriangle [3]int

func heldTriangleKey(t [3]int) heldTriangle {
	if t[1] < t[0] && t[1] < t[2] {
		return heldTriangle{t[1], t[2], t[0]}
	}
	if t[2] < t[0] && t[2] < t[1] {
		return heldTriangle{t[2], t[0], t[1]}
	}
	return heldTriangle(t)
}

func matchHeldCandidate(ctx context.Context, shell Shell, mesh *meshbool.StitchedMesh) (*HeldCandidate, error) {
	ids := make(map[r3.Vec]int, len(mesh.Verts))
	for i, p := range mesh.Verts {
		if !proofbound.FiniteVec(p) {
			return nil, fmt.Errorf("%w: nonfinite held vertex", decaderr.ErrUnsupported)
		}
		if _, ok := ids[p]; ok {
			return nil, fmt.Errorf("%w: duplicate held vertex", decaderr.ErrUnsupported)
		}
		ids[p] = i
	}
	remap := make([]int, len(shell.Vertices))
	named := make([]bool, len(mesh.Verts))
	bound := new(big.Rat).SetFloat64(mesh.Round)
	bound.Mul(bound, bound)
	for i, p := range shell.Vertices {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		v := p.Vec()
		id, ok := ids[v]
		if !ok {
			return nil, fmt.Errorf("%w: moved exact vertex", decaderr.ErrUnsupported)
		}
		remap[i] = id
		named[id] = true
		if !withinHeldBound(p, v, bound) {
			return nil, fmt.Errorf("%w: exact corner exceeds held bound", decaderr.ErrUnsupported)
		}
	}
	available := make(map[heldTriangle]int, len(mesh.Tris))
	edges := make(map[heldEdge]struct{})
	used := make([]bool, len(mesh.Verts))
	for i, tri := range mesh.Tris {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		available[heldTriangleKey(tri)]++
		for j, a := range tri {
			b := tri[(j+1)%3]
			if a < 0 || b < 0 || a >= len(used) || b >= len(used) {
				return nil, fmt.Errorf("%w: invalid held triangle", decaderr.ErrUnsupported)
			}
			used[a] = true
			edges[heldEdge{min(a, b), max(a, b)}] = struct{}{}
		}
	}
	collapsed := make([]bool, len(shell.Triangles))
	for i, tri := range shell.Triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		a, b, c := remap[tri[0]], remap[tri[1]], remap[tri[2]]
		if a == b || b == c || c == a {
			collapsed[i] = true
			if a == b && b == c {
				if !used[a] {
					return nil, fmt.Errorf("%w: lost collapsed point", decaderr.ErrUnsupported)
				}
			} else {
				other := b
				if other == a {
					other = c
				}
				if _, ok := edges[heldEdge{min(a, other), max(a, other)}]; !ok {
					return nil, fmt.Errorf("%w: lost collapsed edge", decaderr.ErrUnsupported)
				}
			}
			continue
		}
		key := heldTriangleKey([3]int{a, b, c})
		if available[key] == 0 {
			return nil, fmt.Errorf("%w: changed held triangle", decaderr.ErrUnsupported)
		}
		available[key]--
	}
	for _, n := range available {
		if n != 0 {
			return nil, fmt.Errorf("%w: held triangle has no source", decaderr.ErrUnsupported)
		}
	}
	for i := range used {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if !used[i] || !named[i] {
			return nil, fmt.Errorf("%w: unaccounted held vertex", decaderr.ErrUnsupported)
		}
	}
	return &HeldCandidate{Mesh: mesh, ExactToHeld: remap, Collapsed: collapsed}, ctx.Err()
}

func withinHeldBound(p proof.Xpt, held r3.Vec, boundSquared *big.Rat) bool {
	nums := [3]*big.Int{p.X, p.Y, p.Z}
	coords := [3]float64{held.X, held.Y, held.Z}
	sum := new(big.Rat)
	for i := range 3 {
		d := new(big.Rat).Sub(new(big.Rat).SetFrac(nums[i], p.W), new(big.Rat).SetFloat64(coords[i]))
		sum.Add(sum, new(big.Rat).Mul(d, d))
	}
	return sum.Cmp(boundSquared) <= 0
}
