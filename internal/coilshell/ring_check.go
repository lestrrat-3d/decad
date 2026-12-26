package coilshell

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
)

// ringPattern is what the builder knows of a shell whose stations are equal steps of one screw move
// (agent-docs/helix-design.md §5.5). Ring j is the wall between the stations j and j+1.
type ringPattern struct {
	stations, stride, walls, capStart int
	// slack bounds how far a held corner may lie from the image of the held corner it repeats: κ·r + r.
	slack float64
}

// pattern reads the ring pattern of sh, which Build made from rec. It has none where the station steps differ.
func (sh Shell) pattern(rec Record) (ringPattern, bool) {
	if rec.stationAt != nil || rec.N < 1 {
		return ringPattern{}, false
	}
	// The image under the inverse of a placed screw move stretches a length by at most κ = (1+e)/(1-e).
	one := big.NewRat(1, 1)
	kappa := proofbound.RatFloatUp(new(big.Rat).Quo(new(big.Rat).Add(one, rec.Defect), new(big.Rat).Sub(one, rec.Defect)))
	slack := proofbound.ProductUpper(proofbound.AbsSumUpper(1, kappa), sh.MaxRound)
	return ringPattern{
		stations: int(rec.N), stride: sh.Stride, walls: sh.Walls, capStart: sh.CapStartCount, slack: slack,
	}, !proofbound.IsNonFinite(slack)
}

// proves reports whether the facets of verts and tris meet only in the corners they share, from one ring and the two caps.
// Any pair of wall facets is the image, under an affine map, of a pair with a facet of ring 0, with each corner moved by at
// most slack. False proves nothing. The error is the context's own.
func (p ringPattern) proves(ctx context.Context, verts []r3.Vec, tris [][3]int) (bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	boxes, err := p.boxes(budget, verts)
	if err != nil {
		return false, err
	}
	walls, err := p.near(budget, boxes, boxes[0], proofbound.ProductUpper(2, p.slack))
	if err != nil {
		return false, err
	}
	if 2*len(walls) >= p.stations {
		return false, ctx.Err() // the test of all facets costs no more
	}
	corners, set := p.part(verts, tris, walls)
	facets, err := revolvemesh.PrepareRevolveFacetAudit(budget, corners, set, p.slack)
	if err == nil {
		_, err = facets.Audit(budget, 0)
	}
	if err != nil {
		return false, ctx.Err()
	}
	caps := [2][][3]int{tris[p.walls : p.walls+p.capStart], tris[p.walls+p.capStart:]}
	ends := [2][2]r3.Vec{boxOf(verts[:p.stride]), boxOf(verts[p.stations*p.stride:])}
	for i, end := range ends {
		rings, err := p.near(budget, boxes, end, 0)
		if err != nil {
			return false, err
		}
		flat := caps[i : i+1]
		if !revolvemesh.BoxGapExceeds(end, ends[1-i], 0) {
			flat = caps[:]
		}
		corners, set := p.part(verts, tris, rings, flat...)
		if err := loftmesh.LoftCrossingAudit(budget, corners, set); err != nil {
			return false, ctx.Err()
		}
	}
	return true, nil
}

// boxes is the box of each ring's held corners.
func (p ringPattern) boxes(budget *proofbound.WorkBudget, verts []r3.Vec) ([][2]r3.Vec, error) {
	if err := budget.Err(); err != nil {
		return nil, err
	}
	out := make([][2]r3.Vec, p.stations)
	for j := range out {
		if err := budget.SpendWork(uint64(2 * p.stride)); err != nil {
			return nil, err
		}
		out[j] = boxOf(verts[j*p.stride : (j+2)*p.stride])
	}
	return out, nil
}

// near lists the rings whose box is not proven further than margin from box.
func (p ringPattern) near(budget *proofbound.WorkBudget, boxes [][2]r3.Vec, box [2]r3.Vec, margin float64) ([]int, error) {
	var out []int
	for j, b := range boxes {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if !revolvemesh.BoxGapExceeds(box, b, margin) {
			out = append(out, j)
		}
	}
	return out, nil
}

// part lists the wall facets of rings and those of caps, with their corners alone. Two facets share a corner here exactly
// where they share it in the shell.
func (p ringPattern) part(verts []r3.Vec, tris [][3]int, rings []int, caps ...[][3]int) ([]r3.Vec, [][3]int) {
	per := p.walls / p.stations
	set := make([][3]int, 0, len(rings)*per+len(tris)-p.walls)
	for _, j := range rings {
		set = append(set, tris[j*per:(j+1)*per]...)
	}
	for _, c := range caps {
		set = append(set, c...)
	}
	corners := make([]r3.Vec, 0, len(set))
	at := make(map[int]int, len(set))
	for i, tri := range set {
		for k, v := range tri {
			w, seen := at[v]
			if !seen {
				w = len(corners)
				at[v], corners = w, append(corners, verts[v])
			}
			set[i][k] = w
		}
	}
	return corners, set
}

// boxOf is the box of held points, of which there is at least one.
func boxOf(points []r3.Vec) [2]r3.Vec {
	lo, hi := points[0], points[0]
	for _, q := range points[1:] {
		lo = r3.Vec{X: min(lo.X, q.X), Y: min(lo.Y, q.Y), Z: min(lo.Z, q.Z)}
		hi = r3.Vec{X: max(hi.X, q.X), Y: max(hi.Y, q.Y), Z: max(hi.Z, q.Z)}
	}
	return [2]r3.Vec{lo, hi}
}
