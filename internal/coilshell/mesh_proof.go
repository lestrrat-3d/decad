package coilshell

import (
	"context"
	"fmt"
	"maps"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// MeshInput holds the built shell coordinates and their displacement records.
type MeshInput struct {
	Verts    []r3.Vec
	Tris     [][3]int
	Delta    float64
	MaxRound float64
}

// Proofs is a coil mesh's §8.1 area slack and §8.2 occupied-volume proof: the total, and the cells that say where
// it lies.
type Proofs struct {
	AreaSlack, VolSymDiff float64
	Cells                 []topo.ErrorCell
}

// MeshProofs is agent-docs/helix-design.md §8.1's areaSlack and §8.2's
// volSymDiff over the held set: walls triangles first, two per cell in
// (station, loop, segment) order, then both caps.
//
// areaSlack chains every wall cell from its held triangles to the bilinear
// patch on its held corners (the cell's area gap,
// proofbound.CellTwistAreaProjectedAllow, or proofbound.CellTwistAreaAllow
// where that arm states no bound), to the bilinear patch on its true corners
// (each corner moves at most r, the largest station rounding), to the true
// cell (coil.CellProof.Density, which charges an arc chord's own cell
// against its chord's), the last two integrals of the absolute area-density
// gap at one shared parameter; the plane-coordinate legs are carried through
// the denoted map by its stretch and by twice its defect over the bilinear
// patch's own area. Each cap triangle adds proofbound.PerturbedTriangleAreaAllow
// at δ, and each cap adds every arc chord's circular segment, at most
// Arc·Sag.
//
// volSymDiff composes two homotopies of the whole closed boundary: the held
// set to the triangles on the true corners, every vertex moving at most r
// (proofbound.SweptVolumeAllow over the area the motion visits), and those
// triangles to the true walls under the shifted correspondence, a line's cap
// fixed and an arc chord's cap moving inside its own plane, which sweeps no
// volume (coil.CellProof.Swept per cell, carried through the map by |det L|).
// Each wall cell's swept set lies within δ of its held triangles and the
// first homotopy's within the coil's box, so Proofs states where the volume is
// (agent-docs/tessellation-design.md §2.1).
func MeshProofs(ctx context.Context, rec Record, mesh MeshInput, walls int) (Proofs, error) {
	stride := len(rec.Pts)
	det := proofbound.RatFloatUp(new(big.Rat).Abs(rec.Det))
	r := mesh.MaxRound
	turns := capTurns(rec, mesh.Tris[walls:walls+(len(mesh.Tris)-walls)/2], stride)
	rec.turnable = canTurn(turns)
	ends := make([][2]int, 0, stride)
	for _, idx := range rec.LoopIdx {
		for k := range idx {
			ends = append(ends, [2]int{idx[k], idx[(k+1)%len(idx)]})
		}
	}
	// A cell's terms depend on its chord and on its station step alone, so they are read once per step length.
	steps := map[int64]int64{}
	for j := range rec.N {
		steps[rec.stepParts(j)]++
	}
	perSegment := map[int64][]float64{}
	perCell := map[int64][]float64{}
	swept := 0.0
	for _, parts := range slices.Sorted(maps.Keys(steps)) {
		density, volume, err := cellProofs(rec, ends, rec.step(parts), r)
		if err != nil {
			return Proofs{}, err
		}
		perSegment[parts], perCell[parts] = density, volume
		for _, v := range volume {
			swept = proofbound.AbsSumUpper(swept, proofbound.ProductUpper(v, float64(steps[parts])))
		}
	}

	slack := 0.0
	cells := make([]topo.ErrorCell, 0, walls/2+1)
	for c := range walls / 2 {
		if c%stride == 0 {
			if err := ctx.Err(); err != nil {
				return Proofs{}, err
			}
		}
		j, p := c/stride, c%stride
		v, w := ends[p][0], ends[p][1]
		at := func(station, vertex int) r3.Vec { return mesh.Verts[station*stride+vertex] }
		twist := proofbound.CellTwistAreaProjectedAllow(at(j, v), at(j+1, v), at(j, w), at(j+1, w))
		if proofbound.IsNonFinite(twist) {
			twist = proofbound.CellTwistAreaAllow(at(j, v), at(j+1, v), at(j, w), at(j+1, w))
		}
		parts := rec.stepParts(int64(j))
		slack = proofbound.AbsSumUpper(slack, twist, perSegment[parts][p])
		cells = append(cells, topo.ErrorCell{
			Box:    topo.BoxOf(at(j, v), at(j+1, v), at(j, w), at(j+1, w)).Grown(mesh.Delta),
			Volume: proofbound.ProductUpper(det, perCell[parts][p]),
		})
	}
	// A cap is the planar section on the true corners, each within r of its held one, and its area is the sum of the
	// triples' signed areas there (agent-docs/helix-design.md §8.1).
	capMove := r
	if rec.turnable {
		capMove = mesh.Delta
	}
	for i, t := range mesh.Tris[walls:] {
		a, b, c := mesh.Verts[t[0]], mesh.Verts[t[1]], mesh.Verts[t[2]]
		slack = proofbound.AbsSumUpper(slack, capTripleAllow(a, b, c, capMove, r, turns[i%len(turns)]))
	}
	// An arc chord's cap triangle stops at the chord: the true cap adds or
	// removes the circular segment between chord and arc, of area at most
	// r²·Δφ³/12 ≤ Arc·Sag, once per cap.
	for _, c := range rec.Profile.Chord {
		if c.Sag == nil {
			continue
		}
		piece := proofbound.RatFloatUp(new(big.Rat).Mul(c.Arc, c.Sag))
		slack = proofbound.AbsSumUpper(slack, proofbound.ProductUpper(2, proofbound.ProductUpper(rec.Stretch, piece)))
	}

	area, err := proofbound.PerturbedAreaUpperContext(ctx, mesh.Verts, mesh.Tris, r)
	if err != nil {
		return Proofs{}, err
	}
	rest := proofbound.SweptVolumeAllow(r, area)
	cells = append(cells, topo.ErrorCell{Box: topo.BoxOf(mesh.Verts...).Grown(mesh.Delta), Volume: rest})
	if rec.turnable {
		cells = nil
	}
	volSymDiff := proofbound.AbsSumUpper(rest, proofbound.ProductUpper(det, swept))
	if proofbound.IsNonFinite(slack) || proofbound.IsNonFinite(volSymDiff) {
		return Proofs{}, fmt.Errorf(`%w: the coil states no finite proof for a required mesh bound`, decaderr.ErrUnsupported)
	}
	return Proofs{AreaSlack: slack, VolSymDiff: volSymDiff, Cells: cells}, nil
}

// capTripleAllow bounds how far a cap triple's signed true area, in the cap's orientation, lies from the held area of
// abc. Every true corner is within r of its held one and move is at least r. turned is nil for a triple that keeps
// the cap's orientation, and otherwise bounds the area it can have against it.
//
// The true and held area vectors differ by at most the allowance at r, and so do their lengths. That covers a triple
// that keeps its orientation. One that turns over has signed area −|S| with |S| ≤ turned, which is farther from the
// held area by at most 2·turned.
func capTripleAllow(a, b, c r3.Vec, move, r float64, turned *big.Rat) float64 {
	allow := proofbound.PerturbedTriangleAreaAllow(a, b, c, move)
	if turned == nil {
		return allow
	}
	twice := proofbound.ProductUpper(2, proofbound.RatFloatUp(turned))
	return math.Max(allow, proofbound.AbsSumUpper(proofbound.PerturbedTriangleAreaAllow(a, b, c, r), twice))
}

// canTurn says that some triple of capTurns' reading may turn over.
func canTurn(turns []*big.Rat) bool {
	return slices.ContainsFunc(turns, func(x *big.Rat) bool { return x != nil })
}

// capTurns reads, per triple of one cap, whether its true corners may turn against the cap's orientation: nil where
// they cannot, and otherwise an upper bound on the area it can then have. Each true corner lies within the profile's
// Round of its recorded plane point, so a triple whose exact cross product beats what that moves it by cannot turn.
// capEnd repeats capStart's plane triples in the same order.
func capTurns(rec Record, caps [][3]int, stride int) []*big.Rat {
	cross := make([]*big.Rat, len(caps))
	total := new(big.Rat)
	margin := make([]*big.Rat, len(caps))
	for i, t := range caps {
		a, b, c := t[0]%stride, t[1]%stride, t[2]%stride
		du, dv := new(big.Rat).Sub(rec.U[b], rec.U[a]), new(big.Rat).Sub(rec.V[b], rec.V[a])
		eu, ev := new(big.Rat).Sub(rec.U[c], rec.U[a]), new(big.Rat).Sub(rec.V[c], rec.V[a])
		cross[i] = new(big.Rat).Sub(new(big.Rat).Mul(du, ev), new(big.Rat).Mul(dv, eu))
		total.Add(total, cross[i])
		// Each edge moves by at most 2ρ, so the cross moves by at most 2ρ(|d|₁ + |e|₁) + 4ρ².
		move := proofarith.FloatRat(2 * max(rec.Profile.Round[a], rec.Profile.Round[b], rec.Profile.Round[c]))
		length := new(big.Rat)
		for _, x := range []*big.Rat{du, dv, eu, ev} {
			length.Add(length, new(big.Rat).Abs(x))
		}
		margin[i] = new(big.Rat).Mul(move, length.Add(length, move))
	}
	// The frame map carries a plane area by at most the square of its stretch.
	stretch := proofarith.FloatRat(rec.Stretch)
	half := new(big.Rat).Mul(big.NewRat(1, 2), new(big.Rat).Mul(stretch, stretch))
	turns := make([]*big.Rat, len(caps))
	for i, x := range cross {
		if total.Sign() < 0 {
			x.Neg(x)
		}
		if x.Cmp(margin[i]) < 0 {
			turns[i] = new(big.Rat).Mul(half, new(big.Rat).Sub(margin[i], x))
		}
	}
	return turns
}

// cellProofs reads, for each chord ends names, the area-density terms of one wall cell over a station step of dt turns
// and the volume its second homotopy sweeps (MeshProofs). r is the largest station rounding.
func cellProofs(rec Record, ends [][2]int, dt *big.Rat, r float64) (density, swept []float64, err error) {
	defect := proofbound.RatFloatUp(rec.Defect)
	for _, e := range ends {
		v, w := e[0], e[1]
		proof, ok := coil.CellProofUpper(rec.Rho[v], rec.Zeta[v], rec.Rho[w], rec.Zeta[w], rec.Profile.Chord[v], rec.Pitch, dt, !rec.turnable)
		if !ok {
			return nil, nil, fmt.Errorf(`%w: the coil wall of profile segment %d states no mesh proof`, decaderr.ErrUnsupported, v)
		}
		ruling := proofbound.ProductUpper(rec.Stretch, proof.Ruling)
		helix := proofbound.ProductUpper(rec.Stretch, proof.Helix)
		// The bilinear patch on the held corners against the one on the
		// true corners: each derivative moves by at most 2r, so the
		// density moves by at most 2r·|∂s| + (|∂λ| + 2r)·2r.
		twoR := proofbound.ProductUpper(2, r)
		roundLeg := proofbound.AbsSumUpper(
			proofbound.ProductUpper(twoR, helix),
			proofbound.ProductUpper(proofbound.AbsSumUpper(ruling, twoR), twoR),
		)
		density = append(density, proofbound.AbsSumUpper(
			proofbound.ProductUpper(rec.Stretch, proof.Density),
			proofbound.ProductUpper(proofbound.ProductUpper(2, defect), proofbound.ProductUpper(proof.Ruling, proof.Helix)),
			roundLeg,
		))
		swept = append(swept, proof.Swept)
	}
	return density, swept, nil
}
