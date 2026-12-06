package exactcut

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// AuditCandidateSectors checks the material sides of each emitted triangle.
// The caller must authenticate and audit both source shells as embedded solid
// boundaries and keep candidate stable. This does not check omitted cells,
// authenticate cell identities, or establish a complete Cut.
func AuditCandidateSectors(ctx context.Context, snapshot *Snapshot, candidate *Candidate) error {
	if ctx == nil || snapshot == nil || candidate == nil {
		return fmt.Errorf("%w: invalid Cut sector audit", decaderr.ErrUnsupported)
	}
	snapshot.mu.RLock()
	if snapshot.closed {
		snapshot.mu.RUnlock()
		return fmt.Errorf("%w: closed exact Cut snapshot", decaderr.ErrUnsupported)
	}
	var shells [2]Shell
	for i := range shells {
		var err error
		shells[i], err = copyShell(ctx, snapshot.shells[i])
		if err != nil {
			snapshot.mu.RUnlock()
			return err
		}
	}
	snapshot.mu.RUnlock()
	if err := auditCandidateSources(ctx, shells, candidate); err != nil {
		return err
	}
	var classifiers [2]*PointClassifier
	for side := range 2 {
		facets, err := prepare(ctx, shells[side])
		if err != nil {
			return err
		}
		classifiers[side] = &PointClassifier{facets: facets}
	}
	for i, source := range candidate.Sources {
		if err := ctx.Err(); err != nil {
			return err
		}
		tri := candidate.Triangles[i]
		var coords [3]*big.Rat
		for axis := range 3 {
			coords[axis] = new(big.Rat)
			for _, id := range tri {
				p := candidate.Vertices[id]
				n := [3]*big.Int{p.X, p.Y, p.Z}
				coords[axis].Add(coords[axis], new(big.Rat).SetFrac(n[axis], p.W))
			}
			coords[axis].Quo(coords[axis], big.NewRat(3, 1))
		}
		point := proof.XptFromRats(coords[0], coords[1], coords[2])
		orig := shells[source.Side].Triangles[source.Triangle]
		a, b, c := shells[source.Side].Vertices[orig[0]], shells[source.Side].Vertices[orig[1]], shells[source.Side].Vertices[orig[2]]
		normal := proof.Xcross(proof.Xsub(b, a), proof.Xsub(c, a))
		n := [3]*big.Int{normal.X, normal.Y, normal.Z}
		axis := 0
		for axis < 3 && n[axis].Sign() == 0 {
			axis++
		}
		if axis == 3 {
			return fmt.Errorf("%w: degenerate Cut source", decaderr.ErrUnsupported)
		}
		other := classifiers[1-source.Side]
		delta, err := sectorStep(ctx, other.facets, point, axis)
		if err != nil {
			return err
		}
		// Stock uses its inner side. Tool faces are reversed and use their
		// outer side. The source shell supplies its own local orientation.
		sign := n[axis].Sign()
		if source.Side == 0 {
			sign = -sign
		}
		step := new(big.Rat).Set(delta)
		if sign < 0 {
			step.Neg(step)
		}
		coords[axis].Add(coords[axis], step)
		sample := proof.XptFromRats(coords[0], coords[1], coords[2])
		inside, boundary, err := other.Classify(ctx, sample)
		if err != nil {
			return err
		}
		if boundary || inside != (source.Side == 1) {
			return fmt.Errorf("%w: Cut facet has wrong material side", decaderr.ErrUnsupported)
		}
	}
	return ctx.Err()
}

// sectorStep chooses a rational distance with no intersection of the other
// shell on either open axis segment from point to point +/- step.
func sectorStep(ctx context.Context, facets []facet, point proof.Xpt, axis int) (*big.Rat, error) {
	approx := point.Vec()
	p := [3]float64{approx.X, approx.Y, approx.Z}
	var lower, upper [3]float64
	for i := range 3 {
		lower[i] = math.Nextafter(p[i], math.Inf(-1))
		upper[i] = math.Nextafter(p[i], math.Inf(1))
	}
	dir := [3]float64{}
	dir[axis] = 1
	d := proof.XptOf(r3.NewVec(dir[0], dir[1], dir[2]))
	step := big.NewRat(1, 1)
	for i, f := range facets {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		separate := false
		for j := range 3 {
			if j != axis && (upper[j] < f.lo[j] || f.hi[j] < lower[j]) {
				separate = true
				break
			}
		}
		if separate {
			continue
		}
		den := proof.XdotRat(f.n, d)
		num := proof.XdotRat(f.n, proof.Xsub(f.x[0], point))
		if den.Sign() != 0 {
			if num.Sign() != 0 {
				limitSectorStep(step, num, den)
			}
			continue
		}
		if num.Sign() != 0 {
			continue
		}
		if meshbool.PointOnTri(point, f.x, f.n) {
			return nil, fmt.Errorf("%w: Cut sector lies in another facet", decaderr.ErrUnsupported)
		}
		separated := false
		for j, a := range f.x {
			edge := proof.Xsub(f.x[(j+1)%3], a)
			atPoint := proof.XdotRat(f.n, proof.Xcross(edge, proof.Xsub(point, a)))
			if atPoint.Sign() >= 0 {
				continue
			}
			velocity := proof.XdotRat(f.n, proof.Xcross(edge, d))
			if velocity.Sign() != 0 {
				limitSectorStep(step, atPoint, velocity)
			}
			separated = true
			break
		}
		if !separated {
			return nil, fmt.Errorf("%w: ambiguous coplanar Cut sector", decaderr.ErrUnsupported)
		}
	}
	return step, ctx.Err()
}

func limitSectorStep(step, numerator, denominator *big.Rat) {
	bound := new(big.Rat).Abs(new(big.Rat).Quo(numerator, denominator))
	bound.Quo(bound, big.NewRat(2, 1))
	if bound.Cmp(step) < 0 {
		step.Set(bound)
	}
}
