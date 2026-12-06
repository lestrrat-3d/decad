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

// AuditCandidateSectors checks material sides at each emitted triangle's
// centroid. The caller must authenticate and audit both source shells as
// embedded solid boundaries, prove source boundaries do not cross a triangle
// interior, and keep candidate stable. This does not check omitted cells,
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

// AuditCandidateCellDecisions checks the kept and discarded recorded cells at
// their centroids against both source shells. The caller must authenticate and
// audit the shells, prove source boundaries do not cross cell interiors, and
// keep candidate stable. It does not prove that the record contains every
// source cell or authenticate its arrangement identities.
func AuditCandidateCellDecisions(ctx context.Context, snapshot *Snapshot, candidate *Candidate) error {
	if ctx == nil || snapshot == nil || candidate == nil || len(candidate.Cells) == 0 || len(candidate.Cells) > 500000 {
		return fmt.Errorf("%w: invalid Cut cell audit", decaderr.ErrUnsupported)
	}
	snapshot.mu.RLock()
	if snapshot.closed {
		snapshot.mu.RUnlock()
		return fmt.Errorf("%w: closed exact Cut snapshot", decaderr.ErrUnsupported)
	}
	var classifiers [2]*PointClassifier
	for side := range 2 {
		shell, err := copyShell(ctx, snapshot.shells[side])
		if err != nil {
			snapshot.mu.RUnlock()
			return err
		}
		facets, err := prepare(ctx, shell)
		if err != nil {
			snapshot.mu.RUnlock()
			return err
		}
		classifiers[side] = &PointClassifier{facets: facets}
	}
	snapshot.mu.RUnlock()
	if len(candidate.Sources) != len(candidate.Triangles) {
		return fmt.Errorf("%w: missing Cut facet source", decaderr.ErrUnsupported)
	}
	kept := 0
	for _, cell := range candidate.Cells {
		if err := ctx.Err(); err != nil {
			return err
		}
		source := cell.Source
		if source.Side < 0 || source.Side >= len(classifiers) || source.Cell < -1 || source.Triangle < 0 ||
			source.Triangle >= len(classifiers[source.Side].facets) {
			return fmt.Errorf("%w: invalid Cut cell source", decaderr.ErrUnsupported)
		}
		original := classifiers[source.Side].facets[source.Triangle]
		for _, point := range cell.Points {
			if !validSectorPoint(point) ||
				proof.XdotDiffSign(original.n, point, original.x[0]) != 0 || !meshbool.PointOnTri(point, original.x, original.n) {
				return fmt.Errorf("%w: Cut cell outside source triangle", decaderr.ErrUnsupported)
			}
		}
		normal := proof.Xcross(proof.Xsub(cell.Points[1], cell.Points[0]), proof.Xsub(cell.Points[2], cell.Points[0]))
		if proof.XdotSign(original.n, normal) != 1 {
			return fmt.Errorf("%w: Cut cell source orientation", decaderr.ErrUnsupported)
		}
		var coords [3]*big.Rat
		for axis := range 3 {
			coords[axis] = new(big.Rat)
			for _, point := range cell.Points {
				n := [3]*big.Int{point.X, point.Y, point.Z}
				coords[axis].Add(coords[axis], new(big.Rat).SetFrac(n[axis], point.W))
			}
			coords[axis].Quo(coords[axis], big.NewRat(3, 1))
		}
		point := proof.XptFromRats(coords[0], coords[1], coords[2])
		other := classifiers[1-source.Side]
		on, err := sectorBoundary(ctx, other.facets, point)
		if err != nil {
			return err
		}
		if on != cell.Coincident {
			return fmt.Errorf("%w: Cut cell coincidence mismatch", decaderr.ErrUnsupported)
		}
		n := [3]*big.Int{original.n.X, original.n.Y, original.n.Z}
		axis := 0
		for axis < 3 && n[axis].Sign() == 0 {
			axis++
		}
		if axis == 3 {
			return fmt.Errorf("%w: degenerate Cut cell source", decaderr.ErrUnsupported)
		}
		delta, err := sectorStep(ctx, other.facets, point, axis)
		if err != nil {
			return err
		}
		sign := n[axis].Sign()
		if source.Side == 0 {
			sign = -sign
		}
		if sign < 0 {
			delta.Neg(delta)
		}
		coords[axis].Add(coords[axis], delta)
		inside, boundary, err := other.Classify(ctx, proof.XptFromRats(coords[0], coords[1], coords[2]))
		if err != nil {
			return err
		}
		want := inside == (source.Side == 1)
		if source.Side == 1 && on {
			want = false
		}
		if boundary || cell.Kept != want {
			return fmt.Errorf("%w: incorrect Cut cell decision", decaderr.ErrUnsupported)
		}
		if !cell.Kept {
			continue
		}
		if kept >= len(candidate.Triangles) || candidate.Sources[kept] != source {
			return fmt.Errorf("%w: Cut cell output source mismatch", decaderr.ErrUnsupported)
		}
		order := [3]int{0, 1, 2}
		if source.Side == 1 {
			order[1], order[2] = order[2], order[1]
		}
		for j, id := range candidate.Triangles[kept] {
			if id < 0 || id >= len(candidate.Vertices) || !validSectorPoint(candidate.Vertices[id]) ||
				candidate.Vertices[id].Key() != cell.Points[order[j]].Key() {
				return fmt.Errorf("%w: Cut cell output geometry mismatch", decaderr.ErrUnsupported)
			}
		}
		kept++
	}
	if kept != len(candidate.Triangles) {
		return fmt.Errorf("%w: unaccounted Cut output triangle", decaderr.ErrUnsupported)
	}
	return ctx.Err()
}

func validSectorPoint(point proof.Xpt) bool {
	if point.X == nil || point.Y == nil || point.Z == nil || point.W == nil || point.W.Sign() <= 0 {
		return false
	}
	return point.X.BitLen() <= 4096 && point.Y.BitLen() <= 4096 && point.Z.BitLen() <= 4096 && point.W.BitLen() <= 4096
}

func sectorBoundary(ctx context.Context, facets []facet, point proof.Xpt) (bool, error) {
	approx := point.Vec()
	p := [3]float64{approx.X, approx.Y, approx.Z}
	var lower, upper [3]float64
	for i := range 3 {
		lower[i] = math.Nextafter(p[i], math.Inf(-1))
		upper[i] = math.Nextafter(p[i], math.Inf(1))
	}
	for i, f := range facets {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		separate := false
		for j := range 3 {
			if upper[j] < f.lo[j] || f.hi[j] < lower[j] {
				separate = true
				break
			}
		}
		if !separate && proof.XdotDiffSign(f.n, point, f.x[0]) == 0 && meshbool.PointOnTri(point, f.x, f.n) {
			return true, nil
		}
	}
	return false, ctx.Err()
}
