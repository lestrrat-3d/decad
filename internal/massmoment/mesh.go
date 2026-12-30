package massmoment

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ErrMeshIntervalUnproved marks a mesh reading whose volume interval cannot
// prove positivity. The caller may retry at a finer mesh tolerance.
var ErrMeshIntervalUnproved = fmt.Errorf("%w: mesh mass or inertia interval is not provably positive", decaderr.ErrUnsupported)

// MeshBounds encloses the denoted solid when its mesh carries a certified
// occupied-volume difference.
type MeshBounds struct {
	Min, Max r3.Vec
	Bound    units.Value
}

// MeshIntervals contains the widened volume and centroidal moment intervals
// before density and float rounding are applied.
type MeshIntervals struct {
	Volume  proofbound.RatInterval
	Center  [3]proofbound.RatInterval
	Central [3][3]proofbound.RatInterval
	Trace   proofbound.RatInterval
}

// tetraMoments accumulates, over signed tetrahedra (O, a, b, c) with O the
// anchor, six times the volume, 24 times each first moment and 120 times each
// second moment: for one tetrahedron with det = a·(b×c) and s = a+b+c,
// 6V = det, 24P_i = det·s_i and 120Q_ij = det·(s_i s_j + Σ_v v_i v_j).
// With D_v the sum of det over the tetrahedra that use vertex v, the sums
// regroup to 24P_i = Σ_v D_v v_i and
// 120Q_ij = Σ (det·s_i) s_j + Σ_v (D_v v_i) v_j. add accumulates the parts
// per triangle and folds each vertex at the last triangle that uses it.
// Coordinates share one power-of-two denominator. Accumulating their integer
// numerators avoids normalizing a rational after every triangle; the sums
// round nothing.
type tetraMoments struct {
	volume6  big.Int
	first    [3]big.Int
	second   [3][3]big.Int // upper triangle, i <= j
	incident []big.Int     // D_v
	pending  []int         // corners of vertex v that add has not seen yet
	sum      [3]big.Int
	det      big.Int
	cross    big.Int
	term     big.Int
	weighted big.Int
}

// newTetraMoments counts each vertex's corners in tris. That pass only
// increments integers, so it debits no step and polls nothing.
func newTetraMoments(vertices int, tris [][3]int) *tetraMoments {
	m := &tetraMoments{incident: make([]big.Int, vertices), pending: make([]int, vertices)}
	for _, tri := range tris {
		for _, v := range tri {
			m.pending[v]++
		}
	}
	return m
}

// add folds one triangle's determinant into the volume, into its corners' D_v
// and into the Σ (det·s_i) s_j part of the second moments. A repeated corner
// index counts once per occurrence. A corner no later triangle uses is folded
// into the first and second moments, and its D_v and its entry in vertices
// are dropped.
func (m *tetraMoments) add(vertices [][3]*big.Int, tri [3]int) {
	a, b, c := vertices[tri[0]], vertices[tri[1]], vertices[tri[2]]
	m.det.SetInt64(0)
	for i := range 3 {
		j, k := (i+1)%3, (i+2)%3
		m.cross.Mul(b[j], c[k])
		m.term.Mul(b[k], c[j])
		m.cross.Sub(&m.cross, &m.term)
		m.term.Mul(a[i], &m.cross)
		m.det.Add(&m.det, &m.term)
	}
	m.volume6.Add(&m.volume6, &m.det)
	for _, v := range tri {
		m.incident[v].Add(&m.incident[v], &m.det)
	}
	for i := range 3 {
		m.sum[i].Add(a[i], b[i])
		m.sum[i].Add(&m.sum[i], c[i])
	}
	for i := range 3 {
		m.weighted.Mul(&m.det, &m.sum[i])
		for j := i; j < 3; j++ {
			m.term.Mul(&m.weighted, &m.sum[j])
			m.second[i][j].Add(&m.second[i][j], &m.term)
		}
	}
	for _, v := range tri {
		if m.pending[v]--; m.pending[v] == 0 {
			m.addVertex(v, vertices[v])
			m.incident[v] = big.Int{}
			vertices[v] = [3]*big.Int{}
		}
	}
}

// addVertex folds vertex v into the first moments and into the
// Σ_v (D_v v_i) v_j part of the second moments.
func (m *tetraMoments) addVertex(v int, point [3]*big.Int) {
	for i := range 3 {
		m.weighted.Mul(&m.incident[v], point[i])
		m.first[i].Add(&m.first[i], &m.weighted)
		for j := i; j < 3; j++ {
			m.term.Mul(&m.weighted, point[j])
			m.second[i][j].Add(&m.second[i][j], &m.term)
		}
	}
}

// moments returns V, P and the upper triangle of Q about the anchor.
func (m *tetraMoments) moments(scale *big.Int) (*big.Rat, [3]*big.Rat, [3][3]*big.Rat) {
	scale3 := new(big.Int).Exp(scale, big.NewInt(3), nil)
	scale4 := new(big.Int).Mul(scale3, scale)
	scale5 := new(big.Int).Mul(scale4, scale)
	volume := new(big.Rat).SetFrac(new(big.Int).Set(&m.volume6),
		new(big.Int).Mul(scale3, big.NewInt(6)))
	var first [3]*big.Rat
	var second [3][3]*big.Rat
	for i := range 3 {
		first[i] = new(big.Rat).SetFrac(new(big.Int).Set(&m.first[i]),
			new(big.Int).Mul(scale4, big.NewInt(24)))
		for j := i; j < 3; j++ {
			second[i][j] = new(big.Rat).SetFrac(new(big.Int).Set(&m.second[i][j]),
				new(big.Int).Mul(scale5, big.NewInt(120)))
		}
	}
	return volume, first, second
}

// scaledVertices states each vertex about anchor as integers over one shared power-of-two scale, with the largest
// magnitude of each coordinate. The binary64 coordinates are exact rational inputs.
func scaledVertices(budget *proofbound.WorkBudget, verts []r3.Vec, anchor r3.Vec) (vertices [][3]*big.Int, scale *big.Int, maxNum [3]big.Int, err error) {
	anchorExact := proofarith.XptOf(anchor)
	lifted := make([]proofarith.Xpt, len(verts))
	maxScaleBits := 1
	for i, v := range verts {
		if err := budget.Step(); err != nil {
			return nil, nil, maxNum, err
		}
		if !proofbound.FiniteVec(v) {
			return nil, nil, maxNum, fmt.Errorf("%w: mesh mass vertex is nonfinite", decaderr.ErrUnsupported)
		}
		lifted[i] = proofarith.Xsub(proofarith.XptOf(v), anchorExact)
		if bits := lifted[i].W.BitLen(); bits > maxScaleBits {
			maxScaleBits = bits
		}
	}
	// XptOf and Xsub keep dyadic coordinates over a power-of-two weight.
	// Align once, then integrate every tetrahedron over that shared scale.
	scale = new(big.Int).Lsh(big.NewInt(1), uint(maxScaleBits-1))
	vertices = make([][3]*big.Int, len(verts))
	for i, point := range lifted {
		if err := budget.Step(); err != nil {
			return nil, nil, maxNum, err
		}
		shift := uint(maxScaleBits - point.W.BitLen())
		for axis, numerator := range [3]*big.Int{point.X, point.Y, point.Z} {
			coord := new(big.Int).Lsh(numerator, shift)
			vertices[i][axis] = coord
			if abs := new(big.Int).Abs(coord); abs.Cmp(&maxNum[axis]) > 0 {
				maxNum[axis].Set(abs)
			}
		}
	}
	return vertices, scale, maxNum, nil
}

// HeldMeshIntervals integrates an audited triangle set about anchor and
// widens its moments by the occupied-volume difference and spatial extents.
func HeldMeshIntervals(ctx context.Context, bounds MeshBounds, anchor r3.Vec, verts []r3.Vec, tris [][3]int, volSymDiff float64) (MeshIntervals, error) {
	if len(verts) == 0 || len(tris) == 0 || !proofbound.FiniteVec(anchor) || !NonNegativeFinite(volSymDiff) {
		return MeshIntervals{}, fmt.Errorf("%w: mesh mass has no finite occupied-volume certificate", decaderr.ErrUnsupported)
	}
	budget := proofbound.NewWorkBudget(ctx)
	vertices, scale, maxMeshNum, err := scaledVertices(budget, verts, anchor)
	if err != nil {
		return MeshIntervals{}, err
	}
	var maxMesh [3]*big.Rat
	for axis := range maxMesh {
		maxMesh[axis] = new(big.Rat).SetFrac(&maxMeshNum[axis], scale)
	}
	sums := newTetraMoments(len(vertices), tris)
	for _, tri := range tris {
		if err := budget.Step(); err != nil {
			return MeshIntervals{}, err
		}
		sums.add(vertices, tri)
	}
	if err := budget.Err(); err != nil {
		return MeshIntervals{}, err
	}
	volume, first, second := sums.moments(scale)
	if volume.Sign() <= 0 {
		return MeshIntervals{}, fmt.Errorf("%w: mesh volume is not positive", ErrMeshIntervalUnproved)
	}
	extent, err := meshMassExtent(bounds, anchor, maxMesh)
	if err != nil {
		return MeshIntervals{}, err
	}
	// Over the symmetric difference D, |∫_D q_i| <= R_i·E and
	// |∫_D q_i q_j| <= R_i·R_j·E, since |q_i| <= R_i on both regions.
	volumeError := proofarith.FloatRat(volSymDiff)
	volumeIV := proofbound.IntervalWiden(proofbound.PointInterval(volume), volumeError)
	if volumeIV.Lo.Sign() <= 0 {
		return MeshIntervals{}, fmt.Errorf("%w: mesh volume interval includes zero", ErrMeshIntervalUnproved)
	}
	var firstIV [3]proofbound.RatInterval
	var secondIV [3][3]proofbound.RatInterval
	for i := range 3 {
		firstIV[i] = proofbound.IntervalWiden(proofbound.PointInterval(first[i]), new(big.Rat).Mul(extent[i], volumeError))
		for j := i; j < 3; j++ {
			secondError := new(big.Rat).Mul(new(big.Rat).Mul(extent[i], extent[j]), volumeError)
			secondIV[i][j] = proofbound.IntervalWiden(proofbound.PointInterval(second[i][j]), secondError)
		}
	}

	var center [3]proofbound.RatInterval
	var central [3][3]proofbound.RatInterval
	for i, origin := range []*big.Rat{proofarith.FloatRat(anchor.X), proofarith.FloatRat(anchor.Y), proofarith.FloatRat(anchor.Z)} {
		offset, _ := proofbound.IntervalQuo(firstIV[i], volumeIV)
		center[i] = proofbound.IntervalAdd(proofbound.PointInterval(origin), offset)
		for j := i; j < 3; j++ {
			shift, _ := proofbound.IntervalQuo(proofbound.IntervalMul(firstIV[i], firstIV[j]), volumeIV)
			central[i][j] = proofbound.IntervalSub(secondIV[i][j], shift)
		}
	}
	trace := proofbound.IntervalAdd(proofbound.IntervalAdd(central[0][0], central[1][1]), central[2][2])
	return MeshIntervals{Volume: volumeIV, Center: center, Central: central, Trace: trace}, nil
}

// meshMassExtent bounds |x_i - O_i| per axis for both the held mesh and the
// denoted solid. Bound widens each true coordinate from its held extreme;
// the exact rational arithmetic introduces no new rounding allowance.
func meshMassExtent(box MeshBounds, anchor r3.Vec, maxMesh [3]*big.Rat) ([3]*big.Rat, error) {
	var extent [3]*big.Rat
	allow := box.Bound.Base()
	if box.Bound.Kind() != units.Length || proofbound.IsNonFinite(allow) || allow < 0 ||
		!proofbound.FiniteVec(box.Min) || !proofbound.FiniteVec(box.Max) {
		return extent, fmt.Errorf("%w: mesh mass has no finite spatial bound", decaderr.ErrUnsupported)
	}
	ends := [3][3]float64{
		{box.Min.X, box.Max.X, anchor.X},
		{box.Min.Y, box.Max.Y, anchor.Y},
		{box.Min.Z, box.Max.Z, anchor.Z},
	}
	for axis, end := range ends {
		lo := new(big.Rat).Abs(new(big.Rat).Sub(proofarith.FloatRat(end[0]), proofarith.FloatRat(end[2])))
		hi := new(big.Rat).Abs(new(big.Rat).Sub(proofarith.FloatRat(end[1]), proofarith.FloatRat(end[2])))
		if hi.Cmp(lo) > 0 {
			lo = hi
		}
		lo.Add(lo, proofarith.FloatRat(allow))
		if maxMesh[axis].Cmp(lo) > 0 {
			lo = maxMesh[axis]
		}
		extent[axis] = lo
	}
	return extent, nil
}

// NonNegativeFinite reports whether a nonnegative displacement is finite.
func NonNegativeFinite(value float64) bool {
	return !proofbound.IsNonFinite(value) && value >= 0
}

// MeshReadingsPositive proves the published mass and the published inertia tensor positive definite, given each
// reading's absolute rounding bound. A tensor entry is the exact value rounded once, so the exact tensor is the
// published one plus a symmetric error E with |E_ij| <= bound_ij. Every eigenvalue of E is at most its Frobenius norm
// F in magnitude, so the exact tensor is positive definite whenever the published tensor less F times the identity is,
// which Sylvester's criterion (all three leading principal minors positive) decides in exact rationals. The test is
// rotation-invariant: a diagonal-dominance test is not, and refuses a turned solid whose principal moments differ by
// more than about a factor of two although its inertia is clearly positive definite.
func MeshReadingsPositive(mass proofbound.BoundedScalar, diagonal, off [3]proofbound.BoundedScalar) bool {
	if mass.Value <= mass.Bound {
		return false
	}
	// off is ordered xy, xz, yz.
	var a [3][3]*big.Rat
	var errSquares big.Rat
	addSquare := func(bound float64, times int64) {
		b := proofarith.FloatRat(bound)
		b.Mul(b, b)
		errSquares.Add(&errSquares, b.Mul(b, big.NewRat(times, 1)))
	}
	pairs := [3][2]int{{0, 1}, {0, 2}, {1, 2}}
	for i, v := range diagonal {
		a[i][i] = proofarith.FloatRat(v.Value)
		addSquare(v.Bound, 1)
	}
	for k, v := range off {
		i, j := pairs[k][0], pairs[k][1]
		a[i][j] = proofarith.FloatRat(v.Value)
		a[j][i] = a[i][j]
		addSquare(v.Bound, 2)
	}
	margin := ratSqrtCeil(&errSquares)
	for i := range 3 {
		a[i][i] = new(big.Rat).Sub(a[i][i], margin)
	}
	// Sylvester: a00 > 0, the 2x2 minor > 0 and the 3x3 determinant > 0.
	if a[0][0].Sign() <= 0 {
		return false
	}
	cross := func(p, q, r, s *big.Rat) *big.Rat { // p*q - r*s
		return new(big.Rat).Sub(new(big.Rat).Mul(p, q), new(big.Rat).Mul(r, s))
	}
	minor2 := cross(a[0][0], a[1][1], a[0][1], a[0][1])
	if minor2.Sign() <= 0 {
		return false
	}
	det := new(big.Rat).Mul(a[0][0], cross(a[1][1], a[2][2], a[1][2], a[1][2]))
	det.Sub(det, new(big.Rat).Mul(a[0][1], cross(a[0][1], a[2][2], a[1][2], a[0][2])))
	det.Add(det, new(big.Rat).Mul(a[0][2], cross(a[0][1], a[1][2], a[1][1], a[0][2])))
	return det.Sign() > 0
}

// ratSqrtCeil returns a rational at least the square root of the nonnegative x.
func ratSqrtCeil(x *big.Rat) *big.Rat {
	if x.Sign() == 0 {
		return new(big.Rat)
	}
	// sqrt(n/d) = sqrt(n*d)/d, and isqrt+1 exceeds the real root.
	root := new(big.Int).Sqrt(new(big.Int).Mul(x.Num(), x.Denom()))
	root.Add(root, big.NewInt(1))
	return new(big.Rat).SetFrac(root, new(big.Int).Set(x.Denom()))
}
