package pointquery

import (
	"context"
	"errors"
	"math"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// PreparedMesh keeps the exact parity projections and index for repeated
// queries against one immutable held mesh.
type PreparedMesh struct {
	verts []r3.Vec
	tris  [][3]int
	mu    sync.Mutex
	// parity is guarded by mu.
	parity *meshbool.ParityMesh
	// distanceMu guards building distance on the first query that needs a distance.
	// The index is read-only after that, so queries read it without distanceMu.
	distanceMu sync.Mutex
	distance   *distanceIndex
}

// NewPreparedMesh prepares reusable query data for one immutable held mesh.
func NewPreparedMesh(verts []r3.Vec, tris [][3]int) *PreparedMesh {
	return &PreparedMesh{verts: verts, tris: tris, parity: meshbool.NewParityMesh(verts, tris)}
}

// Location is the proof result over a verified mesh and its true body.
type Location uint8

const (
	Undecided Location = iota
	Outside
	Inside
	OnBoundary
)

// Locate transfers exact held-mesh parity to the denoted body when its
// boundary and occupied-volume bounds exclude a different answer.
func Locate(ctx context.Context, p r3.Vec, verts []r3.Vec, tris [][3]int,
	boundaryBound, symDiffBound float64) (Location, error) {
	return locate(ctx, p, verts, tris, boundaryBound, symDiffBound, nil, nil, pathSearch{})
}

// LocatePrepared reuses the parity projections and index in prepared across
// repeated queries. Prepared mesh data is immutable, while its lazy parity
// caches are guarded so concurrent queries remain safe.
func LocatePrepared(ctx context.Context, p r3.Vec, prepared *PreparedMesh,
	boundaryBound, symDiffBound float64) (Location, error) {
	if prepared == nil {
		return Undecided, nil
	}
	return locate(ctx, p, prepared.verts, prepared.tris, boundaryBound, symDiffBound, nil, prepared, pathSearch{})
}

// LocatePreparedByPath is LocatePrepared, and where the ball proof cannot decide a point it also looks for a free path
// (escape.go) through the prepared distance index. One lookup at the point finds the directions to try, and the search
// takes at most maxPreparedEscapeScans steps, each one floating-point lookup. A path that arrives is then proven
// ball by ball, exactly where rounded bounds do not reach, which comes on top of both.
// axes are unit directions the path tries both ways, those of the body's own placement; they only steer it.
func LocatePreparedByPath(ctx context.Context, p r3.Vec, prepared *PreparedMesh,
	boundaryBound, symDiffBound float64, axes [3]r3.Vec) (Location, error) {
	if prepared == nil {
		return Undecided, nil
	}
	return locate(ctx, p, prepared.verts, prepared.tris, boundaryBound, symDiffBound, nil, prepared, pathSearch{axes: &axes})
}

// LocateWithDistance reuses an exact held-mesh distance already computed for
// the same point and mesh. Where the ball proof cannot decide a point the
// mesh puts outside, it also tries a free path (escape.go), which a distance
// query needs near a bore of a large body. It tries more directions than LocatePreparedByPath, each with exact distances.
// The caller must pass MeshDistanceSquared's result, or nil to compute it here.
func LocateWithDistance(ctx context.Context, p r3.Vec, prepared *PreparedMesh,
	boundaryBound, symDiffBound float64, distanceSquared *big.Rat) (Location, error) {
	return locate(ctx, p, prepared.verts, prepared.tris, boundaryBound, symDiffBound, distanceSquared, prepared, pathSearch{exact: true})
}

// pathSearch is how locate looks for a free path: not at all, along axes in floating point through the distance index, or
// with exact distances for a point the mesh puts outside.
type pathSearch struct {
	axes  *[3]r3.Vec
	exact bool
}

// cleanDistanceIndex returns the distance index, built on first use, or nil
// when the mesh failed its check and distance queries keep MeshDistanceSquared.
// A build that ctx ends is not kept, and the next call starts it again.
func (m *PreparedMesh) cleanDistanceIndex(ctx context.Context) (*distanceIndex, error) {
	m.distanceMu.Lock()
	defer m.distanceMu.Unlock()
	if m.distance == nil {
		index, err := buildDistanceIndex(ctx, m.verts, m.tris)
		if err != nil {
			return nil, err
		}
		m.distance = index
	}
	if !m.distance.clean {
		return nil, nil //nolint:nilnil // the caller reads every triangle
	}
	return m.distance, nil
}

// distanceSquared is MeshDistanceSquared over the prepared mesh, through its distance index where it has one.
func (m *PreparedMesh) distanceSquared(ctx context.Context, p r3.Vec) (*big.Rat, error) {
	index, err := m.cleanDistanceIndex(ctx)
	if err != nil {
		return nil, err
	}
	if index == nil {
		return MeshDistanceSquared(ctx, p, m.verts, m.tris)
	}
	return index.distanceSquared(ctx, p, m.tris)
}

func locate(ctx context.Context, p r3.Vec, verts []r3.Vec, tris [][3]int,
	boundaryBound, symDiffBound float64, distanceSquared *big.Rat, prepared *PreparedMesh, search pathSearch) (Location, error) {
	if len(tris) == 0 || math.IsNaN(boundaryBound) || math.IsInf(boundaryBound, 0) ||
		math.IsNaN(symDiffBound) || math.IsInf(symDiffBound, 0) ||
		boundaryBound < 0 || symDiffBound < 0 {
		return Undecided, nil
	}
	var inside, onBoundary bool
	var err error
	if prepared == nil {
		subset := make([]int, len(tris))
		for i := range subset {
			subset[i] = i
		}
		inside, onBoundary, err = meshbool.MeshParityContext(ctx, proof.XptOf(p), verts, tris, subset)
	} else {
		// MeshParityAllContext returns what MeshParityPreparedContext returns
		// over every facet, error text included, and may use a parity index.
		prepared.mu.Lock()
		inside, onBoundary, err = meshbool.MeshParityAllContext(ctx, proof.XptOf(p), prepared.parity)
		prepared.mu.Unlock()
	}
	if err != nil && !errors.Is(err, decaderr.ErrBooleanFailed) {
		return Undecided, err
	}
	parityErr := err
	if onBoundary {
		if boundaryBound == 0 {
			return OnBoundary, nil
		}
		return Undecided, nil
	}
	if distanceSquared == nil {
		if prepared != nil {
			distanceSquared, err = prepared.distanceSquared(ctx, p)
		} else {
			distanceSquared, err = MeshDistanceSquared(ctx, p, verts, tris)
		}
		if err != nil {
			return Undecided, err
		}
	}
	if distanceSquared.Sign() == 0 {
		if boundaryBound == 0 {
			return OnBoundary, nil
		}
		return Undecided, nil
	}
	if errors.Is(parityErr, decaderr.ErrBooleanFailed) {
		var resolved bool
		inside, resolved, err = ObliqueParity(ctx, p, verts, tris)
		if err != nil {
			return Undecided, err
		}
		if !resolved {
			return Undecided, nil
		}
	}
	if boundaryBound == 0 && symDiffBound == 0 {
		if inside {
			return Inside, nil
		}
		return Outside, nil
	}
	// Both roundings point downward: SetRat does not exceed the exact squared
	// distance, and Sqrt does not exceed its exact root.
	distance := new(big.Float).SetPrec(256).SetMode(big.ToNegativeInf)
	distance.SetRat(distanceSquared)
	distance.Sqrt(distance)
	lower, _ := distance.Rat(nil)
	radius := new(big.Rat).Sub(lower, proof.FloatRat(boundaryBound))
	if radius.Sign() <= 0 {
		return Undecided, nil
	}
	// A differing answer would make the whole boundary-free ball disagree.
	// Its volume is 4*pi*r^3/3, strictly greater than 4*r^3 since pi > 3.
	ballLowerBound := new(big.Rat).Mul(radius, radius)
	ballLowerBound.Mul(ballLowerBound, radius)
	ballLowerBound.Mul(ballLowerBound, big.NewRat(4, 1))
	if ballLowerBound.Cmp(proof.FloatRat(symDiffBound)) <= 0 {
		// The ball is too small for the body's whole symmetric-difference bound. A free path (escape.go) may still
		// lead a point the held mesh puts outside to the outside of both solids, which reads no volume bound, and one
		// it puts inside to a ball that is large enough.
		if search == (pathSearch{}) || inside && search.exact {
			return Undecided, nil
		}
		if inside {
			deep, err := prepared.reachesDeep(ctx, p, boundaryBound, symDiffBound, distanceSquared, *search.axes)
			if err != nil || !deep {
				return Undecided, err
			}
			return Inside, nil
		}
		var free bool
		if search.exact {
			free, err = prepared.escapeExactly(ctx, p, boundaryBound, distanceSquared)
		} else {
			free, err = prepared.escapeOutside(ctx, p, boundaryBound, distanceSquared, *search.axes)
		}
		if err != nil || !free {
			return Undecided, err
		}
		return Outside, nil
	}
	if inside {
		return Inside, nil
	}
	return Outside, nil
}
