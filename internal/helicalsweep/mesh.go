package helicalsweep

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

const (
	stationsPerTurn = 96
	ringSize        = 32
)

type heldMesh struct {
	Vertices          []r3.Vec
	Triangles         [][3]int
	SpanGroups        []int
	WallTriangles     int
	StartCapTriangles int
	MaxRound          float64
	Delta             float64
	AreaSlack         float64
	VolSymDiff        float64
}

// buildMesh builds the standard mesh.
func buildMesh(ctx context.Context, rec helicalpath.Record, wire b.RatInterval, place placementMap) (heldMesh, error) {
	return buildMeshAt(ctx, rec, wire, place, standardCounts(rec))
}

// buildMeshAt allocates each span junction once. All side cells share the same
// circumference step as the terminal cap fans.
func buildMeshAt(ctx context.Context, rec helicalpath.Record, wire b.RatInterval, place placementMap, at meshCounts) (heldMesh, error) {
	count, ringSize := at.stations, int(at.ring)
	intervals := int(count)
	if rec.Before > 0 {
		intervals++
	}
	if rec.After > 0 {
		intervals++
	}
	out := heldMesh{
		Vertices:   make([]r3.Vec, 0, (intervals+1)*ringSize+2),
		Triangles:  make([][3]int, 0, (intervals+1)*2*ringSize),
		SpanGroups: make([]int, 0, intervals*2*ringSize),
	}
	memo := b.NewTurnTrigMemo()
	sine, cosine := make([]b.RatInterval, ringSize), make([]b.RatInterval, ringSize)
	for j := range ringSize {
		s, c := coil.TurnSinCosMemo(memo, big.NewRat(int64(j), at.ring))
		sine[j], cosine[j] = b.IntervalMul(wire, s), b.IntervalMul(wire, c)
	}
	sines, cosines := newRingTable(sine), newRingTable(cosine)
	addPoint := func(v b.IvVec3) error {
		p, errBound, ok := helicalpath.Held(place.point(v))
		if !ok {
			return fmt.Errorf("%w: a helical sweep mesh vertex has no finite enclosure", decaderr.ErrUnsupported)
		}
		out.Vertices = append(out.Vertices, p)
		out.MaxRound = max(out.MaxRound, errBound)
		return nil
	}
	addRing := func(s helicalpath.Station, span int) error {
		if err := ctx.Err(); err != nil {
			return err
		}
		i := len(out.Vertices)
		radial, across := cosines.products(s.Radial), sines.products(s.Across)
		for j := range ringSize {
			if err := addPoint(b.IvVec3Add3(s.Center, radial[j], across[j])); err != nil {
				return err
			}
		}
		if i == 0 {
			return nil
		}
		for j := range ringSize {
			a, z := i+j, i+(j+1)%ringSize
			out.Triangles = append(out.Triangles, [3]int{a - ringSize, z - ringSize, z}, [3]int{a - ringSize, z, a})
			out.SpanGroups = append(out.SpanGroups, span, span)
		}
		return nil
	}
	start, end := rec.At(new(big.Rat), memo), rec.At(rec.TotalTurns, memo)
	first, last := start.Tip(-rec.Before), end.Tip(rec.After)
	helixSpan := 0
	if rec.Before > 0 {
		if err := addRing(first, 0); err != nil {
			return heldMesh{}, err
		}
		helixSpan = 1
	}
	for i := int64(0); i <= count; i++ {
		var station helicalpath.Station
		switch i {
		case 0:
			station = start
		case count:
			station = end
		default:
			station = rec.At(coil.Fraction(rec.TotalTurns, i, count), memo)
		}
		span := helixSpan
		if i == 0 {
			span = 0
		}
		if err := addRing(station, span); err != nil {
			return heldMesh{}, err
		}
	}
	if rec.After > 0 {
		if err := addRing(last, helixSpan+1); err != nil {
			return heldMesh{}, err
		}
	}
	out.WallTriangles = len(out.Triangles)
	lastRing := len(out.Vertices) - ringSize
	for _, endCap := range []struct {
		center b.IvVec3
		ring   int
		start  bool
	}{{first.Center, 0, true}, {last.Center, lastRing, false}} {
		center := len(out.Vertices)
		if err := addPoint(endCap.center); err != nil {
			return heldMesh{}, err
		}
		for j := range ringSize {
			a, z := endCap.ring+j, endCap.ring+(j+1)%ringSize
			if endCap.start {
				a, z = z, a
			}
			out.Triangles = append(out.Triangles, [3]int{center, a, z})
		}
		if endCap.start {
			out.StartCapTriangles = len(out.Triangles)
		}
	}
	if place.reversed {
		for i := range out.Triangles {
			out.Triangles[i][1], out.Triangles[i][2] = out.Triangles[i][2], out.Triangles[i][1]
		}
	}
	out.proveMesh(rec, wire, at, place)
	if b.IsNonFinite(out.Delta) || b.IsNonFinite(out.AreaSlack) || b.IsNonFinite(out.VolSymDiff) {
		return heldMesh{}, fmt.Errorf("%w: unrepresentable helical sweep mesh proof", decaderr.ErrUnsupported)
	}
	return out, nil
}

// checkHeld proves the held shell one closed outward shell, free of contact with
// itself. The separation proof already proved the true solid simple, so a held
// crossing is a chording artefact.
func checkHeld(ctx context.Context, mesh *topo.Mesh) error {
	audit, err := facetproof.AuditFacetedMesh(ctx, mesh.Vertices, mesh.Triangles)
	if err != nil {
		return err
	}
	if len(audit.Members) != 1 || audit.CompVol[0].Sign() <= 0 {
		return fmt.Errorf("%w: a held helical sweep must have one outward shell", decaderr.ErrUnsupported)
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return err
	}
	budget := b.NewWorkBudget(ctx)
	if len(mesh.Triangles) > loftmesh.MaxLoftAuditTriangles {
		err = loftmesh.LoftCrossingAuditTiled(budget, mesh.Vertices, mesh.Triangles, maxFineTriangles)
	} else {
		err = loftmesh.LoftCrossingAudit(budget, mesh.Vertices, mesh.Triangles)
	}
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return ctxErr
		}
		return fmt.Errorf("%w: held helical sweep crossing audit: %v", decaderr.ErrUnsupported, err)
	}
	return nil
}

func (m *heldMesh) proveMesh(rec helicalpath.Record, wire b.RatInterval, at meshCounts, place placementMap) {
	twoPi := b.RatFloatUp(b.TwoPiIv.Hi)
	phi := b.IntervalScale(b.TwoPiIv, big.NewRat(1, at.ring))
	vStep := b.RatFloatUp(phi.Hi)
	vRound := b.DivUpper(b.ProductUpper(2, m.MaxRound), b.RatFloatDown(phi.Lo))
	stretch := b.AbsSumUpper(1, place.charge.Stretch)
	a := b.ProductUpper(b.RatFloatUp(wire.Hi), stretch)
	round := b.ProductUpper(2, m.MaxRound)
	capSag := b.ProductUpper(a, b.ProductUpper(vStep, vStep/8))

	// In the oriented (s, φ) cap sector, s runs from 0 to 1. The held
	// map interpolates the center and the same chord as the adjacent wall.
	m.addProof(b.AbsSumUpper(capSag, m.MaxRound), b.ProductUpper(2, twoPi),
		a, a, round, vRound,
		b.AbsSumUpper(capSag, round), b.AbsSumUpper(b.ProductUpper(a, vStep), vRound))

	for _, length := range []float64{rec.Before, rec.After} {
		if length > 0 {
			m.addSideProof(length, length, length, stretch, 0, 0, a, vStep, vRound, twoPi)
		}
	}
	angle := b.IntervalScale(b.TwoPiIv, rec.TotalTurns)
	step := b.IntervalScale(angle, big.NewRat(1, at.stations))
	helixRadius := b.ProductUpper(b.RatFloatUp(rec.Radius.Hi), stretch)
	speed := b.ProductUpper(b.RatFloatUp(rec.Speed.Hi), stretch)
	m.addSideProof(b.RatFloatUp(angle.Hi), b.RatFloatUp(step.Hi), b.RatFloatDown(step.Lo),
		b.AbsSumUpper(speed, a), b.AbsSumUpper(helixRadius, a), a, a, vStep, vRound, twoPi)
}

func (m *heldMesh) addSideProof(width, uStep, uStepLower, uD, uDD, mixed, vD, vStep, vRound, twoPi float64) {
	uRound := b.DivUpper(b.ProductUpper(2, m.MaxRound), uStepLower)
	delta := b.AbsSumUpper(m.MaxRound,
		b.ProductUpper(uDD, b.ProductUpper(uStep, b.DivUpper(uStep, 8))),
		b.ProductUpper(vD, b.ProductUpper(vStep, vStep/8)),
		b.ProductUpper(mixed, b.ProductUpper(uStep, vStep/4)))
	uError := b.AbsSumUpper(b.ProductUpper(uDD, uStep), b.ProductUpper(mixed, vStep), uRound)
	vError := b.AbsSumUpper(b.ProductUpper(mixed, uStep), b.ProductUpper(vD, vStep), vRound)
	m.addProof(delta, b.ProductUpper(width, twoPi), uD, vD, uRound, vRound, uError, vError)
}

// addProof integrates the upper norms of the cross-product error and the
// absolute Jacobian of the true-to-held linear homotopy. Edge secants of the
// exact-coordinate interpolant share the corresponding derivative bounds.
func (m *heldMesh) addProof(delta, domain, uD, vD, uRound, vRound, uError, vError float64) {
	m.Delta = max(m.Delta, delta)
	heldU, heldV := b.AbsSumUpper(uD, uRound), b.AbsSumUpper(vD, vRound)
	areaErr := b.AbsSumUpper(b.ProductUpper(uError, heldV), b.ProductUpper(uD, vError))
	m.AreaSlack = b.AbsSumUpper(m.AreaSlack, b.ProductUpper(domain, areaErr))
	sweptDensity := b.ProductUpper(delta, b.ProductUpper(heldU, heldV))
	m.VolSymDiff = b.AbsSumUpper(m.VolSymDiff, b.ProductUpper(domain, sweptDensity))
}
