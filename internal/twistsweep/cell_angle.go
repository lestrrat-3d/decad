package twistsweep

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// cellAngleMargin keeps a cell's turn clear of its limit by far more than the
// rounding of the held station vertices.
const cellAngleMargin = 15.0 / 16

// maxTwistCellAngle is the largest turn, in radians and at most one, of one
// Loft cell of a twisted sweep of profile whose faces cannot cross
// (agent-docs/sweep-design.md §17.6). The turn has the sign of theta. It reads
// the chord polygon the Loft stations, so it sees the Loft's own vertex order
// and therefore its wall diagonals.
//
// It is a construction rule read from the section: nothing built is checked.
// poll, when non-nil, stops the walks made ahead once the build is cancelled.
func maxTwistCellAngle(profile profileRecord, plane planeRecord,
	recordArea, theta float64, poll func() error) (float64, error) {
	// Pairing needs two distinct section planes; the chord points it returns
	// are plane-local, so which second plane it is does not matter.
	far := plane
	far.Origin.Z++
	work0, work1 := freeform.NewFreeformWork(), freeform.NewFreeformWork()
	offsets, walks0, walks1, target, err := loftmesh.ValidateLoftRecords(profile, profile,
		plane, far, nil, [2]float64{recordArea, recordArea}, work0, work1, poll)
	if err != nil {
		return 0, err
	}
	pairs, _, _, _, err := loftmesh.PairRecords(profile, profile, offsets, walks0, walks1, //nolint:dogsled // only the loop pairs are read
		target, work0, work1, poll)
	if err != nil {
		return 0, err
	}
	if len(pairs) != 1 {
		return 0, fmt.Errorf(`%w: a twisted section has one loop`, decaderr.ErrUnsupported)
	}
	limit, ok := cellAngleLimit(pairs[0].V, theta)
	if !ok {
		return 0, fmt.Errorf(`%w: the twisted section has no cell-angle limit`, decaderr.ErrUnsupported)
	}
	return limit, nil
}

// leastTwistCells is the fewest equal cells of a twist through angleUpper
// radians that each turn at most cellLimit. It refuses a count above the
// station or facet-pair ceiling.
func leastTwistCells(poly TwistPolygon, angleUpper, cellLimit float64) (int, error) {
	for cells := 2; cells <= maxStationedTwistCells; cells++ {
		if proofbound.DivUpper(angleUpper, float64(cells)) > cellLimit {
			continue
		}
		if err := stationedTwistFitsWork(poly, cells); err != nil {
			return 0, err
		}
		return cells, nil
	}
	return 0, fmt.Errorf(`%w: this twisted section needs more than %d cells to keep its faces from crossing`,
		decaderr.ErrUnsupported, maxStationedTwistCells)
}

// cellAngleLimit is maxTwistCellAngle over the station polygon itself. With g
// the polygon's area centroid, a cell whose wall triangles are
// (V[j], V[j+1], W[j+1]) and (V[j], W[j+1], W[j]) has simple horizontal slices
// while its turn a keeps both cross(V[j]-g, R(a)e) and cross(R(a)(V[j+1]-g), e)
// on the polygon's own side for every edge e = V[j+1]-V[j].
func cellAngleLimit(points []sectionrecord.Point2, theta float64) (float64, bool) {
	if len(points) < 3 {
		return 0, false
	}
	// Moments are taken about the first point to keep the products small.
	o := points[0]
	area2, mu, mv := 0.0, 0.0, 0.0
	for i, p := range points {
		q := points[(i+1)%len(points)]
		pu, pv, qu, qv := p.U-o.U, p.V-o.V, q.U-o.U, q.V-o.V
		c := pu*qv - qu*pv
		area2 += c
		mu += (pu + qu) * c
		mv += (pv + qv) * c
	}
	if area2 == 0 {
		return 0, false
	}
	gu, gv := o.U+mu/(3*area2), o.V+mv/(3*area2)
	// Mirroring a clockwise polygon reverses the turn and keeps the dot
	// products.
	orientation := math.Copysign(1, area2)
	sense := orientation * math.Copysign(1, theta)
	limit := 1.0
	for i, p := range points {
		q := points[(i+1)%len(points)]
		eu, ev := q.U-p.U, q.V-p.V
		pu, pv := p.U-gu, p.V-gv
		c := orientation * (pu*ev - pv*eu)
		if !(c > 0) {
			return 0, false
		}
		start := math.Atan2(c, -sense*(pu*eu+pv*ev))
		end := math.Atan2(c, sense*((q.U-gu)*eu+(q.V-gv)*ev))
		limit = min(limit, cellAngleMargin*start, cellAngleMargin*end)
	}
	return limit, limit > 0
}
