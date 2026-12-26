package revolveshell

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
)

// BuildRevolvedSectionRing meshes every authenticated meridian span except
// the axial span and the root-face intervals replaced by admitted sectors.
// The returned bound includes circular chording and held trig arithmetic.
// A caller may refine angles and retry when the bound exceeds its allowance.
//
// A +X certificate places each vertex at (U, V·cos, V·sin). A general one
// places it with the blank Revolve's own lift and charges the exact
// SweptPointGap of every vertex instead (ringLiftAbout); its radii are the
// plane-scaled R/|A|↓ (agent-docs/revolve-axis-design.md §5.7).
func BuildRevolvedSectionRing(mesh *facetedrecord.JoinedMesh, section facetedrecord.RevolveSectionCertificate,
	angles []float64, sectors [][2]float64, maxSag float64) (facetedrecord.RevolvedSectionRing, float64, error) {
	ring, charge, err := buildRevolvedSectionRing(mesh, section, angles, sectors, maxSag, false)
	return ring, charge.sag, err
}

// ringCharge bounds how far a ring's facets lie from the Revolve. sag holds for
// every point. volume holds every point where the Revolve and the solid with
// exact stations on the same angles differ, whose sections across the axis have
// polygons for circles, and round is the largest rounding of a vertex. A general ring has no certified scale for
// that volume, so its volume is zero and its round is the whole sag.
type ringCharge struct{ sag, round, volume float64 }

// buildRevolvedSectionRing is BuildRevolvedSectionRing, except that with seamed
// set each ring numbers its vertices from the station at the angle zero, so an
// untouched closed rim starts at the Revolve's seam when angles holds it.
func buildRevolvedSectionRing(mesh *facetedrecord.JoinedMesh, section facetedrecord.RevolveSectionCertificate,
	angles []float64, sectors [][2]float64, maxSag float64,
	seamed bool) (facetedrecord.RevolvedSectionRing, ringCharge, error) {
	var empty facetedrecord.RevolvedSectionRing
	var none ringCharge
	spans := section.Spans
	if mesh == nil || len(spans) < 4 || len(angles) < 3 ||
		section.AxisSpan < 0 || section.AxisSpan >= len(spans) ||
		section.RootSpan < 0 || section.RootSpan >= len(spans) ||
		section.RootSpan == section.AxisSpan ||
		maxSag <= 0 || proofbound.IsNonFinite(maxSag) {
		return empty, none, fmt.Errorf("%w: revolved section ring has invalid inputs", decaderr.ErrUnsupported)
	}
	stations, ok := sectionStations(section)
	if !ok {
		return empty, none, fmt.Errorf("%w: revolved section has no radius bound", decaderr.ErrUnsupported)
	}
	next := func(i int) sectionStation { return stations[(i+1)%len(stations)] }
	if !stations[section.AxisSpan].onAxis || !next(section.AxisSpan).onAxis ||
		stations[section.RootSpan].onAxis || stations[section.RootSpan].negative ||
		next(section.RootSpan).onAxis || next(section.RootSpan).negative {
		return empty, none, fmt.Errorf("%w: revolved section has no finite root ring", decaderr.ErrUnsupported)
	}
	for i, span := range spans {
		if span.End != spans[(i+1)%len(spans)].Start ||
			stations[i].negative || proofbound.IsNonFinite(span.Start.U) ||
			proofbound.IsNonFinite(span.Start.V) {
			return empty, none, fmt.Errorf("%w: revolved section walk is incomplete", decaderr.ErrUnsupported)
		}
	}
	var general ringLiftAbout
	if section.General != nil {
		if general, ok = newRingLiftAbout(section); !ok {
			return empty, none, fmt.Errorf("%w: revolved section lost its Revolve record", decaderr.ErrUnsupported)
		}
	}
	for i, angle := range angles {
		if proofbound.IsNonFinite(angle) || (i != 0 && !(angles[i-1] < angle)) {
			return empty, none, fmt.Errorf("%w: revolved ring angles are unordered", decaderr.ErrUnsupported)
		}
	}
	span := new(big.Rat).Sub(proofarith.FloatRat(angles[len(angles)-1]),
		proofarith.FloatRat(angles[0]))
	if span.Cmp(proofbound.TwoPiInterval().Lo) >= 0 {
		return empty, none, fmt.Errorf("%w: revolved ring covers more than one turn", decaderr.ErrUnsupported)
	}
	startVerts, startTris := len(mesh.Verts), len(mesh.Tris)
	startSources, startGroups := len(mesh.Src), len(mesh.Groups)
	complete := false
	defer func() {
		if !complete {
			mesh.Verts = mesh.Verts[:startVerts]
			mesh.Tris = mesh.Tris[:startTris]
			mesh.Src = mesh.Src[:startSources]
			mesh.Groups = mesh.Groups[:startGroups]
		}
	}()

	ring := facetedrecord.RevolvedSectionRing{Angles: append([]float64(nil), angles...),
		Rings: make([][]int, len(spans)), Seamed: seamed}
	first := ring.FirstStation()
	cosHeld, sinHeld := make([]float64, len(angles)), make([]float64, len(angles))
	cosIv, sinIv := make([]proofbound.RatInterval, len(angles)),
		make([]proofbound.RatInterval, len(angles))
	for i, angle := range angles {
		var ok bool
		sinIv[i], cosIv[i], ok = proofbound.RadSinCosInterval(proofarith.FloatRat(angle))
		if !ok {
			return empty, none, fmt.Errorf("%w: revolved ring angle has no trigonometric bound", decaderr.ErrUnsupported)
		}
		cosHeld[i], sinHeld[i] = math.Cos(angle), math.Sin(angle)
	}
	maxRadius, maxRound := 0.0, 0.0
	var err error
	for i, span := range spans {
		p := span.Start
		if section.General != nil {
			if maxRound, err = generalRingVertices(mesh, &ring, i, p, stations[i], general,
				angles, sinIv, cosIv, maxRound); err != nil {
				return empty, none, err
			}
			if !stations[i].onAxis {
				maxRadius = max(maxRadius, stations[i].radius)
			}
			continue
		}
		if p.V == 0 {
			ring.Rings[i] = []int{len(mesh.Verts)}
			mesh.Verts = append(mesh.Verts, r3.Vec{X: p.U})
			continue
		}
		maxRadius = max(maxRadius, p.V)
		ring.Rings[i] = make([]int, len(angles))
		radius := proofarith.FloatRat(p.V)
		for k := range angles {
			j := (first + k) % len(angles)
			held := r3.Vec{X: p.U, Y: p.V * cosHeld[j], Z: p.V * sinHeld[j]}
			if !proofbound.FiniteVec(held) {
				return empty, none, fmt.Errorf("%w: revolved ring vertex is non-finite", decaderr.ErrUnsupported)
			}
			yError := proofbound.IntervalFloatError(proofbound.IntervalScale(cosIv[j], radius), held.Y)
			zError := proofbound.IntervalFloatError(proofbound.IntervalScale(sinIv[j], radius), held.Z)
			maxRound = max(maxRound, proofbound.Radius3D(max(yError, zError)))
			ring.Rings[i][j] = len(mesh.Verts)
			mesh.Verts = append(mesh.Verts, held)
		}
	}
	if maxRadius <= 0 {
		return empty, none, fmt.Errorf("%w: revolved section has no radial span", decaderr.ErrUnsupported)
	}

	groupForSpan := make([]int, len(spans))
	for i, span := range spans {
		groupForSpan[i] = -1
		if i == section.AxisSpan {
			continue
		}
		if span.Face == nil || len(span.Origins) == 0 {
			return empty, none, fmt.Errorf("%w: revolved section face is missing", decaderr.ErrUnsupported)
		}
		_, planar := span.Face.Surface.(surfacegeom.Plane)
		groupForSpan[i] = len(mesh.Groups)
		mesh.Groups = append(mesh.Groups, facetedrecord.Group{
			Origins: append([]provenance.Ref(nil), span.Origins...),
			Surface: span.Face.Surface, Denoted: span.Face.Denoted,
			Reversed: span.Face.Reversed, Planar: planar,
		})
	}
	ring.Groups = groupForSpan

	maxStep, cubes := 0.0, 0.0
	for j := range angles {
		k := (j + 1) % len(angles)
		step := new(big.Rat)
		if k == 0 {
			step.Add(proofbound.TwoPiInterval().Hi,
				new(big.Rat).Sub(proofarith.FloatRat(angles[0]), proofarith.FloatRat(angles[j])))
		} else {
			step.Sub(proofarith.FloatRat(angles[k]), proofarith.FloatRat(angles[j]))
		}
		stepUp := proofbound.RatFloatUp(step)
		if step.Sign() <= 0 || proofbound.IsNonFinite(stepUp) {
			return empty, none, fmt.Errorf("%w: revolved ring has an invalid interval", decaderr.ErrUnsupported)
		}
		maxStep = max(maxStep, stepUp)
		cubes = proofbound.AbsSumUpper(cubes, proofbound.ProductUpper(stepUp, proofbound.ProductUpper(stepUp, stepUp)))
		for i := range spans {
			if i == section.AxisSpan {
				continue
			}
			if i == section.RootSpan && k != 0 && sectionSectorCovered(angles[j], angles[k], sectors) {
				continue
			}
			a, b := ring.Vertex(i, j), ring.Vertex((i+1)%len(spans), j)
			c, d := ring.Vertex((i+1)%len(spans), k), ring.Vertex(i, k)
			group := groupForSpan[i]
			switch {
			case stations[i].onAxis:
				mesh.Add([3]int{a, b, c}, group)
			case next(i).onAxis:
				mesh.Add([3]int{a, b, d}, group)
			default:
				mesh.Add([3]int{a, b, c}, group)
				mesh.Add([3]int{a, c, d}, group)
			}
		}
	}
	sag := proofbound.AbsSumUpper(proofbound.ProductUpper(maxRadius,
		proofbound.ProductUpper(maxStep, maxStep)/8), maxRound)
	if proofbound.IsNonFinite(sag) || sag > maxSag {
		return empty, none, fmt.Errorf("%w: revolved ring exceeds its chord allowance", decaderr.ErrUnsupported)
	}
	charge := ringCharge{sag: sag, round: sag}
	if section.General == nil {
		charge.round = maxRound
		charge.volume = ringDeficit(spans, cubes)
	}
	complete = true
	return ring, charge, nil
}

// ringDeficit bounds the volume between a Revolve about +X and its polygonal
// solid, over all spans: a groove's polygons leave material the Revolve lacks.
// cubes is the sum of the cubed angle steps.
func ringDeficit(spans []facetedrecord.RevolveSectionSpan, cubes float64) float64 {
	volume := 0.0
	for _, span := range spans {
		// The circle of radius r exceeds the chords by r²(t - sin t)/2 <= r²t³/12
		// for each step t, and r² has the mean (a²+ab+b²)/3 along a frustum.
		run := math.Abs(span.End.U - span.Start.U)
		a, b := span.Start.V, span.End.V
		squares := proofbound.AbsSumUpper(proofbound.ProductUpper(a, a), proofbound.ProductUpper(a, b), proofbound.ProductUpper(b, b))
		volume = proofbound.AbsSumUpper(volume, proofbound.DivUpper(proofbound.ProductUpper(
			proofbound.ProductUpper(squares, cubes), proofbound.UpRound(run)), 36))
	}
	return volume
}

// generalRingVertices appends span i's ring vertices for a general
// certificate: one axis vertex when p lies on the axis, else one vertex per
// angle. It returns maxRound raised to every vertex's SweptPointGap.
func generalRingVertices(mesh *facetedrecord.JoinedMesh, ring *facetedrecord.RevolvedSectionRing, i int,
	p sectionrecord.Point2, station sectionStation, lift ringLiftAbout, angles []float64,
	sinIv, cosIv []proofbound.RatInterval, maxRound float64) (float64, error) {
	count, first := len(angles), ring.FirstStation()
	if station.onAxis {
		count, first = 1, 0
	}
	ring.Rings[i] = make([]int, count)
	for k := range count {
		j := (first + k) % count
		held, gap := lift.vertex(p, station.onAxis, angles[j], sinIv[j], cosIv[j])
		if !proofbound.FiniteVec(held) || proofbound.IsNonFinite(gap) {
			return 0, fmt.Errorf("%w: revolved ring vertex is non-finite", decaderr.ErrUnsupported)
		}
		maxRound = max(maxRound, gap)
		ring.Rings[i][j] = len(mesh.Verts)
		mesh.Verts = append(mesh.Verts, held)
	}
	return maxRound, nil
}

func sectionSectorCovered(lo, hi float64, sectors [][2]float64) bool {
	for _, sector := range sectors {
		if lo >= sector[0] && hi <= sector[1] {
			return true
		}
	}
	return false
}
