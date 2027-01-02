package capband

import (
	"math"
	"runtime"
	"sync"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// BandMassInput holds the root payload's recorded and built readings for one
// cap band. The root adapter authenticates the loop areas and contour before
// the volume and first-moment integrals read them.
type BandMassInput struct {
	Loop, CapBoundary sectionrecord.LoopRecord
	Patches           []Patch
	CapLevel          proofbound.BoundedScalar
	SideLevel         proofbound.BoundedScalar
	SideArea          proofbound.BoundedScalar
	CapArea           proofbound.BoundedScalar
	MaterialSign      float64
	Orientation       float64
	Delta             float64
	LevelDelta        float64
	Closure           Closure
	// Areas, when set, holds AreaOf of every patch in Patches' order, so that
	// BandVolume and BandMoment read each patch's area once between them.
	Areas []proofbound.BoundedScalar
	// Moments, when set, shares patch moment work between a build's bands.
	Moments *MomentMemo
}

// PatchAreas is AreaOf of every patch, in order.
func PatchAreas(patches []Patch) []proofbound.BoundedScalar {
	out := make([]proofbound.BoundedScalar, len(patches))
	for i, g := range patches {
		pa, pb := AreaOf(g)
		out[i] = proofbound.MeasuredScalar(pa, pb)
	}
	return out
}

// areas is the patches' areas, computed where the caller did not set them.
func (in BandMassInput) areas() []proofbound.BoundedScalar {
	if in.Areas != nil {
		return in.Areas
	}
	return PatchAreas(in.Patches)
}

// LevelVolume bounds the volume moved by the side level's displacement. The
// offset sections nest, so only columns through the larger section area can
// change where they leave the band toward the cap.
func LevelVolume(in BandMassInput) float64 {
	if in.LevelDelta <= 0 {
		return 0
	}
	areaMax := math.Max(proofbound.AbsSumUpper(in.SideArea.Value, in.SideArea.Bound),
		proofbound.AbsSumUpper(in.CapArea.Value, in.CapArea.Bound))
	return proofbound.ProductUpper(areaMax, in.LevelDelta)
}

// sweepArea returns the area that SweptVolumeAllow and SweptMomentAllow multiply by Delta, so that the product bounds the
// volume swept while the cap's contour moves from the held C0 to the denoted C1. patchArea sums the patches' areas.
//
// The side level moves first, with the held contour (LevelVolume), so the contour moves at the denoted levels, H apart.
// Move C along the straight lines between matching points, each at most Delta long and in the cap's plane. The two disks
// then sweep nothing. A patch P(u, t) = (1−t)·S(u) + t·C(u) moves at t·v, with v in that plane and |v| ≤ Delta. Of its
// ruling P_t only the height H counts against v and P_u, which both lie in the plane, so it sweeps at most
//
//	Delta·H·∬ t·|P_u|,  P_u = (1−t)·S' + t·C'.
//
// At the start H·∬|P_u| is at most the area of the patch with the held contour at the denoted levels, which the patch's
// own bound covers (BandLevelAreaAllow). After a share s of the way P_u differs from that by at most s·t·|C1'−C0'|, which
// adds at most Delta·H/6·∫|C1'−C0'|. That integral is at most 2·Delta for a line. An arc of radius R ≥ 4·Delta changes its
// length by at most 6π·Delta and its direction by at most π·Delta/R over at most 2πR of length
// (SectionDisplacementLength), together under 13π·Delta. Two arcs of radii under 6·Delta and 4·Delta are shorter than
// 20π·Delta together. So each patch adds 20π/6·Delta·H, and 20π/6 < 10.5.
//
// H is bounded by the held difference plus LevelDelta. The difference alone says nothing about H: it can round to zero.
func sweepArea(in BandMassInput, patchArea proofbound.BoundedScalar) float64 {
	area := proofbound.AbsSumUpper(patchArea.Value, patchArea.Bound, in.CapArea.Value, in.CapArea.Bound)
	if in.Delta <= 0 {
		return area
	}
	gap := proofbound.BoundedSub(in.CapLevel, in.SideLevel)
	height := proofbound.AbsSumUpper(gap.Value, gap.Bound, in.LevelDelta)
	turn := proofbound.ProductUpper(proofbound.ProductUpper(10.5*float64(len(in.Patches)), in.Delta), height)
	return proofbound.AbsSumUpper(area, turn)
}

// BandVolume integrates the band's two flat closing disks and its patches.
// Each term keeps its own bound before cancellation. The cap contour's
// displacement and the side level's displacement are charged once after the
// flux sum; closure slivers are charged before the divergence division.
func BandVolume(in BandMassInput, work *freeform.FreeformWork) (proofbound.BoundedScalar, error) {
	fluxTotal := proofbound.BoundedAdd(
		proofbound.BoundedMul(
			proofbound.MeasuredScalar(in.CapLevel.Value*(-in.MaterialSign), in.CapLevel.Bound), in.CapArea),
		proofbound.BoundedMul(
			proofbound.MeasuredScalar(in.SideLevel.Value*in.MaterialSign, in.CapLevel.Bound), in.SideArea),
	)
	patchAreaTotal := proofbound.BoundedScalar{}
	areas := in.areas()
	for i, g := range in.Patches {
		f := RawFlux(g)
		fluxTotal = proofbound.BoundedAdd(fluxTotal,
			proofbound.MeasuredScalar(-in.MaterialSign*in.Orientation*f.Value, f.Bound))
		patchAreaTotal = proofbound.BoundedAdd(patchAreaTotal, areas[i])
	}
	if !in.Closure.Zero() {
		pointUpper, err := PointUpper(in.Loop, in.CapBoundary, in.Delta, in.Closure,
			in.SideLevel, in.CapLevel, work)
		if err != nil {
			return proofbound.BoundedScalar{}, err
		}
		fluxTotal.Bound = proofbound.AbsSumUpper(fluxTotal.Bound, in.Closure.FluxAllow(pointUpper,
			proofbound.AbsSumUpper(in.SideLevel.Value, in.SideLevel.Bound),
			proofbound.AbsSumUpper(in.CapLevel.Value, in.CapLevel.Bound)))
	}
	result := proofbound.BoundedQuotient(fluxTotal.Value, fluxTotal.Bound, 3, 0)
	result.Bound = proofbound.AbsSumUpper(result.Bound, proofbound.SweptVolumeAllow(in.Delta, sweepArea(in, patchAreaTotal)))
	result.Bound = proofbound.AbsSumUpper(result.Bound, LevelVolume(in))
	return result, nil
}

// BandMoment integrates the first moment of the same closed band as BandVolume.
// The two flat disks contribute only to the axial moment. Patch terms use
// the same orientation correction as the volume flux. The contour, locus,
// level and closure allowances are composed once per band.
func BandMoment(in BandMassInput, work *freeform.FreeformWork) (
	proofbound.BoundedScalar, proofbound.BoundedScalar, proofbound.BoundedScalar, error,
) {
	half := proofbound.ExactScalar(0.5)
	capZTerm := proofbound.BoundedMul(
		proofbound.BoundedMul(proofbound.BoundedMul(in.CapLevel, in.CapLevel), half),
		proofbound.BoundedMul(proofbound.ExactScalar(-in.MaterialSign), in.CapArea))
	sideZTerm := proofbound.BoundedMul(
		proofbound.BoundedMul(proofbound.BoundedMul(in.SideLevel, in.SideLevel), half),
		proofbound.BoundedMul(proofbound.ExactScalar(in.MaterialSign), in.SideArea))
	muTotal := proofbound.BoundedScalar{}
	mvTotal := proofbound.BoundedScalar{}
	mzTotal := proofbound.BoundedAdd(capZTerm, sideZTerm)

	patchAreaTotal := proofbound.BoundedScalar{}
	locusVolume, locusRadialGap := 0.0, 0.0
	fluxes := patchMomentFluxes(in.Patches, in.Moments)
	areas := in.areas()
	for i, g := range in.Patches {
		pmu, pmv, pmz := fluxes[i][0], fluxes[i][1], fluxes[i][2]
		sign := -in.MaterialSign * in.Orientation
		muTotal = proofbound.BoundedAdd(muTotal, proofbound.MeasuredScalar(sign*pmu.Value, pmu.Bound))
		mvTotal = proofbound.BoundedAdd(mvTotal, proofbound.MeasuredScalar(sign*pmv.Value, pmv.Bound))
		mzTotal = proofbound.BoundedAdd(mzTotal, proofbound.MeasuredScalar(sign*pmz.Value, pmz.Bound))
		patchAreaTotal = proofbound.BoundedAdd(patchAreaTotal, areas[i])
		vol, gap := ChordLocusVolume(g)
		locusVolume = proofbound.AbsSumUpper(locusVolume, vol)
		locusRadialGap = math.Max(locusRadialGap, gap)
	}

	levelVolume := LevelVolume(in)
	if in.Delta > 0 || locusVolume > 0 || levelVolume > 0 {
		coordUpper, err := CoordUpper(in.Loop, in.CapBoundary, in.Delta,
			in.SideLevel, in.CapLevel, work)
		if err != nil {
			return proofbound.BoundedScalar{}, proofbound.BoundedScalar{}, proofbound.BoundedScalar{}, err
		}
		allow := proofbound.SweptMomentAllow(in.Delta, sweepArea(in, patchAreaTotal), coordUpper)
		if locusVolume > 0 {
			locusReach := proofbound.AbsSumUpper(coordUpper, locusRadialGap)
			allow = proofbound.AbsSumUpper(allow, proofbound.ProductUpper(locusVolume, locusReach))
		}
		allow = proofbound.AbsSumUpper(allow, proofbound.ProductUpper(levelVolume, coordUpper))
		muTotal.Bound = proofbound.AbsSumUpper(muTotal.Bound, allow)
		mvTotal.Bound = proofbound.AbsSumUpper(mvTotal.Bound, allow)
		mzTotal.Bound = proofbound.AbsSumUpper(mzTotal.Bound, allow)
	}
	if !in.Closure.Zero() {
		pointUpper, err := PointUpper(in.Loop, in.CapBoundary, in.Delta, in.Closure,
			in.SideLevel, in.CapLevel, work)
		if err != nil {
			return proofbound.BoundedScalar{}, proofbound.BoundedScalar{}, proofbound.BoundedScalar{}, err
		}
		inPlane, axial := in.Closure.MomentAllow(pointUpper,
			proofbound.AbsSumUpper(in.SideLevel.Value, in.SideLevel.Bound),
			proofbound.AbsSumUpper(in.CapLevel.Value, in.CapLevel.Bound))
		muTotal.Bound = proofbound.AbsSumUpper(muTotal.Bound, inPlane)
		mvTotal.Bound = proofbound.AbsSumUpper(mvTotal.Bound, inPlane)
		mzTotal.Bound = proofbound.AbsSumUpper(mzTotal.Bound, axial)
	}
	return muTotal, mvTotal, mzTotal, nil
}

// patchMomentFluxes evaluates independent patch integrals in parallel, then
// returns them in patch order so BandMoment's bounded sums keep their order.
func patchMomentFluxes(patches []Patch, memo *MomentMemo) [][3]proofbound.BoundedScalar {
	fluxes := make([][3]proofbound.BoundedScalar, len(patches))
	workers := min(runtime.GOMAXPROCS(0), len(patches))
	if len(patches) < 32 || workers < 2 {
		for i, g := range patches {
			fluxes[i][0], fluxes[i][1], fluxes[i][2] = patchFirstMomentFlux(g, memo)
		}
		return fluxes
	}
	var wg sync.WaitGroup
	wg.Add(workers)
	for worker := range workers {
		go func() {
			defer wg.Done()
			for i := worker; i < len(patches); i += workers {
				fluxes[i][0], fluxes[i][1], fluxes[i][2] = patchFirstMomentFlux(patches[i], memo)
			}
		}()
	}
	wg.Wait()
	return fluxes
}

// CentroidGeometryBound bounds a centroid's distance from an estimate by the
// farthest of the box's eight corners, then adds the box's displacement. The
// distance is convex, so its maximum over the box is attained at a corner.
func CentroidGeometryBound(estimate r3.Vec, bounds measurement.Box) float64 {
	xs := [2]float64{bounds.Min.X, bounds.Max.X}
	ys := [2]float64{bounds.Min.Y, bounds.Max.Y}
	zs := [2]float64{bounds.Min.Z, bounds.Max.Z}
	reach := 0.0
	for _, x := range xs {
		for _, y := range ys {
			for _, z := range zs {
				dd := r3.NewVec(x, y, z).Sub(estimate).Len()
				if dd > reach {
					reach = dd
				}
			}
		}
	}
	return proofbound.AbsSumUpper(reach, bounds.Bound.Mag())
}
