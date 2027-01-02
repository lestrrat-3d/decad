package brepbandmesh

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepfilletmesh"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Motion is the per-vertex displacement from the ideal polyhedron B1
// (agent-docs/tessellation-reach-design.md §7's motion array): the store for every
// vertex, widened by the side level's displacement on a side ring vertex, and
// replaced on a cap contour vertex by its station's gap from the exact
// fraction of the side window plus its rounding and F's level displacement.
func Motion(ctx context.Context, bands []Band, store, round []float64) ([]float64, error) {
	motion := slices.Clone(store)
	budget := proofbound.NewWorkBudget(ctx)
	for bi := range bands {
		bc := &bands[bi]
		if bc.partial != nil {
			bc.partialMotion(motion, store, round)
			continue
		}
		for _, vi := range bc.sideV {
			motion[vi] = math.Max(motion[vi], proofbound.AbsSumUpper(store[vi], bc.sideDelta))
		}
		if err := capblend.CapMotion(ctx, budget, bc.cbp, &bc.lm); err != nil {
			return nil, err
		}
		if bc.fillet != nil {
			bc.fillet.ArcMotion(&bc.lm, bc.face.Delta, bc.band.RadiusDelta())
		}
		for j, vi := range bc.capV {
			motion[vi] = proofbound.AbsSumUpper(bc.lm.CapMotion[j], round[vi], bc.face.Z0Delta)
		}
		if fr := bc.fillet; fr != nil {
			// An interior ring vertex lies within its own interpolation error
			// of the point between its two ends' ideal positions.
			for k := 1; k < fr.Count; k++ {
				for c, vi := range fr.RingV[k] {
					ends := math.Max(motion[fr.RingV[0][c]], motion[fr.RingV[fr.Count][c]])
					motion[vi] = proofbound.AbsSumUpper(ends, fr.Dev[k][c], round[vi])
				}
			}
		}
	}
	return motion, nil
}

func (bc *Band) partialMotion(motion, store, round []float64) {
	if bc.network != nil {
		// A terminal junction's stations are the earlier band's terminal
		// column rings; as this band's side samples they also carry this
		// band's own station bound and its frame's rounding (Part V §7).
		for _, share := range bc.network.sideShares {
			for _, c := range share.cols {
				vi := bc.sideV[c]
				motion[vi] = proofbound.AbsSumUpper(motion[vi],
					proofbound.WalkEndBoundAllow(bc.partial.Columns[c].SideBound), round[vi])
			}
		}
		// A junction station is the owning band's side sample; it keeps that
		// band's motion beside this band's interpolation reading, plus its
		// rounding once more for the second frame (Part V §6).
		shared := map[int]float64{}
		for _, share := range bc.network.shares {
			for k := 1; k < bc.fillet.Count; k++ {
				vi := bc.fillet.RingV[k][share.col]
				shared[vi] = motion[vi]
			}
		}
		bc.fillet.PartialMotion(bc.filletInput(), bc.sideDelta, motion, store, round)
		for vi, before := range shared {
			motion[vi] = proofbound.AbsSumUpper(math.Max(before, motion[vi]), round[vi])
		}
		return
	}
	if bc.fillet != nil {
		bc.fillet.PartialMotion(bc.filletInput(), bc.sideDelta, motion, store, round)
		return
	}
	brepfilletmesh.PartialBoundaryMotion(bc.filletInput(), bc.sideDelta, motion, store)
}

// connectorsProven reports whether every full chamfer band's reflex corners have a proven fan. Motion must have run.
func connectorsProven(bands []Band) bool {
	for bi := range bands {
		if bands[bi].partial == nil && bands[bi].fillet == nil && !capblend.ConnectorsProven(&bands[bi].lm) {
			return false
		}
	}
	return true
}

// cornerCharges is what the near-tangent joins and restated arcs of the full
// chamfer bands add to the occupied-volume proof: the largest distance a
// restated arc moves a vertex, and the volume (capblend.BandCharges). Both are
// zero for bands with neither. Motion must have run, and the admission must
// have passed.
func cornerCharges(budget *proofbound.WorkBudget, bands []Band, bp breprecord.Payload, btopo *breprecord.Topology) (float64, float64, error) {
	shift, volume := 0.0, 0.0
	for bi := range bands {
		bc := &bands[bi]
		if bc.fillet != nil || bc.partial != nil {
			continue
		}
		wall := 0.0
		for _, ui := range bc.sideUse {
			if f := bp.Faces[btopo.Uses[ui].Face]; !f.Planar() {
				wall = math.Max(wall, proofbound.AbsSumUpper(proofbound.UpRound(f.Z1-f.Z0), f.Z0Delta, f.Z1Delta))
			}
		}
		moved, added, err := capblend.BandCharges(budget, bc.cbp, &bc.lm, wall)
		if err != nil {
			return 0, 0, err
		}
		shift, volume = math.Max(shift, moved), proofbound.AbsSumUpper(volume, added)
	}
	return shift, volume, nil
}

// VolumeTerms is the bands' share of the occupied-volume sum. Its first term
// is the circular-segment volume between the chamfer bands the record denotes
// and the ideal chord polyhedron: capblend's ChordVolume over each full
// chamfer band's loop, its reflex corners' apex fans included, with the trimmed wall left to the wall terms of the
// brep tessellator. Motion must have run: the fans' term reads each loop's CapMotion. A fillet strip lies within its patch's stated distance of
// the pipe it chords, so each fillet patch then adds its area (areaUpper)
// times that distance (loop-fillet §7.1).
func VolumeTerms(bands []Band, areaUpper map[*topo.Face]float64) []float64 {
	chordVolume := 0.0
	for bi := range bands {
		bc := &bands[bi]
		if bc.fillet != nil {
			continue
		}
		if bc.partial != nil {
			// Straight cells have no chord-versus-surface volume. At every
			// level an arc's strip misses the circular segments of a circle
			// no larger than its side arc.
			segments := 0.0
			for _, walk := range bc.partial.Walks {
				if walk.Sag > 0 {
					segments = proofbound.AbsSumUpper(segments, tessellation.WalkSegmentArea(bc.partial.Side[walk.Index].SegmentWalk, len(walk.Cols)-1))
				}
			}
			chordVolume = proofbound.AbsSumUpper(chordVolume, proofbound.ProductUpper(bc.band.Setback.AxialUpper(), segments))
			continue
		}
		loop := bc.lm.Proof()
		loop.ZLo, loop.ZHi = proofbound.MeasuredScalar(0, 0), proofbound.MeasuredScalar(0, 0)
		height := [2]float64{}
		if bc.start {
			height[0] = bc.band.Setback.AxialUpper()
		} else {
			height[1] = bc.band.Setback.AxialUpper()
		}
		chordVolume = proofbound.AbsSumUpper(chordVolume, tessellation.CapBlendChordVolume(height, []tessellation.CapBlendLoopProof{loop}),
			capblend.ConnectorVolume(bc.cbp, &bc.lm, height))
	}
	terms := []float64{chordVolume}
	for bi := range bands {
		// The band the outline denotes differs from the one its record builds
		// by at most this volume (loop-fillet §5.11).
		if v := bands[bi].band.Motion.Volume; v > 0 {
			terms = append(terms, v)
		}
	}
	for bi := range bands {
		if bands[bi].fillet == nil {
			continue
		}
		fillet := bands[bi].fillet
		for _, face := range fillet.PatchFaces {
			terms = append(terms, proofbound.ProductUpper(areaUpper[face], fillet.PatchEps[face]))
		}
	}
	return terms
}

// OccupiedVolumeAdmission is capblend.OccupiedVolumeAdmission's question for
// every band of a route L body (modify-general Table DG's DG3 and DG4): each
// band is admitted as the cap-loop chamfer admits its own loop, as a whole
// turn, or a loop whose every corner is a line-line miter, an exactly
// tangent or near-tangent join, or a chamfer's reflex corner, with an arc whose
// recorded end is off its start's circle read about its restated centre
// (cornerCharges). refusal is the first band's
// reason, nil when every band is admitted; err is a budget or context error.
func OccupiedVolumeAdmission(budget *proofbound.WorkBudget, bp breprecord.Payload) (error, error) {
	return admission(budget, bp, capblend.BrepOccupiedVolumeAdmission)
}

// ExactOccupiedVolumeAdmission is OccupiedVolumeAdmission without the reflex
// corner, the near-tangent join and the restated arc. A chamfer of a body with a side notch that it refuses is taken on
// the body's mesh, which mitres the corner (decad's askMitre).
func ExactOccupiedVolumeAdmission(budget *proofbound.WorkBudget, bp breprecord.Payload) (error, error) {
	return admission(budget, bp, capblend.ExactOccupiedVolumeAdmission)
}

func admission(budget *proofbound.WorkBudget, bp breprecord.Payload,
	admit func(*proofbound.WorkBudget, capblend.Payload) (error, error)) (error, error) {
	for bi, b := range bp.LoopBands {
		if err := b.Validate(bp, bi); err != nil {
			return nil, err
		}
		if b.Kind == breprecord.BandFillet {
			// Every corner class a fillet band holds is one its strips chord
			// slice by slice; SF1 refused the rest at the build, and the LF6
			// fan's stations are the connector arc's azimuths at every ring
			// (loop-fillet DF5).
			continue
		}
		if b.Selected != nil {
			// The selected chamfer has straight, planar strips, whose shared
			// vertices are the record's exact contour endpoints, or a chain
			// with arcs, every inner corner of which the build proved exactly
			// tangent (breprecord.AdmitSmoothChamfer).
			continue
		}
		refusal, err := admit(budget, b.TessView(bp.Faces[b.Face], bp.Xform))
		if err != nil || refusal != nil {
			return refusal, err
		}
	}
	return nil, nil //nolint:nilnil // no band refuses and no budget ran out
}
