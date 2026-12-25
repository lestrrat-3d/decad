package breprecord

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// ScaleSource admits p as the source of a uniform scale (agent-docs/evaluator-
// design.md §8 "Positive uniform scale"): a placed record with faces and no
// blend face, loop band or shell band, else ErrUnsupported. straight reports
// A1's recorded stack with line walls alone and no displacement anywhere. Each
// face, slab, region, segment and side split read charges budget one step.
func (p Payload) ScaleSource(budget *proofbound.WorkBudget) (straight bool, err error) {
	if !p.Xform.IsValid() || len(p.Faces) == 0 || len(p.LoopBands) != 0 || p.BossShell != nil || p.PocketShell != nil {
		return false, fmt.Errorf("%w: scale needs a solid BRep with no loop or shell band", decaderr.ErrUnsupported)
	}
	straight = p.Stack != nil && p.Stack.Delta == 0 && len(p.Stack.Slabs) != 0
	for _, face := range p.Faces {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if face.Blend != "" {
			return false, fmt.Errorf("%w: scale needs a BRep with no blend face", decaderr.ErrUnsupported)
		}
		if !straight {
			continue
		}
		if straight, err = straightFace(budget, face); err != nil {
			return false, err
		}
	}
	if !straight {
		return false, nil
	}
	for _, slab := range p.Stack.Slabs {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if slab.Z0Delta != 0 || slab.Z1Delta != 0 {
			return false, nil
		}
		for _, region := range slab.Regions {
			if ok, err := straightRegion(budget, region); err != nil || !ok {
				return false, err
			}
		}
	}
	return true, nil
}

// straightFace reports a face with lines alone and no displacement.
func straightFace(budget *proofbound.WorkBudget, face Face) (bool, error) {
	if face.Delta != 0 || face.Z0Delta != 0 || face.Z1Delta != 0 {
		return false, nil
	}
	if face.Planar() {
		if ok, err := straightRegion(budget, *face.Region); err != nil || !ok {
			return false, err
		}
	} else if _, ok := face.Wall.(sectionrecord.LineSeg); !ok {
		return false, nil
	}
	for _, side := range [...][]brepgeom.Split{face.Side0, face.Side1} {
		for _, split := range side {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if split.ZDelta != 0 {
				return false, nil
			}
		}
	}
	return true, nil
}

// straightRegion reports a region whose loops hold lines alone.
func straightRegion(budget *proofbound.WorkBudget, region momentinput.Profile) (bool, error) {
	straight := func(loop sectionrecord.LoopRecord) (bool, error) {
		for _, segment := range loop.Segments {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if _, ok := segment.(sectionrecord.LineSeg); !ok {
				return false, nil
			}
		}
		return len(loop.Segments) != 0, nil
	}
	if err := budget.Step(); err != nil {
		return false, err
	}
	if ok, err := straight(region.Outer); err != nil || !ok {
		return false, err
	}
	for _, hole := range region.Holes {
		if ok, err := straight(hole); err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}
