package breprecord

import (
	"context"

	"github.com/lestrrat-3d/r3"
)

// HasCavity reports whether a stacked record's faces hold a shell that bounds a
// closed cavity. Build gives every connected set of faces a lump of its own, so
// the caller must not build such a record. ref is the frame of the stack's
// horizontal faces, whose walls all rise along its normal: the lowest
// horizontal face of a shell looks down where material lies above it, and up
// where the shell is a cavity's.
func HasCavity(ctx context.Context, p Payload, ref r3.Frame) (bool, error) {
	btopo, err := TopologyContext(ctx, p)
	if err != nil {
		return false, err
	}
	parent := make([]int, len(p.Faces))
	for i := range parent {
		parent[i] = i
	}
	find := func(x int) int {
		for parent[x] != x {
			parent[x] = parent[parent[x]]
			x = parent[x]
		}
		return x
	}
	for _, edge := range btopo.Edges {
		if edge[0] < 0 || edge[1] < 0 {
			continue
		}
		parent[find(btopo.Uses[edge[0]].Face)] = find(btopo.Uses[edge[1]].Face)
	}
	lowest := map[int]int{}
	for i, f := range p.Faces {
		if f.Region == nil || f.Frame != ref {
			continue
		}
		shell := find(i)
		if have, ok := lowest[shell]; !ok || f.Z0 < p.Faces[have].Z0 {
			lowest[shell] = i
		}
	}
	for _, i := range lowest {
		if p.Faces[i].Outward {
			return true, nil
		}
	}
	return false, nil
}
