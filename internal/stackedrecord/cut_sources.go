package stackedrecord

import (
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// LoopSource names the loop a result loop comes from: loop Loop (0 the outer, then
// the holes) of region Region of slab Slab in the stack before the cut, or the
// tool's outline. A cut keeps the stack's loops verbatim, so the segment order is
// the source's own. The tool's outline becomes a hole and runs the other way.
type LoopSource struct {
	Tool               bool
	Slab, Region, Loop int
}

// PatchSource names the flat face an exposed patch comes from: patch Patch on the
// same side of interface Interface in the stack before the cut, or the tool's end.
type PatchSource struct {
	Tool             bool
	Interface, Patch int
}

// CutSources is where each loop and each exposed patch of a cut stack comes from.
// Loops is indexed by slab, region and loop, Lower and Upper by interface and
// patch. The two end caps are always the stack's own.
type CutSources struct {
	Loops        [][][]LoopSource
	Lower, Upper [][]PatchSource
}

// SourcesOfCut reads the sources of after, one CutOutlines result, from the stack
// it cut. ok is false when after is no such result: a slab that no slab of before
// spans, or two loops of one region that before does not record.
func SourcesOfCut(before, after Payload) (CutSources, bool) {
	var out CutSources
	from := make([]int, len(after.Slabs))
	k := 0
	for j, slab := range after.Slabs {
		if j > 0 && k < len(before.Slabs) && slab.Z0 == before.Slabs[k].Z1 {
			k++
		}
		if k >= len(before.Slabs) || slab.Z0 < before.Slabs[k].Z0 || slab.Z1 > before.Slabs[k].Z1 ||
			len(slab.Regions) != len(before.Slabs[k].Regions) {
			return CutSources{}, false
		}
		from[j] = k
		regions := make([][]LoopSource, len(slab.Regions))
		for r, region := range slab.Regions {
			source := before.Slabs[k].Regions[r]
			known := append([]sectionrecord.LoopRecord{source.Outer}, source.Holes...)
			tools := 0
			for _, loop := range append([]sectionrecord.LoopRecord{region.Outer}, region.Holes...) {
				at := loopIndex(known, loop)
				if at < 0 {
					tools++
					regions[r] = append(regions[r], LoopSource{Tool: true})
					continue
				}
				regions[r] = append(regions[r], LoopSource{Slab: k, Region: r, Loop: at})
			}
			if tools > 1 || regions[r][0].Tool {
				return CutSources{}, false
			}
		}
		out.Loops = append(out.Loops, regions)
	}
	for j, boundary := range after.Interfaces {
		// A level inside one old slab is the tool's end.
		var old Interface
		if from[j] != from[j+1] {
			old = before.Interfaces[from[j]]
		}
		out.Lower = append(out.Lower, patchSources(boundary.LowerExposed, old.LowerExposed, from[j]))
		out.Upper = append(out.Upper, patchSources(boundary.UpperExposed, old.UpperExposed, from[j]))
	}
	return out, true
}

// patchSources matches each patch to the old one with the same outline. A cut only
// adds holes to an old patch, so any other outline is the tool's.
func patchSources(patches, old []momentinput.Profile, at int) []PatchSource {
	var out []PatchSource
	for _, patch := range patches {
		source := PatchSource{Tool: true}
		for i, candidate := range old {
			if equalLoop(candidate.Outer, patch.Outer) {
				source = PatchSource{Interface: at, Patch: i}
				break
			}
		}
		out = append(out, source)
	}
	return out
}

func loopIndex(loops []sectionrecord.LoopRecord, want sectionrecord.LoopRecord) int {
	for i, loop := range loops {
		if equalLoop(loop, want) {
			return i
		}
	}
	return -1
}
