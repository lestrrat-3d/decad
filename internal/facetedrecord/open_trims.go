package facetedrecord

import (
	"cmp"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// OpenTrim is what the common edges of two source groups add to their published bounds, where a Boolean did not prove
// those edges whole: part of such an edge may be gone from the true solid, away from its ends
// (agent-docs/faceted-source-retention-design.md §14). One record covers every common edge of its two groups.
type OpenTrim struct {
	// Faces is the pair of source groups, the lower one first.
	Faces [2]int
	// Length is added to the length bound of each of the edges, in millimetres.
	Length float64
	// Curve is added to the bound of each of the edges that publishes a FacetedCurve, in millimetres.
	Curve float64
}

func compareOpenTrims(a, b OpenTrim) int {
	return cmp.Or(cmp.Compare(a.Faces[0], b.Faces[0]), cmp.Compare(a.Faces[1], b.Faces[1]))
}

// CarriedTrims reads the OpenTrim records a body's edges carry, over faces in group order, the first of them group
// offset. Every edge of one pair states the same record, so the larger figure is kept.
func CarriedTrims(dst map[[2]int]OpenTrim, faces []*topo.Face, offset int) {
	group := make(map[*topo.Face]int, len(faces))
	for i, f := range faces {
		group[f] = offset + i
	}
	for _, f := range faces {
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				e := ce.Edge
				if !(e.OpenLength > 0 || e.OpenCurve > 0) || len(e.Faces) != 2 {
					continue
				}
				a, okA := group[e.Faces[0]]
				b, okB := group[e.Faces[1]]
				if !okA || !okB {
					continue
				}
				pair := [2]int{min(a, b), max(a, b)}
				old := dst[pair]
				dst[pair] = OpenTrim{Faces: pair, Length: max(old.Length, e.OpenLength), Curve: max(old.Curve, e.OpenCurve)}
			}
		}
	}
}

// SortedTrims lists the records of m in order of their pairs, nil for none.
func SortedTrims(m map[[2]int]OpenTrim) []OpenTrim {
	if len(m) == 0 {
		return nil
	}
	out := make([]OpenTrim, 0, len(m))
	for _, trim := range m {
		out = append(out, trim)
	}
	slices.SortFunc(out, compareOpenTrims)
	return out
}

// ScaledTrims is trims under a uniform scale by the positive factor s.
func ScaledTrims(trims []OpenTrim, s float64) []OpenTrim {
	out := slices.Clone(trims)
	for i := range out {
		out[i].Length = proofbound.ProductUpper(out[i].Length, s)
		out[i].Curve = proofbound.ProductUpper(out[i].Curve, s)
	}
	return out
}

// remapOpenTrims follows the records through a face merge, where fp.Src holds the old groups and src the new ones, per
// facet. A pair that becomes one group has no edge left. Records that land on one pair add up.
func (fp *Payload) remapOpenTrims(src []int) {
	if len(fp.OpenTrims) == 0 {
		return
	}
	groups := map[int][]int{}
	for i, old := range fp.Src {
		if next := src[i]; !slices.Contains(groups[old], next) {
			groups[old] = append(groups[old], next)
		}
	}
	out := map[[2]int]OpenTrim{}
	for _, trim := range fp.OpenTrims {
		for _, a := range groups[trim.Faces[0]] {
			for _, b := range groups[trim.Faces[1]] {
				if a == b {
					continue
				}
				pair := [2]int{min(a, b), max(a, b)}
				old := out[pair]
				out[pair] = OpenTrim{Faces: pair, Length: proofbound.AbsSumUpper(old.Length, trim.Length),
					Curve: proofbound.AbsSumUpper(old.Curve, trim.Curve)}
			}
		}
	}
	fp.OpenTrims = SortedTrims(out)
}
