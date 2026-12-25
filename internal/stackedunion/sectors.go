package stackedunion

import (
	"cmp"
	"slices"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file answers an interface whose sections are all sectors about one
// centre between the same two end rays without a sketch scene
// (agent-docs/prism-boolean-design.md Part G §3 "Coaxial sectors"). A solid
// turned through whole quarter turns is a stack of these.

// sectorsOf reads the records refs names as sectors that share their centre and
// end rays, and lists their radii from the smallest, 0 for the centre.
// ok=false leaves them to the scene: any other section, or two different radii
// within ringMargin of the largest.
func (b *ubBuild) sectorsOf(refs []ubRef) (map[int]sectionrecord.Sector, []float64, bool, error) {
	out := make(map[int]sectionrecord.Sector, len(refs))
	radii := []float64{0}
	var one sectionrecord.Sector
	for i, ref := range refs {
		if err := b.st.budget.Step(); err != nil {
			return nil, nil, false, err
		}
		rec := b.record(ref)
		s, ok := sectionrecord.SectorOf(rec.Outer)
		if i == 0 {
			one = s
		}
		if !ok || len(rec.Holes) != 0 || s.Center != one.Center || s.First != one.First || s.Last != one.Last {
			return nil, nil, false, nil
		}
		out[ref.region] = s
		radii = append(radii, s.Inner, s.Outer)
	}
	slices.SortFunc(radii, cmp.Compare[float64])
	radii = slices.Compact(radii)
	for i := 1; i < len(radii); i++ {
		if !(radii[i]-radii[i-1] > ringMargin*radii[len(radii)-1]) {
			return nil, nil, false, nil
		}
	}
	return out, radii, len(refs) != 0, nil
}

// sectorFaces is interfaceFaces of sectors, floors before ceilings and each
// from the centre outwards. Neighbouring floors are one face, and so are
// neighbouring ceilings.
func (b *ubBuild) sectorFaces(sectors map[int]sectionrecord.Sector, radii []float64, refs []ubRef, k int) error {
	material := func(slab, cell int) bool {
		return b.solidIn(slab, func(section int) bool {
			s, ok := sectors[section]
			return ok && s.Inner <= radii[cell] && s.Outer >= radii[cell+1]
		})
	}
	n, at := len(radii)-1, b.many.first+k
	below, above := make([]bool, n), make([]bool, n)
	for i := range n {
		if err := b.st.budget.Step(); err != nil {
			return err
		}
		below[i], above[i] = material(at-1, i), material(at, i)
		if i > 0 && below[i-1] != above[i-1] && below[i-1] != below[i] && above[i-1] != above[i] {
			// The solid meets itself along this arc alone.
			return errUBMiss
		}
	}
	face := sectors[refs[0].region]
	for _, floor := range []bool{true, false} {
		shown := func(i int) bool { return i < n && below[i] != above[i] && below[i] == floor }
		for i := 0; i < n; i++ {
			if !shown(i) {
				continue
			}
			face.Inner = radii[i]
			for shown(i + 1) {
				i++
			}
			face.Outer = radii[i+1]
			region, exact := face.Loop()
			if !exact {
				return errUBMiss
			}
			outer, holes, err := b.regionLoops(profileRecord{Outer: region})
			if err != nil {
				return err
			}
			if err := b.geom.AddFaceRegion(outer, holes, k, floor); err != nil {
				return err
			}
		}
	}
	return nil
}
