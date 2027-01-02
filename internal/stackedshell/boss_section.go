package stackedshell

import (
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

func bossSectionAt(b *prismshell.BossShellBand, axis int, level *big.Rat) ([]momentinput.Profile, float64, bool) {
	var stock, cavity momentinput.Profile
	if b.PlateSections != nil {
		stock, cavity = b.PlateSections.Outer, b.PlateSections.Inner
	} else {
		stock, cavity = b.Plate.Profile(), b.Lower.Profile()
	}
	if axis == 2 {
		return horizontalBossSection(b, stock, cavity, level)
	}
	return verticalBossSection(b, stock, cavity, axis, level)
}

func horizontalBossSection(b *prismshell.BossShellBand, stock, cavity momentinput.Profile,
	z *big.Rat) ([]momentinput.Profile, float64, bool) {
	at := func(level float64) int { return z.Cmp(proofarith.FloatRat(level)) }
	if at(b.Z0) <= 0 || at(b.TopZ) >= 0 {
		return nil, 0, false
	}
	if at(b.InterfaceZ) > 0 {
		var regions []momentinput.Profile
		for _, site := range b.Rects {
			region := site.Boss.Profile()
			if at(b.CavityTopZ) < 0 {
				region = cutCavity(region, site.Upper.Profile().Outer)
			}
			regions = append(regions, region)
		}
		return regions, 0, true
	}
	if at(b.CavityBottomZ) <= 0 {
		return []momentinput.Profile{stock}, 0, true
	}
	if at(b.LowerZ) < 0 {
		// The cavity outline encloses the grown holes. Each hole lining
		// becomes its own section region, pierced by the original hole.
		regions := []momentinput.Profile{cutCavity(stock, cavity.Outer)}
		for i, post := range cavity.Holes {
			regions = append(regions, momentinput.Profile{
				Outer: reverseSectionLoop(post), Holes: []sectionrecord.LoopRecord{stock.Holes[i]},
			})
		}
		return regions, 0, true
	}
	stock.Holes = slices.Clone(stock.Holes)
	distance := new(big.Rat).Sub(proofarith.FloatRat(b.InterfaceZ), z)
	delta := 0.0
	for _, site := range b.Rects {
		radius, charge, ok := sideSectionRadius(site.Boss, site.Boss, b.T, distance)
		if !ok {
			return nil, 0, false
		}
		void := site.Boss.Inset(radius)
		if f := site.Flush; f != nil {
			// A side on a flush wall stays on the wall.
			void = f.Root.Inset(radius)
			for k, level := range []*float64{&void.V0, &void.U1, &void.V1, &void.U0} {
				if !f.Selected[k] {
					*level = sideLevels(f.Root)[k]
				}
			}
		}
		stock.Holes = append(stock.Holes, reverseSectionLoop(void.Profile().Outer))
		// At a rectangular corner the two perpendicular radius shifts
		// are both present. Their sum bounds the corner's displacement.
		delta = max(delta, proofbound.ProductUpper(2, charge))
	}
	return []momentinput.Profile{stock}, delta, true
}
