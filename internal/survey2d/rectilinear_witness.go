package survey2d

import (
	"math"
	"math/big"
	"slices"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// maxWitnessSides bounds the sides of a section RectilinearWitness reads.
const maxWitnessSides = 256

// RectilinearWitness proves that a disk larger than the requested wall fits a
// section whose every side is a line along U or V, by finding a rectangle of
// the section's corner coordinates that lies inside it and is wide and high
// enough. A failed search leaves the complete inradius survey to decide.
func RectilinearWitness(budget *proofbound.WorkBudget, loops [][]SideWalk, thickness, thicknessDelta, tol float64) (bool, error) {
	var sides []SegmentWalk
	var us, vs []float64
	for _, loop := range loops {
		for _, side := range loop {
			w := side.SegmentWalk
			if w.Kind != WalkLine || w.StartBound != (proofbound.WalkEndBound{}) || w.EndBound != (proofbound.WalkEndBound{}) ||
				(w.StartU != w.EndU && w.StartV != w.EndV) || len(sides) == maxWitnessSides ||
				proofbound.IsNonFinite(w.StartU) || proofbound.IsNonFinite(w.StartV) {
				return false, nil
			}
			sides = append(sides, w)
			us, vs = append(us, w.StartU), append(vs, w.StartV)
		}
	}
	slices.Sort(us)
	slices.Sort(vs)
	us, vs = slices.Compact(us), slices.Compact(vs)
	if len(us) < 2 || len(vs) < 2 || proofbound.IsNonFinite(thickness+thicknessDelta) {
		return false, nil
	}
	span := func(a, b float64) *big.Rat { return new(big.Rat).Sub(proofarith.FloatRat(b), proofarith.FloatRat(a)) }
	// The inradius is at most half the narrower side of the section's box, so
	// the margin below includes the full tolerance.
	upper := math.Max(1, math.Min(us[len(us)-1]-us[0], vs[len(vs)-1]-vs[0]))
	need := new(big.Rat).Add(proofarith.FloatRat(thickness), proofarith.FloatRat(thicknessDelta))
	need.Add(need, new(big.Rat).Mul(proofarith.FloatRat(tol), proofarith.FloatRat(upper)))
	need.Add(need, need) // the rectangle's side holding a disk of that radius

	// inside[i][j] says that the cell from us[i], vs[j] lies in the section: a
	// ray from it along −U crosses an odd number of sides. No side enters a cell.
	inside := make([][]bool, len(us)-1)
	for i := range inside {
		inside[i] = make([]bool, len(vs)-1)
	}
	for j := range len(vs) - 1 {
		if err := WallBudgetStep(budget); err != nil {
			return false, err
		}
		var crossed []float64
		for _, w := range sides {
			if w.StartU == w.EndU && math.Min(w.StartV, w.EndV) <= vs[j] && vs[j+1] <= math.Max(w.StartV, w.EndV) {
				crossed = append(crossed, w.StartU)
			}
		}
		slices.Sort(crossed)
		in := false
		for i := range len(us) - 1 {
			for len(crossed) > 0 && crossed[0] <= us[i] {
				in, crossed = !in, crossed[1:]
			}
			inside[i][j] = in
		}
	}
	// For each lowest row, take the fewest rows that are high enough and look for
	// a run of columns filled over all of them that is wide enough.
	top := 0
	for j := range len(vs) - 1 {
		top = max(top, j+1)
		for top < len(vs)-1 && span(vs[j], vs[top]).Cmp(need) < 0 {
			top++
		}
		if span(vs[j], vs[top]).Cmp(need) < 0 {
			break
		}
		from := 0
		for i := range len(us) - 1 {
			if err := WallBudgetStep(budget); err != nil {
				return false, err
			}
			if slices.Contains(inside[i][j:top], false) {
				from = i + 1
				continue
			}
			if span(us[from], us[i+1]).Cmp(need) >= 0 {
				return true, nil
			}
		}
	}
	return false, nil
}
