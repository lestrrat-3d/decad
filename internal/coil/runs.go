package coil

import "math/big"

// StationRun splits the coarse station steps First..Last-1 of a coil into Parts equal steps each
// (agent-docs/helix-design.md §5.2).
type StationRun struct{ First, Last, Parts int64 }

// SplitCount is the number of station steps n coarse steps make under runs. ok is false when runs are not in order,
// overlap, pass n or split a step into fewer than two parts, or when the count passes limit.
func SplitCount(n int64, runs []StationRun, limit int64) (int64, bool) {
	at, total := int64(0), n
	for _, r := range runs {
		if r.First < at || r.Last <= r.First || r.Last > n || r.Parts < 2 || r.Parts > limit {
			return 0, false
		}
		if extra := r.Parts - 1; r.Last-r.First > (limit-total)/extra {
			return 0, false
		}
		total += (r.Last - r.First) * (r.Parts - 1)
		at = r.Last
	}
	return total, total <= limit
}

// Stations are the turn fractions of the stations n coarse steps make under runs, which SplitCount has accepted, and
// the number of parts of the coarse step each station step belongs to.
func Stations(turns *big.Rat, n int64, runs []StationRun) ([]*big.Rat, []int64) {
	var at []*big.Rat
	var parts []int64
	for j := range n {
		for len(runs) > 0 && runs[0].Last <= j {
			runs = runs[1:]
		}
		p := int64(1)
		if len(runs) > 0 && runs[0].First <= j {
			p = runs[0].Parts
		}
		for k := range p {
			at, parts = append(at, Fraction(turns, j*p+k, n*p)), append(parts, p)
		}
	}
	return append(at, new(big.Rat).Set(turns)), parts
}
