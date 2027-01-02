package capband

import (
	"maps"
	"sync"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// MomentMemo shares a cone patch's work between the two cap bands of a build.
// A patch's Mx and My are linear in its height H = CapZ − SideZ and read neither
// level otherwise, so a patch that repeats another's in-plane numbers at the
// same or the negated exact height takes that reading, negated with H. Its
// phase enclosures depend on the angles alone and serve all three axes. A reused
// reading is the one computing it again returns. A nil memo computes everything.
type MomentMemo struct {
	mu     sync.Mutex
	planar map[planarKey][2]proofbound.BoundedScalar
	phases map[[4]float64]map[[2]int][2]proofbound.RatInterval
}

// planarKey is every number a patch's Mx and My read. The height is the exact
// pair axisAnchoredLevels returns, taken with a positive leading part.
type planarKey struct {
	sideRadius, capRadius, th0, th1, capTh0, capTh1, cu, cv, h, e float64
	held                                                          HeldAllow
	wholeTurn                                                     bool
}

// planarKeyOf is g's key, and whether its height is the negation of the key's.
func planarKeyOf(g Patch) (planarKey, bool) {
	e, h := axisAnchoredLevels(g.SideZ, g.CapZ)
	e = -e
	negated := h < 0
	if negated {
		h, e = -h, -e
	}
	return planarKey{
		sideRadius: g.SideRadius, capRadius: g.CapRadius,
		th0: g.Th0, th1: g.Th1, capTh0: g.CapTh0, capTh1: g.CapTh1,
		cu: g.CU, cv: g.CV, h: h, e: e,
		held: g.Held, wholeTurn: g.WholeTurn,
	}, negated
}

// negateReading is the reading of the negated integrand. A zero keeps its sign,
// as computing it does.
func negateReading(v proofbound.BoundedScalar) proofbound.BoundedScalar {
	if v.Value != 0 {
		v.Value = -v.Value
	}
	return v
}

// planarReading returns the stored Mx and My of a patch matching g.
func (m *MomentMemo) planarReading(g Patch) (mu, mv proofbound.BoundedScalar, ok bool) {
	if m == nil {
		return mu, mv, false
	}
	key, negated := planarKeyOf(g)
	m.mu.Lock()
	stored, ok := m.planar[key]
	m.mu.Unlock()
	if negated {
		stored[0], stored[1] = negateReading(stored[0]), negateReading(stored[1])
	}
	return stored[0], stored[1], ok
}

// keepPlanar stores g's Mx and My, read before its sweep direction is applied.
func (m *MomentMemo) keepPlanar(g Patch, mu, mv proofbound.BoundedScalar) {
	if m == nil {
		return
	}
	key, negated := planarKeyOf(g)
	if negated {
		mu, mv = negateReading(mu), negateReading(mv)
	}
	m.mu.Lock()
	defer m.mu.Unlock()
	if m.planar == nil {
		m.planar = map[planarKey][2]proofbound.BoundedScalar{}
	}
	m.planar[key] = [2]proofbound.BoundedScalar{mu, mv}
}

// phasesFor returns a map of the caller's own, holding the phase enclosures
// already kept for g's windows.
func (m *MomentMemo) phasesFor(g Patch) map[[2]int][2]proofbound.RatInterval {
	out := map[[2]int][2]proofbound.RatInterval{}
	if m == nil {
		return out
	}
	m.mu.Lock()
	defer m.mu.Unlock()
	maps.Copy(out, m.phases[phaseKeyOf(g)])
	return out
}

// keepPhases stores the enclosures computed for g's windows. The stored
// endpoints are shared and only read.
func (m *MomentMemo) keepPhases(g Patch, phases map[[2]int][2]proofbound.RatInterval) {
	if m == nil {
		return
	}
	m.mu.Lock()
	defer m.mu.Unlock()
	if m.phases == nil {
		m.phases = map[[4]float64]map[[2]int][2]proofbound.RatInterval{}
	}
	key := phaseKeyOf(g)
	if m.phases[key] == nil {
		m.phases[key] = map[[2]int][2]proofbound.RatInterval{}
	}
	maps.Copy(m.phases[key], phases)
}

func phaseKeyOf(g Patch) [4]float64 { return [4]float64{g.Th0, g.Th1, g.CapTh0, g.CapTh1} }
