package boundarywalk

import (
	"sync"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// arcBoundsMemoCap bounds the memo, which starts over when it is full.
const arcBoundsMemoCap = 4096

// arcBounds are the two bounds of an arc's walk that are read from its exact
// radius and sweep enclosures.
type arcBounds struct{ radius, length float64 }

// arcBoundsMemoMap keeps the arcBounds of recorded arcs process-wide. One
// operation reads the walk of an arc many times, and the bounds depend on the
// numbers of the segment alone, which are its key bit for bit.
type arcBoundsMemoMap struct {
	mu      sync.Mutex
	entries map[sectionrecord.SegmentBits]arcBounds
}

var arcBoundsMemo = &arcBoundsMemoMap{entries: map[sectionrecord.SegmentBits]arcBounds{}}

func (m *arcBoundsMemoMap) get(key sectionrecord.SegmentBits) (arcBounds, bool) {
	m.mu.Lock()
	defer m.mu.Unlock()
	b, ok := m.entries[key]
	return b, ok
}

func (m *arcBoundsMemoMap) put(key sectionrecord.SegmentBits, b arcBounds) {
	m.mu.Lock()
	defer m.mu.Unlock()
	if len(m.entries) >= arcBoundsMemoCap {
		clear(m.entries)
	}
	m.entries[key] = b
}
