// Package revolvecontactmemo keeps a document's completed Revolve contact audits.
package revolvecontactmemo

import (
	"context"
	"encoding/binary"
	"math"
	"strings"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/ringmemo"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

const (
	entryLimit = 16
	keyLimit   = 128 << 10
)

type documentKey struct{}

type documentMemo struct {
	doc  *topo.Document
	memo *Memo
}

// WithDocument lends the document's memo to this tessellation call.
func WithDocument(ctx context.Context, doc *topo.Document, memo *Memo) context.Context {
	return context.WithValue(ctx, documentKey{}, documentMemo{doc, memo})
}

// ForDocument returns the memo only for the active, publicly owned document.
func ForDocument(ctx context.Context, doc *topo.Document) *Memo {
	active, _ := ctx.Value(documentKey{}).(documentMemo)
	if doc == nil || doc.Owner == nil || active.doc != doc {
		return nil
	}
	return active.memo
}

// Key compares the exact geometry, requested chord, coordinate displacement
// and starting debit. The string is an owned encoding, including vertex count
// to distinguish the coordinate and index sections.
type Key struct {
	geometry              string
	chord, delta, charged uint64
}

// NewKey returns false for oversized keys or an interrupted encoding.
func NewKey(ctx context.Context, verts []r3.Vec, tris [][3]int, chord, delta float64, charged uint64) (Key, bool) {
	const header, record = 8, 24
	const maxRecords = (keyLimit - header) / record
	if len(verts) > maxRecords || len(tris) > maxRecords-len(verts) {
		return Key{}, false
	}
	var geometry strings.Builder
	geometry.Grow(header + record*(len(verts)+len(tris)))
	var encoded [record]byte
	binary.LittleEndian.PutUint64(encoded[:header], uint64(len(verts)))
	_, _ = geometry.Write(encoded[:header])
	for i, v := range verts {
		if i%proofbound.WorkPollInterval == 0 && ctx.Err() != nil {
			return Key{}, false
		}
		binary.LittleEndian.PutUint64(encoded[:8], math.Float64bits(v.X))
		binary.LittleEndian.PutUint64(encoded[8:16], math.Float64bits(v.Y))
		binary.LittleEndian.PutUint64(encoded[16:], math.Float64bits(v.Z))
		_, _ = geometry.Write(encoded[:])
	}
	for i, tri := range tris {
		if i%proofbound.WorkPollInterval == 0 && ctx.Err() != nil {
			return Key{}, false
		}
		binary.LittleEndian.PutUint64(encoded[:8], uint64(tri[0]))
		binary.LittleEndian.PutUint64(encoded[8:16], uint64(tri[1]))
		binary.LittleEndian.PutUint64(encoded[16:], uint64(tri[2]))
		_, _ = geometry.Write(encoded[:])
	}
	return Key{geometry.String(), math.Float64bits(chord), math.Float64bits(delta), charged}, true
}

// Work contains the candidate scan charges and the total including reserved pairs.
type Work struct {
	Scan, Total uint64
}

// Memo owns the recent certificates. Its zero value is ready for concurrent use.
type Memo struct {
	recent ringmemo.Memo[Key, Work]
	// joined is the memo that a joined fork reads and writes.
	joined atomic.Pointer[Memo]

	// mu orders a fork's stores against its join. isFork and stores are used only by a fork, which logs every Store
	// call in order.
	mu     sync.Mutex
	isFork bool
	stores []storeCall
}

type storeCall struct {
	key  Key
	work Work
}

// Fork returns a copy of m that shares no later write with it, and the function that joins the copy to m. Joining
// makes on m, in their order, the Store calls made on the copy, and from then on the copy reads and writes m: an audit
// left to verification still holds the copy it was given.
func (m *Memo) Fork() (*Memo, func()) {
	fork := &Memo{isFork: true}
	fork.recent.StoreAll(&m.recent, entryLimit)
	return fork, func() {
		fork.mu.Lock()
		defer fork.mu.Unlock()
		for _, call := range fork.stores {
			m.Store(call.key, call.work)
		}
		fork.joined.Store(m)
		fork.stores = nil
		fork.recent.Reset()
	}
}

// Load returns the charges of a previously completed audit for key.
func (m *Memo) Load(key Key) (Work, bool) {
	if live := m.joined.Load(); live != nil {
		return live.Load(key)
	}
	return m.recent.Load(key)
}

// Store records a completed audit and evicts the oldest key if full.
func (m *Memo) Store(key Key, work Work) {
	m.mu.Lock()
	defer m.mu.Unlock()
	if live := m.joined.Load(); live != nil {
		live.Store(key, work)
		return
	}
	if m.isFork {
		m.stores = append(m.stores, storeCall{key, work})
	}
	m.recent.Store(key, work, entryLimit)
}
