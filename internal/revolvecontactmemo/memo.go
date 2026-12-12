// Package revolvecontactmemo keeps a document's completed Revolve contact audits.
package revolvecontactmemo

import (
	"context"
	"encoding/binary"
	"math"
	"strings"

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
}

// Load returns the charges of a previously completed audit for key.
func (m *Memo) Load(key Key) (Work, bool) { return m.recent.Load(key) }

// Store records a completed audit and evicts the oldest key if full.
func (m *Memo) Store(key Key, work Work) { m.recent.Store(key, work, entryLimit) }
