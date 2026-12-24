package topo

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// NormalCharge bounds how far a wall's tag is from the wall it stands for, as Face.NormalAt reads it. The true wall is a
// plane, a cylinder or a cone of the tag's own kind.
//
// Turn is a distance between unit vectors, at any point of the wall. Reach and Offset are zero for a plane. For a
// cylinder or a cone they bound the error of the tag's radial vector at a point p: it is no longer than Offset +
// Reach*|p - origin|, Offset in millimetres and Reach a ratio.
type NormalCharge struct {
	Turn, Reach, Offset float64
}

// Widen is the smallest charge that covers c and o.
func (c NormalCharge) Widen(o NormalCharge) NormalCharge {
	return NormalCharge{Turn: math.Max(c.Turn, o.Turn), Reach: math.Max(c.Reach, o.Reach), Offset: math.Max(c.Offset, o.Offset)}
}

// NormalRecord is what a wall's record says about its tag. The charge is worked out when it is read, so a build pays
// nothing for it. Only Face.NormalAt reads it: the readers that admit a face by an exact tag keep asking NormalBound and
// TagDeparture.
type NormalRecord interface {
	Charge() NormalCharge
}

// NormalRef holds a NormalRecord for Face, which keeps it behind one pointer to stay small.
type NormalRef struct {
	record NormalRecord
}

// RefNormalRecord is r behind a NormalRef, nil for a nil r.
func RefNormalRecord(r NormalRecord) *NormalRef {
	if r == nil {
		return nil
	}
	return &NormalRef{record: r}
}

// Record is the record r holds, nil for a nil r.
func (r *NormalRef) Record() NormalRecord {
	if r == nil {
		return nil
	}
	return r.record
}

// WidestNormalRecord is a record whose charge covers each of records, for a face merged from several. A nil entry is
// skipped, and no entry left answers nil.
func WidestNormalRecord(records []NormalRecord) NormalRecord {
	var kept widestRecord
	for _, r := range records {
		if r != nil {
			kept = append(kept, r)
		}
	}
	switch len(kept) {
	case 0:
		return nil
	case 1:
		return kept[0]
	}
	return kept
}

type widestRecord []NormalRecord

func (w widestRecord) Charge() NormalCharge {
	var out NormalCharge
	for _, r := range w {
		out = out.Widen(r.Charge())
	}
	return out
}

// ScaledNormalRecord is r for the image of its wall under a similarity of scale s, nil for a nil r. A scale keeps every
// angle and stretches the offset.
func ScaledNormalRecord(r NormalRecord, s float64) NormalRecord {
	if r == nil {
		return nil
	}
	return scaledRecord{of: r, by: math.Abs(s)}
}

type scaledRecord struct {
	of NormalRecord
	by float64
}

func (s scaledRecord) Charge() NormalCharge {
	c := s.of.Charge()
	c.Offset = proofbound.ProductUpper(c.Offset, s.by)
	return c
}
