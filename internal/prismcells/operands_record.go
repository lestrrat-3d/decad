package prismcells

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/sketch"
)

// This file is the carrier record of a pair with a displaced or a moved operand
// (agent-docs/prism-boolean-design.md Part K §5.2a). The many-operand Union
// (internal/prismboolean/union_regions.go) reads its loops' entries here too.

// LoopEntries are one merged loop's carrier-record entries: each segment's ε and each junction's δ.
type LoopEntries struct {
	Segment, Junction []float64
}

// ChainEntries states each result segment's ε, its source segment's, and each
// junction's δ: Δ_v at a cut vertex, and the operand's own junction entry
// where both result segments end at their natural bounds.
func ChainEntries(tags map[sketch.Entity]Origin, records []prismrecord.CarrierRecord,
	vr VertexReading, chain []sketch.BoundaryEdge, loop sectionrecord.LoopRecord) (LoopEntries, bool) {
	n := len(chain)
	out := LoopEntries{Segment: make([]float64, n), Junction: make([]float64, n)}
	if n != len(loop.Segments) || n == 0 {
		return out, false
	}
	for j := range n {
		o, ok := tags[chain[j].Entity]
		if !ok {
			return out, false
		}
		src, ok := sourceEntry(records, o)
		if !ok {
			return out, false
		}
		out.Segment[j] = src
		k := (j + 1) % n
		endCut, _, err := cutEnd(chain[j], loop.Segments[j], false)
		if err != nil {
			return out, false
		}
		startCut, _, err := cutEnd(chain[k], loop.Segments[k], true)
		if err != nil {
			return out, false
		}
		if endCut || startCut {
			at, ok := ChainEnd(chain[j])
			if !ok {
				return out, false
			}
			if v, has := vr.Vertices[at]; has {
				out.Junction[j] = v.Delta
				continue
			}
			// two pieces of one circle meet at its seam
			seam, ok := seamJunction(chain[j], chain[k], tags, records)
			if !ok {
				return out, false
			}
			out.Junction[j] = seam
			continue
		}
		if n == 1 {
			continue // a whole circle states no junction
		}
		next, ok := tags[chain[k].Entity]
		if !ok || next.Region != o.Region || next.Hole != o.Hole {
			return out, false
		}
		jd, ok := ownJunction(records[o.Region], o, next)
		if !ok {
			return out, false
		}
		out.Junction[j] = jd
	}
	return out, true
}

// sourceEntry is the ε of the source segment an origin names.
func sourceEntry(records []prismrecord.CarrierRecord, o Origin) (float64, bool) {
	if o.Region < 0 || o.Region >= len(records) {
		return 0, false
	}
	l := o.Hole + 1
	r := records[o.Region]
	if l < 0 || l >= len(r.Segment) || o.Segment < 0 || o.Segment >= len(r.Segment[l]) {
		return 0, false
	}
	return r.Segment[l][o.Segment], true
}

// ownJunction is the junction δ between two consecutive segments of one
// operand loop, in either walk direction.
func ownJunction(r prismrecord.CarrierRecord, a, b Origin) (float64, bool) {
	l := a.Hole + 1
	if l < 0 || l >= len(r.Junction) {
		return 0, false
	}
	n := len(r.Junction[l])
	switch {
	case n == 0:
		return 0, false
	case b.Segment == (a.Segment+1)%n:
		return r.Junction[l][a.Segment], true
	case a.Segment == (b.Segment+1)%n:
		return r.Junction[l][b.Segment], true
	default:
		return 0, false
	}
}

// OperandsRecord is the carrier record of merged, the loop that chain assembles
// from the cells of the two hole-free sections a and b record, for a pair with a displaced or
// a moved operand (agent-docs/prism-boolean-design.md Part K §5.2a). Each of a and b
// describes its operand's section as the scene holds it. ok=false (err nil)
// means a check failed, and the result keeps no record. The record's
// SectionDelta is the least one its entries allow.
func OperandsRecord(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, cells []*sketch.Profile,
	chain []sketch.BoundaryEdge, merged momentinput.Profile, a, b prismrecord.CarrierRecord) (*prismrecord.CarrierRecord, bool, error) {
	if len(merged.Holes) != 0 || len(a.Profile.Holes) != 0 || len(b.Profile.Holes) != 0 {
		return nil, false, nil
	}
	sources := []prismrecord.CarrierRecord{a, b}
	loops := []sectionrecord.LoopRecord{a.Profile.Outer, b.Profile.Outer}
	var lines []OwnedLine
	for i, loop := range loops {
		for _, segment := range loop.Segments {
			if line, ok := segment.(sectionrecord.LineSeg); ok {
				lines = append(lines, OwnedLine{Owner: i, Line: line})
			}
		}
	}
	if shared, err := SharedLineCarrier(budget, lines); err != nil || shared {
		return nil, false, err
	}
	// The vertex reading names an operand by its region.
	regions := make(map[sketch.Entity]Origin, len(tags))
	for entity, o := range tags {
		if o.Region != 0 {
			return nil, false, nil
		}
		if o.IsB {
			o.Region = 1
		}
		regions[entity] = o
	}
	vr, ok, err := ReadVertices(budget, regions, cells, sources)
	if err != nil || !ok {
		return nil, false, err
	}
	arr, ok, err := NewArrangement(budget, regions, cells, sources, vr)
	if err != nil || !ok {
		return nil, false, err
	}
	floor, err := ContactFloorOf(budget, loops)
	if err != nil {
		return nil, false, err
	}
	if stable, err := arr.Stable(budget, floor); err != nil || !stable {
		return nil, false, err
	}
	if ordered, err := arr.Ordered(budget); err != nil || !ordered {
		return nil, false, err
	}
	entries, ok := ChainEntries(regions, sources, vr, chain, merged.Outer)
	if !ok {
		return nil, false, nil
	}
	record := prismrecord.ZeroCarrierRecord(merged)
	record.Segment[0], record.Junction[0] = entries.Segment, entries.Junction
	hMax := record.HMax()
	if proofbound.IsNonFinite(hMax) {
		return nil, false, nil
	}
	if apart, _, err := CertifiedContact(budget, []sectionrecord.LoopRecord{merged.Outer}, hMax); err != nil || !apart {
		return nil, false, err
	}
	record.SectionDelta = math.Max(record.Max(), hMax)
	return &record, true, nil
}

// walkedRecord restates cr, the record of a section, for that section as the scene holds it on its own frame: a trimmed line
// becomes the whole line between its two ends there (sceneLine). ok=false means no such bound: a trimmed circular segment.
func walkedRecord(cr prismrecord.CarrierRecord) (prismrecord.CarrierRecord, bool) {
	loops := append([]sectionrecord.LoopRecord{cr.Profile.Outer}, cr.Profile.Holes...)
	walked := make([]sectionrecord.LoopRecord, len(loops))
	trimmed := false
	for l, loop := range loops {
		walked[l].Segments = append([]sectionrecord.CurveSegment(nil), loop.Segments...)
		for j, segment := range loop.Segments {
			narrowed, line := narrowedLine(segment)
			if !narrowed {
				continue
			}
			w, err := boundarywalk.WalkOf(segment, nil)
			if !line || err != nil {
				return prismrecord.CarrierRecord{}, false
			}
			start, end, _, err := sceneLine(loop, j, w)
			if err != nil {
				return prismrecord.CarrierRecord{}, false
			}
			trimmed = true
			walked[l].Segments[j] = sectionrecord.LineSeg{Start: start, End: end, TEnd: 1}
		}
	}
	if !trimmed {
		return cr, true
	}
	out := prismrecord.ZeroCarrierRecord(momentinput.Profile{Outer: walked[0], Holes: walked[1:]})
	for l, loop := range loops {
		for j := range loop.Segments {
			at, k := Origin{Hole: l - 1, Segment: j}, (j+1)%len(loop.Segments)
			entry, ok := segmentEntry(cr, loop, at)
			if !ok {
				return prismrecord.CarrierRecord{}, false
			}
			out.Segment[l][j] = entry
			if len(loop.Segments) == 1 {
				continue // a whole circle states no junction
			}
			if out.Junction[l][j], ok = cutJunction(cr, loop, walked[l], j, k, at, Origin{Hole: l - 1, Segment: k}, l); !ok {
				return prismrecord.CarrierRecord{}, false
			}
		}
	}
	return out, true
}

// SceneRecord restates cr, the record of a section, for that section as the
// scene holds it through re. A mapped point lies within Delta of its exact place, or on it
// where re is exact. A line and a circle move by that much. An arc's radius is read from
// two mapped points and so moves by twice as much more, and its read end, a point at that radius on
// the bearing of the mapped End, by at most eight times as much. ok=false means the record states no such
// bound: a narrowed segment, two lines whose ends differ, or a reflected map.
// It must be read after the scene is built, because each mapped point can raise Delta.
func (re *Reexpression) SceneRecord(cr prismrecord.CarrierRecord) (prismrecord.CarrierRecord, bool) {
	if re.Identity {
		return cr, true
	}
	if re.Reflected {
		return prismrecord.CarrierRecord{}, false
	}
	loops := append([]sectionrecord.LoopRecord{cr.Profile.Outer}, cr.Profile.Holes...)
	mapped := make([]sectionrecord.LoopRecord, len(loops))
	for l, loop := range loops {
		mapped[l].Segments = make([]sectionrecord.CurveSegment, len(loop.Segments))
		for j, segment := range loop.Segments {
			next, ok := re.sceneSegment(segment, loop.Segments[(j+1)%len(loop.Segments)])
			if !ok {
				return prismrecord.CarrierRecord{}, false
			}
			mapped[l].Segments[j] = next
		}
	}
	out := prismrecord.ZeroCarrierRecord(momentinput.Profile{Outer: mapped[0], Holes: mapped[1:]})
	delta := re.Delta
	if re.exact {
		delta = 0
	}
	for l, loop := range loops {
		for j, segment := range loop.Segments {
			_, arc := segment.(sectionrecord.ArcSeg)
			_, nextArc := loop.Segments[(j+1)%len(loop.Segments)].(sectionrecord.ArcSeg)
			carrier, junction := 1.0, 1.0
			if arc {
				carrier = 3
			}
			if arc || nextArc {
				junction = 8
			}
			out.Segment[l][j] = proofbound.AbsSumUpper(cr.Segment[l][j], proofbound.ProductUpper(carrier, delta))
			out.Junction[l][j] = proofbound.AbsSumUpper(cr.Junction[l][j], proofbound.ProductUpper(junction, delta))
		}
	}
	return out, true
}

// sceneSegment is segment as the scene holds it. It reports false where segment is narrowed, or where it and next are lines
// that do not meet in one recorded point: their junction runs over a corner, which the map's rounding can move further than
// it moves the ends.
func (re *Reexpression) sceneSegment(segment, next sectionrecord.CurveSegment) (sectionrecord.CurveSegment, bool) {
	switch s := segment.(type) {
	case sectionrecord.LineSeg:
		if after, ok := next.(sectionrecord.LineSeg); !WholeSegmentRange(s.TStart, s.TEnd) || ok && after.Start != s.End {
			return nil, false
		}
		s.Start, s.End = re.MapPoint(s.Start), re.MapPoint(s.End)
		return s, true
	case sectionrecord.CircleSeg:
		if !WholeSegmentRange(s.TStart, s.TEnd) {
			return nil, false
		}
		s.Center = re.MapPoint(s.Center)
		return s, true
	case sectionrecord.ArcSeg:
		if !WholeSegmentRange(s.TStart, s.TEnd) {
			return nil, false
		}
		s.Center, s.Start, s.End = re.MapPoint(s.Center), re.MapPoint(s.Start), re.MapPoint(s.End)
		return s, true
	default:
		return nil, false
	}
}
