package cutshape

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Pieces is the record of a body that may hold several faces of one list of origins: pieces of one operand's face, or of
// its copies'. Piece numbers them, for a face of either shape of the body, from where it lies.
type Pieces interface {
	Piece(f *topo.Face) int
}

// Pair maps the faces of one shape of a body to those of the other. A face goes with the one of the same origins, or, among
// several that the record of one shape tells apart (Pieces), with the one of the same number. In a body without such a
// record, one shape can name a source face that the other found covered, or list its names in another order. A face left over
// there goes with the one face left over that shares an origin with it. Where a face of either shape stays alone, ok is false.
func Pair(from, to *topo.Body) (faces map[*topo.Face]*topo.Face, ok bool) {
	fs, ts := topobuild.Faces(from), topobuild.Faces(to)
	left := topobuild.NewFacesByOrigins(ts)
	pieces, _ := from.Payload.(Pieces)
	if pieces == nil {
		pieces, _ = to.Payload.(Pieces)
	}
	faces = make(map[*topo.Face]*topo.Face, len(fs))
	if len(fs) != len(ts) {
		return faces, false
	}
	var over []*topo.Face
	for _, f := range fs {
		if t := left.Take(f.Origins); t != nil {
			faces[f] = t
		} else {
			over = append(over, f)
		}
	}
	switch {
	case len(over) == 0:
		return faces, true
	case pieces == nil:
		return faces, pairByOneName(faces, over, ts)
	}
	for _, f := range over {
		piece := pieces.Piece(f)
		t := left.TakeWhere(f.Origins, func(t *topo.Face) bool { return pieces.Piece(t) == piece })
		if t == nil {
			return faces, false
		}
		faces[f] = t
	}
	return faces, true
}

// pairByOneName adds to faces each face of over with the one face of ts that is not taken yet and shares an origin with it.
// It reports false where there is none, or more than one.
func pairByOneName(faces map[*topo.Face]*topo.Face, over, ts []*topo.Face) bool {
	taken := make(map[*topo.Face]struct{}, len(ts))
	for _, t := range faces {
		taken[t] = struct{}{}
	}
	named := make(map[provenance.Ref][]*topo.Face, len(over))
	for _, t := range ts {
		if _, ok := taken[t]; ok {
			continue
		}
		for _, origin := range t.Origins {
			named[origin] = append(named[origin], t)
		}
	}
	for _, f := range over {
		var one *topo.Face
		for _, origin := range f.Origins {
			for _, t := range named[origin] {
				if one != nil && one != t {
					return false
				}
				one = t
			}
		}
		if _, twice := taken[one]; one == nil || twice {
			return false
		}
		faces[f], taken[one] = one, struct{}{}
	}
	return true
}

// FaceMates maps each face of one shape of a body to the one face of the other with its origins. A face has no entry where
// another face of its shape, or several of the other one, have them too.
func FaceMates(from, to *topo.Body) map[*topo.Face]*topo.Face {
	if faces, ok := Pair(from, to); ok {
		return faces
	}
	fs := topobuild.Faces(from)
	mine, theirs := topobuild.NewFacesByOrigins(fs), topobuild.NewFacesByOrigins(topobuild.Faces(to))
	faces := make(map[*topo.Face]*topo.Face, len(fs))
	for _, f := range fs {
		if mine.Take(f.Origins) != f {
			continue
		}
		if t := theirs.Take(f.Origins); t != nil {
			faces[f] = t
		}
	}
	pairByLineage(faces, fs, topobuild.Faces(to))
	return faces
}

// pairByLineage adds to faces each face of fs that has no mate, has names besides its own, and shares one of them with
// just one face of ts that is not taken, which no other face of fs without a mate shares a name with. An exact record
// names each face itself and keeps the source face's name beside that, and the mesh of the same body has the source name
// alone.
func pairByLineage(faces map[*topo.Face]*topo.Face, fs, ts []*topo.Face) {
	taken := make(map[*topo.Face]struct{}, len(faces))
	for _, t := range faces {
		taken[t] = struct{}{}
	}
	named := make(map[provenance.Ref][]*topo.Face, len(ts))
	for _, t := range ts {
		if _, ok := taken[t]; ok {
			continue
		}
		for _, origin := range t.AllOrigins() {
			named[origin] = append(named[origin], t)
		}
	}
	one := make(map[*topo.Face]*topo.Face)
	claims := make(map[*topo.Face]int)
	for _, f := range fs {
		if faces[f] != nil {
			continue
		}
		all := f.AllOrigins()
		var found []*topo.Face
		for _, origin := range all {
			for _, t := range named[origin] {
				if !slices.Contains(found, t) {
					found = append(found, t)
				}
			}
		}
		for _, t := range found {
			claims[t]++
		}
		if len(all) > len(f.Origins) && len(found) == 1 {
			one[f] = found[0]
		}
	}
	for f, t := range one {
		if claims[t] == 1 {
			faces[f] = t
		}
	}
}

// AllowFaces is EdgeMates.Allow for faces and the mates that FaceMates gives them.
func AllowFaces(mates map[*topo.Face]*topo.Face, picked, found []*topo.Face) bool {
	for f, mate := range mates {
		if mate != nil && slices.Contains(found, mate) != slices.Contains(picked, f) {
			return false
		}
	}
	return true
}

// CoversFaces reports whether found, faces of the other shape, leaves no picked face out. It holds the mate of each
// picked face that has one. Each picked face without one needs a face of found of its own, apart from those mates and
// from the mate of a face that was not picked. A face
// that shares an origin with a picked face that has a mate is another piece of that one, and stands only for a face it
// shares an origin with itself. Any other may stand for any: a shape can name none of the faces of the record.
func CoversFaces(mates map[*topo.Face]*topo.Face, picked, found []*topo.Face) bool {
	var spare, alone, held []*topo.Face
	mated := make(map[*topo.Face]bool, len(picked))
	for _, f := range picked {
		if m := mates[f]; m != nil {
			mated[m] = true
			held = append(held, f)
		} else {
			alone = append(alone, f)
		}
	}
	others := make(map[*topo.Face]bool, len(mates))
	for _, m := range mates {
		others[m] = true
	}
	got := 0
	for _, t := range found {
		switch {
		case mated[t]:
			got++
		case !others[t]:
			spare = append(spare, t)
		}
	}
	if got != len(mated) {
		return false
	}
	shares := func(a, b *topo.Face) bool {
		theirs := b.AllOrigins()
		return slices.ContainsFunc(a.AllOrigins(), func(o provenance.Ref) bool { return slices.Contains(theirs, o) })
	}
	if len(spare) < len(alone) {
		return false
	}
	// A spare face that is no piece of a mated one may stand for any picked face, so enough of them settle it at once.
	free := 0
	for _, t := range spare {
		if !slices.ContainsFunc(held, func(h *topo.Face) bool { return shares(h, t) }) {
			free++
		}
	}
	if free >= len(alone) {
		return true
	}
	holds := make(map[*topo.Face]*topo.Face, len(spare))
	var place func(f *topo.Face, tried map[*topo.Face]bool) bool
	place = func(f *topo.Face, tried map[*topo.Face]bool) bool {
		for _, t := range spare {
			if tried[t] || !shares(f, t) && slices.ContainsFunc(held, func(h *topo.Face) bool { return shares(h, t) }) {
				continue
			}
			tried[t] = true
			if other := holds[t]; other == nil || place(other, tried) {
				holds[t] = f
				return true
			}
		}
		return false
	}
	return !slices.ContainsFunc(alone, func(f *topo.Face) bool { return !place(f, map[*topo.Face]bool{}) })
}

// ImageRoom is how far the corners of a mesh may still move after a placement or a scaling, where they could move by
// room before it. area is the factor the map multiplies areas by, and far the size of the coordinates it works with. It is
// zero where the map's rounding leaves nothing.
func ImageRoom(room, area, far float64) float64 {
	return max(0, room*math.Sqrt(area)*(1-0x1p-40)-0x1p-48*far)
}

// ImageFloor is a floor under an area bound after a map that multiplies areas by area.
func ImageFloor(floor, area float64) float64 { return max(0, floor*area*(1-0x1p-40)) }

// MissesArea reports whether a cut whose area bound is at least floor is sure to miss the relative tolerance rel, where
// own is the body's own shape and encloses the same area. The cut passes only with a bound x of at most rel times its
// reference (tolerance.AreaReference). That reference is its held area, at most a+e+x with a and e the own area and bound,
// or 1e-9 of its diameter times its edges' length. The second counts here as 0.0032 of the squared diameter, which stands
// for edges of more than three million diameters. A coil has at most 2^20 facets, so no thread has as much.
func MissesArea(floor, rel float64, own *topo.Body) bool {
	if !(rel >= 0 && rel < 1) || !(floor > 0) {
		return false
	}
	pt := intervaljet.Point
	box := own.Bounds
	diam := pt(box.Max.Sub(box.Min).Len() * (1 + 0x1p-50)).Add(pt(2).Mul(pt(box.Bound.Base())))
	area := pt(own.Area.Value.Base()).Add(pt(own.Area.Bound.Base()))
	most, ok := pt(rel).Mul(pt(max(area.Hi, pt(0.0032).Mul(diam.Sq()).Hi))).Div(pt(1).Sub(pt(rel)))
	return ok && floor > most.Hi*(1+0x1p-50) // the gate divides in floats
}
