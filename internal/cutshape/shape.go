package cutshape

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Pair maps the faces of one shape of a body to those of the other. Both shapes have one face for each list of origins.
// Where they do not, ok is false.
func Pair(from, to *topo.Body) (faces map[*topo.Face]*topo.Face, ok bool) {
	key := func(f *topo.Face) string { return fmt.Sprint(f.Origins) }
	fs, ts := topobuild.Faces(from), topobuild.Faces(to)
	at := make(map[string]*topo.Face, len(ts))
	for _, f := range ts {
		at[key(f)] = f
	}
	faces = make(map[*topo.Face]*topo.Face, len(fs))
	for _, f := range fs {
		if t := at[key(f)]; t != nil {
			faces[f] = t
			delete(at, key(f))
		}
	}
	return faces, len(faces) == len(fs) && len(fs) == len(ts)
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
