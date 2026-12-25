package cutshape

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Sided is the record of a body that may hold two faces of one list of origins: two pieces of one operand's face. Far
// reports which of the two f is, for a face of either shape of the body, from where it lies.
type Sided interface {
	Far(f *topo.Face) bool
}

// Pair maps the faces of one shape of a body to those of the other. Both shapes have one face for each list of origins,
// or two that the record of one shape tells apart (Sided). Where they do not, ok is false.
func Pair(from, to *topo.Body) (faces map[*topo.Face]*topo.Face, ok bool) {
	fs, ts := topobuild.Faces(from), topobuild.Faces(to)
	left := topobuild.NewFacesByOrigins(ts)
	sided, _ := from.Payload.(Sided)
	if sided == nil {
		sided, _ = to.Payload.(Sided)
	}
	faces = make(map[*topo.Face]*topo.Face, len(fs))
	var like []*topo.Face
	for _, f := range fs {
		if t := left.Take(f.Origins); t != nil {
			faces[f] = t
		} else if like = append(like, f); sided == nil {
			return faces, false
		}
	}
	for _, f := range like {
		far := sided.Far(f)
		t := left.TakeWhere(f.Origins, func(t *topo.Face) bool { return sided.Far(t) == far })
		if t == nil {
			return faces, false
		}
		faces[f] = t
	}
	return faces, len(fs) == len(ts)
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
