// Package facedeparture proves how far a face's true patch, edges and vertices lie from the surface the STEP writer
// (export) states for it (GapOf), and lets other packages read whether a face is chorded or charged. The root package
// installs the readers when it loads. It adds no public API.
package facedeparture

import (
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// ChordedReader reports whether a *decad.Face chords a curve (a nonzero ChordAllow on the node it holds). Any other
// value, which it cannot read, reports true. The root package sets it once at load time.
var ChordedReader func(face any) bool

// Chorded reports whether face chords a curve. Before the root package has installed ChordedReader it reports true.
func Chorded(face any) bool {
	if ChordedReader == nil {
		return true
	}
	return ChordedReader(face)
}

// ChargedReader reports whether a *decad.Face holds a charged wall (ChargedTag
// on the node it holds). Any other value, which it cannot read, reports true.
// The root package sets it once at load time.
var ChargedReader func(face any) bool

// Charged reports whether face is a curved face whose tag states a nonzero wall
// charge, or a plane whose tag states an ExtentDelta: the true wall may lie off
// the tag by that amount, so a reader that takes the tag's parameters as the
// wall's must not read it. Before the
// root package has installed ChargedReader it reports true, so a reader that
// only refuses on it refuses every face rather than admitting one unread.
func Charged(face any) bool {
	if ChargedReader == nil {
		return true
	}
	return ChargedReader(face)
}

// ChargedTag reports whether f's tag states a charge: a nonzero AxialDelta on
// a tag that is not a plane (a retained Cylinder wall whose true surface lies
// within it), or a nonzero ExtentDelta on a plane (an oblique wall whose true
// patch lies within it of the tag over the face). NaN is nonzero. A plane's
// AxialDelta is no charge here.
func ChargedTag(f *topo.Face) bool {
	if _, plane := f.Surface.(surfacegeom.Plane); plane {
		// An oblique wall's tag lies off its true plane by ExtentDelta over
		// the face's extent and not beyond it, so a reader that takes the tag
		// as the plane must not read it. NaN is nonzero.
		return f.ExtentDelta != 0
	}
	return f.HasAxialDelta && f.AxialDelta != 0
}

// TagIsRecord reports whether a face with a denoted surface has a tag that
// is exactly that surface, by exact rational equality on the recorded data
// (stitchflux.TagIsDenoted). A Cylinder or Torus tag is decided there. A Sphere tag also needs its radius to equal the record's (sphereRadiusIsRecord),
// which TagIsDenoted does not read. A Cone tag is never admitted:
// TagIsDenoted checks only that the meridian lines meet at one apex and that
// the axis is the record's, never the tag's own apex or half-angle, and the
// revolve builds both from a float apex and an atan2 half-angle. recordGapOf
// bounds how far such a tag lies off.
func TagIsRecord(f *topo.Face) bool {
	tagged := stitchflux.TaggedFace{Denoted: f.Denoted, Surface: f.Surface}
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			tagged.Curves = append(tagged.Curves, ce.Edge.Curve)
		}
	}
	switch s := f.Surface.(type) {
	case surfacegeom.Cylinder, surfacegeom.Torus:
		return stitchflux.TagIsDenoted(tagged)
	case surfacegeom.Sphere:
		return stitchflux.TagIsDenoted(tagged) && sphereRadiusIsRecord(f, s)
	}
	return false
}

// sphereRadiusIsRecord reports whether a sphere tag's radius equals its
// circular record's recorded radius exactly. A widened radius leaf refuses.
func sphereRadiusIsRecord(f *topo.Face, s surfacegeom.Sphere) bool {
	ex, ok := stitchflux.ExactRevolveOf(*f.Denoted)
	if !ok || ex.Radius == nil {
		return false
	}
	radius, ok := stitchflux.RatMillimetres(s.Radius)
	return ok && ex.Radius.Cmp(radius) == 0
}
