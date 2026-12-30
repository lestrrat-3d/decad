package topo

// FaceTruth is what a producer states of the true patch under a face past its Surface. The record is immutable, and faces
// may share one: SetTruth replaces it.
type FaceTruth struct {
	// Cylinder is facetedrecord.Group.TrueCylinder on a face of a mesh Boolean, nil for every other face.
	Cylinder *TrueCylinder
	// Wall is facetedrecord.Group.TrueWall on a face of a mesh Boolean, or the exact surface a sweep or a loft states of its
	// own wall. It is nil for every other face.
	Wall *TrueWall
	// Split names the one true face this held face is a part of, nil where the face stands for a true face of its own. An
	// edge between two faces with the same Split is a line of the mesh, and no edge of the true boundary.
	Split *SplitFace
	// Drawn is the exact plane of a straight prism wall whose tag is only a rounding of it, nil for every other face. A
	// face of a mesh Boolean states it through its TruePlane.
	Drawn *DrawnPlane
	// AreaPlane is facetedrecord.Group.AreaPlane on a face of a mesh Boolean, nil for every other face.
	AreaPlane *TruePlane
	// AreaWall is facetedrecord.Group.AreaWall on a face of a mesh Boolean, nil for every other face.
	AreaWall *TrueWall
}

// Truth returns what is stated of f's true patch.
func (f *Face) Truth() FaceTruth {
	if f.truth == nil {
		return FaceTruth{}
	}
	return *f.truth
}

// SetTruth states t of f's true patch, in place of all that was stated.
func (f *Face) SetTruth(t FaceTruth) {
	f.truth = nil
	if t != (FaceTruth{}) {
		f.truth = &t
	}
}

// TrueCylinder is FaceTruth.Cylinder.
func (f *Face) TrueCylinder() *TrueCylinder { return f.Truth().Cylinder }

// TrueWall is FaceTruth.Wall.
func (f *Face) TrueWall() *TrueWall { return f.Truth().Wall }

// Split is FaceTruth.Split.
func (f *Face) Split() *SplitFace { return f.Truth().Split }

// SetTrueCylinder states c of f's true patch and keeps the rest.
func (f *Face) SetTrueCylinder(c *TrueCylinder) {
	t := f.Truth()
	t.Cylinder = c
	f.SetTruth(t)
}

// SetTrueWall states w of f's true patch and keeps the rest.
func (f *Face) SetTrueWall(w *TrueWall) {
	t := f.Truth()
	t.Wall = w
	f.SetTruth(t)
}
