package breprecord

// SectionPair is a proof that a displaced record's boundary and the boundary it
// denotes each lie within Charge of the other. Only the build that made the
// faces states one, for those faces: a record whose faces were built again
// carries none (PairedCharge).
type SectionPair struct {
	Charge float64
	first  *Face
	count  int
}

// NewSectionPair states charge for faces, which must not be empty.
func NewSectionPair(faces []Face, charge float64) *SectionPair {
	return &SectionPair{Charge: charge, first: &faces[0], count: len(faces)}
}

// PairedCharge is the charge of bp's SectionPair. It is false where bp has
// none, or has faces other than the ones the proof was stated for.
func (bp Payload) PairedCharge() (float64, bool) {
	p := bp.SectionPair
	if p == nil || len(bp.Faces) != p.count || &bp.Faces[0] != p.first {
		return 0, false
	}
	return p.Charge, true
}
