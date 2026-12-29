package breprecord

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/massmoment"
)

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

// RoundedShell is a proof that the body a record states is the outward shell of
// a rectangular block in Frame, under the record's placement, with every kept
// edge and corner rounded (massmoment.RoundedShell) and no coordinate rounded
// in floats. Like a SectionPair it holds for the faces it was stated for only.
type RoundedShell struct {
	Frame r3.Frame
	Shell massmoment.RoundedShell
	first *Face
	count int
}

// NewRoundedShell states shell for faces, which must not be empty.
func NewRoundedShell(faces []Face, frame r3.Frame, shell massmoment.RoundedShell) *RoundedShell {
	return &RoundedShell{Frame: frame, Shell: shell, first: &faces[0], count: len(faces)}
}

// ProvenShell is bp's RoundedShell. It is false where bp has none, or has faces
// other than the ones it was stated for.
func (bp Payload) ProvenShell() (RoundedShell, bool) {
	p := bp.RoundedShell
	if p == nil || len(bp.Faces) != p.count || &bp.Faces[0] != p.first {
		return RoundedShell{}, false
	}
	return *p, true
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
