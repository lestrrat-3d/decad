package revolveshell

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/pointcone"
	"github.com/lestrrat-3d/r3"
)

// sectorSeamMargin is the least angle, in radians, between the Revolve's seam
// and the end of a sector. It is far above the rounding of a placed angle and
// far below any station step, so two stations never stand closer than this.
const sectorSeamMargin = 1e-9

var errSectorSeam = fmt.Errorf("%w: a sector ends at the revolved section's seam", decaderr.ErrUnsupported)

// SectorSeamAnchor makes the Revolve's own seam a station of a sector join's
// ring, so each closed rim the sectors leave alone starts at the point it starts
// at on the Revolve. The seam is the angle zero of the section's AngleBasis.
type SectorSeamAnchor struct {
	// Sector is the sector whose root covers the seam, or -1.
	Sector int
	// Angle is the seam's angle in the frame of the first source, before the
	// motion of Sector. It is set only when Sector is not negative.
	Angle float64
}

// sectorSeamAnchor finds the source whose placed root sector covers the seam.
// sector is the root sector of the unplaced source.
func sectorSeamAnchor(basis facetproof.AngleBasis, sector [2]float64,
	sources []facetedrecord.Payload) (*SectorSeamAnchor, error) {
	seam := r3.Vec{Y: 1}
	if basis.General {
		seam = basis.E0
	}
	start := (sector[0]+sector[1])/2 - math.Pi
	for i, source := range sources {
		back, err := source.Xform.Inverse()
		if err != nil {
			return nil, fmt.Errorf("%w: placed sector has no inverse motion", decaderr.ErrUnsupported)
		}
		angle := basis.AngleAt(back.Apply(seam), start)
		if sector[0] < angle && angle < sector[1] {
			return &SectorSeamAnchor{Sector: i, Angle: angle}, nil
		}
	}
	return &SectorSeamAnchor{Sector: -1}, nil
}

// source returns the angle the source cap needs a root station at, or nil.
func (a *SectorSeamAnchor) source() *float64 {
	if a == nil || a.Sector < 0 {
		return nil
	}
	return &a.Angle
}

// at reports whether node, a root station of the unplaced cap, is the seam's
// station once sector i is placed.
func (a *SectorSeamAnchor) at(i int, node pointcone.SectorNode) bool {
	return a != nil && a.Sector == i && node.Angle == a.Angle+2*math.Pi
}

// admits reports whether the placed sector i covers the seam exactly when the
// anchor says so, with neither end within sectorSeamMargin of it.
func (a *SectorSeamAnchor) admits(i int, sector [2]float64) bool {
	if a == nil {
		return true
	}
	if min(math.Abs(sector[0]), math.Abs(sector[1])) <= sectorSeamMargin {
		return false
	}
	return (sector[0] < 0 && 0 < sector[1]) == (a.Sector == i)
}
