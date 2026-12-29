package breprecord

import (
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/r3"
)

// SidePocketSection records the source cut and the shell levels needed to
// section the rounded cavity along the stack axis.
type SidePocketSection struct {
	Frame      r3.Frame
	Outer, Cut prismshell.BossRect
	// Inner is the cavity's box: Outer moved inward by Thickness, and out to
	// Outer at an opened side.
	Inner                                     prismshell.BossRect
	Open                                      [4]bool
	First, Sides                              int
	Base, Floor, Top, CavityBottom, Thickness float64
}
