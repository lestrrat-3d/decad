package stackedunion

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// pairSpread is how many vertex allowances a recorded boundary and the denoted
// one can lie apart. A line's points lie within its ends' allowance a. An arc
// takes its radius from its start, within a of the true radius; its start then
// lies within 2a of the true start, and its end, which may sit up to 2a off that
// circle, gives an angle within 4a of the true end. A point at the same fraction
// of both sweeps is then within 5a.
const pairSpread = 5

// pairedSection is the SectionPair of a Cut or Union of two plain prisms of
// axis-aligned lines and whole circles whose result is displaced by cut
// endpoints alone, and nil for every other build. Every wall of such a result
// lies on a recorded axis line or circle, its loops close on shared canonical
// vertices, and every such vertex lies within the face's Delta of the one it
// denotes. So each face's boundary and the denoted one pair up segment by
// segment (pairSpread), and filling both loops of a planar face pairs their
// interiors too.
func (b *ubBuild) pairedSection(out breprecord.Payload) *breprecord.SectionPair {
	delta := out.SectionDelta()
	if !(delta > 0) || b.holedUnion || b.many != nil || b.aliasCharge != 0 || !b.st.reexpress.Identity ||
		!pairableOperand(b.st.va) || !pairableOperand(b.st.vb) {
		return nil
	}
	for _, level := range b.levels {
		if level.Delta != 0 {
			return nil
		}
	}
	return breprecord.NewSectionPair(out.Faces, proofbound.ProductUpper(pairSpread, delta))
}

// pairableOperand reports an undisplaced prism whose loops hold only whole
// axis-aligned lines and whole circles. A stack proxy can omit other regions.
func pairableOperand(o Operand) bool {
	if !o.plainPrism || o.Proxy.SectionDelta != 0 {
		return false
	}
	for _, loop := range append([]sectionrecord.LoopRecord{o.Proxy.Profile.Outer}, o.Proxy.Profile.Holes...) {
		for _, segment := range loop.Segments {
			switch s := segment.(type) {
			case sectionrecord.LineSeg:
				if math.Abs(s.TEnd-s.TStart) != 1 || s.Start.U != s.End.U && s.Start.V != s.End.V {
					return false
				}
			case sectionrecord.CircleSeg:
				if math.Abs(s.TEnd-s.TStart) != 1 {
					return false
				}
			default:
				return false
			}
		}
	}
	return true
}
