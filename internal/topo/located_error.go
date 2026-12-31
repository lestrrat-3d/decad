package topo

import (
	"math"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// MaxErrorCells caps the cells one LocatedError keeps. A record that would
// need more is not made, and its mesh states the unlocated bound alone.
const MaxErrorCells = 1 << 14

// Box is an axis-aligned box.
type Box struct{ Lo, Hi r3.Vec }

// BoxOf is the box of points, which must not be empty.
func BoxOf(points ...r3.Vec) Box {
	b := Box{Lo: points[0], Hi: points[0]}
	for _, p := range points[1:] {
		b = b.With(Box{Lo: p, Hi: p})
	}
	return b
}

// With is the box of b and o.
func (b Box) With(o Box) Box {
	return Box{Lo: r3.NewVec(min(b.Lo.X, o.Lo.X), min(b.Lo.Y, o.Lo.Y), min(b.Lo.Z, o.Lo.Z)),
		Hi: r3.NewVec(max(b.Hi.X, o.Hi.X), max(b.Hi.Y, o.Hi.Y), max(b.Hi.Z, o.Hi.Z))}
}

// Common is the box of the points in both b and o. ok is false where there is none.
func (b Box) Common(o Box) (common Box, ok bool) {
	if !b.Meets(o) {
		return Box{}, false
	}
	return Box{Lo: r3.NewVec(max(b.Lo.X, o.Lo.X), max(b.Lo.Y, o.Lo.Y), max(b.Lo.Z, o.Lo.Z)),
		Hi: r3.NewVec(min(b.Hi.X, o.Hi.X), min(b.Hi.Y, o.Hi.Y), min(b.Hi.Z, o.Hi.Z))}, true
}

// Grown is b moved out by at least by on every side.
func (b Box) Grown(by float64) Box {
	down := func(v float64) float64 { return math.Nextafter(v-by, math.Inf(-1)) }
	up := func(v float64) float64 { return math.Nextafter(v+by, math.Inf(1)) }
	return Box{Lo: r3.NewVec(down(b.Lo.X), down(b.Lo.Y), down(b.Lo.Z)), Hi: r3.NewVec(up(b.Hi.X), up(b.Hi.Y), up(b.Hi.Z))}
}

// Meets reports whether b and o share a point.
func (b Box) Meets(o Box) bool {
	return b.Lo.X <= o.Hi.X && o.Lo.X <= b.Hi.X && b.Lo.Y <= o.Hi.Y && o.Lo.Y <= b.Hi.Y && b.Lo.Z <= o.Hi.Z && o.Lo.Z <= b.Hi.Z
}

// ErrorCell is a box holding a part of the symmetric difference between a held
// mesh and the true body, and an upper bound on that part's volume in mm³.
type ErrorCell struct {
	Box
	Volume float64
	// Assumed says that no proof places the part in Box: the box of a faceted body's held mesh can miss a true lump that
	// the mesh lost. Within and WithinProven count such a cell everywhere.
	Assumed bool
}

// LocatedError says where a mesh's volume error lies
// (agent-docs/tessellation-design.md §2.1). The symmetric difference of the
// held solid and the true one is covered by a part in each cell and a rest of
// at most Rest anywhere. It is a value about one mesh and one VolSymDiff: Of
// drops it for any other. Cells are shared and never written.
type LocatedError struct {
	Cells []ErrorCell
	Rest  float64
	// Here says that the cells serve only the operation that reads this mesh: its result records the mesh as one cell.
	// Summed again through a later record, many cells rounded up would exceed that one figure in the last places.
	Here bool

	// whole holds the held solid and the true one where wholeOK is set (Enclosing).
	whole   Box
	wholeOK bool

	verts  *r3.Vec
	tris   *[3]int
	nv, nt int
	total  float64
	// late makes Cells where they are not made yet.
	late func() []ErrorCell
	once sync.Once
}

// NewLateLocatedError is NewLocatedError whose cells are made when Of is first asked for them. cells returns nil where it
// cannot state them, and Of then gives nil.
func NewLateLocatedError(verts []r3.Vec, tris [][3]int, total float64, cells func() []ErrorCell, rest float64) *LocatedError {
	e := NewLocatedError(verts, tris, total, nil, rest)
	if e != nil {
		e.late = cells
	}
	return e
}

// NewLocatedError states cells and rest for the held mesh verts and tris whose
// symmetric difference is at most total. It returns nil for an empty mesh, for
// more than MaxErrorCells cells and for a figure that is not finite.
func NewLocatedError(verts []r3.Vec, tris [][3]int, total float64, cells []ErrorCell, rest float64) *LocatedError {
	if len(verts) == 0 || len(tris) == 0 || len(cells) > MaxErrorCells || !(rest >= 0) || proofbound.IsNonFinite(rest) {
		return nil
	}
	return &LocatedError{Cells: cells, Rest: rest, verts: &verts[0], tris: &tris[0], nv: len(verts), nt: len(tris), total: total}
}

// Enclosing states that box holds the held solid and the true one, and returns e. Only the maker of a new e calls it. A nil
// e gives nil.
func (e *LocatedError) Enclosing(box Box) *LocatedError {
	if e != nil {
		e.whole, e.wholeOK = box, true
	}
	return e
}

// Enclosure is a box proven to hold the held solid, whose box is held, and the true one. What the held solid misses is in
// the error, so where every part of the error has a proven place the cells give the box. ok is false where nothing does. It
// reads each cell once and charges nothing.
func (e *LocatedError) Enclosure(held Box) (whole Box, ok bool) {
	if e.wholeOK {
		return e.whole.With(held), true
	}
	if e.Rest > 0 {
		return Box{}, false
	}
	for _, c := range e.Cells {
		if c.Assumed {
			return Box{}, false
		}
		held = held.With(c.Box)
	}
	return held, true
}

// hereAs is out, serving only where source does.
func (out *LocatedError) hereAs(source *LocatedError) *LocatedError {
	if out != nil {
		out.Here = source.Here
	}
	return out
}

// Of returns e when it was stated for this mesh and this total, else nil. A nil
// e gives nil.
func (e *LocatedError) Of(verts []r3.Vec, tris [][3]int, total float64) *LocatedError {
	if e == nil || len(verts) != e.nv || len(tris) != e.nt || &verts[0] != e.verts || &tris[0] != e.tris || total != e.total {
		return nil
	}
	if e.late != nil {
		e.once.Do(func() { e.Cells = e.late() })
		if e.Cells == nil || len(e.Cells) > MaxErrorCells {
			return nil
		}
	}
	return e
}

// Moved restates e for the mesh verts and tris, whose symmetric difference from
// the same true body is at most total, where that mesh and e's differ by a
// volume of at most swept. That volume may lie anywhere, so it joins Rest. A nil
// e gives nil.
func (e *LocatedError) Moved(verts []r3.Vec, tris [][3]int, total, swept float64) *LocatedError {
	if e == nil {
		return nil
	}
	out := NewLocatedError(verts, tris, total, e.Cells, proofbound.AbsSumUpper(e.Rest, swept)).hereAs(e)
	if e.wholeOK && out != nil {
		// The true body is the same one, so only the new held solid can leave the box.
		out.Enclosing(e.whole.With(BoxOf(verts...)))
	}
	return out
}

// AppendSliver appends the cells of a sliver of volume at most volume whose
// section is the same along the whole of its length. The sliver lies within by
// of the quadrilateral with corners b0 and b1 at one end and t0 and t1 at the
// other. Each of slices equal lengths holds an equal share, and its cell is the
// box of that length's corners, grown by the sum of by and the interpolation's
// rounding.
// Each cell charges budget one step.
func AppendSliver(budget *proofbound.WorkBudget, cells []ErrorCell, b0, b1, t0, t1 r3.Vec, by, volume float64, slices int) ([]ErrorCell, error) {
	wide := 0.0
	for _, p := range [...]r3.Vec{b0, b1, t0, t1} {
		wide = max(wide, math.Abs(p.X), math.Abs(p.Y), math.Abs(p.Z))
	}
	by = proofbound.AbsSumUpper(by, 0x1p-48*wide)
	share := proofbound.DivUpper(volume, float64(slices))
	p0, p1 := b0, b1
	for k := range slices {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		f := float64(k+1) / float64(slices)
		q0, q1 := b0.Add(t0.Sub(b0).Scale(f)), b1.Add(t1.Sub(b1).Scale(f))
		cells = append(cells, ErrorCell{Box: BoxOf(p0, p1, q0, q1).Grown(by), Volume: share})
		p0, p1 = q0, q1
	}
	return cells, nil
}

// AppendTubes appends one cell per facet of a held mesh whose true surface runs within bound of the facet it lies
// under. It also returns the sum of the cells' volumes.
//
// Moving each true piece straight onto its facet sweeps every point that changes sides, and no point of that motion
// leaves the points within bound of the facet. So the symmetric difference lies in those tubes. flat, where it
// is set for a facet, states that the facet stands for a part of a plane and lies within place of that plane. Its piece
// first moves within the plane, which sweeps nothing, and then onto the facet, within place of it.
//
// For a triangle of area A and perimeter P the tube of radius b has the volume 2·A·b + π/2·P·b² + 4/3·π·b³ (Steiner).
// This is not a displacement times an area, which a distance alone does not prove (agent-docs/tessellation-design.md
// §11). Each facet charges budget one step.
func AppendTubes(budget *proofbound.WorkBudget, cells []ErrorCell, verts []r3.Vec, tris [][3]int, flat []bool,
	bound, place float64) ([]ErrorCell, float64, error) {
	volumes := make([]float64, 0, len(tris))
	for i, t := range tris {
		if err := budget.Step(); err != nil {
			return nil, 0, err
		}
		a, b, c, radius := verts[t[0]], verts[t[1]], verts[t[2]], bound
		if len(flat) == len(tris) && flat[i] {
			radius = place
		}
		if radius == 0 {
			continue
		}
		volume := tubeVolume(a, b, c, radius)
		volumes = append(volumes, volume)
		cells = append(cells, ErrorCell{Box: BoxOf(a, b, c).Grown(radius), Volume: volume})
	}
	return cells, proofbound.AbsSumUpper(volumes...), nil
}

// tubeVolume bounds the volume of the points within radius of the triangle a, b, c.
func tubeVolume(a, b, c r3.Vec, radius float64) float64 {
	area := proofbound.PerturbedTriangleAreaUpper(a, b, c, 0)
	around := proofbound.AbsSumUpper(proofbound.DvLenUpper(proofbound.HeldDelta(b, a)),
		proofbound.DvLenUpper(proofbound.HeldDelta(c, b)), proofbound.DvLenUpper(proofbound.HeldDelta(a, c)))
	// 1.6 and 4.2 lie above π/2 and 4π/3.
	return proofbound.ProductUpper(radius, proofbound.AbsSumUpper(proofbound.ProductUpper(2, area),
		proofbound.ProductUpper(radius, proofbound.AbsSumUpper(proofbound.ProductUpper(1.6, around),
			proofbound.ProductUpper(4.2, radius)))))
}

// MergeCells joins neighbours in cells, each pair to the box and the volume of
// both, until at most MaxErrorCells are left. It returns cells itself when they
// already fit. Each cell written charges budget one step.
func MergeCells(budget *proofbound.WorkBudget, cells []ErrorCell) ([]ErrorCell, error) {
	for len(cells) > MaxErrorCells {
		merged := make([]ErrorCell, 0, (len(cells)+1)/2)
		for i := 0; i < len(cells); i += 2 {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			c := cells[i]
			if i+1 < len(cells) {
				d := cells[i+1]
				c = ErrorCell{Box: c.With(d.Box), Volume: proofbound.AbsSumUpper(c.Volume, d.Volume), Assumed: c.Assumed || d.Assumed}
			}
			merged = append(merged, c)
		}
		cells = merged
	}
	return cells, nil
}

// Within bounds the error volume inside the union of boxes: Rest, every cell
// that meets one of them and every Assumed one. Each test of a cell against a box charges budget one
// step.
func (e *LocatedError) Within(budget *proofbound.WorkBudget, boxes ...Box) (float64, error) {
	sum := e.Rest
	for _, c := range e.Cells {
		for _, b := range boxes {
			if err := budget.Step(); err != nil {
				return 0, err
			}
			if c.Assumed || c.Meets(b) {
				sum = proofbound.AbsSumUpper(sum, c.Volume)
				break
			}
		}
	}
	return min(sum, e.total), nil
}

// WithinProven is Within for the box holding a mesh, together with the proven cells of with, which may be nil. A cell of
// e whose place is Assumed counts wherever it lies. body, where it is set, is a box proven to hold all the points that count,
// and leaves out the proven cells clear of it. The caller has charged the cells of both.
func (e *LocatedError) WithinProven(mesh Box, with *LocatedError, body *Box) float64 {
	var around Box
	some := false
	if with != nil {
		for _, c := range with.Cells {
			if c.Assumed {
				continue
			}
			if !some {
				around, some = c.Box, true
			}
			around = around.With(c.Box)
		}
	}
	sum := e.Rest
	for _, c := range e.Cells {
		if c.Assumed || (c.Meets(mesh) || some && c.Meets(around)) && (body == nil || c.Meets(*body)) {
			sum = proofbound.AbsSumUpper(sum, c.Volume)
		}
	}
	return min(sum, e.total)
}

// Image carries e through a map to the mesh verts and tris whose symmetric
// difference is at most total. point maps a point in floats and miss bounds how
// far that lands from its true image for every point of a box. factor bounds the map's volume factor
// from above, and least is a lower bound on what the map alone makes of the
// source's total; the rest of total is the image's own rounding, which joins
// Rest. Each cell read charges budget one step. A nil e has a nil image.
func (e *LocatedError) Image(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, total float64,
	point func(r3.Vec) r3.Vec, miss func(Box) float64, factor float64, least *big.Rat) (*LocatedError, error) {
	if e == nil || proofbound.IsNonFinite(total) {
		return nil, nil //nolint:nilnil // an error with no place has an image with none
	}
	mapped := func(c Box) Box {
		var corners [8]r3.Vec
		for k := range corners {
			p := c.Lo
			if k&1 != 0 {
				p.X = c.Hi.X
			}
			if k&2 != 0 {
				p.Y = c.Hi.Y
			}
			if k&4 != 0 {
				p.Z = c.Hi.Z
			}
			corners[k] = point(p)
		}
		return BoxOf(corners[:]...).Grown(miss(c))
	}
	cells := make([]ErrorCell, len(e.Cells))
	for i, c := range e.Cells {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		cells[i] = ErrorCell{Box: mapped(c.Box), Volume: proofbound.ProductUpper(c.Volume, factor), Assumed: c.Assumed}
	}
	extra := new(big.Rat).Sub(new(big.Rat).SetFloat64(total), least)
	rest := proofbound.AbsSumUpper(proofbound.ProductUpper(e.Rest, factor), max(0, proofbound.RatFloatUp(extra)))
	out := NewLocatedError(verts, tris, total, cells, rest).hereAs(e)
	if e.wholeOK && out != nil {
		out.Enclosing(mapped(e.whole).With(BoxOf(verts...)))
	}
	return out, nil
}

// MapMiss bounds how far a float evaluation of an affine map with coefficients
// at most size in magnitude lands from the exact image of a point of b, move
// being the map's translation. Four products and their sums lose under 2^-48 of
// the terms' magnitudes; 2^-40 covers any order of them.
func MapMiss(b Box, move r3.Vec, size float64) float64 {
	return proofbound.ProductUpper(0x1p-40, proofbound.AbsSumUpper(
		proofbound.ProductUpper(size, proofbound.AbsSumUpper(max(-b.Lo.X, b.Hi.X), max(-b.Lo.Y, b.Hi.Y), max(-b.Lo.Z, b.Hi.Z))),
		move.X, move.Y, move.Z))
}
