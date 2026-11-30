package stepasm

import (
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// lengthScale is the model's length unit in millimetres (SA11). Every unit
// context must name the same length unit: a representation in another unit
// would be read at the wrong size.
func lengthScale(m *stepread.Model) (float64, error) {
	scales, err := stepbrep.ContextLengthScales(m)
	if err != nil {
		return 0, err
	}
	for _, s := range scales[min(1, len(scales)):] {
		if s != scales[0] {
			return 0, fmt.Errorf("%w: the model's representations use different length units (%v and %v mm)",
				decaderr.ErrUnsupported, scales[0], s)
		}
	}
	return stepbrep.LengthScale(m)
}

// placement reads the transform that maps a part's coordinates to the
// assembly's: the item_1 frame in the part's representation is carried onto the
// item_2 frame in the assembly's (SA9, SA10).
func (x *index) placement(u usage, leafRep, rootRep int, scale float64) (r3.Transform, error) {
	items, err := x.relationship(u, leafRep, rootRep)
	if err != nil {
		return r3.Transform{}, err
	}
	var frames [2]r3.Transform
	for i, item := range items {
		f, err := x.frame(item, scale)
		if err != nil {
			return r3.Transform{}, err
		}
		if frames[i], err = r3.FromFrame(f); err != nil {
			return r3.Transform{}, fmt.Errorf("%w: placement #%d: %w", decaderr.ErrUnsupported, item.ID, err)
		}
	}
	from, err := frames[0].Inverse()
	if err != nil {
		return r3.Transform{}, fmt.Errorf("%w: placement #%d: %w", decaderr.ErrUnsupported, items[0].ID, err)
	}
	placement, err := from.Then(frames[1])
	if err != nil {
		return r3.Transform{}, fmt.Errorf("%w: the placement of %s #%d: %w", decaderr.ErrUnsupported, nauoName, u.id, err)
	}
	return placement, nil
}

// frame reads an AXIS2_PLACEMENT_3D as a frame whose normal is its axis and
// whose first axis is its reference direction squared to the axis (SA10). Both
// directions must be stated: no default is taken.
func (x *index) frame(e stepread.Entity, scale float64) (r3.Frame, error) {
	if len(e.Params) < 4 {
		return r3.Frame{}, fmt.Errorf("%w: #%d is not an %s", ErrMalformed, e.ID, axisPlacement)
	}
	location, err := x.entity(e.Params[1], "location")
	if err != nil {
		return r3.Frame{}, err
	}
	if location.Name != "CARTESIAN_POINT" || len(location.Params) < 2 {
		return r3.Frame{}, fmt.Errorf("%w: #%d is not a CARTESIAN_POINT", ErrMalformed, location.ID)
	}
	o, err := triple(location.Params[1], location.ID)
	if err != nil {
		return r3.Frame{}, err
	}
	o = o.Scale(scale)
	if !finite(o) {
		return r3.Frame{}, fmt.Errorf("%w: placement #%d lies at a coordinate past the float range", decaderr.ErrUnsupported, e.ID)
	}
	var dirs [2]r3.Vec
	for i, what := range []string{"axis", "reference direction"} {
		v := e.Params[2+i]
		if _, null := v.(stepread.Null); null {
			return r3.Frame{}, fmt.Errorf("%w: placement #%d states no %s, and no default is taken", decaderr.ErrUnsupported, e.ID, what)
		}
		d, err := x.entity(v, what)
		if err != nil {
			return r3.Frame{}, err
		}
		if d.Name != "DIRECTION" || len(d.Params) < 2 {
			return r3.Frame{}, fmt.Errorf("%w: #%d is not a DIRECTION", ErrMalformed, d.ID)
		}
		raw, err := triple(d.Params[1], d.ID)
		if err != nil {
			return r3.Frame{}, err
		}
		var ok bool
		if dirs[i], ok = raw.Normalize(); !ok {
			return r3.Frame{}, fmt.Errorf("%w: placement #%d has a zero %s", ErrMalformed, e.ID, what)
		}
	}
	// r3 decides whether the reference direction is parallel to the axis: its
	// filtered cross product is exactly zero for parallel directions, where a
	// plain one leaves rounding noise that would read as a direction. The frame
	// (axis, reference) gives the reference squared off the axis as its V; the
	// placement's frame is (that, N), whose normal is the axis.
	g, err := r3.NewFrame(o, dirs[0], dirs[1])
	if err != nil {
		return r3.Frame{}, frameError(err, e.ID)
	}
	f, err := r3.NewFrame(o, g.V(), g.N())
	if err != nil {
		return r3.Frame{}, frameError(err, e.ID)
	}
	return f, nil
}

// frameError maps r3.NewFrame's refusals: a reference direction along the axis
// is ErrMalformed, anything else unsupported.
func frameError(err error, id int) error {
	if errors.Is(err, r3.ErrDegenerateFrame) {
		return fmt.Errorf("%w: placement #%d has its reference direction along its axis", ErrMalformed, id)
	}
	return fmt.Errorf("%w: placement #%d: %w", decaderr.ErrUnsupported, id, err)
}

// triple reads three finite numbers.
func triple(v stepread.Value, id int) (r3.Vec, error) {
	list, ok := v.(stepread.List)
	if !ok || len(list) != 3 {
		return r3.Vec{}, fmt.Errorf("%w: #%d does not hold three numbers", ErrMalformed, id)
	}
	var c [3]float64
	for i, n := range list {
		f, ok := n.(stepread.Number)
		if !ok || math.IsNaN(float64(f)) || math.IsInf(float64(f), 0) {
			return r3.Vec{}, fmt.Errorf("%w: #%d holds a value that is not a finite number", ErrMalformed, id)
		}
		c[i] = float64(f)
	}
	return r3.Vec{X: c[0], Y: c[1], Z: c[2]}, nil
}

func finite(v r3.Vec) bool {
	return !math.IsInf(v.X, 0) && !math.IsInf(v.Y, 0) && !math.IsInf(v.Z, 0)
}
