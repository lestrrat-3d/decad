package stepasm

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/stepread"
)

// colourChain is the entities a STYLED_ITEM's style passes through to its
// COLOUR_RGB, each with the parameter that holds its next step and whether
// that parameter is a list of exactly one reference.
var colourChain = []struct {
	name  string
	param int
	list  bool
}{
	{"PRESENTATION_STYLE_ASSIGNMENT", 0, true},
	{"SURFACE_STYLE_USAGE", 1, false},
	{"SURFACE_SIDE_STYLE", 1, true},
	{"SURFACE_STYLE_FILL_AREA", 0, false},
	{"FILL_AREA_STYLE", 1, true},
	{"FILL_AREA_STYLE_COLOUR", 1, false},
}

// colour is a product's colour (SA13), and whether it has one: only when
// every one of its items has exactly one STYLED_ITEM, each resolving through one
// reference per step of the decad chain to a COLOUR_RGB, and all of them give
// the same RGB. A channel of a COLOUR_RGB reached this way that is not a number
// in [0, 1] is ErrMalformed; any other departure gives no colour.
func (x *index) colour(items []int) ([3]uint8, bool, error) {
	var out [3]uint8
	for i, item := range items {
		styled := x.styled[item]
		if len(styled) != 1 {
			return [3]uint8{}, false, nil
		}
		rgb, ok, err := x.styledColour(x.m.Entities[styled[0]])
		if err != nil || !ok {
			return [3]uint8{}, false, err
		}
		if i > 0 && out != rgb {
			return [3]uint8{}, false, nil
		}
		out = rgb
	}
	return out, len(items) > 0, nil
}

// styledColour follows one STYLED_ITEM down the decad chain.
func (x *index) styledColour(e stepread.Entity) ([3]uint8, bool, error) {
	if e.Name != "STYLED_ITEM" || len(e.Params) < 3 {
		return [3]uint8{}, false, nil
	}
	next, ok := single(e.Params[1], true)
	if !ok {
		return [3]uint8{}, false, nil
	}
	for _, step := range colourChain {
		cur, ok := x.m.Entities[int(next)]
		if !ok || cur.Name != step.name || len(cur.Params) <= step.param {
			return [3]uint8{}, false, nil
		}
		if step.name == "SURFACE_STYLE_USAGE" {
			if side, _ := cur.Params[0].(stepread.Enum); side != "BOTH" {
				return [3]uint8{}, false, nil
			}
		}
		if next, ok = single(cur.Params[step.param], step.list); !ok {
			return [3]uint8{}, false, nil
		}
	}
	rgb, ok := x.m.Entities[int(next)]
	if !ok || rgb.Name != "COLOUR_RGB" || len(rgb.Params) < 4 {
		return [3]uint8{}, false, nil
	}
	var out [3]uint8
	for i, v := range rgb.Params[1:4] {
		n, ok := v.(stepread.Number)
		if !ok || !(n >= 0 && n <= 1) {
			return [3]uint8{}, false, fmt.Errorf("%w: colour #%d has a channel that is not a number in [0, 1]", ErrMalformed, rgb.ID)
		}
		out[i] = uint8(math.Round(float64(n) * 255))
	}
	return out, true, nil
}

// single reads a reference, or a list of exactly one reference when list is
// set.
func single(v stepread.Value, list bool) (stepread.Ref, bool) {
	if list {
		l, ok := v.(stepread.List)
		if !ok || len(l) != 1 {
			return 0, false
		}
		v = l[0]
	}
	ref, ok := v.(stepread.Ref)
	return ref, ok
}
