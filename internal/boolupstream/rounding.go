package boolupstream

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// CarryRounding gives result, a prism, stacked or brep record just built from operands, their blend rounding
// (prismrecord.Rounding): the result keeps the operands' curves, so it keeps how far they are from the exact ones. Only
// the normals of the result's walls read it.
func CarryRounding(result *topo.Body, operands ...*topo.Body) {
	carryRounding(result, false, operands)
}

// CarryOffsetRounding is CarryRounding for a shell of source, which also holds offsets of source's curves.
func CarryOffsetRounding(result, source *topo.Body) {
	carryRounding(result, true, []*topo.Body{source})
}

func carryRounding(result *topo.Body, offsets bool, operands []*topo.Body) {
	var sources []prismrecord.RoundingSource
	for _, body := range operands {
		sources = append(sources, RoundingOf(body.Payload)...)
	}
	if len(sources) == 0 {
		return
	}
	join := prismrecord.JoinRounding
	if offsets {
		join = prismrecord.JoinOffsetRounding
	}
	switch p := result.Payload.(type) {
	case prismrecord.Payload:
		p.Rounded = join(p.Frame, p.Xform, sources)
		result.Payload = p
	case stackedrecord.Payload:
		p.Rounded = join(p.Frame, p.Xform, sources)
		result.Payload = p
	case cupwall.Payload:
		p.Stack.Rounded = join(p.Stack.Frame, p.Stack.Xform, sources)
		result.Payload = p
	case breprecord.Payload:
		p.Faces = slices.Clone(p.Faces)
		for i := range p.Faces {
			p.Faces[i].Rounded = join(p.Faces[i].Frame, p.Xform, sources)
		}
		result.Payload = p
	default:
		return
	}
	prismrecord.CarryRounding(result, sources, offsets)
}

// RoundingOf is the rounding records payload holds.
func RoundingOf(payload topo.Payload) []prismrecord.RoundingSource {
	one := func(rounded *prismrecord.Rounding, view prismrecord.Payload) []prismrecord.RoundingSource {
		if rounded == nil {
			return nil
		}
		return []prismrecord.RoundingSource{{Rounded: rounded, Frame: view.Frame, Xform: view.Xform}}
	}
	switch p := payload.(type) {
	case prismrecord.Payload:
		return one(p.Rounded, p)
	case stackedrecord.Payload:
		return one(p.Rounded, prismrecord.Payload{Frame: p.Frame, Xform: p.Xform})
	case cupwall.Payload:
		return one(p.Stack.Rounded, prismrecord.Payload{Frame: p.Stack.Frame, Xform: p.Stack.Xform})
	case capblend.Payload:
		return one(p.Rounded, prismrecord.Payload{Frame: p.Frame, Xform: p.Xform})
	case draftrecord.Payload:
		return one(p.Rounded, prismrecord.Payload{Frame: p.Frame, Xform: p.Xform})
	case breprecord.Payload:
		var out []prismrecord.RoundingSource
		for _, f := range p.Faces {
			source := prismrecord.RoundingSource{Rounded: f.Rounded, Frame: f.Frame, Xform: p.Xform}
			if f.Rounded != nil && !slices.Contains(out, source) {
				out = append(out, source)
			}
		}
		return out
	}
	return nil
}
