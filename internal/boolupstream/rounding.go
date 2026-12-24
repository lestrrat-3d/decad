package boolupstream

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// carryRounding gives result, a prism, stacked or brep record an analytic Boolean just built, the blend rounding of its
// operands (prismrecord.Rounding): the Boolean keeps the operands' curves, so it keeps how far they are from the exact
// ones. Only the normals of the result's walls read it.
func carryRounding(result *topo.Body, operands ...*topo.Body) {
	var sources []prismrecord.RoundingSource
	for _, body := range operands {
		sources = append(sources, roundingOf(body.Payload)...)
	}
	if len(sources) == 0 {
		return
	}
	prismrecord.CarryRounding(result, sources)
	switch p := result.Payload.(type) {
	case prismrecord.Payload:
		p.Rounded = prismrecord.JoinRounding(p.Frame, p.Xform, sources)
		result.Payload = p
	case stackedrecord.Payload:
		p.Rounded = prismrecord.JoinRounding(p.Frame, p.Xform, sources)
		result.Payload = p
	case breprecord.Payload:
		p.Faces = slices.Clone(p.Faces)
		for i := range p.Faces {
			p.Faces[i].Rounded = prismrecord.JoinRounding(p.Faces[i].Frame, p.Xform, sources)
		}
		result.Payload = p
	}
}

// roundingOf is the rounding records payload holds.
func roundingOf(payload topo.Payload) []prismrecord.RoundingSource {
	switch p := payload.(type) {
	case prismrecord.Payload:
		if p.Rounded != nil {
			return []prismrecord.RoundingSource{{Rounded: p.Rounded, Frame: p.Frame, Xform: p.Xform}}
		}
	case stackedrecord.Payload:
		if p.Rounded != nil {
			return []prismrecord.RoundingSource{{Rounded: p.Rounded, Frame: p.Frame, Xform: p.Xform}}
		}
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
