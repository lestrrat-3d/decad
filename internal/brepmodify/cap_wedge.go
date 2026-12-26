package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breploop"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file states a finished blend for point queries, as the receiver and the wedges at its edges
// (agent-docs/point-containment-design.md §13).

// keepWedges sets the blend's source on body, which route E, L or V has built from r's record of the receiver from. A blend
// that is not wedges along planar faces alone keeps none.
func (r *brepLoopRead) keepWedges(ctx context.Context, from topo.Payload, body *topo.Body) error {
	bp, set := r.state.Payload, r.call.Loop
	if set == nil || r.call.Asym != nil || set.DcDelta != 0 || set.DsDelta != 0 ||
		bp.SectionDelta() != 0 || bp.InsetRim || bp.CarrierCharge != 0 || r.state.Displaced != nil {
		return nil
	}
	var wedges []breprecord.CapWedge
	if pp, ok := from.(prismrecord.Payload); ok {
		wedges = r.prismWedges(pp)
	} else if bp.AxialDelta() == 0 {
		var err error
		if wedges, err = r.loopWedges(ctx); err != nil {
			return err
		}
	}
	if len(wedges) == 0 {
		return nil
	}
	return breprecord.KeepBlendSource(ctx, body, &breprecord.BlendSource{From: from, Wedges: wedges})
}

// wedge is the band along loop loop of planar face face, at the call's setbacks.
func (r *brepLoopRead) wedge(face, loop int, sigma float64) breprecord.CapWedge {
	f, set := r.state.Payload.Faces[face], r.call.Loop
	out := breprecord.CapWedge{Frame: f.Frame, Region: *f.Region, Loop: loop, Level: f.Z0, LevelDelta: f.Z0Delta,
		Into: sigma, Dc: set.Dc, Ds: set.Ds, Round: r.call.LoopKind == breprecord.BandFillet, Fills: sigma > 0}
	if !f.Outward {
		out.Into = -sigma
	}
	return out
}

// loopWedges reads a selection of complete loops on any record. It is nil for every other selection: a loop network rounds
// the corners its loops share, and a split selection blends edges between the walls too.
func (r *brepLoopRead) loopWedges(ctx context.Context) ([]breprecord.CapWedge, error) {
	loops, err := r.fullSelection().admitLoops()
	if err == nil {
		err = r.classifyLoops(loops)
	}
	if err != nil {
		return nil, ctx.Err()
	}
	out := make([]breprecord.CapWedge, len(loops))
	for i, sel := range loops {
		out[i] = r.wedge(sel.Face, sel.Loop, sel.Sigma)
	}
	return out, nil
}

// prismWedges reads a selection of cap edges of the prism pp, whole loops or parts of them. It is nil where an edge lies on
// no cap.
func (r *brepLoopRead) prismWedges(pp prismrecord.Payload) []breprecord.CapWedge {
	var out []breprecord.CapWedge
	at := map[[2]int]int{}
	end := len(r.state.Payload.Faces) - 1 // the prism's face view lists the start cap and the end cap last
	view := breploop.Bind(r.state, r.input)
	for i := range view.Len() {
		found := false
		for _, ui := range view.Uses(i) {
			u := r.state.Topology.Uses[ui]
			if u.Part != brepgeom.LoopSeg {
				continue
			}
			key := [2]int{u.Face, u.Loop}
			if _, ok := at[key]; !ok {
				w := r.wedge(u.Face, u.Loop, -1)
				w.Selected, w.Denoted = make([]bool, len(r.state.Topology.Planar[u.Face][u.Loop])), pp.Z0Denoted
				if u.Face == end {
					w.Denoted = pp.Z1Denoted
				}
				at[key], out = len(out), append(out, w)
			}
			out[at[key]].Selected[u.Seg], found = true, true
		}
		if !found {
			return nil
		}
	}
	for i := range out {
		whole := true
		for _, s := range out[i].Selected {
			whole = whole && s
		}
		if whole {
			out[i].Selected = nil
		}
	}
	return out
}
