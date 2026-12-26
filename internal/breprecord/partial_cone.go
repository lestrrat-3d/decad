package breprecord

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is the part of §4.3a (agent-docs/modify-design.md Part G) whose chain runs along arcs: a chamfer band of
// planar and conical strips that join at exact tangent corners.

// HasSelectedArc reports whether the band takes an arc of its loop.
func (b LoopBand) HasSelectedArc() bool {
	for i, on := range b.Selected {
		if !on {
			continue
		}
		if _, ok := b.Orig.Segments[i].(sectionrecord.ArcSeg); ok {
			return true
		}
	}
	return false
}

// AdmitSmoothChamfer is the gate of a chamfer chain with arcs on the outline orig, whose walks are walks. Every free end
// lies on a line, every inner corner is an exact tangent join, and every arc has its material inside and a radius above
// the setback, or exactly the setback, where the strip ends in a tip. It returns which arcs do that.
func AdmitSmoothChamfer(orig sectionrecord.LoopRecord, walks []survey2d.SideWalk, selected []bool, setback capblend.Setback) ([]bool, error) {
	n := len(selected)
	refuse := func(why string) error {
		return fmt.Errorf(`%w: a chamfer along part of an outline with arcs %s`, decaderr.ErrUnsupported, why)
	}
	if len(walks) != n || len(orig.Segments) != n {
		return nil, refuse(`reads two recorded walks as one`)
	}
	tip := make([]bool, n)
	for i, on := range selected {
		prev, next := (i+n-1)%n, (i+1)%n
		if !on {
			continue
		}
		if selected[prev] && !capband.JoinIsG1(orig.Segments[prev], orig.Segments[i]) {
			return nil, refuse(`has an inner corner that is not exactly tangent`)
		}
		w := walks[i]
		if w.IsLine() {
			continue
		}
		switch {
		case !w.IsCircular() || w.Closed || w.Th1 <= w.Th0:
			return nil, refuse(`takes a curve that is no arc with the material inside it`)
		case !selected[prev] || !selected[next]:
			return nil, refuse(`ends on an arc`)
		case filletband.SphereWalk(w, setback.Dc) && setback.DcDelta == 0 && walks[prev].IsLine() && walks[next].IsLine():
			tip[i] = true
		case !(w.Radius > proofbound.AbsSumUpper(setback.Dc, setback.DcDelta, w.RadiusBound)):
			return nil, refuse(`is wider than an arc it follows`)
		}
	}
	return tip, nil
}

// attachSmoothChamferBand builds the band's strips over the record's open edges (capblend.BuildOpenBand) and reads their
// share of the body's sums as bandMassOf reads a complete loop's.
func attachSmoothChamferBand(ctx context.Context, alloc topo.Alloc, body *topo.Body, ref provenance.Producer,
	bp Payload, bi int, open openSet, e brepgeom.Embed, work *freeform.FreeformWork) ([]*topo.Face, []capblend.Patch, bandMass, error) {
	fail := func(err error) ([]*topo.Face, []capblend.Patch, bandMass, error) { return nil, nil, bandMass{}, err }
	b := bp.LoopBands[bi]
	f := bp.Faces[b.Face]
	if b.Loop != 0 || b.Sigma != -1 {
		return fail(fmt.Errorf(`%w: a chamfer along arcs takes an outer outline whose walls run into the body`, decaderr.ErrUnsupported))
	}
	cl, err := capblend.OneLoopCornerLoop(proofbound.NewWorkBudget(ctx), b.Orig, work)
	if err != nil {
		return fail(err)
	}
	tip, err := AdmitSmoothChamfer(b.Orig, cl.Walks, b.Selected, b.Setback)
	if err != nil {
		return fail(err)
	}
	n := len(cl.Walks)
	contour := f.RegionLoop(b.Loop)
	in := capblend.OpenBand{Walks: cl.Walks, Selected: b.Selected, Delta: f.Delta,
		Joins: make([]offset2d.Join, n), Side: make([]*topo.Edge, n), Cap: make([]*topo.Edge, n), Pole: make([]*topo.Vertex, n),
		Terminal: func(capV, sideV *topo.Vertex) *topo.Edge {
			return partialChamferTerminal(open.terminal[bi], capV, sideV)
		}}
	for k, w := range cl.Walks {
		in.Joins[k] = offset2d.Join{VertU: w.StartU, VertV: w.StartV, M: sectionrecord.Point2{U: w.StartU, V: w.StartV}}
	}
	at := 0
	for i, on := range b.Selected {
		if !on {
			continue
		}
		if at >= len(open.side[bi]) {
			return fail(fmt.Errorf(`%w: a chamfer along arcs lacks an edge at its side level`, decaderr.ErrUnsupported))
		}
		in.Side[i] = open.side[bi][at].Edge
		at++
		next := (i + 1) % n
		in.Joins[i].G1 = b.Selected[(i+n-1)%n]
		if tip[i] {
			continue
		}
		if b.CapWalk[i] < 0 || open.capBySeg[bi][b.CapWalk[i]] == nil {
			return fail(fmt.Errorf(`%w: a chamfer along arcs lacks an edge on its face`, decaderr.ErrUnsupported))
		}
		in.Cap[i] = open.capBySeg[bi][b.CapWalk[i]]
		cw, err := boundarywalk.WalkOf(contour.Segments[b.CapWalk[i]], work)
		if err != nil {
			return fail(err)
		}
		in.Joins[i].M = sectionrecord.Point2{U: cw.StartU, V: cw.StartV}
		in.Joins[next].M = sectionrecord.Point2{U: cw.EndU, V: cw.EndV}
	}
	if at != len(open.side[bi]) {
		return fail(fmt.Errorf(`%w: a chamfer along arcs has an edge no strip takes`, decaderr.ErrUnsupported))
	}
	for i := range tip {
		if !tip[i] {
			continue
		}
		// The straight strips on both sides end in the tip: it is one vertex of theirs, at the arc's recorded centre.
		w, prev, next := cl.Walks[i], in.Cap[(i+n-1)%n], in.Cap[(i+1)%n]
		pole := sectionrecord.Point2{U: w.CU, V: w.CV}
		if prev.End != next.Start || in.Joins[i].M != pole || in.Joins[(i+1)%n].M != pole {
			return fail(fmt.Errorf(`%w: a chamfer's cone does not end in one point`, decaderr.ErrUnsupported))
		}
		in.Pole[i] = prev.End
	}
	cbp := b.view(f, bp.Xform)
	band, err := capblend.BuildOpenBand(ctx, topo.Env{Doc: body.Doc, Ref: ref, Alloc: alloc}, body, cbp, f.Z0, b.MatSign(f), in)
	if err != nil {
		return fail(err)
	}
	geom := make([]capblend.Patch, len(band.Patches))
	for p, patch := range band.Patches {
		role := b.PatchRole(p)
		patch.Origins = []provenance.Ref{{Producer: ref, Role: role}}
		geom[p] = capblend.Patch{Role: role, Geom: band.Geom[p]}
	}
	readings, err := capblend.ReadOpenBandMass(ctx, b.Orig, contour, cbp, band, f.Z0, b.MatSign(f))
	if err != nil {
		return fail(err)
	}
	mass, err := bandMassFrom(readings, b, e, work)
	if err != nil {
		return fail(err)
	}
	return band.Patches, geom, mass, nil
}
