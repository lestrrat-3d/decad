package prismtess

import (
	"context"
	"math"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// PrepareAlignedSTL is installed by the root package for the explicit writer.
var PrepareAlignedSTL func(context.Context, any, units.Value, *STLResult) error

// STLResult is private to the explicit writer. No mesh proof is published.
type STLResult struct {
	Mesh interface {
		Vertices() []r3.Vec
		Triangles() [][3]int
	}
	Aligned bool
}

const maxStations = 4096
const maxFacets = 16448

type sample struct {
	p      sectionrecord.Point2
	bound  proofbound.WalkEndBound
	sag    float64
	face   *topo.Face
	next   int
	lo, hi r3.Vec
}
type rim struct {
	first, end, walks  int
	circle             bool
	center             xy
	forward            survey2d.SegmentWalk
	sag, reach, radius float64
}
type privateMesh struct {
	vertices  [2 * maxStations]r3.Vec
	triangles [maxFacets][3]int
	nv, nt    int
}

func (p *privateMesh) Vertices() []r3.Vec  { return p.vertices[:p.nv:p.nv] }
func (p *privateMesh) Triangles() [][3]int { return p.triangles[:p.nt:p.nt] }

// Observation owns a single fixed workspace. All optional loops share
// the same sticky counter. Refusal never aborts the baseline build.
type Observation struct {
	pp                    prismrecord.Payload
	bottom, top           *topo.Face
	node                  *topo.Mesh
	left, n, loops, lifts int
	off, flip             bool
	tol, move             float64
	rims                  [16]rim
	samples               [maxStations]sample
	output                privateMesh
	audit                 capAudit
}

func (o *Observation) take(ctx context.Context, n int) bool {
	if o.off || n < 0 || n > o.left || (o.left>>7 != (o.left-n)>>7 && ctx.Err() != nil) {
		o.off = true
		return false
	}
	o.left -= n
	return true
}

// NewObservation reserves the complete arena up front, including candidate
// arrays, the edge index and scratch. The additional MiB covers fixed call
// frames, closures (at most 16), and the capture and refusal records.
func NewObservation(ctx context.Context, p prismrecord.Payload, mirror bool, tol units.Value) *Observation {
	if 2*unsafe.Sizeof(Observation{})+128+(1<<20) > 64<<20 || ctx.Err() != nil ||
		tol.Unit() != units.Millimeter || p.SurfaceResult || p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 ||
		!(p.Z1 > p.Z0) || p.BlendKind != "" || len(p.BlendSegs) != 0 || p.Carriers != nil || p.ExactCarriers != nil ||
		p.InsetBlend || len(p.Upstream) != 0 || len(p.Profile.Holes) == 0 || len(p.Profile.Holes) >= 16 ||
		p.Frame.U() != (r3.Vec{X: 1}) || p.Frame.V() != (r3.Vec{Y: 1}) || p.Frame.N() != (r3.Vec{Z: 1}) {
		return nil
	}
	b := p.Xform.Basis()
	// Only vertical extrusions and exact reflections across X- or Y-normal planes.
	if mirror {
		if b.EZ != (r3.Vec{Z: 1}) || (b.EX != (r3.Vec{X: 1}) || b.EY != (r3.Vec{Y: -1})) &&
			(b.EX != (r3.Vec{X: -1}) || b.EY != (r3.Vec{Y: 1})) || !p.Reflected() {
			return nil
		}
	} else if p.Xform != r3.Identity() {
		return nil
	}
	return &Observation{pp: p, flip: mirror, tol: tol.Base(), left: 2000000 - 256}
}

// BuildObserved uses the normal native builder. The observer is not a
// tessellation option and cannot be requested through dispatch.
func BuildObserved(ctx context.Context, b *topo.Body, p prismrecord.Payload, role func(int, int) string, chord float64, o *Observation) (*topo.Mesh, error) {
	m, e := build(ctx, b, p, role, chord, nil, true, nil, 0, nil, o)
	if o != nil {
		o.node = m
	}
	return m, e
}

func (o *Observation) loop(ctx context.Context, li int, l sectionrecord.LoopRecord) tessellation.Emission[*topo.Face] {
	if o == nil || !o.take(ctx, 1) {
		return nil
	}
	if li != o.loops || li >= len(o.rims) || len(l.Segments) > maxStations {
		o.off = true
		return nil
	}
	r := &o.rims[li]
	o.loops++
	r.first = o.n
	return func(i, first, prev int, w survey2d.SideWalk, start proofbound.WalkEndBound, c tessellation.ChordSamples[*topo.Face]) {
		if !o.take(ctx, 1) {
			return
		}
		n := len(c.Samples)
		if i != r.walks || first != o.n-r.first || n == 0 || n > maxStations-o.n || len(w.Segs) == 0 ||
			len(c.FaceOf) != n || len(c.BoundOf) != n || len(c.SagOf) != n || c.BoundOf[0] != start ||
			c.Samples[0] != (sectionrecord.Point2{U: w.StartU, V: w.StartV}) {
			o.off = true
			return
		}
		r.walks++
		for _, j := range w.Segs {
			if !o.take(ctx, 1) || j < 0 || j >= len(l.Segments) {
				o.off = true
				return
			}
			switch l.Segments[j].(type) {
			case sectionrecord.LineSeg, sectionrecord.ArcSeg, sectionrecord.CircleSeg:
			default:
				o.off = true
				return
			}
		}
		if s, ok := l.Segments[w.Segs[0]].(sectionrecord.CircleSeg); ok && li > 0 {
			if i != 0 || prev != 0 || len(w.Segs) != 1 || len(l.Segments) != 1 || !w.Closed || !w.IsCircular() ||
				s.CCW || s.TStart != 1 || s.TEnd != 0 || s.Radius.Unit() != units.Millimeter || n < 3 || n > 512 ||
				!(w.Radius > 0) || w.Radius != s.Radius.Base() || w.CU != s.Center.U || w.CV != s.Center.V ||
				w.Th0 != 2*math.Pi || w.Th1 != 0 || !w.StartBound.Derivable() || !w.EndBound.Derivable() ||
				!exactSum(w.CU, w.Radius) || math.Abs(w.StartU-(w.CU+w.Radius)) > start.U || math.Abs(w.StartV-w.CV) > start.V {
				o.off = true
				return
			}
			r.circle = true
			r.forward = survey2d.SegmentWalk{CU: w.CU, CV: w.CV, Radius: w.Radius, Th1: 2 * math.Pi}
		}
		for k, p := range c.Samples {
			if !o.take(ctx, 1) {
				return
			}
			b, sag := c.BoundOf[k], c.SagOf[k]
			if !b.Derivable() || b.U < 0 || b.V < 0 || !(sag >= 0 && sag <= o.tol) || c.FaceOf[k] == nil {
				o.off = true
				return
			}
			o.samples[o.n] = sample{p: p, bound: b, sag: sag, face: c.FaceOf[k], next: o.n + 1}
			o.n++
			r.sag = max(r.sag, sag)
		}
	}
}

func (o *Observation) finish(ctx context.Context, c tessellation.ChordSamples[*topo.Face]) {
	if !o.take(ctx, 1) {
		return
	}
	r := &o.rims[o.loops-1]
	r.end = o.n
	if r.end-r.first != len(c.Samples) || len(c.Samples) < 3 || c.Walks != r.walks || c.MaxSag != r.sag {
		o.off = true
		return
	}
	o.samples[r.end-1].next = r.first
	for i, p := range c.Samples {
		if !o.take(ctx, 1) {
			return
		}
		s := &o.samples[r.first+i]
		if s.p != p || s.bound != c.BoundOf[i] || s.face != c.FaceOf[i] || s.sag != c.SagOf[i] {
			o.off = true
			return
		}
	}
}

func (o *Observation) lift(ctx context.Context, j int, p sectionrecord.Point2, b proofbound.WalkEndBound, lo, hi r3.Vec, x, y float64) {
	if !o.take(ctx, 1) {
		return
	}
	if j != o.lifts || j >= o.n || o.samples[j].p != p || o.samples[j].bound != b ||
		!(x >= 0 && y >= 0 && max(x, y) <= o.tol) || lo.X != hi.X || lo.Y != hi.Y || !(lo.Z < hi.Z) ||
		!valid(lo) || !valid(hi) {
		o.off = true
		return
	}
	s := &o.samples[j]
	s.lo, s.hi = lo, hi
	o.lifts++
	for i := range o.loops {
		if !o.take(ctx, 1) {
			return
		}
		r := &o.rims[i]
		if j >= r.first && j < r.end {
			r.reach = max(r.reach, x, y)
			return
		}
	}
	o.off = true
}

func (o *Observation) indices(ctx context.Context, loops [][]int) {
	if o.off || len(loops) != o.loops {
		o.off = true
		return
	}
	for i, idx := range loops {
		if !o.take(ctx, 1) {
			return
		}
		r := &o.rims[i]
		if len(idx) != r.end-r.first {
			o.off = true
			return
		}
		for k, g := range idx {
			if !o.take(ctx, 1) || g != r.first+k {
				o.off = true
				return
			}
		}
	}
}
