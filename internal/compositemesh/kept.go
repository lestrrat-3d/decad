package compositemesh

import (
	"context"
	"maps"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/keptmesh"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Piece is what the mesh of one span leaves in its Mesh.Kept for the joined mesh: its vertices before the placement, and the
// room of its facet checks, nil where it has none.
type Piece interface {
	Parts() (unplaced []r3.Vec, room *keptmesh.Room)
}

// Kept is what the mesh of a composite sweep leaves for the same record under another placement (agent-docs/tessellation-design.md
// §1.1). It names faces by role and holds no body. Everything but the answers in rooms is immutable.
type Kept struct {
	spans     []sweeprecord.SpanPayload
	xform     r3.Transform
	counts    map[StationKey]int
	angular   []int
	boundary  bool
	all       bool
	coordMax  float64
	unplaced  []r3.Vec
	triangles [][3]int
	runs      []run
	bounds    map[string]float64
	rooms     []*keptmesh.Room
	// volume is a lower bound on the volume the mesh encloses, 0 for a sheet.
	volume, coordBound, areaSlack, volSymDiff float64
	symDiffOK                                 bool
}

// run names the face of the triangles up to end that no run before it names.
type run struct {
	role string
	end  int
}

// keeper collects a Kept while the pieces are joined. It is nil for a mesh that leaves none.
type keeper struct {
	unplaced []r3.Vec
	angular  []int
	runs     []run
	rooms    []*keptmesh.Room
	coordMax float64
	volume   float64
}

// piece takes the parts of the mesh of span i. It returns the vertices before the placement, and nil where the piece left none.
func (k *keeper) piece(span sweeprecord.SpanPayload, piece *topo.Mesh, samples int) []r3.Vec {
	p, ok := piece.Kept.(Piece)
	if !ok {
		return nil
	}
	unplaced, room := p.Parts()
	if len(unplaced) != len(piece.Vertices) {
		return nil
	}
	if room != nil {
		k.rooms = append(k.rooms, room)
	}
	angular := 0
	if span.Arc && !span.Axial {
		angular = len(piece.Vertices)/samples - 1
	}
	k.angular = append(k.angular, angular)
	return unplaced
}

func (k *keeper) triangle(role string) {
	if n := len(k.runs); n > 0 && k.runs[n-1].role == role {
		k.runs[n-1].end++
		return
	}
	end := 1
	if n := len(k.runs); n > 0 {
		end += k.runs[n-1].end
	}
	k.runs = append(k.runs, run{role: role, end: end})
}

// Kept returns what the finished mesh leaves for a moved body, or nil.
func (a *Assembly) Kept(sp sweeprecord.Payload, counts map[StationKey]int) any {
	if a.keep == nil {
		return nil
	}
	k := &Kept{
		spans: sp.Spans, xform: sp.Transform(), counts: maps.Clone(counts), angular: a.keep.angular, boundary: a.verifyBoundary, all: a.verifyAll,
		coordMax: a.keep.coordMax, unplaced: a.keep.unplaced, triangles: slices.Clone(a.mesh.Triangles),
		runs: a.keep.runs, bounds: map[string]float64{}, rooms: a.keep.rooms, volume: a.keep.volume,
		coordBound: a.mesh.CoordBound, areaSlack: a.mesh.AreaSlack, volSymDiff: a.mesh.VolSymDiff, symDiffOK: a.mesh.SymDiffOK,
	}
	for _, r := range k.runs {
		k.bounds[r.role] = a.mesh.FaceBound[a.byRole[r.role]]
	}
	return k
}

// sameSpans reports whether b is a's record under some placement. A placement keeps the profile's own segments.
func sameSpans(a, b []sweeprecord.SpanPayload) bool {
	return len(a) > 0 && slices.EqualFunc(a, b, func(x, y sweeprecord.SpanPayload) bool {
		p, q := x.Prism.Profile.Outer.Segments, y.Prism.Profile.Outer.Segments
		if x.Arc || x.Axial {
			p, q = x.Revolve.Profile.Outer.Segments, y.Revolve.Profile.Outer.Segments
		}
		return len(p) == len(q) && len(p) > 0 && &p[0] == &q[0] &&
			x.Arc == y.Arc && x.ReverseArcCaps == y.ReverseArcCaps && x.Axial == y.Axial && x.AxialCaps == y.AxialCaps &&
			x.Prism.Frame == y.Prism.Frame && x.Prism.Z0 == y.Prism.Z0 && x.Prism.Z1 == y.Prism.Z1 &&
			x.Revolve.Frame == y.Revolve.Frame && x.Revolve.Ax == y.Revolve.Ax &&
			x.Revolve.Phi0 == y.Revolve.Phi0 && x.Revolve.Phi1 == y.Revolve.Phi1
	})
}

// spanAngular is the angular count the mesher of a round span takes at chord with the shared profile counts.
func spanAngular(ctx context.Context, rp revolveplan.Payload, chord float64, counts map[StationKey]int, resolve ResolveRevolve) (int, error) {
	res, err := resolve(ctx, rp, 0)
	if err != nil {
		return 0, err
	}
	floor, err := RevolveFloor(ctx, rp, counts, 0, resolve)
	if err != nil {
		return 0, err
	}
	planned, err := revolveplan.PlanCounts(revolveplan.CountInput{
		Resolution: res, Chord: chord, SectionDelta: rp.SectionDelta,
		Phi0: rp.Phi0, Phi1: rp.Phi1, Full: rp.Full, MeridianFloor: floor,
	})
	return planned.Angular, err
}

// Request is the mesh a moved composite sweep asks for.
type Request struct {
	Payload       sweeprecord.Payload
	ByRole        map[string]*topo.Face
	Chord         float64
	Counts        map[StationKey]int
	Boundary, All bool
	Resolve       ResolveRevolve
	// Anew meshes the body without a kept mesh and answers its checks.
	Anew func(context.Context) error
}

// Place builds the asked mesh from the parts k holds. A nil mesh with a nil error means that the body has to be meshed anew:
// its plan chose other counts or another level, or a proof does not carry over.
//
// The source's figures bound the distance of its mesh from its body. The moved body is a rigid image of that one but for the
// stretch, and each moved vertex lies within the shift of its source's image. So every figure grows by what the shift moves.
func (k *Kept) Place(ctx context.Context, r Request) (*topo.Mesh, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if k.boundary != r.Boundary || k.all != r.All || !maps.Equal(k.counts, r.Counts) || !sameSpans(k.spans, r.Payload.Spans) {
		return nil, nil
	}
	for i, span := range r.Payload.Spans {
		if !span.Arc || span.Axial {
			continue
		}
		angular, err := spanAngular(ctx, span.Revolve, r.Chord, k.counts, r.Resolve)
		if err != nil {
			return nil, ctx.Err()
		}
		if angular != k.angular[i] {
			return nil, nil
		}
	}
	from, to := k.xform, r.Payload.Transform()
	fromRound := 0.0
	if from != r3.Identity() {
		fromRound = keptmesh.Round(k.coordMax, proofbound.VecMaxAbs(from.Translation()))
	}
	move, ok := keptmesh.MoveOf(from, to, fromRound, k.coordMax)
	need := proofbound.AbsSumUpper(move.Shift, k.coordBound)
	if !ok || !(need <= keptmesh.ShiftMax) {
		return nil, nil
	}
	edges := keptmesh.EdgesOf(k.unplaced, k.triangles)
	swept := edges.Swept(move.Shift, move.Size)
	if !r.Payload.SurfaceResult && !(k.volume > swept) {
		return nil, nil
	}
	if ok, err := k.apart(ctx, need, r.Anew); !ok || err != nil {
		return nil, err
	}

	mesh := &topo.Mesh{Kept: k, CoordBound: proofbound.AbsSumUpper(k.coordBound, move.Shift), SymDiffOK: k.symDiffOK,
		Vertices: make([]r3.Vec, len(k.unplaced)), Triangles: slices.Clone(k.triangles),
		Source: make([]*topo.Face, 0, len(k.triangles)), FaceBound: make(map[*topo.Face]float64, len(k.bounds))}
	for i, v := range k.unplaced {
		mesh.Vertices[i] = to.Apply(v)
	}
	if !proofbound.AllFinite(mesh.Vertices) {
		return nil, nil
	}
	if from.IsReflection() != to.IsReflection() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	for _, run := range k.runs {
		face, ok := r.ByRole[run.role]
		if !ok {
			return nil, nil
		}
		for len(mesh.Source) < run.end {
			mesh.Source = append(mesh.Source, face)
		}
		bound := proofbound.AbsSumUpper(k.bounds[run.role], move.Shift)
		mesh.FaceBound[face] = math.Max(mesh.FaceBound[face], bound)
		mesh.Bound = math.Max(mesh.Bound, bound)
	}
	if !(mesh.Bound <= r.Chord) {
		return nil, nil
	}
	if k.all {
		mesh.AreaSlack = proofbound.AbsSumUpper(k.areaSlack, edges.AreaMoved(move.Shift))
		mesh.VolSymDiff = proofbound.AbsSumUpper(k.volSymDiff, swept)
	}
	return mesh, nil
}

// apart settles the facet checks of the placed mesh, whose vertices lie within need of where the source's checks hold them. It
// is false where the source's do not answer for that.
func (k *Kept) apart(ctx context.Context, need float64, anew func(context.Context) error) (bool, error) {
	checked := k.rooms[:0:0]
	for _, room := range k.rooms {
		if !(need <= room.Area) {
			return false, nil
		}
		if room.Check != nil {
			checked = append(checked, room)
		}
	}
	if !k.boundary {
		return true, nil
	}
	passed := func(ctx context.Context) (bool, error) {
		for _, room := range checked {
			if apart, err := room.Apart(ctx, need); !apart || err != nil {
				return false, err
			}
		}
		return true, nil
	}
	if !topo.AssumesChecks(ctx) {
		// They run before the mesh's record holds one: a refusal makes the body mesh anew.
		if ok, err := passed(ctx); !ok || err != nil {
			return false, err
		}
	}
	return true, topo.SettleMeshChecks(ctx, []*topo.HeldCheck{topo.NewHeldCheck(func(ctx context.Context) error {
		if ok, err := passed(ctx); ok || err != nil {
			return err
		}
		return anew(ctx) // its vertices are the same, so its own checks decide
	})})
}

// enclosed is a lower bound on the volume of a closed mesh, 0 where it is not positive.
func enclosed(verts []r3.Vec, tris [][3]int) (float64, bool) {
	sign, size := tessellation.SixfoldVolume(verts, tris, r3.Vec{})
	if sign <= 0 {
		return 0, false
	}
	return math.Max(0, freeform.DownRound(size/6)), true
}
