package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbody"
	"github.com/lestrrat-3d/decad/internal/meshplane"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// solidFromMeshScans is the pair-scan budget of the crossing audit SolidFromMesh runs.
const solidFromMeshScans = 256_000_000

// solidFromMeshTriangles bounds the audit's per-triangle allocations.
const solidFromMeshTriangles = 500_000

// SolidFromMesh returns the command that turns a closed [MeshBody] into a solid [Body] of d, so an imported
// or built mesh takes part in Booleans, mass properties, selection and Verify as a
// body does (agent-docs/mesh-solid-design.md). The mesh is the solid: its vertices
// are held exactly, so the body's boundary bound is zero and its volume is the
// mesh's exact volume, read from the exact signed volume of its triangles. The body is
// Faceted: coplanar triangles that share an exact plane through their vertices, found
// in rational arithmetic, form one face, so a block read from STL has six faces.
//
// m MUST be closed (every edge in two triangles) and wound outward. A mesh that
// is open, non-manifold or wound inward is ErrNotSolid, and so is one with no
// positive volume. A nil context given to Do, a nil document or a nil mesh is
// ErrDegenerate. A failure leaves d unchanged.
//
// A vertex of m that no triangle uses is no part of the solid: the body's box, readings and tessellation leave it
// out, so the vertex numbers of the body's mesh then differ from m's.
//
// Do does not prove the mesh free of self-crossing. Verify runs the exact
// contact audit of the lofted bodies and reports the body's validity undecided
// when the mesh crosses itself, when the audit cannot decide it, when the mesh
// has more than 500,000 triangles, or when the audit exceeds its work ceiling.
// Readers that need a verified mesh state no proof until Verify has passed it.
func SolidFromMesh(d *Document, m *MeshBody) *SolidFromMeshCommand {
	c := &SolidFromMeshCommand{d: d, m: m}
	if d == nil {
		c.state.Record("d", errNilDocument)
	}
	return c
}

// SolidFromMeshCommand turns a closed mesh into a solid. Build it with [SolidFromMesh].
type SolidFromMeshCommand struct {
	state opcommand.State // consumed flag and first recorded fault
	d     *Document       // stored as given
	m     *MeshBody       // stored as given
}

// Do converts the mesh and registers the solid, or returns the error of the first gate that refuses. A second
// call returns [ErrConsumed].
//
//go:noinline
func (c *SolidFromMeshCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationSolidFromMesh, c.run)
}

func (c *SolidFromMeshCommand) run(ctx context.Context) (*Body, error) {
	return solidFromMesh(ctx, c.d, c.m)
}

// solidFromMesh is SolidFromMesh's implementation, for the command and for a composite that registers the solid
// as an intermediate. ctx is not nil, and the errors it returns carry no operation tag
// (agent-docs/command-api-design.md §11).
func solidFromMesh(ctx context.Context, d *Document, m *MeshBody) (*Body, error) {
	body, err := solidFromMeshBody(ctx, d, m)
	if err != nil {
		return nil, err
	}
	if err := facetedrecord.BindMeshPlaneSlabs(ctx, bodyNode(body)); err != nil {
		return nil, err
	}
	if err := d.commitOperationIn(ctx, nil, OperationSolidFromMesh, nil, body); err != nil {
		return nil, err
	}
	return body, nil
}

// solidFromMeshBody proves m a solid and builds its Faceted body without registering it, for
// solidFromMesh and for an operation that commits the body as its own result.
func solidFromMeshBody(ctx context.Context, d *Document, m *MeshBody) (*Body, error) {
	if ctx == nil || d == nil {
		return nil, fmt.Errorf(`%w: a conversion needs a context and a document`, ErrDegenerate)
	}
	return solidFromMeshBodyAt(ctx, d, m, d.producerID(ctx))
}

// solidFromMeshBodyAt is solidFromMeshBody under the producer identity ref, for an operation that evaluates under one.
func solidFromMeshBodyAt(ctx context.Context, d *Document, m *MeshBody, ref producerID) (*Body, error) {
	return solidFromMeshBodyAtWithContactAudit(ctx, d, m, ref, true, 0, false, nil, brepmodify.MeshRims{})
}

// solidFromMeshBodyBoundedAt is solidFromMeshBodyAt for a mesh that stands for a surface it only approximates: every
// vertex carries bound as its distance from that surface, the way a chorded body's vertices do.
func solidFromMeshBodyBoundedAt(ctx context.Context, d *Document, m *MeshBody, ref producerID,
	bound float64) (*Body, error) {
	return solidFromMeshBodyAtWithContactAudit(ctx, d, m, ref, true, bound, false, nil, brepmodify.MeshRims{})
}

// solidFromMeshSourceBoundary publishes a mesh whose vertices correspond to
// those of a source boundary within bound. Root owns the solid conversion,
// including the producer identity and held plane tags.
func solidFromMeshSourceBoundary(ctx context.Context, d *Document, m *MeshBody, ref producerID,
	bound float64, faces [][]*topo.Face) (*Body, error) {
	return solidFromMeshBodyAtWithContactAudit(ctx, d, m, ref, true, bound, true, faces, brepmodify.MeshRims{})
}

// solidFromExactQuarterTurnMeshBodyAt rebuilds a mesh whose vertices came from
// quarterTurnVerts applied to a ContactAudited faceted payload. That exact
// coordinate permutation preserves the source's whole-mesh contact proof.
func solidFromExactQuarterTurnMeshBodyAt(ctx context.Context, d *Document, m *MeshBody, ref producerID) (*Body, error) {
	return solidFromMeshBodyAtWithContactAudit(ctx, d, m, ref, false, 0, false, nil, brepmodify.MeshRims{})
}

func solidFromMeshBodyAtWithContactAudit(ctx context.Context, d *Document, m *MeshBody, ref producerID,
	auditContacts bool, vertexBound float64, chargeSourceVolume bool, facetFaces [][]*topo.Face,
	rims brepmodify.MeshRims) (*Body, error) {
	if ctx == nil {
		return nil, fmt.Errorf(`%w: a nil context cannot control a conversion`, ErrDegenerate)
	}
	if d == nil || m == nil {
		return nil, fmt.Errorf(`%w: a conversion needs a document and a mesh body`, ErrDegenerate)
	}
	report := m.Report()
	switch {
	case !report.Closed || report.NonManifoldEdges != 0:
		return nil, fmt.Errorf(`%w: a solid needs a closed manifold mesh`, ErrNotSolid)
	case report.Inverted:
		return nil, fmt.Errorf(`%w: the mesh is wound inward`, ErrNotSolid)
	}
	verts, tris := meshbody.UsedVertices(m.Vertices(), m.Triangles())
	var checks []*topo.HeldCheck
	if auditContacts {
		checks = append(checks, topo.NewHeldCheck(func(ctx context.Context) error {
			return auditMeshContacts(ctx, verts, tris)
		}))
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	audit, err := facetproof.AuditFacetedMesh(ctx, verts, tris)
	if err != nil {
		return nil, err
	}
	bounds := make([]float64, len(verts))
	for i := range bounds {
		bounds[i] = vertexBound
	}
	var volSymDiff float64
	if chargeSourceVolume && vertexBound > 0 {
		_, volSymDiff, err = proofbound.PerturbedAreaAndRoundingVolumeContext(ctx, verts, tris, vertexBound, bounds)
		if err != nil {
			return nil, err
		}
	}
	// A mesh that only approximates its surface still states its volume error. One whose facets all stand for planes is its
	// own true solid.
	approximate := !chargeSourceVolume && vertexBound > 0 && rims.Bent()
	var located *topo.LocatedError
	if approximate {
		budget := proofbound.NewWorkBudget(ctx)
		cells, total, err := topo.AppendTubes(budget, make([]topo.ErrorCell, 0, len(tris)), verts, tris, rims.Flat,
			vertexBound, rims.Place)
		if err != nil {
			return nil, err
		}
		if cells, err = topo.MergeCells(budget, cells); err != nil {
			return nil, err
		}
		volSymDiff, located = total, topo.NewLocatedError(verts, tris, total, cells, 0)
		if located != nil {
			if whole, ok := located.Enclosure(topo.BoxOf(verts...)); ok {
				located.Enclosing(whole)
			}
		}
	}
	volume, volumeBound, held, err := booleaneval.VolumeReading(ctx, audit, volSymDiff)
	if err != nil {
		return nil, err
	}
	if held.Sign() <= 0 {
		return nil, fmt.Errorf(`%w: the mesh encloses no positive volume`, ErrNotSolid)
	}
	lo, hi := verts[0], verts[0]
	for _, v := range verts[1:] {
		lo = r3.NewVec(math.Min(lo.X, v.X), math.Min(lo.Y, v.Y), math.Min(lo.Z, v.Z))
		hi = r3.NewVec(math.Max(hi.X, v.X), math.Max(hi.Y, v.Y), math.Max(hi.Z, v.Z))
	}
	diameter := proofbound.DvLenUpper(proofbound.HeldDelta(hi, lo))
	if chargeSourceVolume && vertexBound > 0 {
		diameter = proofbound.AbsSumUpper(diameter, proofbound.ProductUpper(2, vertexBound))
	}
	if proofbound.IsNonFinite(diameter) || !(diameter > 0) {
		return nil, fmt.Errorf(`%w: the mesh has no finite diameter`, ErrNotFinite)
	}
	env := envOf(documentNode(d), ref)
	src, groups := meshPlaneGroups(env.Ref, verts, tris)
	if facetFaces != nil {
		src, groups, err = facetedrecord.SourceGridGroups(ctx, tris, audit, src, groups, facetFaces)
		if err != nil {
			return nil, err
		}
	}
	if approximate {
		// A facet square to a world axis is not on its true plane: the corners of the mesh are off by rims.Place.
		for i := range groups {
			groups[i].Surface, groups[i].Retained = nil, false
			groups[i].CapRecord, groups[i].HasAxialDelta = nil, false
			groups[i].HasCentroid = false
		}
	}
	stateMeshRims(src, groups, rims)
	stateSplitFaces(src, groups, rims.Part)
	if chargeSourceVolume && vertexBound > 0 {
		for i := range groups {
			groups[i].CapRecord = nil
			groups[i].AxialDelta = vertexBound
			groups[i].ExtentDelta = vertexBound
			groups[i].HasCentroid = false
		}
	}
	node, err := facetedrecord.BuildWithProof(ctx, env, facetedrecord.Payload{
		HeldChecks: checks,
		Verts:      verts, Tris: tris, Src: src, Groups: groups,
		VertexBound: bounds, MeshBound: vertexBound, VolSymDiff: volSymDiff, Located: located,
		DPair: diameter, ContactAudited: true, Xform: r3.Identity(),
	}, audit, measurement.Measurement{Value: units.CubicMillimeters(volume),
		Exactness: measurement.ExactnessOf(volumeBound), Bound: units.CubicMillimeters(volumeBound)}, held)
	if err != nil {
		return nil, err
	}
	return bodyHandle(node), nil
}

// auditMeshContacts is the exact crossing audit of a closed mesh.
func auditMeshContacts(ctx context.Context, verts []r3.Vec, tris [][3]int) error {
	err := loftmesh.LoftCrossingAuditBounded(proofbound.NewWorkBudget(ctx), verts, tris,
		solidFromMeshTriangles, solidFromMeshScans)
	switch {
	case err == nil:
		return nil
	case errors.Is(err, ErrUnsupported) || ctx.Err() != nil:
		return err
	}
	return fmt.Errorf("%w: the mesh crosses itself: %s", ErrDegenerate, err)
}

// stateMeshRims gives each plane group the record its triangles name: every triangle of the group must name the same
// record of rims, or the group carries none. src is the group of each triangle.
func stateMeshRims(src []int, groups []facetedrecord.Group, rims brepmodify.MeshRims) {
	if len(rims.Cell) != len(src) {
		return
	}
	named := make([]int, len(groups))
	for i := range named {
		named[i] = -2 // no triangle seen yet
	}
	for t, g := range src {
		switch {
		case named[g] == -2:
			named[g] = rims.Cell[t]
		case named[g] != rims.Cell[t]:
			named[g] = -1
		}
	}
	for g, idx := range named {
		if idx >= 0 && idx < len(rims.Records) {
			rim := rims.Records[idx]
			groups[g].PlaneRim = &rim
		}
	}
}

// stateSplitFaces gives the plane groups whose triangles are all parts of one true face the same topo.SplitFace. part
// numbers the true face of each triangle; a negative number, or none, states nothing.
func stateSplitFaces(src []int, groups []facetedrecord.Group, part []int) {
	if len(part) != len(src) {
		return
	}
	splits, mixed := map[int]*topo.SplitFace{}, make([]bool, len(groups))
	for t, g := range src {
		split := splits[part[t]]
		if split == nil && part[t] >= 0 {
			split = &topo.SplitFace{Part: part[t]}
			splits[part[t]] = split
		}
		switch {
		case split == nil || groups[g].Split != nil && groups[g].Split != split:
			mixed[g] = true
		default:
			groups[g].Split = split
		}
	}
	for g := range groups {
		if mixed[g] {
			groups[g].Split = nil
		}
	}
}

// meshPlaneGroups assigns each triangle a source group by meshplane.Groups: triangles whose vertices lie on one
// oriented plane share a group, found exactly from the floats the vertices hold, and a triangle of no area is a
// group of its own. It stays in the root to tag a group square to a world axis by axisAlignedFrame.
func meshPlaneGroups(producer provenance.Producer, verts []r3.Vec, tris [][3]int) ([]int, []facetedrecord.Group) {
	src, planes := meshplane.Groups(verts, tris)
	groups := make([]facetedrecord.Group, len(planes))
	for gi, p := range planes {
		group := facetedrecord.Group{
			Origins:     []provenance.Ref{{Producer: producer, Role: fmt.Sprintf("mesh_face(%d)", gi)}},
			Planar:      p.Planar,
			Centroid:    p.Centroid,
			HasCentroid: p.HasCentroid,
		}
		at := verts[tris[p.First][0]]
		if frame, ok := axisAlignedFrame(p.Normal, at); ok {
			// The plane's coordinate is a float vertex's own and its normal an exact unit axis,
			// so the tag is the true plane with no departure: a retained plane.
			group.Surface, group.Retained = surfacegeom.Plane{Frame: frame}, true
			// The plane is also its own record at level zero, held and denoted alike with no displacement, so
			// a ToFace stop can read it (agent-docs/mesh-solid-design.md §6).
			group.CapRecord = &topo.CapRecord{Frame: frame, Xform: r3.Identity(), Z: 0, ZDenoted: new(big.Rat)}
			group.HasAxialDelta = true
		}
		groups[gi] = group
	}
	return src, groups
}

// axisAlignedFrame returns the frame of the plane through the float vertex at, when the
// exact normal n has one non-zero part, so the plane is square to a world axis and its unit
// normal and its offset are exact floats. The frame's normal is n's direction and its origin
// is at.
func axisAlignedFrame(n proofarith.DyV3, at r3.Vec) (r3.Frame, bool) {
	axis := -1
	for i, part := range n {
		if part.Sign() == 0 {
			continue
		}
		if axis >= 0 {
			return r3.Frame{}, false
		}
		axis = i
	}
	if axis < 0 {
		return r3.Frame{}, false
	}
	x, y, z := r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0), r3.NewVec(0, 0, 1)
	// u × v is the plane's outward normal.
	pairs := [3][2][2]r3.Vec{{{y, z}, {z, y}}, {{z, x}, {x, z}}, {{x, y}, {y, x}}}
	pick := pairs[axis][0]
	if n[axis].Sign() < 0 {
		pick = pairs[axis][1]
	}
	frame, err := r3.NewFrame(at, pick[0], pick[1])
	if err != nil {
		return r3.Frame{}, false
	}
	return frame, true
}
