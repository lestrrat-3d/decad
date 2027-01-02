package decad

import (
	"context"
	"crypto/sha256"
	"encoding/binary"
	"encoding/hex"
	"errors"
	"fmt"
	"math"
	"reflect"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/conedprism"
	"github.com/lestrrat-3d/decad/internal/denotation"
	"github.com/lestrrat-3d/decad/internal/flatshaft"
	"github.com/lestrrat-3d/decad/internal/helicalsweep"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/patchchain"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prooflineage"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/runchamfer"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/statedigest"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/sweepmitre"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/twistsweep"
	"github.com/lestrrat-3d/sketch"
)

// Digest is a SHA-256 identity of the evaluator state of a body or a pair of
// bodies (agent-docs/body-digest-design.md).
type Digest [32]byte

// String returns the digest as 64 lowercase hex digits.
func (g Digest) String() string { return hex.EncodeToString(g[:]) }

// bodyDigestMemo is what Body.Digest stores: the digest and the walk that
// PairDigest reads the shared structure from.
type bodyDigestMemo struct {
	sum  Digest
	walk *statedigest.Walk
}

// Digest returns the identity of everything decad's evaluator can read from b:
// b and every value reachable from it, the document records that name a
// reached body, and the document's gap tolerance, chain tolerance and rim
// split. Producer, level and curve ids enter as the order in which the walk
// first meets them, so the digest does not depend on how many operations ran
// before. Containers, handle addresses and caches do not enter.
//
// Two bodies with equal digests answer the single-body queries that read
// only the body's own geometry identically (Volume, Bounds, Tessellate,
// LocatePoint, ...). Origin() is not among them: it returns the raw producer
// id, which the digest relabels. For a question about two bodies, use
// [Document.PairDigest]: two equal body digests do not cover what the two
// bodies share. The first call walks the body, polling ctx; later calls
// return the stored digest. A nil body or a nil ctx is [ErrDegenerate]. A
// value the encoding cannot state (a function, a channel, an unclassified
// synchronization field, two map keys that encode alike) is [ErrUnsupported]
// naming its field path.
//
// The digest is stable within one build of the program: it hashes machine
// representations, so it is not a file format.
func (b *Body) Digest(ctx context.Context) (Digest, error) {
	m, err := b.digestMemo(ctx)
	if err != nil {
		return Digest{}, err
	}
	return m.sum, nil
}

// PairDigest returns the identity of the pair (a, b) in that order: both body
// digests and every node and id the two walks share. Equal pair digests mean
// IntersectionVolume(a, b) gives the same answer: the same error code, gap
// shift and volume bits (agent-docs/body-digest-design.md §4). Intersect runs
// the same evaluation, so it gives that answer too when both pairs pass its
// operand gates: both bodies live and in one container. Containers never
// enter the digest. Equal digests of a pair with a retired body promise
// nothing about the ErrRetiredBody gate. The digests do not cover Cut or any
// other two-body evaluation: Cut reads operations and consumers, which the
// digest omits. PairDigest(a, b) and PairDigest(b, a) differ in general. A
// body of another document is [ErrForeignBody]; a nil body, a == b or a nil
// ctx is [ErrDegenerate]. Retired bodies are digested like live ones.
func (d *Document) PairDigest(ctx context.Context, a, b *Body) (Digest, error) {
	if a == nil || b == nil {
		return Digest{}, fmt.Errorf("%w: a nil body has no digest", ErrDegenerate)
	}
	if a == b {
		return Digest{}, fmt.Errorf("%w: a pair needs two distinct bodies", ErrDegenerate)
	}
	if a.n.Doc != documentNode(d) || b.n.Doc != documentNode(d) {
		return Digest{}, ErrForeignBody
	}
	ma, err := a.digestMemo(ctx)
	if err != nil {
		return Digest{}, err
	}
	mb, err := b.digestMemo(ctx)
	if err != nil {
		return Digest{}, err
	}
	h := sha256.New()
	h.Write([]byte("decad.PairDigest.v1"))
	h.Write(ma.sum[:])
	h.Write(mb.sum[:])
	h.Write(statedigest.Shared(ma.walk, mb.walk))
	var out Digest
	h.Sum(out[:0])
	return out, nil
}

func (b *Body) digestMemo(ctx context.Context) (*bodyDigestMemo, error) {
	if b == nil {
		return nil, fmt.Errorf("%w: a nil body has no digest", ErrDegenerate)
	}
	if ctx == nil {
		return nil, fmt.Errorf("%w: a nil context", ErrDegenerate)
	}
	ownNode(b)
	if m := b.digest.Load(); m != nil {
		return m, nil
	}
	w, err := bodyDigestEncoder.Encode(ctx, documentSettingsKey(documentHandle(b.n.Doc)), reflect.ValueOf(b))
	if err != nil {
		if errors.Is(err, statedigest.ErrUnsupported) {
			return nil, fmt.Errorf("%w: %w", ErrUnsupported, err)
		}
		return nil, err
	}
	m := &bodyDigestMemo{sum: w.Sum, walk: w}
	if b.cut != nil { // operations read today's cut, and the other queries the thread's own mesh
		o, err := b.operandIn(ctx)
		if err != nil {
			return nil, err
		}
		if o != b {
			mo, err := o.digestMemo(ctx)
			if err != nil {
				return nil, err
			}
			h := sha256.New()
			h.Write([]byte("decad.Digest.thread"))
			h.Write(w.Sum[:])
			h.Write(mo.sum[:])
			m = &bodyDigestMemo{walk: mo.walk}
			h.Sum(m.sum[:0])
		}
	}
	if !b.digest.CompareAndSwap(nil, m) {
		return b.digest.Load(), nil
	}
	return m, nil
}

// documentSettingsKey encodes the document values the evaluator reads that no
// body holds: the gap tolerance, chain tolerance and rim split, and the text of
// the errors an invalid option named. d is nil for a body outside any document.
func documentSettingsKey(d *Document) []byte {
	out := []byte("decad.Digest.v1")
	if d == nil {
		return append(out, 0)
	}
	out = append(out, 1)
	out = binary.LittleEndian.AppendUint64(out, math.Float64bits(d.gapReach))
	out = appendErrText(out, d.gapErr)
	out = binary.LittleEndian.AppendUint64(out, math.Float64bits(d.chainTol))
	out = appendErrText(out, d.chainErr)
	if d.rimSplit {
		return append(out, 1)
	}
	return append(out, 0)
}

func appendErrText(out []byte, err error) []byte {
	if err == nil {
		return append(out, 0)
	}
	out = append(out, 1)
	out = binary.LittleEndian.AppendUint64(out, uint64(len(err.Error())))
	return append(out, err.Error()...)
}

// digestSkipFields lists the fields the digest leaves out. Each is a cache the
// evaluator documents as result-neutral, or the digest's own memo, or a field
// bodyDigestSideTables states in its place. Back-pointers
// (the Owner fields) are left out by the encoder's owner rule.
// TestRd93c8edbb2588a5b fails on any other synchronization field in the graph.
var digestSkipFields = map[reflect.Type][]string{
	reflect.TypeFor[loftrecord.Payload]():          {"placementPairing", "Held", "FaceNames"},
	reflect.TypeFor[loftrecord.ChainPayload]():     {"Held"},
	reflect.TypeFor[twistsweep.Payload]():          {"Check"},
	reflect.TypeFor[twistsweep.CompositePayload](): {"Check"},
	reflect.TypeFor[coilshell.Payload]():           {"Held", "Walls", "arcAreas"},
	reflect.TypeFor[runchamfer.Payload]():          {"read"}, // integrals of the other fields
	reflect.TypeFor[boredshaft.Payload]():          {"proven", "inner"},
	reflect.TypeFor[boredshaft.Holes]():            {selKindFaces},
	reflect.TypeFor[boredshaft.Slant]():            {"faces"},
	reflect.TypeFor[flatshaft.Payload]():           {"shaft", "proven"},
	reflect.TypeFor[flatshaft.Tool]():              {"planes"},
	reflect.TypeFor[conedprism.Payload]():          {"prism", "proven", "exact"},
	reflect.TypeFor[conedprism.Tool]():             {selKindFaces, "cone"},
	reflect.TypeFor[conedprism.Join]():             {selKindFaces},
	// Memo keeps readings of the walk's own loop for one operation.
	reflect.TypeFor[survey2d.SideWalk](): {"Memo"},
	// Overrun restates whether the tool of the recorded Cut ran past the ends. The digest walks that operand.
	reflect.TypeFor[revolvebore.Candidate](): {"Overrun"},
	// reads is set only on the copy one build reads from, and Walks restates what Profile determines.
	reflect.TypeFor[revolveplan.Payload](): {"reads", "Walks"},
	// Snapped says how the sweep was stated, not what the body is.
	// outerEnds and holeEnds restate what the walks and their records determine.
	reflect.TypeFor[momentinput.ProfileWalks](): {"outerEnds", "holeEnds"},
	reflect.TypeFor[revolveangle.Sweep]():       {"Snapped"},
	// bodyDigestSideTables states Edges for a partial bevel only, so a full one keeps its digest.
	reflect.TypeFor[breprecord.BoxBevel](): {"Edges"},
	// ellipses restates what the fillet bands determine, and lengths is nil on every body.
	reflect.TypeFor[brepPayload](): {"ellipses", "lengths"},
	// reads restates what the slabs' regions determine.
	reflect.TypeFor[stackedrecord.Payload](): {"reads"},
	// The body holds the payload's WideBound.
	// LateBoundary is a bound the operation gives, for Tessellate and SectionOutline alone.
	// Tee only lets a later cut mesh from the bars. It says nothing about this body.
	// Settled holds what the stitch that built the mesh proved of it, for the next Boolean to read.
	reflect.TypeFor[facetedPayload]():       {"HeldChecks", "Wide", "WideMesh", "Settled", "LateBoundary", "LateBoundaryMesh", "Tee", "AreaTerms"},
	reflect.TypeFor[helicalsweep.Payload](): {"held"}, // made from the other fields
	reflect.TypeFor[sweepmitre.Payload]():   {"Held"},
	reflect.TypeFor[topo.Body](): {"PlanarConvexity", "PlanarSnapshot", "HeldSnapshot", "PlanarHints", "Tess", "PointReading", "MassReading", "KeptMesh", "SweepRadii", "SizePoints", "ExactFaces", "GeometryPending", "HeldChecks", "RecordSources",
		// UnionSources only lets a later Boolean build from exact sections. It says nothing about this body.
		"UnionSources",
		// HeldCorners only lets a selector find a corner by the point an operand held it at.
		"HeldCorners"},
	// Surface is the HeldChecks of the body the mesh is held by. Refused reads the kept answer of a check whose inputs
	// the digest holds, and no payload keeps a mesh that has it set.
	reflect.TypeFor[topo.Mesh]():         {"Surface", "Refused", "Kept", "DirectOnly", "Admit"},
	reflect.TypeFor[topo.LocatedError](): {"late", "once"}, // makes Cells
	reflect.TypeFor[Body]():              {"pairReports", "digest", "placement", "cut", "cutOf", "spare", "written", "onFaces", "faces", "facesRun", "readView"},
	// step names the build step that committed the operation, which is not part of what the body is.
	reflect.TypeFor[Operation](): {"step"},
	// LengthLater reads a length from cuts the payload holds, and only Edge.Length calls it.
	reflect.TypeFor[topo.Edge](): {"LengthLater"},
	// memo is the distance that the slab's other fields give.
	reflect.TypeFor[topo.MeshPlaneSlab](): {"memo"},
	// cache holds a tessellation bound to the body and operation that built it.
	reflect.TypeFor[blindGroupProof](): {"cache"},
	// grid indexes Sites, and every constructor builds it from them.
	reflect.TypeFor[occupancy.Record](): {"grid"},
	// memo keeps readings that the shape's other fields give.
	occupancy.CylinderShapeType(): {"memo"},
	// BoxBound is worked out from the other fields by the one builder of each payload. Audit is the check of those
	// same fields that Verify runs.
	reflect.TypeFor[stitchrecord.Payload]():         {"Audit", "BoxBound"},
	reflect.TypeFor[stitchrecord.UnstitchPayload](): {"BoxBound"},
	reflect.TypeFor[patchchain.BodyPayload]():       {"BoxBound"},
	// Both build convex pieces on first use from the numbers that key states.
	reflect.TypeFor[occupancy.Leaf](): {"pieces", "inner"},
	// once and read only make table, which Prepare works out before the encoder reads it.
	reflect.TypeFor[prismrecord.Rounding](): {"once", "read"},
}

// digestRefuseTypes lists the types whose values Digest refuses with ErrUnsupported: live state the digest cannot
// capture. A sketch keeps solver state its owner can still edit, and every sketch entity, point loft source and cone
// certificate a payload holds links back to its sketch, so refusing the sketch refuses them all.
var digestRefuseTypes = map[reflect.Type]string{
	reflect.TypeFor[sketch.Sketch]():    "it is a live sketch its owner can still edit",
	reflect.TypeFor[sketch.FitSpline](): "it is a live sketch entity that caches its own evaluation",
}

// digestIDFields lists the integer fields that hold a producer copied out of an Origin: the contained-Cut lineage
// compares them with a body's producer. They are relabeled with the producer type so that equality holds.
var digestIDFields = func() map[reflect.Type]map[string]reflect.Type {
	producer := reflect.TypeFor[provenance.Producer]()
	return map[reflect.Type]map[string]reflect.Type{
		reflect.TypeFor[prooflineage.VolumeLineage]():       {"TargetProducer": producer, "ToolProducer": producer},
		reflect.TypeFor[prooflineage.SourceCentroid]():      {"Producer": producer},
		reflect.TypeFor[prooflineage.SourceMoments]():       {"Producer": producer},
		reflect.TypeFor[prooflineage.ContainedCutMoments](): {"resultProducer": producer},
	}
}()

var bodyDigestEncoder = statedigest.New(statedigest.Config{
	Skip: digestSkipFields,
	// A revolve with no reversed arc and no rounded blend, and a part with no rounded tool, keep the digest they had
	// without the field.
	OmitZero: map[reflect.Type][]string{
		reflect.TypeFor[revolveplan.Payload](): {"ArcShift", "ShiftedLines", "SliverLines", "RadialShift", "BlendHeld",
			"ExactWalls", "ConnectorWalls"},
		reflect.TypeFor[revolveseat.Part](): {"Blurred"},
	},
	IDFields:    digestIDFields,
	RefuseTypes: digestRefuseTypes,
	Opaque:      []reflect.Type{reflect.TypeFor[*topo.Document](), reflect.TypeFor[*Document]()},
	IDs:         []reflect.Type{reflect.TypeFor[provenance.Producer](), reflect.TypeFor[denotation.LevelID](), reflect.TypeFor[denotation.CurveID]()},
	OwnerField:  "Owner",
	Prepare: func(p reflect.Value) {
		switch p.Type() {
		case bodyPtrType:
			ownNode((*Body)(p.UnsafePointer()))
		case roundingPtrType:
			(*prismrecord.Rounding)(p.UnsafePointer()).Table()
		}
	},
	Extra: bodyDigestSideTables,
})

var (
	bodyPtrType     = reflect.TypeFor[*Body]()
	roundingPtrType = reflect.TypeFor[*prismrecord.Rounding]()
	boxBevelPtrType = reflect.TypeFor[*breprecord.BoxBevel]()
)

// bodyDigestSideTables returns the document records for a body handle: the
// operation that produced it, its circle build and placement witnesses and its
// identity-placement mark. They are what the history routes read through
// historyProducers and the circle replays. consumers is not read: only the
// paired and blind Cut routes read it. TestR829b8f33d20b4bb3 lists every
// document table keyed by a body and says which this reads.
//
// For a box bevel short of all twelve edges it returns the edge mask, which
// digestSkipFields leaves out of the struct.
func bodyDigestSideTables(p reflect.Value) []reflect.Value {
	if p.Type() == boxBevelPtrType {
		if bv := (*breprecord.BoxBevel)(p.UnsafePointer()); !bv.Full() {
			return []reflect.Value{reflect.ValueOf(bv.Edges)}
		}
		return nil
	}
	if p.Type() != bodyPtrType {
		return nil
	}
	h := (*Body)(p.UnsafePointer()) // p may come from an unexported field, so Interface would panic
	d := documentHandle(h.n.Doc)
	if d == nil {
		return nil
	}
	d.n.LiveMu.RLock()
	op := d.producers[h]
	cb := d.circleBuilds[h]
	cp := d.circlePlacements[h]
	_, idp := d.identityPlacements[h]
	d.n.LiveMu.RUnlock()
	return []reflect.Value{reflect.ValueOf(op), reflect.ValueOf(cb), reflect.ValueOf(cp), reflect.ValueOf(idp)}
}
