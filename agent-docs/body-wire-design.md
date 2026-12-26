# Read-only body wire format

The analytic and held-facet STEP frames are implemented. General body geometry is not yet
supported.

## Purpose

Send body geometry to a read-only receiver that chooses its own tessellation tolerance.
The format uses STEP's surface and topology vocabulary; it does not serialize a `decad.Body`
or make the received geometry a modeling operand. Rendering is one consumer.

## Binary frame

Write ASCII `DCS1` for analytic STEP, `DCS2` for faceted STEP, `DCS4` for sheet facets,
or `DCS5` for a solid display mesh;
then a uint32 little-endian compressed length, a uint32 uncompressed length, and a zero
uint32. Follow the header with one gzip-compressed payload. `DCS1` and `DCS2` carry STEP
Part 21. `DCS4` and `DCS5` carry the facet records below. The reader also accepts `DCS3`, the
older sheet record without face groups, which the writer never emits.
Each length is at most 64 MiB. `Read` consumes one frame and leaves subsequent frames unread.
It reads the compressed payload in bounded chunks, so a header never allocates more than the
bytes the reader supplies; a payload shorter than its declared length is a malformed frame.
Decompression grows with the bytes produced and stops one byte past the declared size.
Reject malformed headers, unsupported versions, extra gzip members, size mismatches and
decompression past the declared size. A write error may leave a partial frame in the stream.

Use a fixed STEP header and gzip metadata, so equal bodies and equal sender verification
tolerances give equal bytes. A sender supplies a positive length for STEP's boundary check;
this does not set the receiver's tessellation tolerance.

## Current producer and receiver

`bodywire.Write` calls `export.NewSTEPFile`, preferring its analytic product. For a source
that holds a `facetedrecord.Payload`, it calls `export.NewFacetedSTEPFile` to preserve its
held facets and their bound. If an analytic source cannot be exported analytically, accept
the faceted fallback and report its source boundary bound. Parse the written STEP and pass
it through the actual receiver's tessellator before writing a frame. If the receiver does not
support analytic output, retry with faceted STEP. Refuse if the receiver cannot read the
fallback. The public STEP product description distinguishes the writer's analytic and faceted paths (`agent-docs/step-export-design.md`).

A faceted STEP product uses `DCS2` in place of `DCS1` and appends an IEEE binary64 source
boundary bound in millimetres to the 16-byte header, before the gzip bytes. Its bound is the
source `Mesh.Bound()` at the sender's verification tolerance. Its STEP faces are that mesh's
own triangles (`agent-docs/step-export-design.md` Geometry contract), and the STEP reader
triangulates each three-vertex face using its original coordinates. For an analytic source
this is a sender-side approximation. The producer only sends `DCS2` after that real receiver
accepts its STEP. The frame records the source's bound as the sender's claim; it does not
authenticate it or establish the source's proofs at the receiver.

`Body.SourceBoundaryBound` returns the sender's claimed bound and true for `DCS2` through `DCS5`;
for `DCS1` it returns false. A `DCS2` tessellation request below the stored bound is refused,
because the held facets cannot be refined to meet it. The root adapter in `reader_install.go`
reads the private `Body.n.Payload` solely to identify `facetedrecord.Payload`, then passes
that decision to `internal/stepwire`; it does not expose a root handle to internal algorithms.

## Sheet facet record

The wire writer sends sheets as their boundary-verified tessellation in a
`DCS4` frame. It has the same 24-byte header and source-bound field as `DCS2`. Its gzip payload
starts with uint64 vertex count nv and uint64 triangle count nt. The vertices follow as IEEE binary64
little-endian `(x,y,z)` triples in millimetres; triangles follow as uint32 little-endian index
triples; then one uint32 little-endian face group per triangle, the triangle's source face
(`decad.Mesh.SourceFaces`) numbered from 0 by first appearance. Copy the mesh's coordinates,
indices and positive-side winding unchanged. The record does not claim that the sheet encloses
volume. Before allocation, require nv and nt positive, nv ≤ (64 MiB − 16)/24, nt ≤ 5,000,000,
nt ≤ (64 MiB − 16 − 24nv)/16, nv ≤ 2³², and a payload of exactly 16 + 24nv + 16nt bytes. After
decoding, refuse a nonfinite coordinate, an index of nv or more, a triangle that repeats an index,
and a group above one more than every group before it (so the first is 0). Every failure is
`ErrMalformedMesh`. A `DCS3` record is the same without the group table (12 bytes per triangle);
it reads with no faces.
The receiver returns the same facets at tolerances no smaller than the sender's bound; it does
not claim to refine them. `Body.IsSheet` distinguishes this record from the solid STEP records.

## Solid display mesh record

`WriteDisplay` may explicitly skip verification for solid and sheet bodies. It
requests `VerifyNone` and propagates tessellation failures; the remaining mesh
audits are unchanged. Wire bodies are refused. The `DCS6` frame uses the DCS5
facet payload and source bound. Its reserved header word is 0 for solids and 1
for sheets; other values are malformed. `IsUnverified` reports this record.
The mark states that verification was skipped, not which checks would fail.
Older readers reject `DCS6` at the header rather than treating it as verified.

`bodywire.WriteDisplay` accepts a solid body with a boundary-verified `VerifyAll` tessellation
at the supplied chord. It copies the exact held vertex coordinates, indices and winding to a
`DCS5` frame. The header and payload layout are the same as `DCS3`, with no face group table.
`Body.IsDisplayMesh` identifies this record. The receiver applies the same frame, mesh and
claimed-bound rules as for an ungrouped sheet and exposes a `MeshBody` with no face identity.
The record carries the sender's claimed boundary bound and conveys neither an exact solid nor a
proof the receiver can use. `bodywire.Write` remains the entry point for STEP and sheet records.

`bodywire.Read` retains the parsed STEP model. `Body.Tessellate` reads that model at the
receiver's positive length and returns a `MeshBody`: its geometry and measurements describe
the mesh itself. It does not claim a proven boundary bound to the original decad body. The
reader handles the STEP geometry in `agent-docs/format-io-design.md` STEP import: planes,
cylinders, cones, sphere caps, whole spheres and star-shaped sphere patches, and torus rings,
bands, patches, horn patches and pipe bends. Curved walls, sphere and torus grids and circular edges are
sampled only at tessellation time, so a `DCS1` body refines at every receiver tolerance.
A cone face's area is read from its circles and tip, which the sender writes exactly, never from the
stated half-angle, so the written cone's departure (`agent-docs/step-export-design.md`) does not reach it. A
receiver that does not read a cone's tip refuses such a `DCS1` body with `ErrUnsupported`.
Unsupported STEP entities return `ErrUnsupported`.

## Receiver surface coverage

**A body is sent as `DCS1` only when the writer emits analytic STEP and the reader reads every
face of it; otherwise it is sent as `DCS2`.** The sender's pre-check runs the real reader at the
verification tolerance and retries the faceted product on `ErrUnsupported` alone, so the sphere
and torus readers report a well-formed construct they do not read as `ErrUnsupported` (STEP
import I4).
A loop shape the reader admits is decided by its edges, never by its sample counts, so a frame
that passes the pre-check reads at every receiver tolerance whose mesh stays under the triangle
limit. The one exception is a torus
patch's two meridians sampled to different counts, which happens only when their sweeps differ
by rounding at a step boundary (STEP import I17).

| Source faces | Frame | Deciding rule |
|---|---|---|
| Planes, cylinders, a box filleted along its edges, a rod filleted at its circular edges | `DCS1` | Writer analytic arm; reader I11, I12, I15, I17, I18 |
| Whole sphere or regular ring from a full Revolve | `DCS1` | Writer complete-surface arm; reader I17 ring, I18 whole sphere |
| Box corner fillet balls, loop fillet torus patches, pocket mouth horn patches | `DCS1` | Writer patch arms; reader I17, I18 |
| Round bar or pipe swept along lines and arcs, where every bend's tag and rims hold exactly | `DCS1` | Writer pipe bend arm; reader I17 pipe bend |
| Revolved hemisphere, a capsule end, or other sphere face bounded by one great circle | `DCS1` | Writer great-circle cap; reader I15 |
| Sphere face bounded by a smaller circle | `DCS2` | Writer refuses: the circle is not proven to lie on the sphere |
| Any cone today | `DCS2` | Writer refuses: no producer's cone tag is proven, and an apex without a vertex is refused |
| A body with a cavity or several lumps | as its faces | One solid per lump, one void shell per cavity on either arm (`agent-docs/step-export-design.md` §9) |
| A face whose tag states a departure | `DCS2` | Writer faceted arm (`agent-docs/step-export-design.md`) |
| A held-facet payload (`facetedrecord.Payload`) | `DCS2` | Held facets and their bound |

`internal/stepbrep.ReadAtTolerance` accepts the requested circular chord. Its edge sampler
refuses a sample count above the triangle limit before allocation.

`Body.Tessellate` accepts `decad.WithMaxMeshTriangles` and `decad.WithMaxMeshBytes`, the options
`decad.ReadSTEP` takes, and returns `decad.ErrMeshTooLarge` past either. The default and the
upper bound is the 5,000,000 triangle ceiling; an option can lower it but not raise it. The
byte limit charges 48 bytes per triangle (`stepbrep.ReadWithLimits`), which turns the byte limit into a
triangle limit. The edge sampler checks its count against that limit before allocating the
samples, and the triangle emitter stops at it. A sheet mesh is checked against both
limits before it is copied. `internal/meshparse.OptionLimits`, installed by the root, resolves
the options because their idents are unexported. `Body.Tessellate` refuses
`decad.WithChordTolerance` with `ErrDegenerate`: its tolerance argument is the chord. `decad.ReadSTEP` takes
that option and reads at 0.01 mm without it (`agent-docs/format-io-design.md` STEP import I16, I20).
The minimum chord counts of STEP import I10 apply to the receiver too. The sender's verification
tolerance must not become the receiver's requested chord or a claim about the decoded geometry.

The current STEP writer first performs a boundary-verified tessellation and handles solids and sheets.
It emits analytic surfaces only for the cases `agent-docs/step-export-design.md` admits.
Neither that admission nor the STEP reader covers all decad bodies. Sheets use the facet
fallback above. Other held-facet payload classes use the STEP faceted fallback when admitted.

## Received topology and readings

`bodywire.ReadSTEPAssembly` reads the single-level assembly structure described in
`format-io-design.md`, STEP assembly import, and retains one received `Body` per
distinct product. Occurrences share the product and carry its rigid placement; the
body remains in product coordinates. A file without assembly usage is read as
`bodywire.ReadSTEP`, with the SA0 product name and identity placement. Input bytes are
bounded at read, while triangle limits apply at tessellation. The receiver's face and
held-facet ceilings apply per product. A product's identity or B-rep error is wrapped
with its name; an error returns no assembly. Chord tolerance is supplied to tessellation.

Topology and tessellation walk exactly each product's ordered items. The product's own
description determines whether its planar, straight-edged face labels form facet groups;
groups are independent across products. A product is a sheet when all its items are
surface models. Received STEP bodies have no sender boundary bound.

`bodywire.Read` and `bodywire.ReadSTEP` keep the received body's faces and edges as handles. `Body.Faces` and
`Body.Edges` return the same pointers on every call, built once at read; `Tessellation.TriangleFaces` and
`Edge.Faces` hand out those pointers, so they compare with `==`. The order is the reader's walk and is not a
selector. `agent-docs/format-io-design.md` STEP import §4 owns the walk, the face classes and the definitions the
readings measure.

| Source | Faces | Edges | `Face.Kind` | Area and length |
|---|---|---|---|---|
| `DCS1`, or a STEP file that is not a decad faceted product | one per STEP face | one per `EDGE_CURVE` | its surface | closed form (format-io STEP import §4) |
| `DCS2`, or a decad faceted solid STEP file, labels honoured | one per label group | facet group edges | `KindFaceted` | sum of its facets or segments |
| `DCS2`, or a decad faceted STEP file, labels not honoured | none | none | — | — |
| `DCS3` (legacy sheet) | none | none | — | — |
| `DCS4` (sheet with groups) | one per group | facet group edges | `KindFaceted` | sum of its facets or segments |

- Labels are honoured when the model has exactly one `PRODUCT`, described `faceted decad solid`, every walked face
  is a `PLANE` and every edge a `LINE`, and every walked face's name matches `^decad:face:(0|[1-9][0-9]{0,9})$` with
  a number below the face count (`agent-docs/step-export-design.md` writes them). The plane-and-line rule keeps the
  labelled facet mesh the same at every chord. A face's group is its label renumbered from 0 by first appearance
  in walk order. Any other model's labels are ignored, never an error. Labels only group facets; readings stay
  readings of the received facets.
- For a labelled record `Read` and `ReadSTEP` build the facet mesh once, at a 1 mm chord or the source bound if
  larger, under the 5,000,000-triangle ceiling, so `ErrMeshTooLarge` can refuse there. `Tessellate` and
  `TessellateTopology` return that mesh, charged 48 bytes per triangle as a read would be. A `DCS4` record's facets
  are its groups' mesh, charged 24 bytes per vertex and per triangle as any sheet record.
- Facet group edges (`internal/facetgroup`): a mesh edge is a boundary segment when it has one triangle (keyed by its
  group, free) or its triangles carry two or more groups (keyed by those groups); one whose two or more triangles
  share one group is interior. A chain joins segments of one key and ends at a vertex with other than two segments
  or with two of different keys. An open chain starts at its lower-index end. A closed chain starts at its lowest
  vertex, or at the vertex where it ends when it passes one, and steps first to the lower-index neighbour. Edges sort
  by groups, then shared before free, then by vertex chain. A face's edges are the edges that name its group, in edge
  order; an edge's faces are its groups, ascending. Area sums each facet's enclosed area and length each segment's
  enclosed length, so the bound is rounding only.

- `Read` walks the STEP of every `DCS1` and `DCS2` frame at read time (format-io T2), so a surface or curve the
  reader does not read is refused there with `ErrUnsupported` and an unresolved reference with `ErrMalformedMesh`.
- `ReadSTEP` reads at most the `decad.WithMaxMeshBytes` limit (default as `decad.ReadSTEP`), parses, walks the faces
  (an assembly is `ErrUnsupported`) and returns a body with no source bound. Its `IsSheet` is true for a model with
  at least one `SHELL_BASED_SURFACE_MODEL` and no solid items (format-io I2). The triangle options
  apply at `Tessellate`; `decad.WithChordTolerance` is `ErrDegenerate`, as at `Tessellate`.
- `TessellateTopology` has `Tessellate`'s validation, limits and errors, and its vertices and triangles are
  `Tessellate`'s at the same arguments. It adds the face of each triangle and, per edge, the mesh vertices from the
  edge's start vertex to its end vertex. A body without faces gets nil maps.
- `Face.Area` and `Edge.Length` take a context because they evaluate interval trigonometry on demand. A nil context
  or handle is `ErrDegenerate`, and a canceled context returns its error. An analytic reading's refusals are those of
  format-io STEP import §4 (the walk, `Classify` and the closed forms); a reading no float holds is `ErrNotFinite`.
  The reader's malformed and too-large errors reach `Read`, `ReadSTEP`, `Tessellate`, `TessellateTopology`,
  `Face.Area` and `Edge.Length` as `ErrMalformedMesh` and `ErrMeshTooLarge`.
- Readings describe the received geometry, never the sender's body.

### Compatibility

| Frame | Reader |
|---|---|
| `DCS1` | reads; entity faces and edges |
| `DCS2`, labelled | reads; facet group faces and edges. A reader without label support ignores the names and reads identical geometry |
| `DCS2`, unlabelled (older writer) | reads; no faces |
| `DCS3` (older writer) | reads; no faces |
| `DCS4` | reads; facet group faces and edges. A reader built before `DCS4` refuses it with `ErrMalformedMesh` "frame header" after 16 bytes and leaves the rest of the frame unread, so a stream cannot resume past it; receivers upgrade before senders |

The writer never emits `DCS3`. Equal bodies and equal verification tolerances give equal bytes: labels and
groups are deterministic.

## Receiver tests

Tests live in the private `decad-test` repository (`agent-docs/testing.md`). Each `DCS1` class in
the coverage table is proven with a real decad producer, `bodywire.Write`, `bodywire.Read` and
`Body.Tessellate` at two receiver tolerances, 0.5 mm and 0.01 mm. Each test asserts that every
vertex lies on one of the source body's analytic surfaces within `1e-9·max(1, size)` mm, that
every triangle centroid lies within three times the tolerance of one (STEP import I19), that the
mesh is closed and outward, and that its volume differs from the reference volume by at most
three times the tolerance times the curved faces' area (the whole mesh area where the test does
not compute it), with the finer error under a fifth of the coarser.
The reference is a closed form where the test writes one, else the source's `Body.Volume` value
widened by its bound.
A reader that tessellated at the sender's tolerance, or skipped interior rows, fails the centroid
and convergence assertions. Each `DCS2` class keeps a test that the frame is `DCS2` and refuses a
tolerance below its source bound.

The topology tests send a decad box and a drilled plate through `bodywire.Write` and `bodywire.Read`: face and edge
counts, handles that compare by pointer, exact box areas and lengths, the plate's planar areas against the source's
and the closed form 1200 − 16π, the bore's 40π, the hole circle's 8π, a filleted cube's corner balls at 2π each, a
filleted rod's torus bands at 4π² + 2π each, identical readings across reads and tessellations, `TessellateTopology`
equal to `Tessellate` at 0.5 and 0.01 mm with every triangle on a face and every edge chain along its faces'
triangles, read-time refusal of a free-form surface and a dangling point, and the legacy frames with no faces.
`ReadSTEP` of `export.STEP` output reads the same faces and readings, a labelled faceted solid has its source's face
count, an unlabelled faceted sheet has no faces, a surface model is a sheet, and an `export.STEPItems` file is
`ErrUnsupported`. A revolved cone with an apex goes out as a labelled `DCS2` frame and comes back with one faceted
face per source face, each area the sum of its triangles, and edges equal to `facetgroup.Derive`'s; one edited label,
or the legacy `DCS2` frame, gives no faces. A stitched two-face sheet goes out as `DCS4` and comes back with two
faceted faces of exact area 100 mm² joined by one edge; the legacy `DCS3` frame still reads with no faces; and a
`DCS4` payload with a length mismatch, a group above the first-appearance limit, a truncated group table, or
2³² − 1 triangles declared in 100 bytes is `ErrMalformedMesh`, the last before any count-sized allocation.

## Required expansion

- Preserve each supported body's held geometry, topology, orientation and applicable error
  bounds. An approximate stand-in must not be described as exact.
- Extend exact held-facet transfer beyond `facetedrecord.Payload`. Keep a sender-side
  tessellation fallback distinguishable from analytic geometry and carry its bound.
- Extend analytic support to sheets, multiple shells and lumps, bounded analytic stand-ins,
  and free-form surfaces and curves. Refuse unsupported classes explicitly until their records
  and receiver behavior are implemented.
- Offer mass properties and body-to-body clearance of a received body's analytic geometry.
  This needs a two-sided displacement bound for the receiver's own tessellation of each face
  class and an occupied-volume bound, so the mesh readings (`MeshBody.MassProperties`,
  `MeshBody.Clearance`) can be widened to the received surfaces. Until then a receiver measures
  its tessellation, which carries no bound to the received body.
- Measure faces `Classify` refuses (`agent-docs/format-io-design.md` STEP import §4): a sphere cap
  bounded by lines or a `POLY_LOOP`, and a one-bound (ladder) cylinder or cone face whose arc at one
  height is split into several edges.
- Define resource limits and cancellation through parsing, sampling and triangulation.
  Reject malformed references and oversized data before count-based allocation.
- Prove each geometry class with a real decad producer, the real frame encoder and decoder,
  and receiver-side tessellation. Compare computed geometry at more than one tolerance for
  curved bodies. The receiver must not claim decad's proofs without establishing them.

## Rotation note

STEP carries the transformed geometry, not a stored basis, so the receiver never orthonormalizes
one with `r3.FromBasis`. The transform into STEP has no stated error bound to the original body,
and the receiver must not claim one until STEP transport states it.

The STEP producer writes a rotated full cylinder as an analytic surface with two circular
bounds when its source seam points do not align exactly. The wire tests cover a rotated solid
cylinder and a rotated plate with a circular hole. `agent-docs/step-export-design.md` owns the
writer's construction and its existing precision limitations.
