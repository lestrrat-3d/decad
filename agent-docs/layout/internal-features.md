# decad file layout: internal packages for Loft, prism and placement

Internal packages of Loft, prism and Shell, body placement and the trim graph. The rules for rows live in `agent-docs/layout.md`.

## Layout

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/displacedface/` | Identifies displaced walls. See prism-boolean Part K §8.7. |
| `internal/surfacegroup/` | Groups connected surface elements by topology. |
| `internal/subd/` | Subdivides polygon cages into Catmull-Clark surfaces. See subd. |
| `internal/pointcone/` | Point-loft cone crossing samples about an exact axis, far-cap subdivision and contact split, cap and triangle crossing bounds, sector cap paths, subdivision, merged angles and root-edge order, and the strict-side meridian offset. See loft-point, loft-face-sections and revolve-axis. |
| `internal/pointloft/` | Builds the point-section Loft apex fan and proves its source stations, boundary, area and volume. See loft-point. |
| `internal/loftrecord/` | The loft and chain loft payloads and builders: `FromProfiles`/`FromChains`, `FromProfilesReusing` (`PairingReuse` keeps a pairing for placement), evaluation, placement, topology, bore proofs, corner Fillet, masses, coaxial circles as a turned body. See loft §5, §7, §16, §18, §21, evaluator §8. |
| `internal/loftsplit/` | Cuts recorded profile segments at stated parameter fractions into pieces of the same curves, so loft sections of different segment counts pair. See loft §3.1. |
| `internal/loftmesh/` | Loft and chain mesh assembly, point-plane and LoftFaces cap layouts and proofs, stations, bounds, split and collar grids, triangle clearance, and contact scans. See loft-point and tessellation. |
| `internal/smoothloft/` | Three-section homothety, constant curved-section admission and independent rectangles with exact height curves for Section; varying curves, four-section rounded rectangles, and twisted sections of one fitted edge with whole lines. See loft-sections. |
| `internal/loftfillet/` | Loft fit/circle root-fillet candidate, the fillet on a consumed line's fit-spline vertex, tangent-root certificate, connector and carrier departures, section contact audits and circle-bore containment. See loft §17–§18. |
| `internal/loftcylinder/` | Cap and source-circle audits, cap tags, mirrored blank and pairs, Join seams, Union and bore Cut dispatch with placed and mirrored forms, cap and mirrored Chamfer, proof teeth, local rebuilds, shell and bounds. See loft-cylinder-boolean and loft-mirror-boolean. |
| `internal/loftcontact/` | Varying Loft/prism carrier, hull, exact arithmetic, source partition and paired cap certificates, the output shell with its caps, walls, audit, embedding and volume, quarter-Loft held seams and pair separation and held cap outers. See loft-mirror-boolean. |
| `internal/loftdirect/` | Curved-contact spans, quarter-arc crossing and wall-order certificates, the Loft/prism output proof, and the direct-shell Union of two Loft/prism bodies. |
| `internal/loftmirror/` | Joins one authenticated axial Loft to its end-cap reflection into one faceted body that records the join. See loft-mirror-boolean. |
| `internal/turnedoutline/` | Union, Cut and Intersect of coaxial round parts as (radius, height) rectangles: readers, grid and result records; Verify's gap and common volume of two such parts. Prism-boolean Part M, interference §3.5. |
| `internal/turnedtouch/` | Depth bound of a round wire against a coaxial solid, for `Report.Touches`. Verification §1.1. |
| `internal/axialsection/` | Joins prisms and matching axial lofts, read as axial extrusions, into one axial loft by sketch loop containment, placed operands first. See axial-section-boolean and axial-pattern-join. |
| `internal/prismboolean/` | Analytic Boolean admission, the many-prism stack (`stacked_many.go`) and its remembered sources (`source_*.go`), `cut_in_turn.go`, `kept_stack.go`, `own_plane.go`, group-source replay, bounded cap selection and record authentication. See prism-boolean §3 and general-boolean §3 A1, A5, A7, A8. |
| `internal/stackedunion/` | Builds A1 stacked Union slabs, scenes, clear circles (`rings.go`), sectors and BRep faces, for two operands, many (`many.go`) or a Cut or Intersect of remembered prisms (`expression.go`), after `internal/prismboolean` admits them, and states A7 and A8 blind cuts as BReps. See general-boolean §3. |
| `internal/stackedshell/` | Exact stacked-shell admission from two-slab records and face views. See modify-general §3.1a–c, §3.1e, §3.1g for boss, pocket, counterbore and side-cut routes. Owns `RefuseClosed`. `breprecord` builds shells. |
| `internal/prismshell/` | Prism cap-shell gates with tube, band and closed-shell records; side sections, the side-opening prism, wall bands, nested boss authentication, mesh and proof, closed stack reversal, denoted slab levels and stack faces. See modify §8, shell-opening §3–§5, shell-faceted-boss. |
| `internal/brepmodify/` | Fillet, Chamfer, Shell engines: brep and stacked routes P (and its displaced reading), E, L, V and S; revolve, loft, Union and cutter routes; asymmetric chamfer, side openings, twisted cups, tapered-circle rim and cup, free-form rim chamfer, faceted views. See brep-modify, modify-reach §8.5. |
| `internal/joinedwall/` | Names the operand cylinder of a stacked BRep wall and joins the pieces a level cut from it, without the vertices inside. See modify Part B §2.3. |
| `internal/rimstrip/` | Checks angular and axial coverage of finite cylindrical patches. See faceted-vertex-bounds. |
| `internal/rimextension/` | Proves material occupancy and rebuilds the exposed bevel between a stopped cut and a cylindrical support. See modify. |
| `internal/rimbevel/` | Meshes a prism of fit splines and lines with one or both outer rims chamfered, without a Boolean: Bézier span enclosures, matched stations, ring mesh, and the proven surface, volume and area bounds. See modify-reach §8.5. |
| `internal/rimoffset/` | Offsets a smooth closed loop of fit splines and lines for the free-form rim chamfer: sampled offset fit points, joint bisectors, curvature fold and deviation checks, and the matched pieces of a loop and its offset. See modify-reach §8.5. |
| `internal/prismrecord/` | The prism record and its node builder (`Build`, `Placed`, extents, map charge); plane-local lifts, point bounds, lift factor, centroid envelope, placement operand, cap frames, mass record, exact box, section-plane test, exact-section gates. Root `prismPayload` aliases it. See evaluator §5, §8. |
| `internal/prismtess/` | Builds a prism payload's chorded mesh node and its face, area and occupied-volume bounds. See tessellation §5. |
| `internal/tessdispatch/` | Routes a body to the tessellator of its payload, and builds the composite Sweep, mitred Sweep, PatchEdges and cap-blend meshes around them. See tessellation design, sweep Table D. |
| `internal/stackedrecord/` | Stacked record and node builder (`Build`, `Placed`, `Plan`, extents, runs, bounds), aliased by root `stackedPrismPayload`; blind-cut slabs via `prismcells`, the opposed cut in `opposed_cut.go` (`ApplyOpposedBlindCut`); interfaces, columns, patches, mesh. See stacked-prism §2.2–§7, evaluator §8. |
| `internal/prismextent/` | Prism and profile boundary extremes, bounds and extent readings. See evaluator §5. |
| `internal/prismplacement/` | Exact prism axis shifts, sweep spans, relative placement, parallel-plane maps, exact rectangular boxes in a reference frame, denoted sweep levels and their exact ranges. See prism-boolean §3, stacked-prism §2.1. |
| `internal/prismcells/` | Analytic prism entry and pair admission, scene construction, §4.2 union, cut, intersect and crossing resolution, merges and audits, cells, charges, trim walks, the placed-axis rectangle gate, overlap volume, arrangement caps and the exact touch check. See prism-boolean §4, §6, G3, section design. |
| `internal/prismpattern/` | Prism-pattern Union blank and copy authentication, radial source gaps, wall certificates, fillet contacts, ring cuts, polar sectors, clearance, rounded shell and caps, wall mesh, root chords and section separation. See prism-pattern-union. |
| `internal/cupwall/` | The cup record and view with denoted levels, its node builder (`Build`, `Placed`, cup roles and face order), the `PlanCapShell` offset stage and the cup wall theorem and morphology recheck. Root `cupPayload` and `cupView` alias it. See modify-reach §9.1, payload verification §4, evaluator §8. |
| `internal/shellsurvey/` | Shell inradius, section cavity limit, work budget and contained-disk witness. See modify §8. |
| `internal/shellseparation/` | Bounded source-shell and held-copy separation, exact slab projections, and placement error. See faceted-vertex-bounds §3.7. |
| `internal/arrangeplan/` | Shelf packing of rectangular footprints onto a bed with a gap. See arrange. |
| `internal/jointinfer/` | Matches cylinder and plane face records of two parts into pin-in-bore, pin-in-slot and face-contact joints. See parts design §7.1. |
| `internal/jointcheck/` | Box gaps, interval verdicts, line offsets and the overlap witness of two planar faces for the structural joint check. See parts design §7.2. |
| `internal/explodeplan/` | Breadth-first walk of a joint graph from a ground part, with box travels and offsets for an exploded view, and the layer spread of a derived explode (`spread.go`: coaxial test, stacks, steps, settle); plain millimetre boxes. See parts design §5, §5.9 and §5.10. |
| `internal/explodeblock/` | Projection of a tessellation along a direction, the pairwise blocking test with `Mesh.Bound` rules (blocked, free, undecided, with a witness), translated-copy grouping, candidate directions, the triangle grid and the blocking table. See parts design §5.7. |
| `internal/explodeorder/` | Removal-order search over per-direction blocker lists: rounds of free parts, strongly connected components leaving as rigid groups, order and direction constraints, no-free-direction and conflict errors; plain part indices. See parts design §5.8. |
| `internal/pathsample/` | Equal-arc-length points along a path of lines and circular arcs. See path-pattern. |
| `internal/glyphs/` | TrueType layout of a line of text and flattening of its glyph outlines to closed polygons. See text. |
| `internal/igesread/` | IGES 5.3 fixed-format records into entities, delimiters and the unit. See iges-import. |
| `internal/igesbrep/` | Planar-faced manifold solid B-rep entities into a welded, consistently wound triangle mesh. See iges-import. |
| `internal/stepread/` | ISO 10303-21 file syntax into entity numbers, names and parameter values. See step-import. |
| `internal/stepasm/` | A STEP file's single-level product structure into names, descriptions, placements, colours and item numbers; reads no B-rep. See format-io design, STEP assembly import. |
| `internal/stepbrep/` | STEP solid and surface-model B-reps into a welded triangle mesh at a caller chord, and their received faces, edges, face classes and closed-form face and edge readings. See step-import. |
| `internal/polytri/` | Ear-clipping triangulation of a planar polygon with holes. See step-import. |
| `internal/ctxpoll/` | One look at a context for each stride of work, shared by the IGES read and polytri. See iges-import. |
| `internal/anasurf/` | Exact plane tags with interval offsets, three-plane meets as enclosures and strict half-space tests. See trim-graph Component 2. |
| `internal/trimgraph/` | Lifts a retained faceted body into faces, edges and vertices on exact plane tags, and decides edge convexity from the tags. See trim-graph Component 1, Table L. |
| `internal/trimtest/` | Hand-made retained prisms and a pyramid with exact plane frames, for the trim-graph packages' tests. |
| `internal/facemesh/` | Meshes one planar face of a trim graph over `internal/triangulation`, refusing a dropped point or a triangle that fails the exact orientation margin. See trim-graph Component 4. |
| `internal/trimrebuild/` | Splices new faces into a receiver's held mesh, composes the volume, area and diameter bounds, runs the held-embedding gate and builds the body. See trim-graph Component 5. |
| `internal/spherecylcut/` | Certified sphere–cylinder graph cuts. See free-form intersection. |
| `internal/trimshell/` | Shell over a trim graph: the closed inward shell of a convex planar receiver, the offset-plane vertex meets and gate C1. See trim-graph Component 6. |
