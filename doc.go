// Package decad is a headless CAD engine for Go: the 3D modeling layer above
// the [sketch] 2D constraint engine and the [r3] coordinate-math layer, with
// every scalar quantity a typed [units] value.
//
// # Why this exists
//
// decad is built to be driven by a coding agent as a verification step BEFORE
// it commits to writing real CAD software code (an Autodesk Fusion add-in, say).
// 3D modeling is easy to get subtly wrong — a profile that does not sweep the
// way you expect, a feature that leaves a self-intersecting or non-watertight
// body, a wall thinner than the tool that has to cut it, two components that
// interfere. Discovering that inside Fusion, after the script has run, is
// expensive.
//
// Instead, an agent reproduces the part here first and interrogates it
// programmatically — is the body watertight, what is its volume and bounding
// box, does it self-intersect, do these two bodies collide — and only carries
// the plan into the CAD package once the geometry is proven sound.
//
// # Quickstart
//
// The canonical loop is sketch → model → verify → gate. Build and solve a 2D
// profile in [sketch], turn it into a body with a feature verb, then gate the
// live document on [Report.Passed]:
//
//	w := sketch.NewWorld()
//	s, err := w.CreateSketch(w.XY())
//	if err != nil {
//		return err
//	}
//	rect := s.CreateRectangle(0, 0, 100, 60)
//	s.Fix(rect.A)
//	if _, err := s.Solve(context.Background()); err != nil {
//		return err
//	}
//
//	doc := decad.New()
//	body, err := decad.Extrude(doc, s, s.Profiles()[0],
//		decad.Distance{D: units.Millimeters(10), Dir: decad.Along}).Do(context.Background())
//	if err != nil {
//		// Every failure wraps a sentinel from errors.go — branch with
//		// errors.Is(err, decad.ErrUnsupported), decad.ErrCardinality, etc.
//		return err
//	}
//
//	// Verify can fail (a cancelled context) and return a NIL report, so gate
//	// only after checking err — report.Passed() would panic otherwise.
//	report, err := doc.Verify(context.Background())
//	if err != nil {
//		return err
//	}
//	if !report.Passed() {
//		// Something is not proven right: report.Status says how severe,
//		// and each report.Bodies entry carries that body's verdict.
//	}
//	_ = body
//
// A runnable version of this loop is Example_xbd9f90dcb0bc26e3 in this package's
// test files. The examples directory holds fuller, feature-specific cases —
// selectors, revolve, the modify ops, booleans, verification, and error
// recovery — each an executable test with a verified
// output block.
//
// # Units and coordinates
//
// Every SCALAR quantity is a typed [units.Value]: distances, angles, radii,
// thicknesses, tolerances, and every measurement and its error bound. A value
// carries its Kind, so a length handed where an angle is wanted is a loud
// [ErrUnitKind], never a silent coercion.
//
// Coordinates are the deliberate exception (core §5.2). A position is a bare
// [r3.Vec] (or a plane-local Point2) in millimetres by convention — not a
// units.Value — and a direction vector is dimensionless. So scalar inputs read
// units.Millimeters(10), while a translation or a selector direction reads
// r3.NewVec(200, 0, 25) with no unit marker.
//
// # Evaluator support
//
// The evaluator builds a documented subset of modeling operations and refuses
// the rest explicitly (never a wrong-but-confident result). The current map,
// and the sentinel a refused combination returns:
//
//	Extrude       line/circle/arc/Tier A free-form segments   builds
//	  Tier B/C free-form segment (conic, ellipse, unequal-
//	    weight NURBS)                                         ErrUnsupported
//	  Tier A chain with a cusp or a joint that doubles
//	    back (spline design §6.5, R19)                        ErrUnsupported
//	  free-form work past the fixed budget (R7)               ErrUnsupported
//	  Taper   line/circle/arc walls, G1 circular joins,
//	    Distance/ToFace/ThroughAll/Symmetric/TwoSided extent    builds
//	  Taper   arc meeting a line at an angle, one side of
//	    the sketch plane (draft §15)                          builds
//	  Taper   free-form wall, two arcs meeting at an angle,
//	    SurfaceResult                                       ErrUnsupported
//	  boolean of a body with such a line-arc corner           ErrUnsupported
//	  Tessellate/export/boolean/mass of a draft body          builds
//	  boolean/mass of one with an inexact G1 join or a
//	    trimmed segment (draft §9.1)                          ErrUnsupported
//	  open chain section                                      builds a sheet
//	  chain section with Taper or SurfaceResult       ErrUnsupported
//	Draft    prism operand, its complete wall set or a
//	  subset, about one of its caps (draft design PR 3, 5)    builds
//	  subset moving one of two walls at a circular corner,
//	    NeutralFrame, non-cap neutral face, operand other
//	    than a straight prism                                 ErrUnsupported
//	Sweep         zero-twist LineTo / circular arc paths       builds
//	  Helix, centered circle and tangent extensions          builds
//	  composite path without exact transported frames or
//	    certified span separation                             ErrUnsupported
//	  closed path                                             ErrUnsupported
//	  Twist: centred convex whole-line or symmetric Line/Arc profile,
//	    origin XY plane, one positive-Z line, <= 1 turn     builds
//	    or line then cardinal XZ quarter arc, <= 1 rad      builds
//	  other nonzero twist                                     ErrUnsupported
//	  MitredJoins / SectionScale over a LineTo path
//	    and a whole-line profile                              builds
//	Revolve       cylinder / cone / sphere / torus / annulus  builds
//	Coil          profile of whole lines, arcs and circles
//	              beside an in-plane axis                     builds
//	  profile proven to touch or cross the axis               ErrDegenerate
//	  profile the axis's rounding leaves undecided            ErrUnsupported
//	  one turn or more of a profile one pitch wide or wider   ErrUnsupported
//	  free-form, elliptical or trimmed profile segment        ErrUnsupported
//	  past 32768 stations or 1048576 triangles                ErrUnsupported
//	  held shell crossing itself between stations             ErrUnsupported
//	  crossing audit scanning past its pair ceiling           ErrUnsupported
//	Union/Cut/Intersect  prism/revolve/loft/faceted/mitred sweep/coil,
//	                     crossings                            builds
//	  a coil cut from a cylinder or a bore (a thread)         builds
//	  boolean-result operand coarser than the pair
//	    tolerance where the pair meets it                     ErrUnsupported
//	  cap-loop chamfer operand whose band has a mitered
//	    circular wall                                         ErrUnsupported
//	  brep operand carrying complete-loop chamfer bands
//	    of such a wall or corner                              ErrUnsupported
//	  curved-surface tangent, facets never meet               ErrUnsupported
//	  exact coplanar / face-on-face / point contact outside
//	    the admitted analytic prism reduction                 ErrUnsupported
//	  empty result (disjoint intersect, emptied cut)          ErrBooleanFailed
//	Fillet/Chamfer  straight prism, lateral edges             builds
//	Fillet/Chamfer  revolve meridian junction edges           builds
//	Fillet/Chamfer  TangentChain over proven G1 joins         builds
//	  a tangent chain that branches or cannot be decided      ErrUnsupported
//	Chamfer       Asymmetric, prism lateral edge,
//	  revolve junction or complete prism cap loop(s)          builds
//	  asymmetric brep independent straight-edge chamfer       builds
//	  asymmetric brep complete-loop chamfer                    builds
//	  asymmetric stacked independent straight-edge chamfer    builds
//	  asymmetric stacked complete-loop chamfer                 builds
//	Chamfer       complete prism cap loop(s)                  builds
//	Fillet/Chamfer  brep or stacked boolean result, straight
//	  edge along a reference axis                             builds
//	Fillet/Chamfer  complete loop(s) of planar faces of a brep
//	  or stacked boolean result                               builds
//	Fillet        complete prism cap loop(s), as a brep       builds
//	  Fillet of single straight prism cap edges              builds
//	  Fillet of one convex prism cap edge beside an oblique
//	    wall or along an oblique line, as a faceted body       builds
//	  Fillet of cap loops with independent straight edges    builds
//	  loop fillet at a regular convex line-arc or arc-arc
//	    corner, not tangent (LF8)                              builds
//	  mesh, STEP, mesh boolean and surveys of a loop-filleted
//	    body                                                  builds
//	  brep loop selection partial or sharing an edge;
//	    a face beside the loop curved,
//	    oblique, split, or on both sides of its face          ErrUnsupported
//	  chamfer along a smooth part of an outer cap loop with
//	    arcs                                                   builds
//	  other partial cap-loop or mixed cap-loop chamfer         ErrUnsupported
//	  cap-loop setback the radius or sweep cannot name        ErrUnsupported
//	  cap-loop corner whose offset cannot be enclosed         ErrUnsupported
//	  revolve cap edge or edge on the axis                    ErrUnsupported
//	  revolve blend arc centred across the axis               ErrUnsupported
//	  brep edges sharing a vertex outside complete
//	    loops, ending on a curved face or blend, on or along
//	    a split, oblique or displaced straight wall, or end
//	    faces disagreeing                                     ErrUnsupported
//	  other receiver, or a cap-loop chamfer result            ErrUnsupported
//	Shell         straight prism (tube, cup, or one band per
//	              loop when both caps leave a holed section)  builds
//	Shell         positive-taper circular draft, far cap removed
//	              inward                                         builds
//	Shell         partial revolve, both angular caps removed  builds
//	Shell         full revolve, ShellClosed (closed)          builds
//	Shell         hole-free prism, ShellClosed (closed)       builds
//	Shell         revolve, one run of side faces removed (and
//	              both angular caps), any line or arc corner  builds
//	Shell         hole-free prism, one run of side faces
//	              removed, every walk a line or an arc        builds
//	  a prism side opening with an oblique removed end face
//	    of several segments, a rim cut no range of a removed
//	    arc's record names, or a float arc–arc end cut under
//	    a kept cap                                            ErrUnsupported
//	  a kept angular cap                                      ErrUnsupported
//	  revolve side run in pieces, a smooth end corner, or a
//	    rim past the removed walk's far end                   ErrUnsupported
//	  holed meridian, or one meeting the axis twice           ErrUnsupported
//	  offset reaching across the axis                         ErrUnsupported
//	  ShellClosed on other receivers                          ErrUnsupported
//	Fillet/Chamfer/Shell  brep or stacked boolean result that
//	                      reads as a prism along an axis      builds
//	Shell         brep read as a prism cut by through tools,
//	              inward, caps or one run of straight walls
//	              along section axes removed                  builds
//	Shell         one exact rectangular or circular boss on a
//	              rectangular plate, one cap removed, or
//	              several bosses, plate bottom removed        builds
//	              rectangular pockets in a rectangular plate,
//	              plate bottom or plate top removed           builds
//	              rectangular bosses or pockets, or round
//	              bosses, on a plate, no openings,
//	              inward; a reversed stack needs an exact
//	              frame flip                                    builds
//	  a brep or stacked result that reads as neither          ErrUnsupported
//	  outward; a curved removed wall, or a wall run ending
//	    at a reflex corner; dilated tools that meet, reach
//	    a cap or the material past their walls                ErrUnsupported
//	Loft          same-type segment pairs, distinct planes    builds
//	LoftSections  three admitted profiles on equal XY levels  builds
//	              three independent-width/height rectangles    builds
//	              four rounded rectangles, cubic width       builds
//	              three exactly identical curved profiles   builds
//	              three linearly varying four-arc circles    builds
//	  another section count                                   ErrDegenerate
//	  another shape or plane                                  ErrUnsupported
//	  hole-count or per-loop segment-count mismatch           ErrUnsupported
//	  a pair not the same line, arc, circle or Tier A type    ErrUnsupported
//	  a free-form pair of unequal Bézier span counts          builds
//	  a chorded pair past the shared station cap's remaining cells
//	    (64 per paired segment, 512 to 8192 in all)           ErrUnsupported
//	  free-form work or sketch reconstruction past its budget
//	    (a helical gear outline builds to 69 teeth)           ErrUnsupported
//	  a chorded pair whose displacement has no derivation     ErrUnsupported
//	  a chord cell collapsing on one section only             ErrUnsupported
//	  audit's fixed pair-test budget exhausted                ErrUnsupported
//	  a lifted or placed vertex past the float64 range        ErrUnsupported
//	  a build whose volume allowance swamps the body          ErrUnsupported
//	  the two profiles lie in the same geometric plane        ErrDegenerate
//	  a proven self-contact or self-intersection              ErrDegenerate
//	  a circular pair whose two sides walk opposite senses    ErrDegenerate
//	Split         solid prism or revolve, sheet sharing its
//	              generator; one solid per piece              builds
//	  any other pair, or a miss on the shared-generator gate  ErrUnsupported
//	  a tool that separates no part of the target             ErrDegenerate
//	Transform     any body this evaluator built               builds
//	Verify        every body; surveys read prisms/revolves/cups/cap blends,
//	  and the undercut survey reads draft bodies
//	  a question the evaluator cannot decide                  Status Suspect
//	Tessellate / export.STL / export.OBJ  prism, revolve, cup, loft,
//	                        cap-loop chamfer, boolean body,
//	                        brep body with complete-loop bands builds
//	  revolve whose tolerance its coordinate stages exhaust   ErrUnsupported
//	  revolve chording no bounded refinement can prove        ErrUnsupported
//	  boolean body at a tolerance finer than its bound        ErrUnsupported
//	  a chorded free-form wall past the fixed work budget     ErrUnsupported
//
// Methods: Revolve accepts SurfaceResult for a sheet result.
// The TangentChain method expands a Fillet's or Chamfer's edges
// across proven tangent continuations, Asymmetric gives a Chamfer
// two setbacks, Sense picks a shell's wall sense, and ShellClosed builds
// a closed shell (built for a full revolve, a hole-free prism and an
// inward rectangular plate with bosses or pockets; [ErrUnsupported] elsewhere),
// and Taper drafts an extrude's walls by a signed angle, a positive one
// narrowing the body away from the sketch plane (agent-docs/modify-design.md Part D); a
// taper the support map does not list is [ErrUnsupported], returned before
// the document changes. Draft leans an existing prism's walls, all of
// them or a selected subset, the same way about one of its caps.
// Twist names a sweep's distributed twist. Its admitted straight
// polygon, symmetric Line/Arc, and cardinal curved polygon cases are
// described in agent-docs/sweep-design.md §17. A boolean restates a one-cell
// twisted sweep through its stationed boundary
// (agent-docs/twist-sweep-cut-design.md).
// Alignment
// picks a loft's per-loop correspondence rotation
// and is accepted at most once; a repeat is [ErrDegenerate], as is a repeated
// Splits, which cuts recorded segments of either section at stated
// fractions of their parameter ranges so loops of different segment counts
// pair one to one, and a repeated
// LeftHand, which turns a coil left-handed. Separately,
// Verify's options (WithTolerance, WithMinWallThickness, WithPullDirection,
// WithConcaveRadius, WithClearances) take effect. The export package's STL and
// OBJ writers take an explicit chord tolerance.
//
// # Layering
//
//	decad    3D bodies, features, verification   (this module)
//	  |
//	sketch   parametric 2D constraint solving    github.com/lestrrat-3d/sketch
//	  |
//	r3       vectors, frames, rigid transforms   github.com/lestrrat-3d/r3
//	  |
//	units    typed quantities (Value, Kind)      github.com/lestrrat-3d/units
//
// The arrows point down and NEVER back up: decad imports sketch, r3 and units;
// none of them knows decad exists. A 2D question — does this profile close, is this
// sketch fully constrained — is answered by sketch and consumed here as a given.
// decad does not re-derive it.
//
// r3 deliberately excludes shapes ("if it lives in ℝ³ it belongs there; if it
// IS a shape it does not"), and sketch deliberately excludes anything that must
// be computed FROM a solid. decad is the layer both of them were leaving room
// for.
//
// # Design
//
// The public API is landing incrementally against an approved design: what
// this package exports today is the leading edge of that surface, and
// whatever it does not yet export — ultimately the document, features,
// evaluator and verification surface — remains design-only. The
// contract for the whole surface is agent-docs/api-design.md — the core design.
// Companion designs carry its deep ends; the agent-docs/layout/ part files list every
// design document. Every
// capability it consumes from sketch, r3 and units exists today — no open
// dependency gaps — and nothing that contradicts it may be added to this
// package.
//
// [sketch]: https://github.com/lestrrat-3d/sketch
// [r3]: https://github.com/lestrrat-3d/r3
// [units]: https://github.com/lestrrat-3d/units
package decad
