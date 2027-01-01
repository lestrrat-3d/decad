# Cut from a sketch profile

`CutExtrude` and `CutRevolve` cut a solid by sketch profiles and an extent,
with no tool body in the caller's code. Each maps to one feature in CAD tools
that cut directly from a sketch (an extrude or revolve with the cut operation).

## 1. Behavior

- Input: a live solid target, a sketch, a non-empty list of profiles of that
  sketch, and an `Extent` (`CutExtrude`) or an `Axis` and `AngularExtent`
  (`CutRevolve`). `CutExtrude` has the `StartOffset` and `Taper` methods that `Extrude` has, and
  neither cut has `SurfaceResult` (command-api-design M11).
- Each profile is swept by the ordinary `Extrude` or `Revolve`, so every gate,
  extent rule and refusal of those calls applies unchanged. Body-relative stops
  read live bodies, the target included.
- The tools are built under a private construction context: they are never
  public history and are retired before the call returns.
- With more than one profile, the tools are united in order and the target is
  cut once (`combineTools` with `merge`). A turned or joined target is cut by all
  of them in one exact build where that admits them
  (`agent-docs/prism-boolean-design.md` Part G §3 "Cut by several tools"). Profiles whose tools overlap are one
  removed volume; the many-tool union avoids cutting a target that already
  holds a coarse mesh from an earlier cut. Tools that are apart from one
  another and too many for one union scene are cut one at a time instead,
  where at most one of them reaches the target's outline
  (`agent-docs/prism-boolean-design.md` §10).
- One cut of several profiles builds what a cut per profile builds: a
  `CutExtrude` whose prism tools lie apart tries the cuts in turn on the records
  first, and a refused united cut is retried as cuts in turn
  (`agent-docs/prism-boolean-design.md` Part G §3 "Cut by tools in turn" and
  "Refused united tool").
- The result retires the target and records one `OperationCutExtrude` or
  `OperationCutRevolve` whose consumed input is the target.

## 2. Several bodies

`CutExtrudeBodies` and `CutRevolveBodies` apply one cut to a non-empty list of
live solids of one document, as CAD tools do when one cut feature names several
participant bodies.

- Each target is cut by the route of §1 with tools of its own, built from the
  document as it was before the call, so each result, its readings and its
  bounds are those of the one-body cut of that target alone. A `ThroughAll` or
  `ToFace` stop reads no other target's result.
- A retry on meshes or by tools in turn is taken per target.
- The results commit together and record one `OperationCutExtrude` or
  `OperationCutRevolve`: the inputs are the targets, in order, and the outputs
  are their results, in the same order. Each result stays in its target's
  container.
- A target the tools miss behaves as in the one-body cut.
- One refusal refuses the whole call.

## 3. Errors

A nil context, target or sketch, an empty profile list or a nil profile is
`ErrDegenerate`. A non-solid target is `ErrNotSolid`. A cut that removes
everything is `ErrBooleanFailed`. All other refusals are those of `Extrude`,
`Revolve` and `Cut`. Every failure leaves the target live and the document
unchanged.

An empty target list, a nil target or a repeated target is `ErrDegenerate`, and
a target of another document is `ErrForeignBody`. The faults of the list (empty,
nil, repeated) come first. Each target is then checked and cut in list order, so
the call reports the first target that refuses and names it as `targets[i]`.

## 4. Tests

`apitest/cut_profile_test.go` checks volumes and bounds for several disjoint
profiles, overlapping profiles, a revolved groove, the recorded operation kind,
the live-body set after the call, and the refusal cases.
`apitest/cut_bodies_test.go` compares every result of a several-body cut with the
one-body cut of the same target, and checks history, containers, refusals and
cancellation.
