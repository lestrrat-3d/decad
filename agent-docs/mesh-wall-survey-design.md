# Mesh wall and undercut survey design

`Verify` with `WithMinWallThickness` surveys the wall of a faceted body, the result of a mesh Boolean, by casting rays
through its held mesh (a BRep or stacked result gets a mesh for the question, §7), and with `WithPullDirection` surveys its undercuts the same way (§6). The survey finds thin
walls and cannot rule them out, so it proves a body too thin and never proves one thick enough. The sampling is
plain-data code in `internal/meshthick/`, and `internal/verifyrun/faceted_wall.go` turns it into the wall reading the
report publishes.

## 1. What it measures

| Decision | Rule |
|---|---|
| W1 | From the centre of each held triangle of nonzero area, a ray runs along the inward normal, the negated normal of a mesh wound counter-clockwise seen from outside. The ray's length to the nearest other triangle, at least `1e-9` of the mesh diameter away, is one thickness sample. The triangle the ray starts on is skipped. |
| W2 | The sampled thickness `s` is the smallest sample. The thinnest wall of the true body is no larger than `s`, because it is the minimum over every surface point and the samples are a subset of them. |
| W3 | The upper bound is `s + 2·MeshBound + 1e-9·max(diameter, s)`: `s` widened by the held mesh's proven displacement bound at each end of the wall, and by an allowance for the float rounding of the ray casts. |
| W4 | The reading published as the wall is the interval from zero to that upper bound: value and bound both half of it, `Approximate`. The lower end is zero because the rays prove no wall is thick enough. |
| W5 | The interval is below the tool exactly when the upper bound is, which is `DiagWallTooThin` and `Violating`, proven. An interval that reaches the tool straddles it, which is `DiagUndecidedWall` and `Suspect`. A body whose rays all miss, or whose mesh held no triangle, reads `DiagUnsupportedSurveyPayload`. |
| W6 | The reading's bound is half its upper end, so the tolerance gate always reports `DiagMeasurementBeyondTolerance` beside it. That finding is `Suspect` and never hides a `Violating` one. |

## 2. What it does not claim

The survey never reports a body `Sound` on the wall: a passing wall check needs a lower bound, and rays give only an
upper one. A thick body reads `Suspect` with an undecided wall, and a thin one reads `Violating`.

A knife edge counts. A ray from a face near an acute edge, such as the rim where a bore meets a face at a shallow
angle, leaves the material a short way off, so such an edge reads as a wall as thin as the ray. The wall is thin there.

The mesh must be closed and wound counter-clockwise seen from outside, which a mesh Boolean result is. A mesh that is
not gives a reading without meaning.

## 3. Cost

The mesh is sorted into a bounding-volume tree of leaves of at most four triangles, and each ray prunes against the
smallest sample found so far. Each node and each triangle a ray reads is a step of the verification budget, so a canceled
context stops it.

A ray meets a tree box by the slab test (`internal/meshthick/ray.go`). The test multiplies by the ray's inverse, and where
the answer lies within the rounding of that, it divides instead, so it answers as the test by division does on every ray.
`TestRayMeetsAsByDivision` compares the two on rays through corners, where the last bit decides. The order in which a ray
visits the boxes stays fixed: hits a rounding apart are common on flat walls, and another order could publish another of them.

## 4. Verification

The sampler tests measure a box, a cube, a cube with a cavity pushed to 1 mm from one face and a wedge. The API tests
union two 1 mm plates crossing at 45 degrees and require a proven `DiagWallTooThin` against a 2 mm tool, an undecided
wall against a 0.5 mm tool, and no thin finding for 8 mm plates against a 2 mm tool. A reading scaled below the upper
bound turns the second test red, and a survey that casts no rays turns the first red.

## 5. Not covered

- Proving a wall thick enough, and so a `Sound` wall verdict for a faceted body that is not an axis-square solid with no vertex bound, which `agent-docs/orthogonal-design.md` reads exactly.
- A sheet body, which has no inward side.
- Proving a pull free of undercuts, except for an axis-square solid pulled along a world axis (`agent-docs/orthogonal-design.md` Wall survey §3), and a concave-radius survey of a faceted body that is not an axis-square solid, which stays unsupported (`agent-docs/orthogonal-design.md` Wall survey §4).

## 6. Undercuts against a pull

The same tree answers the pull question.

| Decision | Rule |
|---|---|
| U1 | A triangle whose outward normal has a component along the pull must be released along it, and one with a component against the pull along the reverse. A triangle within `1e-6` of square to the pull (a sine below that) is seen edge on and casts no ray. |
| U2 | From the centre of each such triangle a ray runs in its release direction. The triangle is undercut when the nearest triangle the ray crosses at least `clearance` out, and whose outward normal points against the ray by more than `1e-6`, is one the ray enters material through. `clearance` is twice the mesh's displacement bound plus `1e-9` of the diameter, so the hit is not the mesh's approximation of the triangle's own neighbours. |
| U3 | Blocked triangles name their faces, once each, in face order. Any listed face makes `DiagUndercut`, `Violating`, with `ok` and `undecided` both set. A body with no blocked triangle reads `DiagUndecidedUndercut`, `Suspect`, with nothing listed, because one ray per triangle shows no face free. |
| U4 | A ray that runs along a wall, as one along a tessellated cylinder's axis does, is within float rounding of every facet's plane. A hit counts only when its triangle is more than `1e-6` from parallel to the ray, in both the wall survey (W1) and this one, so a graze never reads as a crossing. |

A face blocked by the body is a proven undercut whatever parting surface the mould takes: a face looking along the pull
can only be formed by the half that moves along it, and material above the face stops that half.

## 7. BRep and stacked results

A `breprecord.Payload` or a `stackedrecord.Payload` holds no mesh, so `recordedWall` builds one for the question. It
asks for `VerifyAll` at half the chord a Boolean of the body with itself would use (`booloperand.ChordShare`,
`meshbool.PairChordFrom`), and reads W1 to W6 from it with the mesh's own proven bound in place of `MeshBound`. At the
full chord that bound hides a wall a mesh Boolean of the same part proves too thin. A body with no such mesh, or one
whose boundary is unproven, reads `DiagUnsupportedSurveyPayload`.

`Verify` alone builds this mesh, and only when a tool thickness is asked for, or for a pull that §8 cannot show free.

## 8. Faces an exact body blocks itself

The normal rule (`agent-docs/verification-design.md` §6) clears a face looking exactly against the pull. That is right for
the face the mould parts at, and wrong for one with material behind it, such as the inner wall of a shelled box pulled
sideways. Where the normal rule finds every face of an exact solid clear, `internal/verifyrun/blocked_pull.go` asks the
second question.

Call a face looking exactly against the pull a back face. A line along the pull that meets no edge enters material only
through a back face, because every other face looks along the pull or square to it. So where no two back faces share area
across the pull, almost every line enters once, its material is one piece, and no area of any face is blocked.

| Decision | Rule |
|---|---|
| B1 | At most one back face proves the pull free. The faces counted are those of the built body, chamfer patches included. |
| B2 | A BRep, a prism and a stack are read through their face view. Two back faces share no area when they lie in one plane, by exact levels with no bound; when their boxes across the pull are apart, each widened by every bound its record carries; or when `prismcells.SectionsApart` finds their regions apart, both recorded in one frame with no displacement. A record with bands or an inset rim trims its faces, so only B1 reads it. |
| B3 | A stack of one slab, or of two that share one level, is free along its own axis: a line's material is in one slab or in both, which is one piece. A cup is two such slabs. |
| B4 | A revolved body pulled exactly along its axis is read by B2 on its meridian: two rings share area only where the radii of their segments do. An end cap of a partial turn holds the axis direction and is no back face. Turned by exactly half a turn and pulled along a radius at a whole quarter turn, its two end caps lie in one plane, and no other cleared face is a back face, so it is free. |
| B5 | Every other body is read by the rays of §6 through the mesh of §7. A hit lists the blocked faces and reads `DiagUndercut`, with `undecided` set. Rays that miss prove nothing, so the body reads `DiagUndecidedUndercut`. |
| B6 | A stack without a face view (a group, or one enclosing a cavity) is read by the rays alone, and reads `DiagUnsupportedSurveyPayload` where they find nothing. |

A pull is never shown free by rays, and a body that B1 to B4 show free builds no mesh.

The normal rule itself reads a pull exactly along a revolved body's axis from the recorded meridian: a wall's component
along the axis is that of its segment's normal in the sketch plane, decided in exact numbers. A pull exactly along the
radius at a whole quarter turn from the sweep's start plane is exact too: the sign of a wall's component is that of its
radial part and of the quarter the sweep covers, and an end cap's is that of its azimuth
(`revolvesurvey.QuarterSweep`). For any other pull the components are floats, and a wall is clear or opposed only where
its whole range lies farther from zero than the rounding and the record's own bounds.
