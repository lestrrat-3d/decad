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
| W1a | A ray counts only when the surfaces at its two ends are proven to face each other within the caller's draft allowance α (`agent-docs/verification-design.md` §6): the angle between the first normal and the reverse of the second, plus each normal's doubt, is at most α. |
| W1b | A normal comes from what is certain of the facet's face. A face with a recorded plane, cylinder, cone, sphere or torus gives that surface's normal (`Face.NormalAt`), with the face's own bound and the turn over `MeshBound`. A flat face with no surface gives the facet's normal, off by at most `asin(2·MeshBound/height)`. A mesh with `MeshBound` 0 is the solid, and its facet normals are exact. Every other contact has none: a displacement bound and the neighbouring facets do not bound a surface's normal. The turn is taken over `MeshBound` plus W3's ray rounding, a facet whose rounded cross product may be over 10⁻⁶ rad off gives no normal, and the angles add rounded up. |
| W1c | A ray counts only where a ball spans it (`internal/meshthick/ball.go`). It does where the ball as wide as the ray, which touches both its ends, holds no triangle of the held mesh deeper than `2·MeshBound + 1e-9·diameter`. A wall drafted within α holds no ball that wide, so failing that it does where the largest ball in the mesh that touches the ray's start triangle at its origin also touches the mesh at a contact within α of opposite to the origin. Its radius is at most half the ray's length, and each first touch with a triangle's plane, edge or corner is solved in closed form. A contact within that same distance of touching counts, since the true surface may touch there. The ball so found is read against every triangle once more and dropped where it holds one deeper than that: at a ray that starts on a sharp edge, the face across the edge passes through the origin and no first touch with it is solved. |
| W1d | Every ray that would lower the sample is checked for a ball, whatever the tool, so the reading does not depend on the tool asked about. Where a ray from a triangle's centre has no spanning ball, rays start again at the middle of each of its edges: a ball touching a facet at its centre stops early on a curved surface the facet is a chord of, and a wall between two flat faces may hold its ball only at their middle, which a split face has on an edge. A retried ray counts as the longer of itself and the centre's ray. |
| W1e | W1a's proof of a curved face's normal on a revolve costs more than a ball. Until a ray is spanned, such a ray is checked for its ball first. The order never changes the reading. |
| W2 | The sampled thickness `s` is the smallest sample. On a mesh with `MeshBound` 0 the ball of W1c is a spanning ball of the body (`agent-docs/verification-design.md` §6) no wider than the ray, so the thinnest wall is no larger than `s`. A ray alone is no such bound: two faces can oppose across a strip too narrow to hold any ball that touches both. |
| W3 | The upper bound is `s + 2·MeshBound + 1e-9·max(diameter, s)`: `s` widened by the held mesh's proven displacement bound at each end of the wall, and by an allowance for the float rounding of the ray casts. |
| W4 | The reading published as the wall is the interval from zero to that upper bound: value and bound both half of it, `Approximate`. The lower end is zero because the rays prove no wall is thick enough. |
| W5 | The interval is below the tool exactly when the upper bound is, which is `DiagWallTooThin` and `Violating`, proven. An interval that reaches the tool straddles it, which is `DiagUndecidedWall` and `Suspect`. A body whose rays all miss, or whose mesh held no triangle, reads `DiagUnsupportedSurveyPayload`. |
| W6 | The reading's bound is half its upper end, so the tolerance gate always reports `DiagMeasurementBeyondTolerance` beside it. That finding is `Suspect` and never hides a `Violating` one. |

## 2. What it does not claim

The survey never reports a body `Sound` on the wall: a passing wall check needs a lower bound, and rays give only an
upper one. A thick body reads `Suspect` with an undecided wall, and a thin one reads `Violating`. Where rays hit but none
counts, the body reads `Suspect` with an undecided wall.

An edge wider than α is no wall, however close a ray runs to it. A wedge of an angle within α is one. A wall with no
certain normal on either side reads `Suspect`.

The mesh must be closed and wound counter-clockwise seen from outside, which a mesh Boolean result is. A mesh that is
not gives a reading without meaning.

With `MeshBound` above 0 the ball of W1c is the held mesh's, and no proof carries it to a ball of the true body, so the
upper bound of W3 is not proven there. W1c and W1d never give a triangle a sample shorter than its centre's ray.

## 3. Cost

The mesh is sorted into a bounding-volume tree of leaves of at most four triangles, and each ray prunes against the
smallest sample found so far. Each node and each triangle a ray reads is a step of the verification budget, so a canceled
context stops it.

A ray meets a tree box by the slab test (`internal/meshthick/ray.go`). The test multiplies by the ray's inverse, and where
the answer lies within the rounding of that, it divides instead, so it answers as the test by division does on every ray.
`TestR011457a509d1b2ac` compares the two on rays through corners, where the last bit decides. The order in which a ray
visits the boxes stays fixed: hits a rounding apart are common on flat walls, and another order could publish another of them.

## 4. Verification

The sampler tests measure a box, a cube, a cube with a cavity pushed to 1 mm from one face, a wedge, and a 45° prism that
reads its two parallel ends at α = 15°. A trapezoid prism whose faces 8 mm apart are 1 mm wide on top reads no wall and a
drafted wall within α still counts. A cube reads its side from the edge middles, and the order of W1e changes no
reading. The trapezoid prism also holds the second reading of W1c: without it a ball started on its top edge counts. The API tests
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
| U2a | A faceted body's facets stand for pieces of its true faces, joined as the facets are, with no true point farther than `MeshBound` from the facet's corresponding point (`Settled` widens it by the surface checks' patches). So a hit counts only where the ray leaves its own triangle and meets the blocking one farther inside their edges than `MeshBound` and the rounding of the ray can move them (`meshthick.UndercutsInside`). Along the ray the held distance must reach U2's clearance, which alone does not keep the two crossings in order: a surface within `MeshBound` of a facet whose normal makes cosine c with the ray crosses it within `MeshBound`/c of the facet's plane. So the distance must also exceed the sum of that over both facets, and twice the sum is asked, which covers rounding. A slanted pair closer than that along the ray proves nothing. A ray from a triangle's centre often meets the edge two triangles of a flat face share, so three more points are tried. With no bound, only the centre ray runs. |
| U3 | Blocked triangles name their faces, once each, in face order. Any listed face makes `DiagUndercut`, `Violating`, with `ok` and `undecided` both set. A body with no blocked triangle reads `DiagUndecidedUndercut`, `Suspect`, with nothing listed, because a few rays per triangle show no face free. |
| U4 | A ray that runs along a wall, as one along a tessellated cylinder's axis does, is within float rounding of every facet's plane. A hit counts only when its triangle is more than `1e-6` from parallel to the ray, in both the wall survey (W1) and this one, so a graze never reads as a crossing. |

A face blocked by the body is a proven undercut whatever parting surface the mould takes: a face looking along the pull
can only be formed by the half that moves along it, and material above the face stops that half.

## 7. BRep and stacked results

A `breprecord.Payload`, a `stackedrecord.Payload` or a prism with turned holes and ball cavities (`revolveinset.Payload`)
holds no mesh, so `recordedWall` builds one for the question. It asks for `VerifyAll` at half the chord a Boolean of the body with itself would use (`booloperand.ChordShare`,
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
| B2 | A BRep, a prism and a stack are read through their face view. Two back faces share no area when they lie in one plane, by exact levels with no bound; when their boxes across the pull are apart, each widened by every bound its record carries; or when `prismcells.SectionsApart` finds their regions apart, both recorded in one frame with no displacement. A record with bands or an inset rim trims its faces, so only B1 reads it. The bevels of a bevelled box need no box here: the two sides beside a bevel oppose every pull it looks back along. |
| B3 | A stack of one slab, or of two that share one level, is free along its own axis: a line's material is in one slab or in both, which is one piece. A cup is two such slabs. |
| B4 | A revolved body pulled exactly along its axis is read by B2 on its meridian: two rings share area only where the radii of their segments do. An end cap of a partial turn holds the axis direction and is no back face. Turned by exactly half a turn and pulled along the radius a quarter turn from both ends, its two end caps lie in one plane, and no other cleared face is a back face, so it is free. |
| B5 | Every other body is read by the rays of §6 through the mesh of §7. Each facet stands for a piece of its own face, joined to its neighbours' pieces as the facets are, within the mesh's bound. So a hit counts only where the ray leaves its own triangle and meets the blocking one farther inside their edges than that bound and the rounding of the ray can move it (`meshthick.UndercutsOfMoved`): the line through the matching point of the true face then still enters material beyond it. The strips of a cap blend, a draft or a banded face pair their points farther apart than the bound they publish (`agent-docs/tessellation-reach-design.md` §7.4), so rays do not read those bodies. A hit lists the blocked faces and reads `DiagUndercut`, with `undecided` set. Rays that miss prove nothing, so the body reads `DiagUndecidedUndercut`. |
| B6 | A stack without a face view (a group, or one enclosing a cavity), or a prism with turned holes and ball cavities, is read by the rays alone, and reads `DiagUnsupportedSurveyPayload` where they find nothing. |

A pull is never shown free by rays, and a body that B1 to B4 show free builds no mesh.

The normal rule itself reads a pull exactly along a revolved body's axis from the recorded meridian: a wall's component
along the axis is that of its segment's normal in the sketch plane, decided in exact numbers. A pull exactly along the
radius at a whole quarter turn from the sweep's start plane is exact too: the sign of a wall's component is that of its
radial part and of the quarter the sweep covers, and an end cap's is that of its azimuth
(`revolvesurvey.QuarterSweep`). For any other pull the components are floats, and a wall is clear or opposed only where
its whole range lies farther from zero than the rounding and the record's own bounds.

## 9. What a pull direction states

A part turned by `Transform` holds the rounded matrix of a rotation, and its turned axis is rarely a vector of three
float64 numbers. Read exactly, the walls of a turned box are not even square to each other, and a wall opposes every pull
by its last digit. The pull question is asked about a part that was moved rigidly, so
`internal/verifyrun/pull_cells.go` judges an exact body as one. Every other query keeps the exact image under the stored
matrix.

| Reading | What it states |
|---|---|
| Sound | The body moved rigidly is proven free, for all faces at once, along a direction that the given numbers state. |
| Violating | A face of that body opposes the given numbers themselves, or the body blocks one along them, and no such free direction was found. It does not state that every direction the numbers can state is blocked. |
| Suspect | Neither is proven. |

| Decision | Rule |
|---|---|
| C1 | Let M be the exact map from the record's sketch coordinates to the world, and e its orthonormality defect (`massmoment.MapCharge.Stretch`), the sum of the entries of \|MᵀM − I\|. Its polar factor Q is a rotation, or a rotation with a mirror, with \|Q − M\| ≤ e: M = QS with S symmetric, so \|Q − M\| = \|S − I\| is the largest \|σ − 1\| over the singular values σ of M, and \|σ − 1\| ≤ \|σ − 1\|(σ + 1) = \|σ² − 1\| ≤ e. |
| C2 | The body judged is the record turned by Q. A direction c that frees the record in its own coordinates, by §8 and with no placement, frees that body along Qc, because Q keeps every angle. |
| C3 | The numbers p state a direction where a vector v along it has every coordinate within 2⁻⁵¹\|p\| + e\|v\| of p. 2⁻⁵¹, about 4.4e-16, is half a unit in the last place of an angle between 4 and 2π radians, so it covers the rounding of any turn within one full circle: a turn by 270 degrees holds 1.8e-16 where the true matrix holds zero. A slope below that counts as straight. |
| C4 | Membership is proven by the held matrix: some λ > 0 has every coordinate of λMc within 2⁻⁵¹\|p\| of p, in exact numbers. Then v = λQc differs from λMc by at most e\|v\|. |
| C5 | The directions c tried are the axes of the sketch plane, each straight wall's direction and normal, unnormalized, and p taken back by M and rounded. Each must pass C4. Directions that are exactly parallel count once, and at most eight of the record's own are compared, so the number of surveys does not grow with the walls. Each survey charges the work budget. |
| C6 | A direction that §8 proves free for the record gives Sound. The stored image under M gives no verdict of its own. |
| C7 | Without one, the record is judged by the given numbers. Where M is exact (e = 0) they are taken exactly, so any slope of a face against them is an undercut. Otherwise the first direction c that passes C4 stands for them. Qc lies within an angle of 2(2⁻⁵¹ + e) of p, so a face counts as opposed only where its component stays below zero and off exactly antiparallel for every turn of that size (`survey2d.PlacedFrameMap.Allow`), in exact numbers for every record but a revolved one pulled aslant, whose floats charge it. A face closer than that is undecided. |
| C8 | Where a direction clears the normal rule but is not proven free, the rays of B5 take over. On a body moved by a rounded map the distance from Q's body to the stored image adds to the mesh's bound. |
| C9 | This holds for a map with e ≤ 2⁻⁴⁴, about a hundred roundings of a turn. `r3.Transform` holds no scale or shear, so such a map is a rounded motion. |

A cap blend, a draft and a BRep with bands are judged on their placed faces, under one map M: the record's sketch map
for a cap blend or a draft, and the placement's linear part for a BRep, whose face frames are record numbers. With
M = QS as in C1 and n a record face's unit normal, the stored image's normal is normalize(M^-T n) =
Q normalize(S^-1 n), and sin of its angle to Qn is at most e. So where e > 0 (and e <= 2^-44) the normal rule runs with
`Allow` = 2(2^-51 + 2e): a wall, cap or band patch is listed only where it stays opposed for every turn of the pull of
that size, and is then opposed both on the stored image and on Q's body. A face closer than that is undecided. A wall's
component is read against its recorded length, so near -1 it is also held off by the map's stretch of lengths in the plane. An
all-clear stands only with a whole-body free proof along p on the stored image, which M^-1 carries to the record, where
C4 holds exactly. A sheet has no such proof and clears nothing. Where e = 0 nothing changes.

Where that leaves the answer undecided with nothing listed, a cap blend or a BRep with bands is read in its own
coordinates by C1-C9, whole: walls and caps from the record, band patches from a throwaway build of it there, faces
named back on the body by role. A role with no match, or an answer left undecided, keeps that of the placed faces.

Every other record whose survey reads the placed faces (a shelled boss or pocket) has no form in its own coordinates.
Both its verdicts, and those of a map beyond C9, are about the stored image and the given
numbers alone, as §8 states them. A faceted body is judged by §6 alone.
