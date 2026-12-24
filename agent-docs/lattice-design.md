# Lattice design

`GyroidLattice` fills a box with a gyroid, the triply periodic wall used for lightweight print infill, and returns it as a
closed `MeshBody`. The sampling and the cutting are plain-data code in `internal/lattice/`.

## 1. Contract

```go
type LatticeSpec struct {
    Min, Max   r3.Vec
    Cell       units.Value
    Level      units.Value
    Resolution int
}

func GyroidLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error)
```

| Decision | Rule |
|---|---|
| G1 | The solid is `{ p in box : |g(p)| ≤ Level }` where `g = sin kx·cos ky + sin ky·cos kz + sin kz·cos kx` and `k = 2π / Cell`, with coordinates measured from the world origin. `g` runs from −3/2 to 3/2, so `Level` lies strictly between 0 and 3/2: 0.3 is a thin wall, 1 a heavy one, and values near 3/2 almost fill the box. |
| G2 | The lattice is capped by the box: the part of each box face that lies in the wall is covered by triangles in that face, so the mesh is closed and its face vertices lie exactly on the faces. The mesh reaches a face of the box where the grid it is cut on (G3, G7) finds wall on that face: at a node there, or on an edge whose ends lie on either side of the wall. The mesh's bounds are the box's when that holds on all six faces. A true wall that touches a face only between those places is not on the mesh's face, and the bounds stop short there. No second grid is tried for the face. §2's P2 names the faces that are always reached. |
| G3 | `g` is sampled on a grid whose outer nodes lie on the box's faces. Each axis of the box is divided evenly into the fewest steps no longer than `Cell / Resolution` (zero takes 16), an extent within a billionth of a step of a whole number of steps taking that number. G6 refuses a box under half of `Cell / Resolution` thick, so every step is between half of that length and the whole of it, and no grid cell is a sliver. |
| G4 | Each grid cube is cut into six tetrahedra about its diagonal from the corner of least coordinates to the opposite corner, the same in every cube, so neighbouring cubes agree on the faces they share. The wall's two sides, the sheets `g = Level` and `g = −Level`, are cut separately. A tetrahedron with nodes on both sides of a sheet adds one triangle, or two when it has two of each. Each vertex is the point of its edge where the true field reaches the sheet's level, found by false position and then moved along the edge where it must be, to stay off the edge's ends and off the other sheet's vertex. The root and the move together leave `|g|` within two thousandths of `Level` of `Level`, save where G8 ends a wall sooner, at a smaller `|g|`. Only the rounding of the coordinates limits this: the vertices of one edge stay 64 roundings of the box's largest coordinate apart (about 1e-13 mm at 10 mm), and at most a thousandth of the edge, so a wall thinner than that is built that thick. An edge whose ends lie on either side of the whole wall carries a vertex of each sheet, so a wall thinner than a step is kept. |
| G8 | Where `Level` is below the bend `E` of §2, the wall the mesh has along a grid edge with an end outside the wall is no longer than `16·Level / (k·s)`, where `s` bounds how fast the field changes with one phase (1 for Schwarz P, 2 for the gyroid and the diamond, 4 for Fischer-Koch S and the Lidinoid, 6 for IWP and Split P, 7 for Neovius). A wall that runs along the edge is longer there, and its vertex is put at that length, inside the wall: `|g|` is then below `Level`. In a grid cell with no side as short as that length, a tetrahedron whose four nodes all lie in the wall has its uppermost node counted as outside, on the side its `g` has. This gives §2's P3. At `E` and above, no wall is cut short and no node is moved out, which gives P2. The last step of G7 fills such tetrahedra. |
| G7 | A box whose first grid (G3) finds no wall, or takes over 8 million triangles, is read at a second set of samples, `Min + (i + 1/2)·Cell/Resolution` up to and including `Max`. Each sample has a node, and the box's faces have theirs. A node stands where its sample is, but one less than a quarter of `Cell / Resolution` from the far face is put a quarter from it, so no cell is a sliver and the mesh stays closed however near a face a sample falls. Where the first grid finds no wall, the wall's piece is smaller than a step. The second grid is cut as the first is, with each face read where it is. Where either cut takes over 8 million triangles, the field on each face is read from the samples next to it, the wall is left out wherever it passes between two nodes and holds neither, and every tetrahedron whose nodes all lie in the wall is filled. That mesh may take 14 million triangles. A second grid of over 8 million samples is refused. A lattice with a sample in the wall always gives triangles, so a mesh is built whenever the samples hold wall and the limits allow it. |
| G5 | The sheets do not cross. Where both cross an edge their vertices keep the wall's order on it, and both cut a four-sided section along the same diagonal, so moving one sheet's vertices along the edges to the other's only grows the part it cuts off. The sheets' triangles wind away from the wall and the caps' away from the box. The mesh is closed with consistent winding, wound outward, and `MeshBody.Volume` reads. This holds for the coordinates as they are rounded, on both grids: the steps of a cell are within a factor of 4 of each other, and vertices stay 64 roundings of the box's largest coordinate from each other and from the nodes along the longest axis of their edge, so at least 16 along every axis it moves on. A box so far from the origin that a step is under `2⁻³⁴` of its largest coordinate is outside this rule: its vertices can round together and leave the mesh open (a 4 mm box at 2^52 mm). |
| G6 | `Cell` is a positive length (`ErrDegenerate` for zero, `ErrNegativeMagnitude` for a negative, `ErrUnitKind` for a wrong kind). `Level` is dimensionless (`ErrUnitKind`) and outside 0 to 3/2 `ErrDegenerate`. `Resolution` below 4 is `ErrDegenerate`. A box with no volume is `ErrDegenerate` and a non-finite corner `ErrNotFinite`. A box that ends less than half of `Cell / Resolution` past `Min` along some axis is `ErrDegenerate` at any level: its corners can all lie in a wall that holds almost none of it, and it leaves cells too thin to cut. A lattice that needs over 8 million samples on the first grid, or on the second where G7 takes it, or too many triangles for every step of G7, is `ErrDegenerate`, and so is one neither grid finds in the box. A canceled context returns its error. |

## 2. Exactness

The result is a triangulation of the wall and not the lattice itself, so its volume is a reading of the mesh, as every
`MeshBody` reading is, and `Volume`'s `Bound` says nothing of the lattice. This section says how far the mesh can be from
the lattice. It holds for every kind, box, cell and level that the first grid (G3) builds, to the rounding of the coordinates and of `g`.
Of a mesh from the second grid (G7) only P3 is promised, and nothing from its last step, which only a lattice past 8 million
triangles reaches. A wall the first grid misses is a piece smaller than a step, and its place is then known to a step only.

`L` is the level. `hx`, `hy` and `hz` are the longest steps of the grid along each axis, none over `Cell / Resolution`
by more than a billionth of it. `s` is G8's slope bound. The bend is

    E = Q·k²·(hx² + hy² + hz²) / 8,  at most 14.9·Q / Resolution²

| Kind | Q | E at 8 samples | E at 16 samples | largest level |
|---|---|---|---|---|
| Schwarz P | 1 | 0.24 | 0.06 | 3 |
| gyroid | 2 | 0.47 | 0.12 | 1.5 |
| diamond | 2 | 0.47 | 0.12 | 1.41 |
| Fischer-Koch S | 6 | 1.39 | 0.35 | 1.41 |
| Neovius | 7 | 1.63 | 0.41 | 13 |
| Lidinoid | 7 | 1.63 | 0.41 | 1.35 |
| IWP | 8 | 1.86 | 0.47 | 5 |
| Split P | 9.8 | 2.27 | 0.57 | 1.8 |

| Promise | Rule |
|---|---|
| P1 | Every point the mesh holds has `|g| ≤ 1.002·L + E`, at every level. |
| P2 | Where `L ≥ E`, the mesh holds every point of the box with `|g| ≤ 0.998·L − E`. With P1, its volume lies between the lattice's volumes at the levels `0.998·L − E` and `1.002·L + E`, and it reaches every face of the box that has such a point. |
| P3 | Where `L < E`, its volume is at most `96·L/(k·s) · (nx·Ay·Az + ny·Az·Ax + nz·Ax·Ay)`, for a box `Ax` by `Ay` by `Az` cut in `nx`, `ny` and `nz` steps. The ceiling is in proportion to `L`. It stops falling only where the wall's length on an edge, `16·L/(k·s)`, is below `2⁻⁴⁵` of the box's largest coordinate. |

Where `L < E` nothing is promised of the lattice's share the mesh holds: the volume can be far over or under the
lattice's, and a piece can be missing. No rule on this grid can promise a share for every level. That takes `E` well under
`L`, and 8 million samples allow a 20 mm gyroid block with 10 mm cells at most 99 samples to a cell, for an `E` of 0.003. A
level of 1e-9 would take over 170,000 samples to a cell. Take a finer `Resolution` until `E` is under `L`.

**The bend.** Any product of sines and cosines of `mx·x`, `my·y` and `mz·z` is the mean, over the choices of sign, of
cosines of `±mx·x ± my·y ± mz·z` shifted by a constant. Along a direction `u` the second derivative of each is at most
`(±mx·ux ± my·uy ± mz·uz)²`, and the mean of that over the signs is `mx²·ux² + my²·uy² + mz²·uz²`. Adding the terms of
a kind, each times the size of its coefficient, gives at most `Q·|u|²` in the phases. The diamond's terms are first joined
into four sines of coefficient ½, each of three phases with `m = 1`.

**The average.** Let `p` be an average `Σ wᵢ·vᵢ` of points `vᵢ` of one grid cell, with `wᵢ ≥ 0` and `Σ wᵢ = 1`. Expanding
`g` about `p`, the first-order terms cancel, so `|g(p) − Σ wᵢ·g(vᵢ)| ≤ ½·Q·k²·Σ wᵢ·|vᵢ − p|²`. Along each axis the
weighted square distance from the mean of numbers in an interval of length `h` is at most `h²/4`. The sum is at most `E`.

**P1.** The mesh's part of a tetrahedron is a polyhedron, so each of its points is an average of its vertices. Those are
grid nodes in the wall and G4's and G8's points, where `|g| ≤ 1.002·L`.

**P2.** With `L ≥ E` the rule of G8 is off. The part of a tetrahedron outside the mesh on the side of `g = L` is a polyhedron
whose vertices are nodes with `g > L` and points of the sheet, where `g ≥ 0.998·L`. So `g ≥ 0.998·L − E` all over it, and the
other side is the same with the sign turned. The caps are cut from the triangles of a box face in the same way, which gives
the faces.

**P3.** Move the vertices of one sheet along their grid edges to the other sheet's, and both to the edge's end where that end
is in the wall. A tetrahedron with a node outside the wall is left with no volume, since at most three of its nodes are in
the wall. A vertex that moves a length `d` along an edge `e` changes the volume cut off by `d/3` times the area of its
triangles seen along `e`. They lie in the tetrahedron, whose volume is `|e|/3` times its own area seen along `e`. So the
change is at most `d/|e|` of the tetrahedron's volume. G8 keeps `d` to `16·L/(k·s)`, there are six edges, and no edge is
shorter than the cell's shortest side `a`, so the wall takes at most `96·L/(k·s)/a` of the cell. A cell that G8 lets fill
has `a ≤ 16·L/(k·s)` and meets the same ceiling. A cell's volume over `a` is its largest face, and adding the faces of
all cells gives P3. None of this asks where the nodes' fields are read, so it holds on the second grid, with its own steps
for `nx`, `ny` and `nz`.

The tests check P1 and P2 at over 300,000 points of the mesh and more outside it, on 1,920 grids, with levels from a billionth of the range to
0.9 of it, 4 to 24 samples to a cell and boxes from half a step to five steps, and P3 on the same boxes, on both grids and
through `Surface`. They write the fields, `Q` and `s` out on their own. 2,000 random boxes, many ending a rounding or a
sliver past a sample, must give a mesh closed by its rounded coordinates on every step of G7.

**What the reduced mesh takes.** G7's last step cuts by which samples lie in the wall and by nothing else. A cut that puts every
face and all beyond it outside the wall, on the same samples, takes at least a seventh as many triangles, cube by cube: over
every set of samples in the wall, a cube inside takes the same number, and with its caps one on a face takes at most 5 times,
one on an edge of the box 7 times and one at a corner 3 times as many. So a lattice of 2 million triangles by that cut is under the
14 million allowed here.

Closer readings for some lattices, measured and not promised: the gyroid at level 0.5 agrees with a direct sampling of `g`
within 4 percent at 8 samples to a cell and within 1 percent at 16, and the error falls as `Resolution` grows from 8 to
24. For one cell of every kind at a thousandth and a billionth of the range, on both grids at 4, 6, 8 and 16 samples, the
volume is between 0.3 and 4 times the lattice's. A 20 mm gyroid block at level 1e-9 stays under the most its field allows,
1.91e-5 mm³. For every kind and for walls from a fiftieth of the range to nearly the whole of it, the tests require a
closed mesh whose every vertex lies on a face of the box, or where `|g|` is within two thousandths of `L` of `L`, or, for
at most a tenth of them and none in the thickest walls, inside the wall.

## 3. Not covered

- Strut lattices, a lattice of a kind other than the three of §4, and a lattice that varies its thickness through space.
- A lattice that follows a body's surface, and an infill whose lattice mesh is not one `SolidFromMesh` takes (a closed mesh of
  at most 65,528 triangles).
- A mesh that is smooth or merged to a stated surface distance: the mesh is the grid's.

## 4. Other surfaces

`SchwarzPLattice`, `DiamondLattice`, `NeoviusLattice`, `IWPLattice`, `FischerKochSLattice`, `LidinoidLattice` and
`SplitPLattice` take the same `LatticeSpec` and cut the same way: only the field `g` changes, so G1 to G6 hold with
that field and its range.

| Decision | Rule |
|---|---|
| K1 | Schwarz P is `g = cos kx + cos ky + cos kz`, from −3 to 3. `Level` lies strictly between 0 and 3. |
| K2 | The diamond is `g = sin kx·sin ky·sin kz + sin kx·cos ky·cos kz + cos kx·sin ky·cos kz + cos kx·cos ky·sin kz`, from −√2 to √2 (the largest of `|g|`, at `kx = ky = kz = π/4`). `Level` lies strictly between 0 and √2. |
| K5 | The Neovius surface is `g = 3(cos kx + cos ky + cos kz) + 4 cos kx·cos ky·cos kz`, from −13 to 13 (at `k = 0` and `k = π`). `Level` lies strictly between 0 and 13. |
| K6 | The IWP surface is `g = 2(cos kx·cos ky + cos ky·cos kz + cos kz·cos kx) − (cos 2kx + cos 2ky + cos 2kz)`, from −5 (at `kx = π`, `ky = kz = 0`) to 3. Its largest `|g|` is 5, so `Level` lies strictly between 0 and 5. |
| K7 | The Fischer-Koch S surface is `g = cos 2kx·sin ky·cos kz + cos kx·cos 2ky·sin kz + sin kx·cos ky·cos 2kz`, from −√2 to √2. `Level` lies strictly between 0 and √2. |
| K8 | The Lidinoid is `g = ½(sin 2kx·cos ky·sin kz + sin 2ky·cos kz·sin kx + sin 2kz·cos kx·sin ky) − ½(cos 2kx·cos 2ky + cos 2ky·cos 2kz + cos 2kz·cos 2kx) + 0.15`, from −1.35 to 1.15. Its largest `|g|` is 1.35, so `Level` lies strictly between 0 and 1.35. |
| K9 | The Split P surface is `g = 1.1(sin 2kx·sin kz·cos ky + sin 2ky·sin kx·cos kz + sin 2kz·sin ky·cos kx) − 0.2(cos 2kx·cos 2ky + cos 2ky·cos 2kz + cos 2kz·cos 2kx) − 0.4(cos 2kx + cos 2ky + cos 2kz)`, from −1.8 to about 1.81. `Level` lies strictly between 0 and 1.8, the least `|g|` reaches (a level between 1.8 and the true maximum is refused though a surface exists). |
| K3 | A level at or above the kind's largest `|g|`, or at or below zero, is `ErrDegenerate`; the other gates are G6's. `internal/lattice.Surface` takes the kind and `Gyroid` is its gyroid case. |
| K4 | The tests write each field out from the definition, read the solid fraction by sampling it on a grid of their own as §2 does, and require the closed mesh, the capped bounds, the convergence with `Resolution` and the growth with `Level` of every kind, and that the kinds' volumes differ at one level. A thin wall (a level of 0.15 of the range, one cell sampled 48 times to a cell) follows the Neovius, IWP, Fischer-Koch S and Lidinoid fields within 2.5 per cent and the more folded Split P field within 4, so a wrong coefficient fails it. `Infill` takes every kind (`NeoviusInfill`, `IWPInfill`). |

## 5. Infill

`Infill(b, kind, cell, level)` returns the command that fills a solid with a lattice. `Resolution(n)` sets the samples to a cell (16 unless called) and `Skin(t)` keeps a skin (I5). `Do` is tagged `OperationInfill`, including the refusals of its nested `Shell` and the non-`BooleanError` refusals of its `Union` and `Intersect`; a bare `BooleanError` keeps `OperationIntersect` or `OperationUnion`. A `Resolution` below 4 and a refused `Skin` name their method as the subject. A failed or canceled `Do` leaves the document as it found it: the lattice body and the copies are withdrawn. The command form is `agent-docs/command-api-design.md`.

| Decision | Rule |
|---|---|
| I1 | The lattice is built over `b`'s bounding box grown by a quarter cell on every side, so the box's faces are clear of the body's and no face of the lattice lies in one of the body's; a box whose `Bound` reaches a quarter cell is grown past that `Bound` first (the mesh Boolean refuses coplanar overlap). The field is that of §1 and §4 measured from the world origin, so the same spec fills two bodies in step. |
| I2 | The lattice mesh is made a solid by `SolidFromMesh` and intersected with `b` by `Intersect`; both are consumed and the result replaces them in `b`'s document. The result is the lattice material inside the body: without a `Skin` call the body's skin is not kept. |
| I5 | `Skin` (a positive length) keeps a solid skin round the part: `Infill` copies `b` twice, closes one copy with `Shell` of the skin's thickness and no opening, fills the other as I1 to I3 say, and unites the two with `Union`, so the result is the skin and the lattice inside the cavity. `b` is consumed when the whole join has built, and a refusal at any step, among them a `Shell` that cannot build the part or a skin as thick as the part, retires the copies made and leaves `b` live. The tests read the volume and the points of a block with a 1 mm skin against the skin and the field written out from their definitions, and the refusals of a skin that is not a length, too thick or negative. Ignoring the skin fails the first. |
| I3 | The result is the Boolean's: a faceted body whose volume reads inside the bound the Boolean proves, and whose own refusals (an ambiguous parity ray at some resolutions, a lattice past 65,528 triangles) surface unchanged, the latter as `ErrUnsupported`. An unknown kind, a non-positive cell, a non-length cell or a level outside the kind's range are the lattice builders' errors. |
| I4 | The tests fill a 10 x 10 x 12 mm block with the gyroid and read the result against the field written out from its definition: points well inside the wall are inside and points well clear are outside, to 99% (the lattice mesh at 8 samples to a cell may misplace a few points at its saddles even unfilled), the volume agrees with the field's sampled fraction to 4 percent, the bounds stay inside the block, and the block and the lattice are consumed. Returning the unfilled lattice fails them. |

