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
| G2 | The lattice is capped by the box: the part of each box face that lies in the wall is covered by triangles in that face, so the mesh is closed and its face vertices lie exactly on the faces. The mesh reaches a face of the box where the grid it is cut on (G3, G7) finds wall on that face: at a node there, or on an edge whose ends lie on either side of the wall. The mesh's bounds are the box's when that holds on all six faces. A true wall that touches a face only between those places is not on the mesh's face, and the bounds stop short there. |
| G3 | `g` is sampled on a grid whose outer nodes lie on the box's faces. Each axis of the box is divided evenly into the fewest steps no longer than `Cell / Resolution` (zero takes 16), an extent within a billionth of a step of a whole number of steps taking that number. |
| G4 | Each grid cube is cut into six tetrahedra about its diagonal from the corner of least coordinates to the opposite corner, the same in every cube, so neighbouring cubes agree on the faces they share. The wall's two sides, the sheets `g = Level` and `g = −Level`, are cut separately. A tetrahedron with nodes on both sides of a sheet adds one triangle, or two when it has two of each. Each vertex is the point of its edge where the true field reaches the sheet's level, found by false position and then moved along the edge where it must be, to stay off the edge's ends and off the other sheet's vertex. The root and the move together leave `|g|` within two thousandths of `Level` of `Level`, save where G8 ends a wall sooner. Only the rounding of the coordinates limits this: the vertices of one edge stay 64 roundings of the box's largest coordinate apart (about 1e-13 mm at 10 mm), and at most a thousandth of the edge, so a wall thinner than that is built that thick. An edge whose ends lie on either side of the whole wall carries a vertex of each sheet, so a wall thinner than a step is kept. |
| G8 | The wall the mesh has along a grid edge with an end outside the wall is no longer than `16·Level / (k·s)`, where `s` bounds how fast the field changes with one phase (1 for Schwarz P, 2 for the gyroid and the diamond, 4 for Fischer-Koch S and the Lidinoid, 6 for IWP and Split P, 7 for Neovius). A wall that runs along the edge is longer there, and its vertex is put at that length, inside the wall: `|g|` is then below `Level`. Where that length is shorter than every step of the grid, a tetrahedron whose four nodes all lie in the wall has its uppermost node counted as outside, on the side its `g` has, since a wall that thin holds no tetrahedron. So the volume of a thin wall falls in proportion to `Level` on every grid, also where many nodes lie in the middle of the wall. It is an estimate at the grid's accuracy and not a bound on the true volume (§2). The last two steps of G7 fill such tetrahedra. |
| G7 | A box whose grid finds no wall on some face of the box, or whose mesh passes 8 million triangles, is sampled again at the same spacing with the inner nodes half a step in from the box's least corner, `Min + (i + 1/2)·Cell/Resolution`. A piece of wall smaller than a step can lie between the nodes of the first grid and hold one of the second. A first mesh that has triangles is replaced only by one that reaches every face it does and more. A second grid of over 8 million samples is not taken: the first mesh stands if it has triangles, and the lattice is refused by G6 if not. If the second mesh also passes 8 million triangles, the wall is left out wherever it passes between two nodes of the second grid and holds neither, and G4's thin wall and G8's volume are not kept: a wall that holds every node of that grid fills the box. If that mesh passes 8 million triangles as well, the field on each face of the box is read from the nodes next to the face, so a wall found only on the face is left out and vertices next to a face can lie off the wall. |
| G5 | The sheets do not cross. Where both cross an edge their vertices keep the wall's order on it, and both cut a four-sided section along the same diagonal, so moving one sheet's vertices along the edges to the other's only grows the part it cuts off. The sheets' triangles wind away from the wall and the caps' away from the box. The mesh is closed with consistent winding, wound outward, and `MeshBody.Volume` reads. A box so far from the origin that a step is only a few roundings of its coordinates is outside this rule: its vertices can round together and leave the mesh open (a 4 mm box at 2^52 mm). |
| G6 | `Cell` is a positive length (`ErrDegenerate` for zero, `ErrNegativeMagnitude` for a negative, `ErrUnitKind` for a wrong kind). `Level` is dimensionless (`ErrUnitKind`) and outside 0 to 3/2 `ErrDegenerate`. `Resolution` below 4 is `ErrDegenerate`. A box with no volume is `ErrDegenerate` and a non-finite corner `ErrNotFinite`. A lattice that needs over 8 million samples on the first grid, or on the second where only that one could build it, or over 8 million triangles by every step of G7, is `ErrDegenerate`, and so is one no step of G7 finds in the box. A canceled context returns its error. |

## 2. Exactness

The result is a triangulation of the wall and not the lattice itself, so its volume is a reading of the mesh, as every
`MeshBody` reading is. Its vertices lie on the wall's surface as closely as G4 says, inside the wall where G8 puts them, or on the box's faces, and its flat triangles between
them leave the wall a little thick where the grid is coarse. A gyroid at level 0.5 holds 2.7 percent too much volume at 8
samples to a cell and 0.7 percent at 16. The Fischer-Koch S, Lidinoid and Split P fields vary twice as fast and need about
twice the samples for the same error. For a wall much thinner than a step the volume settles to a fixed share of the
true one, set by the grid and not by the level. Over two cells of every kind, on G3's and G7's grids, that share runs from
0.87 to 1.10 at 16 samples to a cell, 0.74 to 1.70 at 8, and 0.37 (Lidinoid) to 3.6 (Schwarz P) at 4. A fold of the wall that holds no node and that no grid edge passes right through is lost, and past 8 million triangles so is the thin wall G7 leaves out.

The tests compute the solid fraction by sampling `g` directly on a grid of its own and compare the volumes: the gyroid at
level 0.5 agrees within 4 percent at 8 samples to a cell and within 1 percent at 16, and the error falls as `Resolution`
grows from 8 to 24. For every kind and for walls from a fiftieth of the field's range to nearly the whole of it, they
require a closed mesh whose every vertex lies on a face of the box or where `|g|` is within two thousandths of `Level` of
`Level`, or, for at most a tenth of them and none in the thickest walls, inside the wall. At levels of a thousandth and a
billionth of the range, on both grids at 4 to 16 samples, every kind has between 0.3 and 4 times the volume its field gives
it, and a 20 mm gyroid block at level 1e-9 stays under the most its field allows, 1.91e-5 mm³. A Schwarz P wall at level
1e-9 that crosses the grid squarely has its true volume within 1 percent.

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

