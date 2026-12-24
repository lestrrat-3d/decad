package decad

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/lattice"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// defaultLatticeResolution is the samples to a cell a [LatticeSpec] with no
// Resolution takes.
const defaultLatticeResolution = 16

// LatticeSpec describes a lattice for [GyroidLattice], [SchwarzPLattice],
// [DiamondLattice], [NeoviusLattice], [IWPLattice], [FischerKochSLattice], [LidinoidLattice] and [SplitPLattice].
type LatticeSpec struct {
	// Min and Max are the box's corners in millimetres; Min is below Max on every
	// axis.
	Min, Max r3.Vec
	// Cell is the length after which the lattice repeats along each axis, a
	// positive length.
	Cell units.Value
	// Level is a dimensionless wall thickness: the solid is where the lattice's
	// field g lies within Level of zero, |g| ≤ Level. The gyroid's g runs from
	// −3/2 to 3/2, so a level of 0.3 gives a thin wall, 1 a heavy one and values
	// near 3/2 a nearly full box; the Schwarz-P field runs from −3 to 3 and the
	// diamond's from −√2 to √2, the Neovius field from −13 to 13, the IWP field
	// from −5 to 3, the Fischer-Koch S field from −√2 to √2 and the Lidinoid from −1.35 to 1.15 and the Split P from −1.8 to about 1.81. Level lies strictly between 0 and the field's largest absolute
	// value (agent-docs/lattice-design.md §4).
	Level units.Value
	// Resolution is the number of samples to a cell along each axis, from 4 up.
	// The zero value takes 16. A finer grid follows the surface more closely and
	// makes more triangles.
	Resolution int
}

// GyroidLattice builds a gyroid lattice, the triply periodic wall used for
// lightweight print infill, as a closed [MeshBody] filling the box of spec
// (agent-docs/lattice-design.md). The box's faces cap the lattice, so the mesh
// is closed and wound outward, and its [MeshBody.Volume] reads.
//
// The wall's two sides are cut by marching tetrahedra on a grid over the box.
// Every vertex lies on a face of the box or where the field's size is within two
// thousandths of Level of Level, or a rounding of the coordinates from there, except that a
// wall running along a grid edge can be cut short there, at a vertex inside it. The mesh is not a
// B-rep, and the flat triangles between the vertices can leave the wall by the field's bend in one
// step of the grid: E = Q·(2π/Cell)²·(hx² + hy² + hz²)/8 for the longest step h along each axis.
// Q is 2 for the gyroid, and E is at most 14.9·Q/Resolution² (0.12 at 16 samples to a cell).
// Every point the mesh holds has |g| ≤ 1.002·Level + E. Where Level is at least E the mesh also
// holds every point of the box with |g| ≤ 0.998·Level − E, so its volume lies between those two
// lattices' volumes. Where Level is below E, its volume has a ceiling in proportion to Level
// (agent-docs/lattice-design.md §2) but can be far from the lattice's, and pieces of the wall
// can be missing: take a finer Resolution. [MeshBody.Volume]'s Bound covers the mesh and not
// its distance from the lattice. The mesh reaches a face of the box where the grid finds wall
// on it, so a piece between samples can leave its bounds short. So can a Level below E, where a grid cell wholly in
// the wall can have one node counted as outside, and a face with wall sampled only at such nodes is not reached.
// The lattice fills a box, not a body: nothing here takes a mesh body into a Boolean.
//
// A box takes a plainer cut where this grid finds no wall in it, where the mesh would pass 8 million triangles,
// where the box is so far from the origin that a step is under 2⁻³⁴ of its largest coordinate, where its steps are
// so long, past about 10¹⁵³ mm, that a triangle's normal might not fit a float, and where its cell is so small that a
// phase 2π·p/cell might not fit one. That cut leaves out the wall where it passes between two samples, none of the
// bounds above hold for its mesh, and its vertices can round
// together and leave [MeshBody.Report] showing it open.
//
// ctx MUST NOT be nil. A nil context, a box with no volume, a cell that is not
// positive, a level not between 0 and 3/2 (the gyroid field's largest value), a Resolution below 4, and a lattice
// that needs more than 8 million samples, or more than 8 million triangles and 2 million by the plainer cut, are
// ErrDegenerate, as are a box under half of Cell/Resolution thick and one neither cut finds a wall in.
// A cell of the wrong unit kind is ErrUnitKind and a negative one
// ErrNegativeMagnitude. A level that is not dimensionless is ErrUnitKind.
// Non-finite corners are ErrNotFinite. A canceled context returns its error.
func GyroidLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindGyroid)
}

// SchwarzPLattice builds a Schwarz primitive (P) lattice, cos kx + cos ky + cos kz,
// a triply periodic wall of cubic symmetry whose solid is where |g| ≤ Level, as a
// closed [MeshBody] filling the box of spec (agent-docs/lattice-design.md §4).
// Everything GyroidLattice says holds, except that Q is 1, the field runs from −3 to 3 and
// Level lies strictly between 0 and 3.
func SchwarzPLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindSchwarzP)
}

// DiamondLattice builds a Schwarz diamond lattice, the field
// sin kx·sin ky·sin kz + sin kx·cos ky·cos kz + cos kx·sin ky·cos kz +
// cos kx·cos ky·sin kz, whose solid is where |g| ≤ Level, as a closed
// [MeshBody] filling the box of spec (agent-docs/lattice-design.md §4).
// Everything GyroidLattice says holds, except that the field runs from −√2 to √2
// and Level lies strictly between 0 and √2.
func DiamondLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindDiamond)
}

// NeoviusLattice builds a Neovius lattice, the field
// 3(cos kx + cos ky + cos kz) + 4 cos kx·cos ky·cos kz, whose solid is where
// |g| ≤ Level, as a closed [MeshBody] filling the box of spec
// (agent-docs/lattice-design.md §4). Everything GyroidLattice says holds, except
// that Q is 7, the field runs from −13 to 13 and Level lies strictly between 0 and 13.
func NeoviusLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindNeovius)
}

// FischerKochSLattice builds a Fischer-Koch S lattice, the field
// cos 2kx·sin ky·cos kz + cos kx·cos 2ky·sin kz + sin kx·cos ky·cos 2kz, whose solid is where
// |g| ≤ Level, as a closed [MeshBody] filling the box of spec (agent-docs/lattice-design.md §4). Everything
// GyroidLattice says holds, except that Q is 6, the field runs from −√2 to √2 and Level lies strictly between 0 and √2.
func FischerKochSLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindFischerKochS)
}

// LidinoidLattice builds a Lidinoid lattice, the field
// ½(sin 2kx·cos ky·sin kz + sin 2ky·cos kz·sin kx + sin 2kz·cos kx·sin ky) −
// ½(cos 2kx·cos 2ky + cos 2ky·cos 2kz + cos 2kz·cos 2kx) + 0.15, whose solid is where |g| ≤ Level, as a closed
// [MeshBody] filling the box of spec (agent-docs/lattice-design.md §4). Everything GyroidLattice says holds, except
// that Q is 7 and the field runs from −1.35 to 1.15, so Level lies strictly between 0 and 1.35, the largest |g|.
func LidinoidLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindLidinoid)
}

// SplitPLattice builds a Split P lattice, the field
// 1.1(sin 2kx·sin kz·cos ky + sin 2ky·sin kx·cos kz + sin 2kz·sin ky·cos kx) −
// 0.2(cos 2kx·cos 2ky + cos 2ky·cos 2kz + cos 2kz·cos 2kx) − 0.4(cos 2kx + cos 2ky + cos 2kz), whose solid is where
// |g| ≤ Level, as a closed [MeshBody] filling the box of spec (agent-docs/lattice-design.md §4). Everything
// GyroidLattice says holds, except that Q is 9.8 and the field runs from −1.8 to about 1.81 and Level lies strictly between 0 and
// 1.8.
func SplitPLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindSplitP)
}

// IWPLattice builds an I-graph and wrapped package (IWP) lattice, the field
// 2(cos kx·cos ky + cos ky·cos kz + cos kz·cos kx) − (cos 2kx + cos 2ky + cos 2kz),
// whose solid is where |g| ≤ Level, as a closed [MeshBody] filling the box of
// spec (agent-docs/lattice-design.md §4). Everything GyroidLattice says holds,
// except that Q is 8 and the field runs from −5 to 3, so Level lies strictly between 0 and
// 5, the largest |g|.
func IWPLattice(ctx context.Context, spec LatticeSpec) (*MeshBody, error) {
	return buildLattice(ctx, spec, lattice.KindIWP)
}

// buildLattice is the gates and the build shared by the lattice kinds.
func buildLattice(ctx context.Context, spec LatticeSpec, kind lattice.Kind) (*MeshBody, error) {
	if ctx == nil {
		return nil, fmt.Errorf(`%w: a nil context cannot control a lattice`, ErrDegenerate)
	}
	for _, c := range []float64{spec.Min.X, spec.Min.Y, spec.Min.Z, spec.Max.X, spec.Max.Y, spec.Max.Z} {
		if math.IsNaN(c) || math.IsInf(c, 0) {
			return nil, fmt.Errorf(`%w: a lattice corner is not finite`, ErrNotFinite)
		}
	}
	cell, err := sectionrecord.MagnitudeIn(spec.Cell, units.Length, units.Millimeter, "the lattice cell")
	if err != nil {
		return nil, err
	}
	if spec.Level.Kind() != units.Dimensionless {
		return nil, fmt.Errorf(`%w: the lattice level must be dimensionless`, ErrUnitKind)
	}
	level := spec.Level.Base()
	if math.IsNaN(level) || math.IsInf(level, 0) {
		return nil, fmt.Errorf(`%w: the lattice level is not finite`, ErrNotFinite)
	}
	res := spec.Resolution
	if res == 0 {
		res = defaultLatticeResolution
	}
	vertices, triangles, err := lattice.Surface(ctx, kind, spec.Min, spec.Max, cell, level, res)
	if errors.Is(err, lattice.ErrDegenerate) {
		// %w keeps lattice.ErrResolution reachable for Infill, which names the method.
		return nil, fmt.Errorf("%w: %w", ErrDegenerate, err)
	}
	if err != nil {
		return nil, err
	}
	// Surface returns fresh slices that buildLattice does not retain or mutate.
	// This transfers their ownership to the mesh body.
	body, err := newMeshBody(ctx, vertices, triangles, false)
	if err != nil {
		return nil, err
	}
	// A small mesh is analyzed without reading the context, which may have ended since.
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return body, nil
}
