package exactcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/sketch/geom"
)

// Candidate is an unsealed exact Cut boundary. Edge pairing alone does not
// establish embeddedness, source identity, occupied set or a publishable body.
type Candidate struct {
	Vertices  []proof.Xpt
	Triangles [][3]int
	Sources   []FacetSource
	Cells     []SourceCell
}

// FacetSource identifies the source triangle and arrangement cell of an
// emitted triangle. Cell is -1 when no contact subdivided the source.
// Cell indices are local to the source triangle's arrangement.
type FacetSource struct {
	Side, Triangle, Cell int
}

// SourceCell records one triangulated source cell before its keep decision.
// Its points follow the source orientation, including on the tool side.
// The record is unsealed and does not certify coverage or membership.
type SourceCell struct {
	Source     FacetSource
	Points     [3]proof.Xpt
	Coincident bool
	Kept       bool
}

// BuildAuditedCandidate builds the private Cut candidate, replays its source
// cells, checks their material decisions, and audits the resulting shell. The
// caller must authenticate the source producers, establish complete contacts
// and Sketch graph correctness, and audit both source shells. The returned
// candidate is mutable and is not a published solid or certificate.
func BuildAuditedCandidate(ctx context.Context, op *geom.ExactOperation, snapshot *Snapshot) (*Candidate, error) {
	candidate, err := BuildCandidate(ctx, op, snapshot)
	if err != nil {
		return nil, err
	}
	if err := AuditCandidateCellCoverage(ctx, op, snapshot, candidate); err != nil {
		return nil, err
	}
	if err := AuditCandidateCellDecisions(ctx, snapshot, candidate); err != nil {
		return nil, err
	}
	if err := AuditCandidateShell(ctx, candidate); err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return candidate, nil
}

// BuildCandidate selects exact source cells and checks directed edge pairing.
// Its caller must separately authenticate the source shells, establish their
// embedded solid boundaries and incident sectors, independently audit this
// candidate and prove all held-mesh and publication contracts.
func BuildCandidate(ctx context.Context, op *geom.ExactOperation, snapshot *Snapshot) (*Candidate, error) {
	if ctx == nil || op == nil || snapshot == nil {
		return nil, fmt.Errorf("%w: invalid exact Cut input", decaderr.ErrUnsupported)
	}
	snapshot.mu.RLock()
	if snapshot.closed {
		snapshot.mu.RUnlock()
		return nil, fmt.Errorf("%w: closed exact Cut snapshot", decaderr.ErrUnsupported)
	}
	var shells [2]Shell
	for i := range shells {
		var err error
		shells[i], err = copyShell(ctx, snapshot.shells[i])
		if err != nil {
			snapshot.mu.RUnlock()
			return nil, err
		}
	}
	contacts := append([]Contact(nil), snapshot.contacts...)
	snapshot.mu.RUnlock()
	var classifiers [2]*PointClassifier
	for side := range 2 {
		var err error
		classifiers[side], err = NewPointClassifier(ctx, shells[1-side])
		if err != nil {
			return nil, err
		}
	}
	touched := [2]map[int]struct{}{{}, {}}
	for _, contact := range contacts {
		touched[0][contact.A] = struct{}{}
		touched[1][contact.B] = struct{}{}
	}
	result := &Candidate{}
	ids := make(map[string]int)
	record := func(cell SourceCell) error {
		if len(result.Cells) >= 500000 {
			return fmt.Errorf("%w: Cut cell triangle limit", decaderr.ErrUnsupported)
		}
		result.Cells = append(result.Cells, cell)
		return nil
	}
	emit := func(points [3]proof.Xpt, source FacetSource) error {
		if len(result.Triangles) >= 500000 {
			return fmt.Errorf("%w: Cut triangle limit", decaderr.ErrUnsupported)
		}
		var triangle [3]int
		for i, p := range points {
			key := p.Key()
			id, ok := ids[key]
			if !ok {
				id = len(result.Vertices)
				ids[key] = id
				result.Vertices = append(result.Vertices, p)
			}
			triangle[i] = id
		}
		if source.Side == 1 {
			triangle[1], triangle[2] = triangle[2], triangle[1]
		}
		result.Triangles = append(result.Triangles, triangle)
		result.Sources = append(result.Sources, source)
		return nil
	}
	for side, shell := range shells {
		for index, indices := range shell.Triangles {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			var own [3]proof.Xpt
			for i, id := range indices {
				own[i] = shell.Vertices[id]
			}
			if _, ok := touched[side][index]; !ok {
				keep, err := cutCellKeep(ctx, classifiers[side], side, own)
				if err != nil {
					return nil, err
				}
				source := FacetSource{Side: side, Triangle: index, Cell: -1}
				if err := record(SourceCell{Source: source, Points: own, Kept: keep}); err != nil {
					return nil, err
				}
				if keep {
					if err := emit(own, source); err != nil {
						return nil, err
					}
				}
				continue
			}
			if err := appendTriangleCells(ctx, op, snapshot, classifiers[side], side, index, own, emit, record); err != nil {
				return nil, err
			}
		}
	}
	if err := auditCandidateEdges(ctx, result.Triangles); err != nil {
		return nil, err
	}
	if err := auditCandidateSources(ctx, shells, result); err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return result, nil
}

// auditCandidateSources checks each emitted facet against its captured source
// triangle. Cell coverage, source authentication, and shell validity are
// separate gates.
func auditCandidateSources(ctx context.Context, shells [2]Shell, candidate *Candidate) error {
	if len(candidate.Sources) != len(candidate.Triangles) {
		return fmt.Errorf("%w: missing Cut facet source", decaderr.ErrUnsupported)
	}
	for i, source := range candidate.Sources {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		if source.Side < 0 || source.Side >= len(shells) || source.Cell < -1 {
			return fmt.Errorf("%w: invalid Cut facet source", decaderr.ErrUnsupported)
		}
		shell := shells[source.Side]
		if source.Triangle < 0 || source.Triangle >= len(shell.Triangles) {
			return fmt.Errorf("%w: invalid Cut source triangle", decaderr.ErrUnsupported)
		}
		var original [3]proof.Xpt
		for j, id := range shell.Triangles[source.Triangle] {
			if id < 0 || id >= len(shell.Vertices) {
				return fmt.Errorf("%w: invalid source vertex", decaderr.ErrUnsupported)
			}
			original[j] = shell.Vertices[id]
			if !validSectorPoint(original[j]) {
				return fmt.Errorf("%w: invalid source point", decaderr.ErrUnsupported)
			}
		}
		normal := proof.Xcross(proof.Xsub(original[1], original[0]), proof.Xsub(original[2], original[0]))
		var points [3]proof.Xpt
		for j, id := range candidate.Triangles[i] {
			if id < 0 || id >= len(candidate.Vertices) {
				return fmt.Errorf("%w: invalid Cut vertex", decaderr.ErrUnsupported)
			}
			points[j] = candidate.Vertices[id]
			if !validSectorPoint(points[j]) || proof.XdotDiffSign(normal, points[j], original[0]) != 0 ||
				!meshbool.PointOnTri(points[j], original, normal) {
				return fmt.Errorf("%w: Cut facet outside source triangle", decaderr.ErrUnsupported)
			}
		}
		oriented := proof.Xcross(proof.Xsub(points[1], points[0]), proof.Xsub(points[2], points[0]))
		want := 1
		if source.Side == 1 {
			want = -1
		}
		if proof.XdotSign(normal, oriented) != want {
			return fmt.Errorf("%w: Cut facet source orientation", decaderr.ErrUnsupported)
		}
	}
	return ctx.Err()
}

func cutCellKeep(ctx context.Context, classifier *PointClassifier, side int, triangle [3]proof.Xpt) (bool, error) {
	var coordinates [3]*big.Rat
	for axis := range 3 {
		sum := new(big.Rat)
		for _, p := range triangle {
			values := [3]*big.Int{p.X, p.Y, p.Z}
			sum.Add(sum, new(big.Rat).SetFrac(values[axis], p.W))
		}
		coordinates[axis] = sum.Quo(sum, big.NewRat(3, 1))
	}
	point := proof.XptFromRats(coordinates[0], coordinates[1], coordinates[2])
	inside, boundary, err := classifier.Classify(ctx, point)
	if err != nil {
		return false, err
	}
	if boundary {
		return false, fmt.Errorf("%w: uncovered cell meets other boundary", decaderr.ErrUnsupported)
	}
	return side == 0 && !inside || side == 1 && inside, nil
}

func appendTriangleCells(ctx context.Context, op *geom.ExactOperation, snapshot *Snapshot, classifier *PointClassifier,
	side, index int, own [3]proof.Xpt, emit func([3]proof.Xpt, FacetSource) error, record func(SourceCell) error) error {
	arrangement, err := BuildArrangement(ctx, op, snapshot, side, index)
	if err != nil {
		return err
	}
	defer arrangement.Close()
	cells, err := arrangement.Cells()
	if err != nil {
		return err
	}
	for cellIndex, cell := range cells {
		if len(cell.Triangles) == 0 {
			return fmt.Errorf("%w: empty triangle cell", decaderr.ErrUnsupported)
		}
		var parts [][3]proof.Xpt
		for _, tri := range cell.Triangles {
			var points [3]proof.Xpt
			for i, id := range tri {
				p, err := arrangement.Point(id)
				if err != nil {
					return err
				}
				points[i], err = snapshot.Lift(ctx, side, index, p)
				if err != nil {
					return err
				}
			}
			parts = append(parts, points)
		}
		var keep bool
		if len(cell.Covering) == 0 {
			keep, err = cutCellKeep(ctx, classifier, side, parts[0])
		} else {
			var peers [][3]proof.Xpt
			for _, peer := range cell.Covering {
				triangle, e := snapshot.Triangle(ctx, 1-side, peer)
				if e != nil {
					return e
				}
				peers = append(peers, triangle)
			}
			keep, err = CoincidentCutKeeps(ctx, side, own, peers)
		}
		if err != nil {
			return err
		}
		for _, part := range parts {
			source := FacetSource{Side: side, Triangle: index, Cell: cellIndex}
			if err := record(SourceCell{Source: source, Points: part, Coincident: len(cell.Covering) != 0, Kept: keep}); err != nil {
				return err
			}
			if keep {
				if err := emit(part, FacetSource{Side: side, Triangle: index, Cell: cellIndex}); err != nil {
					return err
				}
			}
		}
	}
	return nil
}

func auditCandidateEdges(ctx context.Context, triangles [][3]int) error {
	type edge struct{ a, b int }
	uses := make(map[edge][2]int)
	for i, tri := range triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		for j := range 3 {
			a, b := tri[j], tri[(j+1)%3]
			if a == b {
				return fmt.Errorf("%w: collapsed exact Cut edge", decaderr.ErrUnsupported)
			}
			key, direction := edge{a, b}, 0
			if a > b {
				key, direction = edge{b, a}, 1
			}
			count := uses[key]
			count[direction]++
			uses[key] = count
		}
	}
	if len(triangles) == 0 {
		return fmt.Errorf("%w: empty exact Cut", decaderr.ErrUnsupported)
	}
	for _, count := range uses {
		if count != [2]int{1, 1} {
			return fmt.Errorf("%w: unpaired exact Cut edge", decaderr.ErrUnsupported)
		}
	}
	return ctx.Err()
}
