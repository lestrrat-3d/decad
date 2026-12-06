package exactcut

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/sketch/geom"
)

// AuditCandidateCellCoverage replays the captured triangle arrangements and
// compares every source-oriented cell triangle with the candidate's record.
// The caller must authenticate the snapshot and establish complete contacts
// and Sketch graph correctness. Candidate must stay stable during the call.
func AuditCandidateCellCoverage(ctx context.Context, op *geom.ExactOperation, snapshot *Snapshot, candidate *Candidate) error {
	if ctx == nil || op == nil || snapshot == nil || candidate == nil || len(candidate.Cells) > 500000 {
		return fmt.Errorf("%w: invalid Cut coverage audit", decaderr.ErrUnsupported)
	}
	snapshot.mu.RLock()
	if snapshot.closed {
		snapshot.mu.RUnlock()
		return fmt.Errorf("%w: closed exact Cut snapshot", decaderr.ErrUnsupported)
	}
	var shells [2]Shell
	for side := range 2 {
		var err error
		shells[side], err = copyShell(ctx, snapshot.shells[side])
		if err != nil {
			snapshot.mu.RUnlock()
			return err
		}
	}
	contacts := append([]Contact(nil), snapshot.contacts...)
	snapshot.mu.RUnlock()
	touched := [2]map[int]struct{}{{}, {}}
	for i, contact := range contacts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		touched[0][contact.A] = struct{}{}
		touched[1][contact.B] = struct{}{}
	}
	next := 0
	compare := func(source FacetSource, points [3]proof.Xpt, coincident bool) error {
		if next >= len(candidate.Cells) {
			return fmt.Errorf("%w: missing Cut source cell", decaderr.ErrUnsupported)
		}
		cell := candidate.Cells[next]
		if cell.Source != source || cell.Coincident != coincident {
			return fmt.Errorf("%w: changed Cut source cell", decaderr.ErrUnsupported)
		}
		for i, point := range points {
			if !validSectorPoint(cell.Points[i]) || point.Key() != cell.Points[i].Key() {
				return fmt.Errorf("%w: changed Cut source cell geometry", decaderr.ErrUnsupported)
			}
		}
		next++
		return nil
	}
	for side, shell := range shells {
		for index, triangle := range shell.Triangles {
			if err := ctx.Err(); err != nil {
				return err
			}
			if _, ok := touched[side][index]; !ok {
				var points [3]proof.Xpt
				for i, id := range triangle {
					points[i] = shell.Vertices[id]
				}
				if err := compare(FacetSource{Side: side, Triangle: index, Cell: -1}, points, false); err != nil {
					return err
				}
				continue
			}
			if err := auditArrangementCells(ctx, op, snapshot, side, index, compare); err != nil {
				return err
			}
		}
	}
	if next != len(candidate.Cells) {
		return fmt.Errorf("%w: extra Cut source cell", decaderr.ErrUnsupported)
	}
	return ctx.Err()
}

func auditArrangementCells(ctx context.Context, op *geom.ExactOperation, snapshot *Snapshot, side, index int,
	compare func(FacetSource, [3]proof.Xpt, bool) error) error {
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
		for _, tri := range cell.Triangles {
			var points [3]proof.Xpt
			for i, id := range tri {
				point, err := arrangement.Point(id)
				if err != nil {
					return err
				}
				points[i], err = snapshot.Lift(ctx, side, index, point)
				if err != nil {
					return err
				}
			}
			if err := compare(FacetSource{Side: side, Triangle: index, Cell: cellIndex}, points, len(cell.Covering) != 0); err != nil {
				return err
			}
		}
	}
	return ctx.Err()
}
