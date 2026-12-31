package revolveshell

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// SectorUnionMany admits one Revolve and one authentic point
// Loft source, followed by copies of that same source. Operand order does
// not assign a geometric role; source records do. The certificate may be
// about +X or about a general axis (agent-docs/revolve-axis-design.md).
// It builds the join at SectorJoinDefaultCeiling.
func SectorUnionMany(ctx context.Context, env topo.Env,
	operands []*topo.Body) (*topo.Body, bool, error) {
	return SectorUnionManyAt(ctx, env, operands, SectorJoinDefaultCeiling)
}

// SectorUnionManyAt is SectorUnionMany with the join built directly at the
// boundary bound ceiling, in mm, instead of at SectorJoinDefaultCeiling. It
// admits the same operands. The ceiling is clamped to
// [0, SectorJoinDefaultCeiling] as RebuildSectorsJoin clamps it, and the join
// retains it, so the result equals SectorUnionMany's join rebuilt by
// RebuildSectorsJoin at ceiling: both call buildSectorsJoin with the same
// certificate, the same sources (cert.Trimmed, then the placed copies) and
// the same clamped ceiling. A ceiling that admits no mesh, or one the join
// cannot meet, is decaderr.ErrUnsupported from a matched set.
func SectorUnionManyAt(ctx context.Context, env topo.Env,
	operands []*topo.Body, ceiling float64) (*topo.Body, bool, error) {
	if body, matched, err := sectorUnionManyAt(ctx, env, operands, ceiling, false); matched || err != nil {
		return body, matched, err
	}
	if chargedSidesOff(ctx) {
		return nil, false, nil
	}
	return declineCharged(ctx, true)(sectorUnionManyAt(ctx, env, operands, ceiling, true))
}

// sectorUnionManyAt builds the join of the first operand pair that
// certifySector certifies with charged.
func sectorUnionManyAt(ctx context.Context, env topo.Env,
	operands []*topo.Body, ceiling float64, charged bool) (*topo.Body, bool, error) {
	for blankIndex, blank := range operands {
		for firstIndex, first := range operands {
			if firstIndex == blankIndex {
				continue
			}
			cert, ok := certifySector(blank, first, charged)
			if !ok {
				continue
			}
			if err := TraceSectorLoop(cert); err != nil {
				return nil, true, err
			}
			sources := make([]facetedrecord.Payload, 0, len(operands)-1)
			sources = append(sources, cert.Trimmed)
			for i, operand := range operands {
				if i == blankIndex || i == firstIndex {
					continue
				}
				placed, ok := operand.Payload.(facetedrecord.Payload)
				if !ok || placed.RevolveLoftSector == nil ||
					placed.RevolveLoftSector.Source != cert.Trim ||
					placed.Xform != placed.RevolveLoftSector.Motion {
					return nil, true, fmt.Errorf("%w: placed sector lost its source", decaderr.ErrUnsupported)
				}
				sources = append(sources, placed)
			}
			grouping, err := sectorGroups(cert, sources)
			if err != nil {
				return nil, true, err
			}
			ceiling = min(ceiling, SectorJoinDefaultCeiling)
			if !(ceiling > 0) {
				return nil, true, fmt.Errorf("%w: sector join ceiling %g mm admits no mesh",
					decaderr.ErrUnsupported, ceiling)
			}
			body, err := buildSectorsJoin(ctx, env, cert, sources, grouping, ceiling)
			return body, true, err
		}
	}
	return nil, false, nil
}

type chargedSidesOffKey struct{}

// WithoutChargedSides returns a context under which no Union takes a sector
// through its ChargedSide proof. The pair fold of a set the sector route
// declined runs under it, so each step joins the pair as it does without that
// proof.
func WithoutChargedSides(ctx context.Context) context.Context {
	return context.WithValue(ctx, chargedSidesOffKey{}, true)
}

func chargedSidesOff(ctx context.Context) bool {
	off, _ := ctx.Value(chargedSidesOffKey{}).(bool)
	return off
}

// declineCharged turns a sector route's refusal into a decline when charged is
// set, so a later route takes the operands. A cancellation stays an error.
func declineCharged(ctx context.Context, charged bool) func(*topo.Body, bool, error) (*topo.Body, bool, error) {
	return func(body *topo.Body, matched bool, err error) (*topo.Body, bool, error) {
		if charged && errors.Is(err, decaderr.ErrUnsupported) && ctx.Err() == nil {
			return nil, false, nil
		}
		return body, matched, err
	}
}

// ChargedJoin reports whether rec's certificate holds a ChargedSide proof.
func ChargedJoin(rec *facetedrecord.RevolveLoftJoinRecord) bool {
	return rec != nil && rec.Certificate != nil && rec.Certificate.Boundary.ChargedSide
}

// SectorUnion authenticates source geometry before construction. The
// certificate may be about +X or about a general axis.
func SectorUnion(ctx context.Context, op meshbool.OperationKind,
	env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	if op != meshbool.OpUnion {
		return nil, false, nil
	}
	for _, charged := range []bool{false, true} {
		if charged && chargedSidesOff(ctx) {
			break
		}
		cert, ok := certifySector(a, b, charged)
		if !ok {
			cert, ok = certifySector(b, a, charged)
		}
		if !ok {
			continue
		}
		body, err := sectorUnion(ctx, env, cert)
		return declineCharged(ctx, charged)(body, true, err)
	}
	return nil, false, nil
}

func sectorUnion(ctx context.Context, env topo.Env,
	cert *facetedrecord.RevolveLoftSectorCertificate) (*topo.Body, error) {
	if err := TraceSectorLoop(cert); err != nil {
		return nil, err
	}
	return BuildSectorsJoin(ctx, env, cert, []facetedrecord.Payload{cert.Trimmed})
}

// NextSectorUnion rebuilds a serial join from the retained
// authenticated Revolve and point-Loft sources. The faceted joined operand
// is not used as a geometric source for the next contact. The new copy's
// motion must be a rotation about the certificate's axis that
// massmoment.AxisRotation admits: a reflected, translated or obtuse copy, or
// one whose axis drifts past massmoment.DriftSinLimit, declines.
func NextSectorUnion(ctx context.Context, op meshbool.OperationKind,
	env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	if op != meshbool.OpUnion {
		return nil, false, nil
	}
	joined, placed := a, b
	jp, ok := joined.Payload.(facetedrecord.Payload)
	if !ok || jp.RevolveLoftJoin == nil {
		joined, placed = b, a
		jp, ok = joined.Payload.(facetedrecord.Payload)
	}
	p, placedOK := placed.Payload.(facetedrecord.Payload)
	if !ok || !placedOK || jp.RevolveLoftJoin == nil ||
		jp.Xform != r3.Identity() || p.RevolveLoftSector == nil ||
		p.RevolveLoftSector.Source == nil ||
		jp.RevolveLoftJoin.Certificate == nil ||
		jp.RevolveLoftJoin.Certificate.Trim != p.RevolveLoftSector.Source ||
		p.Xform != p.RevolveLoftSector.Motion {
		return nil, false, nil
	}
	axis := jp.RevolveLoftJoin.Certificate.Section.Axis
	if _, _, ok := massmoment.AxisRotation(p.RevolveLoftSector.Motion, axis); !ok {
		return nil, false, nil
	}
	record := jp.RevolveLoftJoin
	sectors := make([]facetedrecord.Payload, 0, len(record.Placed)+2)
	sectors = append(sectors, record.First)
	sectors = append(sectors, record.Placed...)
	sectors = append(sectors, p)
	// A nil grouping leaves the error of a separate set to the join below.
	grouping, err := sectorGroups(record.Certificate, sectors)
	if err != nil && !RevolveSectorSourcesSeparate(sectors, axis) {
		return nil, false, nil //nolint:nilerr // The mesh Boolean may still join a set this route declines.
	}
	body, err := buildSectorsJoin(ctx, env,
		record.Certificate, sectors, grouping, RecordCeiling(record))
	return declineCharged(ctx, ChargedJoin(record))(body, true, err)
}
