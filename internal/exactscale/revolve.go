package exactscale

import (
	"context"
	"errors"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// Revolve is the image of an undisplaced solid Revolve of whole lines, circles
// and arcs whose axis states no bound, snap or allowance. The axis is resolved
// again on the scaled section, because the distance within which an end counts
// as on the axis does not scale with it; ok is false where the answer differs.
// The image states no Upstream roles; the caller sets them. The only error is a
// context's own.
func Revolve(ctx context.Context, rp revolveplan.Payload, anchor r3.Vec, s float64) (revolveplan.Payload, bool, error) {
	if rp.SurfaceResult || rp.SectionDelta != 0 || rp.SectionWhole || rp.Carriers != nil || rp.BlendDelta != 0 ||
		rp.OriginRest != (r3.Vec{}) || rp.MeshChord != 0 || rp.HalfCut || rp.DraftCircleCaps ||
		rp.DraftCircleShellRoles || rp.SourceCapOrigins[0] != nil || rp.SourceCapOrigins[1] != nil ||
		!rp.Xform.IsValid() || !plainAxis(rp.Ax) || !wholeProfile(rp) {
		return revolveplan.Payload{}, false, nil
	}
	m := &scaler{anchor: anchor, s: s, exact: true}
	out := rp
	out.Walks, out.Upstream = nil, nil
	out.Profile = m.profile(rp.Profile)
	if rp.ArcShift != 0 {
		out.ArcShift = proofbound.ProductUpper(s, rp.ArcShift)
	}
	out.Frame, out.Xform = m.place(rp.Frame, rp.Xform)
	line := revolveaxis.Line2{AU: m.mul(rp.Ax.AU), AV: m.mul(rp.Ax.AV), DU: rp.Ax.DU, DV: rp.Ax.DV}
	if !m.exact {
		return revolveplan.Payload{}, false, nil
	}
	ax, side, err := revolveplan.ResolveAxisSide(ctx, out.Profile, line, freeform.NewFreeformWork())
	if err != nil {
		return revolveplan.Payload{}, false, missed(err)
	}
	if side != 1 || !plainAxis(ax) || ax.AU != line.AU || ax.AV != line.AV || ax.DU != line.DU || ax.DV != line.DV ||
		rp.RadialProof && !ax.RadialProof {
		return revolveplan.Payload{}, false, nil
	}
	out.Ax, out.RadialProof = ax, ax.RadialProof
	same, err := sameWalls(ctx, rp, out)
	if err != nil || !same {
		return revolveplan.Payload{}, false, missed(err)
	}
	return out, true, nil
}

func wholeProfile(rp revolveplan.Payload) bool {
	for _, loop := range append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...) {
		for _, segment := range loop.Segments {
			switch s := segment.(type) {
			case sectionrecord.LineSeg:
				if !prismcells.WholeSegmentRange(s.TStart, s.TEnd) {
					return false
				}
			case sectionrecord.CircleSeg:
				if !prismcells.WholeSegmentRange(s.TStart, s.TEnd) {
					return false
				}
			case sectionrecord.ArcSeg:
				if !prismcells.WholeSegmentRange(s.TStart, s.TEnd) {
					return false
				}
			default:
				return false
			}
		}
	}
	return true
}

func plainAxis(ax revolveaxis.Frame) bool {
	return ax.AUBound == 0 && ax.AVBound == 0 && ax.DUBound == 0 && ax.DVBound == 0 &&
		ax.RadialAdmitAllow == 0 && ax.Snap == revolveaxis.SnapAllow{}
}

// missed drops a refusal, which leaves the body to its faceted image, and keeps
// every other error.
func missed(err error) error {
	if errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrDegenerate) {
		return nil
	}
	return err
}

// sameWalls reports that two records of one section layout sweep the same kinds
// of wall from the same segments, with the same ends and centres on the axis.
func sameWalls(ctx context.Context, a, b revolveplan.Payload) (bool, error) {
	loops := func(p revolveplan.Payload) []sectionrecord.LoopRecord {
		return append([]sectionrecord.LoopRecord{p.Profile.Outer}, p.Profile.Holes...)
	}
	la, lb := loops(a), loops(b)
	for i := range la {
		ra, err := revolveaxis.ResolveLoop(ctx, la[i], freeform.NewFreeformWork(), "revolve scale", a.ChargedWalk, a.Ax.SnapTol)
		if err != nil {
			return false, err
		}
		rb, err := revolveaxis.ResolveLoop(ctx, lb[i], freeform.NewFreeformWork(), "revolve scale", b.ChargedWalk, b.Ax.SnapTol)
		if err != nil {
			return false, err
		}
		if !slices.Equal(ra.Kinds, rb.Kinds) || ra.SingleClosed != rb.SingleClosed {
			return false, nil
		}
		for k, w := range ra.Walks {
			x := rb.Walks[k]
			if !slices.Equal(w.Segs, x.Segs) || (w.StartV == 0) != (x.StartV == 0) || (w.EndV == 0) != (x.EndV == 0) ||
				w.IsCircular() && (w.CV == 0) != (x.CV == 0) {
				return false, nil
			}
		}
	}
	return true, nil
}
