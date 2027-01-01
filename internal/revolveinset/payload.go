// Package revolveinset builds a straight prism or a turned body with turned holes and bosses along its axis, or a prism
// with them square to a flat side wall
// (agent-docs/coplanar-contact-design.md §29.6).
package revolveinset

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Payload is the record of a prism, or of a turned host, with turned holes and bosses. Names are those of the faces the
// walls and caps of the prism or the host come from, by their role in it.
type Payload struct {
	revolveseat.Inset
	Names map[string]Names
	// made holds the bodies of the first Voids and of the first Bosses as an earlier Build made them, for a later Build to
	// copy. Nothing writes to them again.
	made [2][]*topo.Body
}

// Names are one face's provenance.
type Names struct{ Origins, Upstream []provenance.Ref }

func namesOf(face *topo.Face) Names {
	return Names{Origins: slices.Clone(face.Origins), Upstream: slices.Clone(face.Upstream)}
}

// caps are the roles of a prism's caps in the order of revolveseat.Part.Discs.
var caps = [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}

// capRoles are the roles, in the prism or the host, of the two faces that hold the parts' discs.
func (p Payload) capRoles() [2]string {
	if p.Host == nil {
		return caps
	}
	return [2]string{fmt.Sprintf("side(0,%d)", p.Host.Faces[0]), fmt.Sprintf("side(0,%d)", p.Host.Faces[1])}
}

// Caps are the two faces of base, the prism's or the host's body, that hold the parts' discs.
func (p Payload) Caps(base *topo.Body) [2]*topo.Face {
	faces, roles := topobuild.FacesByRole(base), p.capRoles()
	return [2]*topo.Face{faces[roles[0]], faces[roles[1]]}
}

// Transform returns the placement all parts share.
func (p Payload) Transform() r3.Transform { return p.Prism.Xform }

// Placed rebuilds the body under a rigid placement. The admission's facts are about the parts beside each other in
// their common coordinates, which the placement carries over unchanged. A part with a placement of its own would move by a
// product that rounds, so only its own place is taken. Another one is refused, and the body then keeps its second shape alone.
func (p Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	was := p.Prism.Xform
	p.Prism.Xform, p.Voids, p.Bosses = composed, slices.Clone(p.Voids), slices.Clone(p.Bosses)
	p.made = [2][]*topo.Body{}
	if p.Host != nil {
		host := *p.Host
		host.Turned.Xform = composed
		p.Host = &host
	}
	for _, parts := range [][]revolveseat.Part{p.Voids, p.Bosses} {
		for i := range parts {
			if parts[i].Tool.Xform != was {
				if composed == was {
					continue
				}
				return nil, fmt.Errorf("%w: a turned part with a placement of its own does not move exactly", decaderr.ErrUnsupported)
			}
			parts[i].Turned.Xform, parts[i].Tool.Xform = composed, composed
			if parts[i].Host != nil {
				host := *parts[i].Host
				host.Xform = composed
				parts[i].Host = &host
			}
		}
	}
	return Build(ctx, env, p)
}

// sideways widens the centroid bound of a part that leans. A full turn puts its centroid on the axis, because the part has
// the same section at every angle. A cap that leans changes the section with the angle by at most the section's charge. In the
// tool's own coordinates that moves the centroid off the axis by at most 2π times the charge of the second moment over the
// volume. With f2 the sum of the squares of the lift's entries, no length grows by more than √f2, and no volume by more than
// (f2/3)^1.5.
func sideways(body *topo.Body, rp revolveplan.Payload) error {
	charge, err := revolveaxis.ChargeOf(rp.Profile, rp.Ax, rp.OutlineDelta(), freeform.NewFreeformWork())
	if err != nil {
		return err
	}
	f2, basis := 0.0, rp.Basis()
	for _, v := range []r3.Vec{basis.W, basis.E0, basis.E1} {
		w := rp.Xform.ApplyDir(v)
		f2 += w.Dot(w)
	}
	least := proofbound.RatFloatDown(new(big.Rat).Sub(proofarith.FloatRat(body.Volume.Value.Base()), proofarith.FloatRat(body.Volume.Bound.Base())))
	if !(least > 0) {
		return fmt.Errorf("%w: a turned part has no certain volume", decaderr.ErrUnsupported)
	}
	move := 2 * math.Pi * charge.Second() / least * f2 * f2 / (3 * math.Sqrt(3)) * (1 + 0x1p-40)
	bound := proofbound.AbsSumUpper(body.Centroid.Bound.Base(), move)
	body.Centroid.Bound, body.Centroid.Exactness = units.Millimeters(bound), measurement.ExactnessOf(bound)
	return nil
}

// Hole is one hole's own body with the discs it shares with flat faces of the body it is taken from. Discs[c] lies in the
// face at At[c] of a list that the caller keeps, whose first two are that body's caps. Joined says that it is a boss, added to
// that body.
type Hole struct {
	Body   *topo.Body
	Discs  [2]*topo.Face
	At     [2]int
	Joined bool
}

// closed reports a hole that opens no cap: a cavity, whose faces are a shell of their own.
func (h Hole) closed() bool { return h.Discs[0] == nil && h.Discs[1] == nil }

// disc returns h's disc in the face at c, or nil.
func (h Hole) disc(c int) *topo.Face {
	for i, at := range h.At {
		if at == c && h.Discs[i] != nil {
			return h.Discs[i]
		}
	}
	return nil
}

// Opened are the roles of the prism's faces that Hole.At counts: the caps and then each side wall that a part opens.
func (p Payload) Opened() []string {
	out := caps[:]
	for _, v := range p.Parts() {
		for c, seg := range v.Discs {
			if role := v.Opens(c); seg >= 0 && !slices.Contains(out, role) {
				out = append(slices.Clip(out), role)
			}
		}
	}
	return out
}

// Bodies returns the prism, or the host, and the body of each of p.Parts, which other bodies share: a caller only reads the parts.
func (p Payload) Bodies(ctx context.Context, env topo.Env) (*topo.Body, []Hole, error) {
	var base *topo.Body
	var err error
	if p.Host != nil {
		base, err = revolveplan.Build(ctx, env, p.Host.Turned, freeform.NewFreeformWork())
	} else {
		base, err = prismrecord.Build(ctx, env, p.Prism, freeform.NewFreeformWork())
	}
	if err != nil {
		return nil, nil, err
	}
	if len(base.Lumps) != 1 || len(base.Lumps[0].Shells) != 1 {
		return nil, nil, fmt.Errorf("%w: a body with turned holes needs one shell", decaderr.ErrUnsupported)
	}
	parts, opened := p.Parts(), p.Opened()
	// A straight wall that is recorded in two pieces is one face with two roles, and it can be opened once only.
	// A turned host opens its own two ring faces alone, which have other roles.
	walls, seen := topobuild.FacesByRole(base), make(map[*topo.Face]struct{}, len(opened))
	for _, role := range opened {
		seen[walls[role]] = struct{}{}
	}
	if p.Host == nil && len(seen) != len(opened) {
		return nil, nil, fmt.Errorf("%w: two openings lie in two pieces of one wall", decaderr.ErrUnsupported)
	}
	holes := make([]Hole, len(parts))
	for i, v := range parts {
		made, at := p.made[0], i
		if holes[i].Joined = i >= len(p.Voids); holes[i].Joined {
			made, at = p.made[1], i-len(p.Voids)
		}
		if at < len(made) {
			holes[i].Body = made[at]
		} else if holes[i].Body, err = revolveplan.Build(ctx, env, v.Turned, freeform.NewFreeformWork()); err != nil {
			return nil, nil, err
		} else if v.Leans {
			if err := sideways(holes[i].Body, v.Turned); err != nil {
				return nil, nil, err
			}
		}
		faces := topobuild.FacesByRole(holes[i].Body)
		for c, seg := range v.Discs {
			if seg < 0 {
				continue
			}
			disc := faces[fmt.Sprintf("side(0,%d)", seg)]
			if disc == nil || len(disc.Loops) != 1 && len(disc.Loops) != 2 {
				return nil, nil, fmt.Errorf("%w: a turned part opens a cap in one disc or one ring", decaderr.ErrUnsupported)
			}
			holes[i].Discs[c], holes[i].At[c] = disc, slices.Index(opened, v.Opens(c))
		}
	}
	return base, holes, nil
}

// Build makes the prism's or the host's body with the holes' faces in place of their discs. A disc's rim becomes a hole of
// the cap, shared with the turned face that leaves it. The faces of a hole without a disc are a void shell.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	body, holes, err := p.Bodies(ctx, env)
	if err != nil {
		return nil, err
	}
	p.made = [2][]*topo.Body{}
	for i, h := range holes {
		list := &p.made[0]
		parts, at := p.Voids, i
		if h.Joined {
			list = &p.made[1]
			parts, at = p.Bosses, i-len(p.Voids)
		}
		*list = append(*list, h.Body)
		// End caps and side walls of prisms walk with material on the left. Align the copied disc
		// and its spherical wall before OpenFace takes the disc's rim and sew flips the pocket wall.
		reverseWalk := p.Host == nil && parts[at].Turned.SectionDelta == 0 && h.equatorialOpening()
		holes[i] = h.copied(env.Alloc, reverseWalk)
	}
	ends := p.Caps(body) // by the roles that the names below replace
	covers, faces := ends[:], topobuild.FacesByRole(body)
	for _, role := range p.Opened()[len(ends):] {
		covers = append(covers, faces[role])
	}
	for role, face := range topobuild.FacesByRole(body) {
		names := p.Names[role]
		face.Origins, face.Upstream = slices.Clone(names.Origins), slices.Clone(names.Upstream)
	}
	sewn, err := openCaps(env, body, covers, holes)
	if err != nil {
		return nil, err
	}
	if err := sew(ctx, env.Alloc, body, holes, sewn); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}

// openCaps takes the holes' discs out of the flat faces covers of body, whose one shell holds them. An opened face is
// replaced, in body and in covers, by a new one with the discs' rims as holes. A hole may open the face in a ring instead of
// a disc. What the ring leaves inside is one more face, which openCaps adds to the body with the names of the opened one.
// It returns the edges of the rims.
func openCaps(env topo.Env, body *topo.Body, covers []*topo.Face, holes []Hole) (map[*topo.Edge]struct{}, error) {
	sewn := make(map[*topo.Edge]struct{})
	shell := body.Lumps[0].Shells[0]
	for c, old := range covers {
		if old == nil {
			return nil, fmt.Errorf("%w: a body with holes has no such cap", decaderr.ErrUnsupported)
		}
		if !slices.ContainsFunc(holes, func(h Hole) bool { return h.disc(c) != nil }) {
			continue
		}
		var discs [2][]*topo.Face // of holes and of bosses, whose walls stay as they are
		for _, h := range holes {
			disc := h.disc(c)
			if disc == nil {
				continue
			}
			kind := 0
			if h.Joined {
				kind = 1
			}
			discs[kind] = append(discs[kind], disc)
			for _, loop := range disc.Loops {
				for _, use := range loop.CoEdges {
					// Convex in the part's own body, it stays convex between the cap and a hole's wall. A boss's wall meets the cap in
					// a concave edge.
					sewn[use.Edge] = struct{}{}
					if h.Joined {
						use.Edge.Convex = false
					}
				}
			}
		}
		cover := old
		for kind, open := range discs {
			if len(open) != 0 {
				cover = topobuild.OpenFace(env.Alloc, body, cover, open, kind == 0)
			}
		}
		cover.Origins, cover.Upstream = slices.Clone(old.Origins), slices.Clone(old.Upstream)
		for _, h := range holes {
			if disc := h.disc(c); disc != nil && len(disc.Loops) == 2 {
				inner, err := island(env.Alloc, body, cover, disc, !h.Joined)
				if err != nil {
					return nil, err
				}
				shell.Faces = append(shell.Faces, inner)
			}
		}
		shell.Faces[slices.Index(shell.Faces, old)] = cover
		covers[c] = cover
	}
	return sewn, nil
}

// island makes the face that the ring disc leaves inside the opened face cover, and takes it out of cover's area.
func island(alloc topo.Alloc, body *topo.Body, cover, disc *topo.Face, turned bool) (*topo.Face, error) {
	loop := disc.Loops[1]
	area, err := discArea(loop)
	if err != nil {
		return nil, err
	}
	rim := topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: topobuild.LoftLoopCoedges(loop.CoEdges, turned)})
	inner := topobuild.NewFace(alloc, topo.Face{AxialDelta: cover.AxialDelta, HasAxialDelta: cover.HasAxialDelta,
		NormalBound: cover.NormalBound, Surface: cover.Surface, CapRecord: cover.CapRecord, Body: body, Loops: []*topo.Loop{rim},
		Origins: slices.Clone(cover.Origins), Upstream: slices.Clone(cover.Upstream)})
	inner.Area, inner.AreaBound = area.Value, area.Bound
	for _, use := range loop.CoEdges {
		for i, face := range use.Edge.Faces {
			if face == disc {
				use.Edge.Faces[i] = inner
			}
		}
	}
	rest := proofbound.BoundedSub(proofbound.MeasuredScalar(cover.Area, cover.AreaBound), area)
	cover.Area, cover.AreaBound = rest.Value, rest.Bound
	return inner, nil
}

// discArea is the area inside a loop of one whole circle, read from the circle's length.
func discArea(loop *topo.Loop) (proofbound.BoundedScalar, error) {
	if len(loop.CoEdges) != 1 || loop.CoEdges[0].Edge.LengthUnbounded {
		return proofbound.BoundedScalar{}, fmt.Errorf("%w: a ring's rim is not one measured circle", decaderr.ErrUnsupported)
	}
	rim := loop.CoEdges[0].Edge
	length := proofbound.MeasuredScalar(rim.Length, rim.LengthBound)
	return proofbound.BoundedDiv(proofbound.BoundedMul(length, length), proofbound.MeasuredScalar(4*math.Pi, 0x1p-50)), nil
}

// sew adds the holes' other faces to body, whose caps openCaps has opened, and takes the holes out of its measurements or
// adds a boss to them.
func sew(ctx context.Context, alloc topo.Alloc, body *topo.Body, holes []Hole, sewn map[*topo.Edge]struct{}) error {
	shell := body.Lumps[0].Shells[0]
	// Seen from the body, each wall of a hole faces the other way and each edge between two of them bends the other way.
	for _, h := range holes {
		into := shell
		if h.closed() {
			into = alloc.NewFaceShell()
			into.Void = true
			body.Lumps[0].Shells = append(body.Lumps[0].Shells, into)
		}
		for _, edge := range topobuild.Edges(h.Body) {
			if _, seam := sewn[edge]; !seam && !h.Joined {
				edge.Convex = !edge.Convex && !edge.Tangent
			}
		}
		for _, face := range topobuild.Faces(h.Body) {
			if face == h.Discs[0] || face == h.Discs[1] {
				continue
			}
			if !h.Joined {
				stitchrecord.ReverseFaceOrientation(face)
			}
			face.Body = body
			// The faces carry the operands' names alone, as a faceted Boolean's do, so either shape of the result has the same.
			face.Origins = slices.DeleteFunc(slices.Clone(face.Origins),
				func(r provenance.Ref) bool { return r.Producer == h.Body.Origin.Producer && !blendRole(r.Role) })
			into.Faces = append(into.Faces, face)
		}
	}
	if err := compositesweep.AuditBoundary(ctx, body, sewn); err != nil {
		return err
	}
	for _, edge := range topobuild.Edges(body) {
		if len(edge.Faces) != 2 {
			return fmt.Errorf("%w: the boundary of a body with holes is not closed", decaderr.ErrUnsupported)
		}
	}
	var less, more []*topo.Body
	for _, h := range holes {
		if h.Joined {
			more = append(more, h.Body)
			body.Bounds = Hull(body.Bounds, h.Body.Bounds)
		} else {
			less = append(less, h.Body)
		}
	}
	return revolvebore.Combine(body, less, more)
}

// Hull is a box that holds both boxes.
func Hull(a, b measurement.Box) measurement.Box {
	bound := math.Max(a.Bound.Base(), b.Bound.Base())
	return measurement.Box{
		Min:   r3.NewVec(math.Min(a.Min.X, b.Min.X), math.Min(a.Min.Y, b.Min.Y), math.Min(a.Min.Z, b.Min.Z)),
		Max:   r3.NewVec(math.Max(a.Max.X, b.Max.X), math.Max(a.Max.Y, b.Max.Y), math.Max(a.Max.Z, b.Max.Z)),
		Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound),
	}
}
