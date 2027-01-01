# decad file layout: Contact packages

Internal packages for contact classification and manifold publication.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/contactruling/` | Publishes a contact manifold from the clearance kernel's exact ruling certificate. See contact-geometry §4.5. |
| `internal/contactruling/placed/` | Classifies a placed source cylinder against an exact planar body and publishes the ruling manifold. See contact-geometry §4.5. |
| `internal/pair/diskrect/` | A disk against an axis-aligned rectangle in one plane: proven gap and shared area about an enclosed centre, planar turns, and both claims over a whole joint cell. See linkage §5.10, §14.3. |
| `internal/pair/box/` | Exact box paths and oriented-box translation, contact, oriented, sphere-box and cylinder-box proofs, interval separation, patches, clips, and witness and normal readings with their measurements. |
| `internal/contactbox/` | Source-box and oriented-box admission over body nodes, with their exact classification and the face, point and normal manifolds they publish into a contact report: axis, contained, clipped and oblique patches. See contact-geometry §4. |
| `internal/contactround/` | Source sphere and cylinder admission over body nodes and their contact classification against boxes, spheres and oriented boxes, and the exact axis points of a turned solid. See contact-sweep §4–§5 and clearance §6.1. |
| `internal/contactfaceted/` | Exact faceted support-face proof, bounded strict separation from a source-box floor, and the floor contact classification. See contact-geometry §4. |
| `internal/contactpair/` | The contact-pair classifier and its proof-only strict-separation query. It routes source-box, sphere, cylinder, faceted-floor, planar and placed-ruling pairs, then retries an undecided pair through held meshes. See contact-geometry §1 and §4. |
