// Package facetgroup derives the faces and edges of a faceted body from a group number on each triangle, and
// measures them exactly over their facets (agent-docs/body-wire-design.md "Received topology and readings"). A face
// is a group of triangles; an edge is a chain of mesh edges that bound one triangle or separate triangles of
// different groups. It touches no body or document.
package facetgroup
