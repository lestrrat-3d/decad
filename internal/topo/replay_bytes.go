package topo

import (
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/denotation"
)

// What a bounded replay reserves for one node: the node and the certificates its pointers may hold.
const (
	FaceReplayBytes   = uint64(unsafe.Sizeof(Face{}) - unsafe.Sizeof((*PrismFaceToken)(nil)) + unsafe.Sizeof(PrismFaceToken{}))
	EdgeReplayBytes   = uint64(unsafe.Sizeof(Edge{})) + tokenReplayBytes
	VertexReplayBytes = uint64(unsafe.Sizeof(Vertex{})) + tokenReplayBytes + uint64(unsafe.Sizeof(VertexNote{})-unsafe.Sizeof(denotation.LevelToken{}))

	tokenReplayBytes = uint64(unsafe.Sizeof(denotation.LevelToken{}) + unsafe.Sizeof(denotation.CurveToken{}) -
		unsafe.Sizeof((*denotation.LevelToken)(nil)) - unsafe.Sizeof((*denotation.CurveToken)(nil)))
)
