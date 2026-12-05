package topo

import "context"

// LiveView supplies the ordered private live set of a staged operation.
// LiveNodes returns a copy whose elements remain immutable while it is read.
type LiveView interface {
	LiveNodes() []*Body
}

type liveViewKey struct{}

type liveViewBinding struct {
	doc  *Document
	view LiveView
}

// WithLiveView attaches a private live set to ctx for d.
func WithLiveView(ctx context.Context, d *Document, view LiveView) context.Context {
	return context.WithValue(ctx, liveViewKey{}, liveViewBinding{doc: d, view: view})
}

func liveViewOf(ctx context.Context, d *Document) LiveView {
	if ctx == nil {
		return nil
	}
	binding, _ := ctx.Value(liveViewKey{}).(liveViewBinding)
	if binding.doc != d {
		return nil
	}
	return binding.view
}

// IsLiveIn checks b against the ctx's live set, including a staged view.
func (d *Document) IsLiveIn(ctx context.Context, b *Body) bool {
	if view := liveViewOf(ctx, d); view != nil {
		for _, node := range view.LiveNodes() {
			if node == b {
				return true
			}
		}
		return false
	}
	return d.IsLive(b)
}
