package ntbox3d

// CompoundDebugWireCount exposes the number of currently registered compound debug
// wireframe entries for leak regression tests.
func CompoundDebugWireCount() int {
	return compoundDebugWireCount()
}

// DepthRefreshCount exposes the number of hierarchy depth-cache rebuilds performed by s.
func (s *Space) DepthRefreshCount() uint64 {
	return s.depthRefreshes
}
