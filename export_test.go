package ntbox3d

// CompoundDebugWireCount exposes the number of currently registered compound debug
// wireframe entries for leak regression tests.
func CompoundDebugWireCount() int {
	return compoundDebugWireCount()
}
