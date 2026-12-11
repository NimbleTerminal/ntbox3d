#!/usr/bin/env sh
set -eu
ROOT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
BOX3D_DIR="$(cd -- "$ROOT_DIR" && go list -m -f '{{.Dir}}' nimbleterminal.dev/box3d-go)"
if [ -z "$BOX3D_DIR" ]; then
	(cd -- "$ROOT_DIR" && go mod download nimbleterminal.dev/box3d-go >/dev/null)
	BOX3D_DIR="$(cd -- "$ROOT_DIR" && go list -m -f '{{.Dir}}' nimbleterminal.dev/box3d-go)"
fi
exec /bin/sh "$BOX3D_DIR/scripts/run_wasm_test.sh" "$@"
