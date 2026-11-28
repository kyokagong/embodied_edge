#!/usr/bin/env bash
# Cargo owns artifact placement, including explicit CARGO_TARGET_DIR overrides.
workspace_target_directory() {
    (
        cd "${1:?Workspace root required}"
        cargo metadata --offline --locked --format-version 1 --no-deps |
            python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])'
    )
}
