# Shared helpers for the opt-in incremental mode of test-ros.sh and test-sim.sh.
# Source this file; it defines functions only.

# Default persistent workspace for a source checkout. Keyed by the checkout's
# absolute path so separate worktrees never share a CMake build tree.
uamc_default_incremental_dir() {
  local workspace=$1
  local key
  key=$(printf '%s' "$workspace" | sha1sum | cut -c1-12)
  printf '%s/uamc-ros-ws/%s\n' "${XDG_CACHE_HOME:-$HOME/.cache}" "$key"
}
