# Shared build settings for the scripts that build their own clean workspace.
# UAMC_BUILD_JOBS (default 4) sets compile jobs; each C++ job can take
# 1-1.5 GB. ccache, when installed, hashes paths relative to the working
# directory, so each fresh temporary workspace of one checkout reuses earlier
# builds; a hit gives the same object file as compiling.
uamc_build_setup() {
  UAMC_MAKEFLAGS=${MAKEFLAGS:--j${UAMC_BUILD_JOBS:-4}}
  uamc_cmake_cache_args=()
  if command -v ccache >/dev/null 2>&1; then
    export CCACHE_BASEDIR=${CCACHE_BASEDIR:-/} CCACHE_NOHASHDIR=true
    uamc_cmake_cache_args=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
  fi
}
