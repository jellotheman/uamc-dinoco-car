# Gazebo camera rendering for the test scripts (simulation only; nothing here
# reaches the car). Under WSL with a GPU, Mesa's d3d12 driver renders on the
# GPU instead of the CPU (llvmpipe), which frees the CPU for the nodes.
#   UAMC_SIM_RENDER=gpu (default when /dev/dxg is present) | cpu
#   UAMC_SIM_GPU=<adapter name substring> (default NVIDIA)
uamc_render_setup() {
  local mode=${UAMC_SIM_RENDER:-auto}
  if [[ "$mode" == auto ]]; then
    if [[ -e /dev/dxg && -e /usr/lib/wsl/lib/libd3d12.so ]]; then mode=gpu; else mode=cpu; fi
  fi
  case "$mode" in
    gpu)
      export GALLIUM_DRIVER=d3d12
      export MESA_D3D12_DEFAULT_ADAPTER_NAME=${UAMC_SIM_GPU:-NVIDIA}
      export LD_LIBRARY_PATH=/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
      ;;
    cpu)
      export LIBGL_ALWAYS_SOFTWARE=1
      ;;
    *)
      echo "UAMC_SIM_RENDER must be gpu, cpu or auto, not '$mode'." >&2
      return 2
      ;;
  esac
  echo "==> Sim rendering: $mode${GALLIUM_DRIVER:+ ($MESA_D3D12_DEFAULT_ADAPTER_NAME via d3d12)}"
}
