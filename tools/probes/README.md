# Probes

Small read-only probes used while debugging the stack. They live in the
repository (not in a temp directory) so they survive reboots and are the
same from session to session.

| File | What it shows | Build (in this directory) |
|---|---|---|
| `metal-device.m` | Every Metal device with its registry id, and the system default device. No command buffer - nothing is submitted. | `clang -fobjc-arc -o metal-device metal-device.m -framework Metal -framework Foundation` |
| `cg-displays.c` | Online CoreGraphics displays, which is main, vendor/model, built-in. Read-only. | `clang -o cg-displays cg-displays.c -framework CoreGraphics -framework Foundation` |
| `vk-enum.c` | Vulkan ICD enumeration through `vk_icdGetInstanceProcAddr` (default: `/Library/GPUBundles/nvmtl/libvulkan_intel.dylib`). No GPU submission. | `clang -o vk-enum vk-enum.c` |

Notes:
- `metal-device` goes through the whole user-space chain (Metal -> NVMTL plugin -> ANV -> xemac -> IntelXe), so its output also says the Vulkan device came up.
- `vk-enum` takes the ICD dylib as an optional argument; `XEMAC_TRACE=1` prints the ioctl trace.
- Kernel-side observables stay in the driver's sysctls/registry properties (`debug.intelxe.*`, `debug.nmintelfb_*`, `debug.nmxaccel*`, `IntelXeRegCtx`, `IntelXeH2GRejected`, `NMXAutoArm`).
