// SPDX-License-Identifier: MIT
// vfppgtt: is a PPGTT-flagged batch address translated through the VM's page tables, or does the engine treat it as
// a GGTT address? The batch BO is bound at VA 0xb4e3e000 - page-aligned and, in the VF's GGTT window, mapped to the
// driver's misc page - and its batch stores a marker into ITSELF at VA+0x100 through the PPGTT. If the marker appears
// in the BO's CPU mapping the store was translated by the page tables (PPGTT honored); if not, the engine used the
// GGTT (the misc page content, zeros up to the MI_BATCH_BUFFER_END a GGTT-batch golden run leaves at +0x900: run one
// first, debug.intelxe.vf_ggtt_batch=1 + vf_relay=6, so a bypass cannot run into unmapped commands).
//   ./vfppgtt [va-hex] [engine-class]   default 0xb4e3e000, 0 (render)
// The RENDER engine by default: a hung copy-engine context on this VF cannot be reset by the host's PF
// ("bcs0 reset request timed out"), which breaks the VF's FLR and forces a host GuC reload - the render engine resets
// cleanly. Do not run these diagnostics on the copy engine unless the host is expendable.
// Build as kxtest (user/tests/kernel/kxtest.c header).
#include <IOKit/IOKitLib.h>
#include <errno.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "xe_drm.h"

static io_connect_t conn;
static int xioctl(unsigned long req, void *arg) {
	uint64_t in[2] = {req, (uint64_t)(uintptr_t)arg}, out = 0;
	uint32_t n = 1;
	kern_return_t kr = IOConnectCallScalarMethod(conn, 0, in, 2, &out, &n);
	if (kr) return -1;
	errno = (int)out;
	return out ? -1 : 0;
}
static uint32_t gem(uint64_t size, uint32_t placement, uint32_t flags, uint16_t caching) {
	struct drm_xe_gem_create g = {.size = size, .placement = placement, .flags = flags, .cpu_caching = caching};
	if (xioctl(DRM_IOCTL_XE_GEM_CREATE, &g)) {
		fprintf(stderr, "GEM_CREATE failed: %d\n", errno);
		exit(1);
	}
	return g.handle;
}
static void *map(uint32_t handle, uint64_t size) {
	struct drm_xe_gem_mmap_offset m = {.handle = handle};
	if (xioctl(DRM_IOCTL_XE_GEM_MMAP_OFFSET, &m)) return NULL;
	mach_vm_address_t addr = 0;
	mach_vm_size_t sz = size;
	if (IOConnectMapMemory64(conn, (uint32_t)(m.offset >> 12), mach_task_self(), &addr, &sz, kIOMapAnywhere)) return NULL;
	return (void *)(uintptr_t)addr;
}
static int bind(uint32_t vm, uint32_t bo, uint64_t addr, uint64_t range, uint16_t pat) {
	struct drm_xe_vm_bind b = {.vm_id = vm, .num_binds = 1};
	b.bind.obj = bo;
	b.bind.range = range;
	b.bind.addr = addr;
	b.bind.op = DRM_XE_VM_BIND_OP_MAP;
	b.bind.pat_index = pat;
	return xioctl(DRM_IOCTL_XE_VM_BIND, &b);
}
static uint64_t absNs(uint64_t fromNow) {
	mach_timebase_info_data_t tb;
	mach_timebase_info(&tb);
	return mach_absolute_time() * tb.numer / tb.denom + fromNow;
}
// review 7.8: tested on aco-dev-3 with PAT 3 and clflush removed (vfppgtt passed, marker 0xfeedf00d): WB is
// coherent on the primary GT with a coherent PAT index; clflush retained for uncached PAT / defense.
static void cpuSync(void *p, size_t n) {
	for (size_t i = 0; i < n; i += 64) __builtin_ia32_clflush((char *)p + i);
	__sync_synchronize();
}
#define CHECK(x) do { if ((x) != 0) { fprintf(stderr, "FAIL %s: errno %d\n", #x, errno); return 1; } } while (0)

int main(int argc, char **argv) {
	const uint64_t va = argc > 1 ? strtoull(argv[1], NULL, 0) : 0xb4e3e000;
	const uint16_t engClass = argc > 2 ? (uint16_t)atoi(argv[2]) : 0;
	io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("IntelXe"));
	if (!svc || IOServiceOpen(svc, mach_task_self(), 0, &conn)) {
		fprintf(stderr, "no IntelXe service\n");
		return 1;
	}
	struct drm_xe_vm_create vc = {0};
	CHECK(xioctl(DRM_IOCTL_XE_VM_CREATE, &vc));
	uint32_t bo = gem(0x10000, 1, 0, DRM_XE_GEM_CPU_CACHING_WB);
	uint32_t *w = map(bo, 0x10000);
	if (!w) return 1;
	CHECK(bind(vc.vm_id, bo, va, 0x10000, 3));   // PAT 3 = XE_CACHE_WB on Xe_LPG (built for the ARL VF)
	w[0x100 / 4] = 0;
	uint32_t n = 0;
	w[n++] = 0x20 << 23 | 2;                  // MI_STORE_DATA_IMM, 1 dword, PPGTT
	w[n++] = (uint32_t)(va + 0x100);
	w[n++] = (uint32_t)((va + 0x100) >> 32);
	w[n++] = 0xfeedf00d;
	w[n++] = 0xa << 23;                      // MI_BATCH_BUFFER_END
	w[n++] = 0;
	cpuSync(w, 0x10000);
	struct drm_xe_engine_class_instance eci = {.engine_class = engClass};
	struct drm_xe_exec_queue_create qc = {.width = 1, .num_placements = 1, .vm_id = vc.vm_id, .instances = (uint64_t)(uintptr_t)&eci};
	CHECK(xioctl(DRM_IOCTL_XE_EXEC_QUEUE_CREATE, &qc));
	struct drm_syncobj_create sc = {0};
	CHECK(xioctl(DRM_IOCTL_SYNCOBJ_CREATE, &sc));
	struct drm_xe_sync s = {.type = DRM_XE_SYNC_TYPE_SYNCOBJ, .flags = DRM_XE_SYNC_FLAG_SIGNAL, .handle = sc.handle};
	struct drm_xe_exec ex = {.exec_queue_id = qc.exec_queue_id, .num_syncs = 1, .syncs = (uint64_t)(uintptr_t)&s,
		.address = va, .num_batch_buffer = 1};
	const int xerr = xioctl(DRM_IOCTL_XE_EXEC, &ex);
	// GpuProbe.kext: the LIVE engine MMU registers while the job is (or should be) on the engine - the context image
	// only shows what the driver wrote, this shows what the restore loaded (PDP all zero: never loaded).
	{
		char probe[1024];
		size_t plen = sizeof probe;
		if (sysctlbyname("debug.gpuprobe", probe, &plen, NULL, 0) == 0 && plen) printf("gpuprobe: %s\n", probe);
	}
	uint32_t handles[1] = {sc.handle};
	struct drm_syncobj_wait ww = {.handles = (uint64_t)(uintptr_t)handles, .count_handles = 1,
		.timeout_nsec = (int64_t)absNs(1000000000ull)};
	const int werr = xerr ? -1 : xioctl(DRM_IOCTL_SYNCOBJ_WAIT, &ww);
	cpuSync(w, 0x10000);
	printf("va 0x%llx class %u: exec %s wait %s; self-store marker 0x%08x -> %s\n", (unsigned long long)va, engClass,
		xerr ? "FAILED" : "ok",
		werr ? "FAILED" : "ok", w[0x100 / 4],
		w[0x100 / 4] == 0xfeedf00d ? "PPGTT IS HONORED (the store was translated by the page tables)" :
		"PPGTT BYPASSED (the engine used the GGTT address)");
	struct drm_xe_exec_queue_destroy qd = {.exec_queue_id = qc.exec_queue_id};
	xioctl(DRM_IOCTL_XE_EXEC_QUEUE_DESTROY, &qd);
	struct drm_xe_vm_destroy vd = {.vm_id = vc.vm_id};
	xioctl(DRM_IOCTL_XE_VM_DESTROY, &vd);
	IOServiceClose(conn);
	return 0;
}
