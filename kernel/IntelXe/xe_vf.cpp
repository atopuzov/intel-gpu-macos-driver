// SPDX-License-Identifier: MIT
// SR-IOV VF bring-up for IntelXe (docs/design/DESIGN-vf-port.md milestone B): the GuC MMIO channel a VF talks to
// its PF-owned GuC through, the VF/PF MMIO relay service (the i915-sriov oracle's proven path), the xe-style
// self-config KLV queries and the CT relay that supersedes the MMIO relay once the CT is up.
//
// On a VF almost nothing is visible in MMIO - the PF provisions the GGTT window, contexts, doorbells and the GuC's
// VF state - so every exchange logs its request and reply: the log is the only evidence of what happened.
#include "IntelXe.h"
#include "uapi/intelxe_bootargs.h"
#include "xe_preempt.h"   // kXeFuse4 (the VF runtime fuse list)
#include <sys/sysctl.h>

// debug.intelxe.vf_relay: run the VF bring-up at a level on demand (sudo sysctl debug.intelxe.vf_relay=4). The VF path
// never starts the service, so this sysctl - registered by vfSurvey - is how each level is tried without a reboot.
// It exists ONLY when the intelxe_vf_relay boot-arg is present (intelxe_vf_relay=0: live work, nothing at boot;
// 1..6: run that level at boot). Absent, the VF is surveyed read-only and nothing can start the bring-up: the kill
// switch is a boot-arg, so "remove it and reboot" always stops this code.
SYSCTL_DECL(_debug_intelxe);
extern struct sysctl_oid sysctl__debug_intelxe;   // the node itself (SYSCTL_DECL only declares its children list)
extern struct sysctl_oid sysctl__debug_intelxe_pt_pat, sysctl__debug_intelxe_pte_ae, sysctl__debug_intelxe_bo_map,
	sysctl__debug_intelxe_vf_ggtt_batch, sysctl__debug_intelxe_vf_engregs, sysctl__debug_intelxe_rpcs,
	sysctl__debug_intelxe_ctx_prio,
	sysctl__debug_intelxe_pdp_raw, sysctl__debug_intelxe_ctx_mode, sysctl__debug_intelxe_pdp_mode,
	sysctl__debug_intelxe_ctx_restore,
	sysctl__debug_intelxe_asid_write, sysctl__debug_intelxe_force_restore, sysctl__debug_intelxe_pt_root_level,
	sysctl__debug_intelxe_batch_ggtt, sysctl__debug_intelxe_pt_flush, sysctl__debug_intelxe_golden_wait_ms,
	sysctl__debug_intelxe_vf_retry, sysctl__debug_intelxe_vf_retry_ms, sysctl__debug_intelxe_vf_guc_wait_ms,
	sysctl__debug_intelxe_vf_guc_busy_ms, sysctl__debug_intelxe_vf_reset_tries, sysctl__debug_intelxe_vf_guc_retries,
	sysctl__debug_intelxe_vf_reset_delay_ms, sysctl__debug_intelxe_vf_skip_reset, sysctl__debug_intelxe_vf_up_render_only,
	sysctl__debug_intelxe_vf_ggtt_ct, sysctl__debug_intelxe_vf_ggtt_ct_stats;
static int gVfRelayLevel = 0;          // the level last asked for (read back by the sysctl)
static IntelXe *gVfDev = nullptr;      // the VF instance the sysctl runs on (set by vfSurvey)
static bool gVfLive = false;           // intelxe_vf_relay boot-arg present: the bring-up sysctls are registered
// The boot-arg bring-up is deferred out of vfSurvey(): it runs during start(), before gDev (and formerly gXePlat)
// are assigned, and the VF path dereferences them (three panics on 2026-12-20: ctSetup 0x2c with gXePlat NULL,
// then vfRegRead 0x260 with gDev NULL). start() enters vfBootRun() on a thread call once it is set up.
static bool gVfBootPending = false;
static volatile UInt32 gVfRunning = 0; // one bring-up at a time: several processes can write the sysctl
static int vfRelayHandler SYSCTL_HANDLER_ARGS {
	int level = gVfRelayLevel;
	const int err = sysctl_handle_int(oidp, &level, 0, req);
	if (err || !req->newptr || !gVfDev) return err;
	if (!gVfLive) return EPERM;   // not registered without the boot-arg, and never run without it
	if (!OSCompareAndSwap(0, 1, &gVfRunning)) return EBUSY;   // a bring-up is already running
	gVfRelayLevel = level;
	LOG("VF relay: debug.intelxe.vf_relay=%d, running", level);
	if (level) gVfDev->vfRun(level);
	gVfRunning = 0;
	return 0;
}
SYSCTL_PROC(_debug_intelxe, OID_AUTO, vf_relay, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, vfRelayHandler, "I",
	"run the VF bring-up at this level (1 GuC MMIO + PF relay, 2 + self-config KLVs, 3 + runtime regs, 4 + CT relay, 5 + MSI, 6 + device init)");
// 0.1.89 VF A/B knobs (default 0 = 0.1.88 behavior). vf_sem_intr writes GEN12_GUC_SEM_INTR_ENABLES (0xc71c) as
// i915's guc_route_semaphores does on a VF (0x800000ff = ROUTE_TO_GUC | ENABLE_ALL). memirq sets up the VF
// memory-based interrupt page, registers its GuC source/status KLVs, puts the LRC block (0x50..0x5b) into new
// contexts and switches irqHandle to the memirq page (xe_memirq.c / i915 init_vf_irq_reg_state).
int gVfSemIntr = 0, gVfMemirq = 1;   // memirq default 1 on the VF path (0.1.91 WS soak); 0 = old DG1 MMIO path
int gVfMedia = 1;                    // media GT VF bring-up knob: 1 = default on the VF (0.1.94), 0 = off (old behavior)
int gVfMediaMemirq = 0;              // media GuC own memirq KLVs (INTR_MGUC source 24/status 0x18f), opt-in boot-arg
static bool gVfMediaMemirqBoot = false;   // intelxe_media_memirq was on the boot-arg line: register debug.intelxe.media_memirq
static int vfSemIntrHandler SYSCTL_HANDLER_ARGS {
	int v = gVfSemIntr;
	const int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v != 0 && v != 1) return EINVAL;
	gVfSemIntr = v;
	if (gVfDev && gVfDev->vfCtReady()) {
		if (gDevLock) IOLockLock(gDevLock);
		gVfDev->vfSemIntrApply();
		if (gDevLock) IOLockUnlock(gDevLock);
	}
	LOG("VF semaphore interrupts: debug.intelxe.vf_sem_intr=%d%s", v, gVfDev && gVfDev->vfCtReady() ? "" : " (applied at bring-up)");
	return 0;
}
SYSCTL_PROC(_debug_intelxe, OID_AUTO, vf_sem_intr, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, vfSemIntrHandler, "I",
	"VF semaphore interrupt routing: 0 = untouched (default), 1 = GEN12_GUC_SEM_INTR_ENABLES = 0x800000ff as i915");
static int vfMemirqHandler SYSCTL_HANDLER_ARGS {
	int v = gVfMemirq;
	const int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v != 0 && v != 1) return EINVAL;
	const int old = gVfMemirq;
	if (v == old) return 0;
	// review 2.10: the memirq page and the LRC slots of every existing context are fixed at bring-up;
	// switching the model at run time leaves existing contexts on the old vector (lost interrupts).
	// The boot-arg/next bring-up is the A/B path.
	if (gVfDev && (gVfDev->up || gVfDev->vfCtReady())) {
		LOG("VF memirq: debug.intelxe.memirq=%d refused after bring-up (currently %d): requires reboot", v, old);
		return EBUSY;
	}
	gVfMemirq = v;
	LOG("VF memirq: debug.intelxe.memirq=%d (prepared at bring-up)", v);
	return 0;
}
SYSCTL_PROC(_debug_intelxe, OID_AUTO, memirq, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, vfMemirqHandler, "I",
	"VF memory-based interrupts: 1 = memirq page + GuC KLVs + LRC slots 0x50..0x5b (VF default), 0 = DG1 MMIO path; change requires reboot once the VF is up");
// Media GuC's own memory-based interrupt source/status (Linux xe_memirq_init_guc with INTR_MGUC = bit 24, source byte
// 0x400+24, status vector 24*16, GUC2HOST bit 15 -> 0x18f). Only registered when the boot-arg intelxe_media_memirq is
// present (default off), so the controller never touches media KLVs unless explicitly opted in. Enabling live sends the
// two SELF_CFG KLVs over the media GuC's MMIO channel (works with its CT up, like debug.intelxe.memirq for the primary);
// disabling leaves the already-programmed KLVs in place (the handler still clears source 24/polls media) and stops
// programming them at the next media CT setup.
static int vfMediaMemirqHandler SYSCTL_HANDLER_ARGS {
	int v = gVfMediaMemirq;
	const int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v != 0 && v != 1) return EINVAL;
	const int old = gVfMediaMemirq;
	if (v == old) return 0;
	// review 2.10: same as the primary memirq; existing media contexts keep the interrupt vector they
	// were built with, so a live switch requires reboot (boot-arg intelxe_media_memirq).
	if (gVfDev && (gVfDev->up || gVfDev->mediaOn())) {
		LOG("VF media memirq: debug.intelxe.media_memirq=%d refused after bring-up (currently %d): requires reboot", v, old);
		return EBUSY;
	}
	gVfMediaMemirq = v;
	LOG("VF memirq: debug.intelxe.media_memirq=%d (prepared at bring-up)", v);
	return 0;
}
SYSCTL_PROC(_debug_intelxe, OID_AUTO, media_memirq, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, vfMediaMemirqHandler, "I",
	"VF media GuC memory-based interrupts (INTR_MGUC): boot-arg intelxe_media_memirq exposes this; 1 registers source 24/status 0x18f KLVs, 0 off; change requires reboot once the media GT is up");
static int vfMediaHandler SYSCTL_HANDLER_ARGS {
	int v = gVfMedia;
	const int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (v != 0 && v != 1) return EINVAL;
	gVfMedia = v;
	if (v && gVfDev) {
		const bool ok = gVfDev->mediaUp();
		LOG("VF media: debug.intelxe.vf_media=1 -> %s", ok ? "media GT up" : "media bring-up failed");
		if (!ok) return EIO;
	}
	LOG("VF media: debug.intelxe.vf_media=%d", v);
	return 0;
}
SYSCTL_PROC(_debug_intelxe, OID_AUTO, vf_media, CTLTYPE_INT | CTLFLAG_RW, nullptr, 0, vfMediaHandler, "I",
	"VF media GT bring-up: 1 = bootstrap the media GuC and its CT relay (video queues; VF default), 0 = off");
static bool vfOidRegistered = false;

// ─── ABI (Linux xe / i915 headers, named per exchange below) ─────────────────────────────────────────────────────
// GuC MMIO VF actions (abi/guc_actions_sriov_abi.h): requests in VF_SW_FLAG(0..3), replies in the same registers.
static constexpr uint32_t VF2GUC_MATCH_VERSION = 0x5500, VF2GUC_VF_RESET = 0x5507, VF2GUC_QUERY_SINGLE_KLV = 0x5509;
// VF MMIO relay service (gt/uc/abi/guc_actions_vf_abi.h GUC_ACTION_VF2GUC_MMIO_RELAY_SERVICE): MAGIC in 27:24,
// OPCODE in 23:16, DATA1..3 in the next dwords (gt/iov/abi/iov_actions_mmio_abi.h).
static constexpr uint32_t VF2GUC_MMIO_RELAY_SERVICE = 0x5005;
static constexpr uint32_t kRelayMagic = 0xf;
static constexpr uint32_t IOV_OP_HANDSHAKE = 0x01, IOV_OP_UPDATE_GGTT = 0x02, IOV_OP_GET_RUNTIME = 0x10;
// Inner VF/PF action over the CT relay (intel_iov gt/iov/abi/iov_actions_abi.h): batched GGTT PTE update.
static constexpr uint32_t kIovActionVf2PfUpdateGgtt32 = 0x0102;
// The VF/PF ABI version asked for (gt/iov/abi/iov_version_abi.h: latest is 1.0).
static constexpr uint32_t kIovAbiMajor = 1, kIovAbiMinor = 0;
// The GuC VF interface version asked for first (xe vf_minimum_guc_version: 1.2 has the GMD_ID KLV).
static constexpr uint32_t kGucVerWanted = 1u << 16 | 2u << 8;
// Self-config KLV keys the PF provisions for a VF (abi/guc_klvs_abi.h; the LMEM size 0x0003 is DGFX-only, skipped here
// as an integrated VF has no local memory).
static constexpr uint32_t KLV_GGTT_START = 0x0001, KLV_GGTT_SIZE = 0x0002,
	KLV_NUM_CONTEXTS = 0x0004, KLV_TILE_MASK = 0x0005, KLV_NUM_DOORBELLS = 0x0006,
	KLV_BEGIN_DOORBELL_ID = 0x8a0a, KLV_BEGIN_CONTEXT_ID = 0x8a0b,
	KLV_EXEC_QUANTUM = 0x8a01, KLV_PREEMPT_TIMEOUT = 0x8a02, KLV_SCHED_PRIORITY = 0x8a0c,
	KLV_GLOBAL_GMD_ID = 0x3000, KLV_GLOBAL_SCHED_GROUPS = 0x3001, KLV_GLOBAL_NUM_PAGING = 0x3003;
// HXG message fields (abi/guc_messages_abi.h): ORIGIN bit 31 (host 0, GuC 1), TYPE 30:28. H2G: REQUEST 0,
// FAST_REQUEST 2. G2H: RESPONSE_SUCCESS 7, RESPONSE_FAILURE 6, BUSY 3, RETRY 5.
static constexpr uint32_t HXG_ORIGIN = 1u << 31;
static constexpr uint32_t HXG_TYPE_SUCCESS = 7u, HXG_TYPE_FAILURE = 6u, HXG_TYPE_RETRY = 5u, HXG_TYPE_BUSY = 3u;
static constexpr uint32_t kGucRespVfMigrated = 0x107;   // XE_GUC_RESPONSE_VF_MIGRATED (abi/guc_errors_abi.h)
// Relay transport actions (xe abi/guc_actions_sriov_abi.h): VF2GUC_RELAY_TO_PF carries the inner VF/PF message,
// the PF's answer comes back as the GUC2VF_RELAY_FROM_PF event with the same relay id.
static constexpr uint32_t VF2GUC_RELAY_TO_PF = 0x5103;   // kGuc2VfRelayFromPf is in IntelXe.h
static constexpr uint32_t kRelayTimeoutMs = 2000;   // xe RELAY_TIMEOUT_MSEC

// The VF GGTT window base: added wherever a GGTT address is programmed into hardware (the relay OFFSET stays relative).
uint32_t gGgttBase;

// ─── The GuC MMIO channel ───────────────────────────────────────────────────────────────────────────────────────
// One MMIO HXG exchange on the VF's GuC channel (xe_guc_mmio_send_recv): the request dwords go into VF_SW_FLAG(0..3),
// GUC_HOST_INTERRUPT notifies, the reply header and payload come back from the same registers. Unlike mmioSend this
// keeps all four reply dwords - the KLV values and relay data live in flags 1..3 - and logs every outcome. Linux
// re-posts on RETRY (with bounded backoff here, debug.intelxe.vf_guc_retries) and re-sends once when the scratch
// registers read 0 after a reset; the wait/busy/reset budgets remain sysctls because a slow and a wedged GuC look
// alike from here.
int gVfGucWaitMs = 50, gVfGucBusyMs = 2000, gVfResetTries = 10, gVfGucRetries = 8, gVfResetDelayMs = 200;
// debug.intelxe.vf_up_render_only: the copy engine's golden regularly never gets scheduled (the BCS flake); with 1
// the VF is up once the render golden recorded, so the user-space tests can run despite it.
int gVfUpRenderOnly = 0;
// debug.intelxe.vf_skip_reset: the VF reset is a one-shot request to the PF's GuC, and after a guest reboot (the VF
// state on the host survives it) it may answer RETRY forever while the rest of the relay is still usable. 1 skips
// VF2GUC_VF_RESET and goes straight to the version match - try it before asking for a host reboot.
int gVfSkipReset = 0;
// One GuC MMIO exchange, shared by vfGucMmio (VF bring-up/queries, four reply dwords) and mmioSend (self-config,
// carry a data0). The per-GT lock covers the whole exchange: the four VF_SW_FLAG registers are one channel and a
// GGTT relay update, a CT setup and a reset must never interleave. Like xe_guc_mmio_send_recv, a RETRY reply is
// re-posted with backoff (bounded by debug.intelxe.vf_guc_retries, default 8) and a zero scratch register after a
// reset is re-sent once; failure 0x107 is recognised as VF_MIGRATED (migration recovery is not implemented here).
int IntelXe::gucMmioExchange(const uint32_t *req, uint32_t len, uint32_t reply[4], uint32_t gt, const char *who) {
	if (!bar0) return ENXIO;
	if (len < 1 || len > 4) return EINVAL;
	const uint32_t flag0 = gt ? MED_VF_SW_FLAG0 : VF_SW_FLAG0;
	const uint32_t hostInt = gt ? MED_GUC_HOST_INTERRUPT : GUC_HOST_INTERRUPT;
	IOLock *const lk = gVfMmioLock ? (gt ? gVfMmioLock[1] : gVfMmioLock[0]) : nullptr;
	if (lk) IOLockLock(lk);
	uint32_t h = 0;
	int err = 0;
	bool lost = false;
	const uint32_t maxRetry = gVfGucRetries > 0 ? (uint32_t)gVfGucRetries : 0;
	for (uint32_t tries = 0;; tries++) {
		for (uint32_t i = 0; i < len; i++) wr(flag0 + 4 * i, req[i]);
		(void)rd(flag0 + 12);   // post the request before notifying
		wr(hostInt, 0);
		h = 0;
		if (!waitFor(flag0, HXG_ORIGIN, HXG_ORIGIN, (uint32_t)gVfGucWaitMs * 1000u, &h)) {
			if (h == 0 && !lost) { lost = true; continue; }   // scratch registers cleared during FLR: re-send once
			LOG("%s: MMIO 0x%04x: no reply from the GuC (VF_SW_FLAG0 0x%08x, sent 0x%08x 0x%08x)", who, req[0] & 0xffff, h,
				req[0], len > 1 ? req[1] : 0);
			err = ETIMEDOUT;
			break;
		}
		if (((h >> 28) & 7) == HXG_TYPE_BUSY)
			waitFor(flag0, 6u << 28, 6u << 28, (uint32_t)gVfGucBusyMs * 1000u, &h);
		const uint32_t type = (h >> 28) & 7;
		if (type == HXG_TYPE_RETRY) {
			if (tries < maxRetry) {
				const uint32_t delayMs = 1u << (tries < 4 ? tries : 4);   // 1,2,4,8,16 ms backoff
				IOSleep(delayMs);
				continue;
			}
			LOG("%s: MMIO 0x%04x: GuC re-post limit %u reached (reply 0x%08x)", who, req[0] & 0xffff, maxRetry, h);
			err = EIO;
			break;
		}
		if (type == HXG_TYPE_SUCCESS) { err = 0; break; }
		if (type == HXG_TYPE_FAILURE) {
			const uint32_t code = h & 0xffff, hint = (h >> 16) & 0xfff;
			if (code == kGucRespVfMigrated) {
				LOG("%s: MMIO 0x%04x: GuC reports VF_MIGRATED (error 0x%x); migration recovery is not implemented", who,
					req[0] & 0xffff, code);
				err = EIO;
			} else {
				LOG("%s: MMIO 0x%04x: GuC failure 0x%x hint %u (reply 0x%08x; payload 0x%08x 0x%08x 0x%08x)", who, req[0] & 0xffff,
					code, hint, h, rd(flag0 + 4), rd(flag0 + 8), rd(flag0 + 12));
				err = EIO;
			}
			break;
		}
		if (type == HXG_TYPE_BUSY) {
			LOG("%s: MMIO 0x%04x: GuC still BUSY after %u ms (0x%08x)", who, req[0] & 0xffff, gVfGucBusyMs, h);
			err = ETIMEDOUT;
		} else {
			LOG("%s: MMIO 0x%04x: GuC unexpected reply 0x%08x (payload 0x%08x 0x%08x 0x%08x)", who, req[0] & 0xffff, h,
				rd(flag0 + 4), rd(flag0 + 8), rd(flag0 + 12));
			err = EIO;
		}
		break;
	}
	if (!err && reply)
		for (uint32_t i = 0; i < 4; i++) reply[i] = i ? rd(flag0 + 4 * i) : h;
	if (lk) IOLockUnlock(lk);
	return err;
}
int IntelXe::vfGucMmio(const uint32_t *req, uint32_t len, uint32_t reply[4], uint32_t gt) {
	return gucMmioExchange(req, len, reply, gt, gt ? "VF media" : "VF");
}

// xe vf_reset_guc_state: VF2GUC_VF_RESET, retried only on timeout (10 tries). Resets the GuC's per-VF state before any
// other VF message; the reply is a bare success.
int IntelXe::vfGucReset(uint32_t gt) {
	const char *who = gt ? "VF media" : "VF";
	if (gVfSkipReset) {
		LOG("%s: GuC VF reset skipped (debug.intelxe.vf_skip_reset)", who);
		return 0;
	}
	const uint32_t req[1] = {VF2GUC_VF_RESET};
	// Every failure is retried, the RETRY reply included: the GuC answering RETRY is alive but not ready yet (an
	// attempt right after the VF is assigned gets it), and the reset is the one-shot the rest of the bring-up needs.
	int err = ETIMEDOUT;
	for (uint32_t i = 0; i < (uint32_t)gVfResetTries; i++) {
		if (i && gVfResetDelayMs > 0) IOSleep(gVfResetDelayMs);
		uint32_t r[4] = {};
		err = vfGucMmio(req, 1, r, gt);
		if (!err) {
			LOG("%s: GuC VF reset done (reply 0x%08x)", who, r[0]);
			return 0;
		}
		LOG("%s: GuC VF reset not accepted (%d), retry %u/%d", who, err, i + 1, gVfResetTries);
	}
	return err;
}

// xe vf_handshake_with_guc: VF2GUC_MATCH_VERSION proposes the VF interface version (BRANCH/MAJOR/MINOR, ANY = 0) and
// the GuC answers (response[1]) with branch 31:24, major 23:16, minor 15:8, patch 7:0.
int IntelXe::vfGucMatchVersion(uint32_t *found, uint32_t gt) {
	const char *who = gt ? "VF media" : "VF";
	uint32_t req[2] = {VF2GUC_MATCH_VERSION, kGucVerWanted};
	uint32_t r[4] = {};
	const int err = vfGucMmio(req, 2, r, gt);
	if (err) {
		LOG("%s: GuC version match 1.2 failed (%d); asking which VF interface version exists", who, err);
		req[1] = 0;   // BRANCH_ANY | MAJOR_ANY | MINOR_ANY
		uint32_t any[4] = {};
		if (!vfGucMmio(req, 2, any, gt))
			LOG("%s: the GuC reports VF interface version %u.%u.%u.%u", who, any[1] >> 24, (any[1] >> 16) & 0xff,
				(any[1] >> 8) & 0xff, any[1] & 0xff);
		return err;
	}
	if (r[0] & 0x0fff0000) LOG("%s: version match reply has MBZ bits set: 0x%08x", who, r[0]);
	*found = r[1];
	LOG("%s: GuC VF interface version %u.%u.%u.%u (asked 1.2)", who, r[1] >> 24, (r[1] >> 16) & 0xff, (r[1] >> 8) & 0xff,
		r[1] & 0xff);
	return 0;
}

// xe guc_action_query_single_klv: VF2GUC_QUERY_SINGLE_KLV by key; the reply header's LENGTH (15:0) is the value size
// in dwords, the value itself follows in flags 1..3 (at most 3 dwords).
int IntelXe::vfQueryKLV(uint32_t key, uint32_t *value, uint32_t len, uint32_t gt) {
	const uint32_t req[2] = {VF2GUC_QUERY_SINGLE_KLV, key};
	uint32_t r[4] = {};
	const int err = vfGucMmio(req, 2, r, gt);
	if (err) return err;
	const char *who = gt ? "VF media" : "VF";
	if (r[0] & 0x0fff0000) {
		LOG("%s: KLV 0x%04x: MBZ bits set in the reply: 0x%08x", who, key, r[0]);
		return EPROTO;
	}
	const uint32_t got = r[0] & 0xffff;
	if (got > len) {
		LOG("%s: KLV 0x%04x: %u dwords, room for %u", who, key, got, len);
		return EOVERFLOW;
	}
	if (got < len) {
		LOG("%s: KLV 0x%04x: only %u of %u dwords: 0x%08x", who, key, got, len, r[1]);
		return ENODATA;
	}
	for (uint32_t i = 0; i < len && i < 3; i++) value[i] = r[1 + i];
	return 0;
}

// ─── The VF/PF relay ───────────────────────────────────────────────────────────────────────────────────────────
// VF2GUC_MMIO_RELAY_SERVICE: MAGIC (27:24) is echoed by the PF's reply for mismatch detection, OPCODE (23:16)
// selects the VF/PF action and DATA1..3 carry its payload. This is the early relay, usable before the VF's CT is
// up (i915-sriov's intel_iov_query.c guc_send_mmio_relay is the same exchange).
int IntelXe::vfMmioRelay(uint32_t opcode, uint32_t magic, const uint32_t data[3], uint32_t reply[4]) {
	const uint32_t req[4] = {VF2GUC_MMIO_RELAY_SERVICE | magic << 24 | opcode << 16, data[0], data[1], data[2]};
	const int err = vfGucMmio(req, 4, reply);
	if (err) {
		LOG("VF relay: opcode 0x%02x failed (%d)", opcode, err);
		return err;
	}
	const uint32_t back = (reply[0] >> 24) & 0xf;
	if (back != magic) {
		LOG("VF relay: opcode 0x%02x: magic %u echoed as %u (reply 0x%08x)", opcode, magic, back, reply[0]);
		return EPROTO;
	}
	if (gTrace || opcode != IOV_OP_UPDATE_GGTT)   // every GGTT page would otherwise write one line (debug.intelxe.trace)
		LOG("VF relay: opcode 0x%02x ok: 0x%08x 0x%08x 0x%08x 0x%08x", opcode, reply[0], reply[1], reply[2], reply[3]);
	return 0;
}

// i915 vf_handshake_with_pf_mmio: the VF/PF ABI handshake over the MMIO relay (opcode 0x01, magic 0xf), asking for
// the latest version (1.0); the reply's DATA1 is the agreed MAJOR:MINOR.
int IntelXe::vfRelayHandshake() {
	const uint32_t data[3] = {kIovAbiMajor << 16 | kIovAbiMinor, 0, 0};
	uint32_t r[4] = {};
	const int err = vfMmioRelay(IOV_OP_HANDSHAKE, kRelayMagic, data, r);
	if (err) return err;
	const uint32_t major = r[1] >> 16, minor = r[1] & 0xffff;
	vfPfVersion = r[1];
	LOG("VF relay: VF/PF ABI %u.%u agreed (asked %u.%u)", major, minor, kIovAbiMajor, kIovAbiMinor);
	return major ? 0 : ENODATA;
}

// Fuse registers of i915's VF runtime list that IntelXe.h does not name (mtl_early_regs).
static constexpr uint32_t RPM_CONFIG0 = 0xd00, MIRROR_FUSE3 = 0x9118, PAVP_FUSE1 = 0x911c, CTC_MODE = 0xa26c,
	GSC_HECI1_FWSTS5 = 0x116c68;

// i915 vf_get_runtime_info_mmio: the PF owns the allow-list of registers a VF may not read, so ask it for the fuse
// set it exposes to a VF (intel_iov_query.c mtl_early_regs - the engine topology the PF bring-up reads directly).
// The i915 PF's mtl_runtime_regs also carries the standalone media GT's fuse and HuC status at their absolute
// offsets (0x389140, 0x38c1dc), which is how the media GT's VDBOX/VEBOX enable mask is read on a VF.
// Up to 3 offsets per exchange (OFFSET1 can't be zero), the reply's DATA1..3 are the values; a chunk the PF refuses
// is retried one offset at a time so one missing entry does not hide the rest.
int IntelXe::vfQueryRuntimeMmio() {
	static const struct { uint32_t off; const char *name; } ask[] = {
		{RPM_CONFIG0, "RPM_CONFIG0"}, {kXeFuse4, "FUSE4"}, {MIRROR_FUSE3, "MIRROR_FUSE3"},
		{PAVP_FUSE1, "PAVP_FUSE1"}, {XELP_EU_ENABLE, "EU_ENABLE"}, {XELP_GT_GEOMETRY_DSS_ENABLE, "GEOMETRY_DSS"},
		{GT_VEBOX_VDBOX_DISABLE, "VEBOX_VDBOX_DISABLE"}, {XEHP_GT_COMPUTE_DSS_ENABLE, "COMPUTE_DSS"},
		{XEHPC_GT_COMPUTE_DSS_ENABLE_EXT, "COMPUTE_DSS_EXT"}, {CTC_MODE, "CTC_MODE"},
		{HUC_KERNEL_LOAD_INFO, "HUC_LOAD_INFO"}, {GSC_HECI1_FWSTS5, "GSC_HECI1_FWSTS5"},
		{MEDIA_GT_GSI_OFFSET + GT_VEBOX_VDBOX_DISABLE, "MEDIA_VEBOX_VDBOX_DISABLE"},
		{MEDIA_GT_GSI_OFFSET + HUC_KERNEL_LOAD_INFO, "MEDIA_HUC_LOAD_INFO"},
	};
	const uint32_t n = sizeof(ask) / sizeof(ask[0]);
	int err = 0;
	vfRuntimeRegN = 0;
	auto store = [&](uint32_t off, uint32_t val) {
		if (vfRuntimeRegN < 16) vfRuntimeRegs[vfRuntimeRegN++] = {off, val};
	};
	for (uint32_t i = 0; i < n; i += 3) {
		const uint32_t data[3] = {ask[i].off, i + 1 < n ? ask[i + 1].off : 0, i + 2 < n ? ask[i + 2].off : 0};
		uint32_t r[4] = {};
		const int e = vfMmioRelay(IOV_OP_GET_RUNTIME, kRelayMagic, data, r);
		if (!e) {
			for (uint32_t k = 0; k < 3 && data[k]; k++) store(data[k], r[1 + k]);
			continue;
		}
		err = e;
		for (uint32_t k = 0; k < 3 && data[k]; k++) {
			const uint32_t one[3] = {data[k], 0, 0};
			uint32_t rr[4] = {};
			if (!vfMmioRelay(IOV_OP_GET_RUNTIME, kRelayMagic, one, rr)) store(data[k], rr[1]);
		}
	}
	vfPrintRuntime();
	return err;
}

// The PF's runtime register values (xe_gt_sriov_vf_read32's cache): logged, and kept for the VF's later read32.
int IntelXe::vfPrintRuntime() {
	for (uint32_t i = 0; i < vfRuntimeRegN; i++)
		LOG("VF runtime: 0x%05x = 0x%08x", vfRuntimeRegs[i].offset, vfRuntimeRegs[i].value);
	return (int)vfRuntimeRegN;
}

// i915 intel_iov_ggtt_vf_update_pte over the MMIO relay (opcode 0x02): OFFSET (31:12) is relative to the VF's GGTT
// region, MODE (11:10) and NUM_COPIES (9:0) describe extra PTEs (0 here: one PTE per call), PTE_LO/HI follow. The PF
// validates the range against the VF provisioning, writes the PTEs and acknowledges (reply NUM_PTES).
int IntelXe::vfRelayGgttUpdate(uint32_t offset, uint64_t pte) {
	const uint32_t data[3] = {offset & 0xfffff000u, (uint32_t)pte, (uint32_t)(pte >> 32)};
	uint32_t r[4] = {};
	const int err = vfMmioRelay(IOV_OP_UPDATE_GGTT, kRelayMagic, data, r);
	if (err) return err;
	const uint32_t n = r[0] & 0xffffff;
	if (n != 1) LOG("VF relay: GGTT update at 0x%x: the PF applied %u PTEs (wanted 1)", offset, n);
	return n == 1 ? 0 : EPROTO;
}

// ─── Section 8: batched GGTT PTE updates over the CT relay ────────────────────────────────────────────────────
// i915's VF buffers consecutive PTEs and, once the CT is up, sends many per VF2PF_UPDATE_GGTT32 request
// (intel_iov_query.c intel_iov_query_update_ggtt_pte_relay); the i915 PF applies them in one sgtable update
// (intel_iov_service.c pf_reply_update_ggtt). Our MMIO relay carries one PTE per exchange. debug.intelxe.vf_ggtt_ct=1
// uses the CT relay form for primary-GT writes:
//   outer HXG request VF2GUC_RELAY_TO_PF {relay id, inner...} (intel_iov_relay.c vf_relay_send)
//   inner HXG request ACTION 0x0102 (VF2PF_UPDATE_GGTT32):
//     msg[1] = OFFSET (31:12: VF-relative page index << 12) | MODE (11:10 = 0 DUPLICATE) | NUM_COPIES (9:0 = 0)
//     DATAn = PTE_LO, PTE_HI per page (VF2PF_UPDATE_GGTT32_REQUEST_DATAn_PTE_LO/HI)
//   reply GUC2VF_RELAY_FROM_PF {relay id, inner RESPONSE_SUCCESS/FAILURE}; inner DATA0 = PTEs applied.
// The knob's default stays 0 (per-page MMIO) until validated live; any CT failure falls back to the MMIO relay.
int gVfGgttCt = 0;
static uint32_t gVfGgttCtBatches, gVfGgttCtPtes, gVfGgttCtFallbacks;
static bool gVfGgttCtOkLogged, gVfGgttCtFailLogged;
static int vfGgttCtStatsHandler SYSCTL_HANDLER_ARGS {
	char b[160];
	const int n = snprintf(b, sizeof b, "batches %u ptes %u fallbacks %u\n", __atomic_load_n(&gVfGgttCtBatches, __ATOMIC_RELAXED),
		__atomic_load_n(&gVfGgttCtPtes, __ATOMIC_RELAXED), __atomic_load_n(&gVfGgttCtFallbacks, __ATOMIC_RELAXED));
	return SYSCTL_OUT(req, b, (size_t)(n > 0 ? n : 0) + 1);
}
SYSCTL_PROC(_debug_intelxe, OID_AUTO, vf_ggtt_ct_stats, CTLTYPE_STRING | CTLFLAG_RD, nullptr, 0, vfGgttCtStatsHandler, "A",
	"VF GGTT CT-relay batches: batches/ptes applied, MMIO fallbacks");
SYSCTL_INT(_debug_intelxe, OID_AUTO, vf_ggtt_ct, CTLFLAG_RW, &gVfGgttCt, 0,
	"VF GGTT PTE updates: 1 = batched VF2PF_UPDATE_GGTT32 over the CT relay once the relay is up (falls back to per-page MMIO on any error); 0 = per-page MMIO relay (default)");
static constexpr uint32_t kGgttCtMaxPtes = 64;   // <= VF2PF_UPDATE_GGTT_MAX_PTES (125) and the CT 255-dword message cap

int IntelXe::vfRelayGgttCtBatch(uint32_t offset, const uint64_t *ptes, uint32_t n, uint32_t gt) {
	if (!gVfRelayLock || gt || n == 0 || n > kGgttCtMaxPtes) return EINVAL;
	const uint32_t gi = gt ? 1 : 0;
	uint32_t outer[4 + 2 * kGgttCtMaxPtes];
	outer[0] = VF2GUC_RELAY_TO_PF;
	outer[1] = 0;   // relay id filled under the lock
	outer[2] = kIovActionVf2PfUpdateGgtt32;
	outer[3] = (offset & 0xfffff000u);   // OFFSET | MODE 0 (DUPLICATE) | NUM_COPIES 0
	for (uint32_t i = 0; i < n; i++) {
		outer[4 + 2 * i] = (uint32_t)ptes[i];
		outer[4 + 2 * i + 1] = (uint32_t)(ptes[i] >> 32);
	}
	const uint32_t outLen = 4 + 2 * n;
	IOLockLock(gVfRelayLock);
	const uint32_t rid = ++vfRelayId;
	outer[1] = rid;
	IOLockLock(gG2hLock[gi]);
	vfRelayWantId[gi] = rid;
	vfRelayReplyN[gi] = 0;
	vfRelayDone[gi] = false;
	IOLockUnlock(gG2hLock[gi]);
	int err = 0;
	uint32_t retries = 0;
	const uint32_t maxRetry = gVfGucRetries > 0 ? (uint32_t)gVfGucRetries : 0;
	for (;;) {
		const int serr = ctSend(outer, outLen, gt, true);
		if (serr) {
			LOG("VF CT relay: GGTT update of %u PTEs at 0x%x: send failed (%d)", n, offset, serr);
			err = serr;
			break;
		}
		bool resend = false;
		for (;;) {
			uint32_t msg[64] = {}, got = 0;
			const int werr = vfRelayWait(rid, kRelayTimeoutMs, msg, &got, gt);
			if (werr) {
				LOG("VF CT relay: GGTT update of %u PTEs at 0x%x: no reply for id %u (%d)", n, offset, rid, werr);
				err = werr;
				break;
			}
			if (got < 3 || msg[1] != rid) {
				LOG("VF CT relay: GGTT update: reply too short (%u) or wrong id %u (wanted %u)", got,
					got > 1 ? msg[1] : 0, rid);
				err = EPROTO;
				break;
			}
			const uint32_t type = (msg[2] >> 28) & 7;
			if (type == HXG_TYPE_BUSY) continue;
			if (type == HXG_TYPE_RETRY) {
				if (retries++ < maxRetry) {
					resend = true;
					break;
				}
				LOG("VF CT relay: GGTT update of %u PTEs at 0x%x: RETRY limit %u reached", n, offset, maxRetry);
				err = EIO;
				break;
			}
			if (type == HXG_TYPE_FAILURE) {
				// The inner reply is one dword: header (type) | FAILURE_MSG_0_ERROR (15:0).
				LOG("VF CT relay: GGTT update of %u PTEs at 0x%x: PF failure 0x%x", n, offset, msg[2] & 0xffff);
				err = EIO;
				break;
			}
			if (type != HXG_TYPE_SUCCESS) {
				LOG("VF CT relay: GGTT update of %u PTEs at 0x%x: unexpected reply type %u (0x%08x)", n, offset, type, msg[2]);
				err = EPROTO;
				break;
			}
			// VF2PF_UPDATE_GGTT32_RESPONSE_MSG_LEN is 1: NUM_PTES is in the response header's DATA0 (27:0).
			const uint32_t applied = msg[2] & 0xfffffff;
			if (applied != n) {
				LOG("VF CT relay: GGTT update at 0x%x: PF applied %u PTEs, wanted %u", offset, applied, n);
				err = EPROTO;
				break;
			}
			err = 0;
			break;
		}
		if (err || !resend) break;
	}
	IOLockLock(gG2hLock[gi]);
	vfRelayWantId[gi] = 0;
	vfRelayDone[gi] = false;
	IOLockUnlock(gG2hLock[gi]);
	IOLockUnlock(gVfRelayLock);
	return err;
}

// Apply up to n consecutive PTE updates at VF-relative `offset`: the batched CT relay when enabled (+ up, gt 0),
// else (or on any CT failure) the per-page MMIO relay. *done is the leading count known applied (for rollback).
int IntelXe::vfRelayGgttWrite(uint32_t offset, const uint64_t *ptes, uint32_t n, uint32_t gt, uint32_t *done) {
	if (done) *done = 0;
	if (n == 0) return 0;
	if (gVfGgttCt && vfCtUp && !gt) {
		const int cerr = (n > kGgttCtMaxPtes) ? EINVAL : vfRelayGgttCtBatch(offset, ptes, n, gt);
		if (!cerr) {
			__atomic_add_fetch(&gVfGgttCtBatches, 1, __ATOMIC_RELAXED);
			__atomic_add_fetch(&gVfGgttCtPtes, n, __ATOMIC_RELAXED);
			if (!gVfGgttCtOkLogged) {
				gVfGgttCtOkLogged = true;
				LOG("VF CT relay: batched GGTT update %u PTEs at 0x%x ok (Vf2pfUpdateGgtt32)", n, offset);
			}
			if (done) *done = n;
			return 0;
		}
		__atomic_add_fetch(&gVfGgttCtFallbacks, 1, __ATOMIC_RELAXED);
		if (!gVfGgttCtFailLogged) {
			gVfGgttCtFailLogged = true;
			LOG("VF GGTT CT-relay batch failed (%d) at 0x%x: falling back to the per-page MMIO relay", cerr, offset);
		}
	}
	for (uint32_t i = 0; i < n; i++) {
		const int err = vfRelayGgttUpdate(offset + i * 4096, ptes[i]);
		if (err) {
			if (done) *done = i;
			return err;
		}
		if (done) *done = i + 1;
	}
	return 0;
}

// ─── The CT relay (once the CT is up) ─────────────────────────────────────────────────────────────────────────
// GUC2VF_RELAY_FROM_PF events are matched by relay id in gucPollGt and delivered to vfCtRelayHandshake through the
// mailbox (vfRelayWait); no CT ring reader discards unrelated G2H messages while a handshake is waiting.
// xe relay_action_handshake over the CT: an HXG REQUEST VF2GUC_RELAY_TO_PF carrying the relay id and the inner VF/PF
// message (HXG request 0x0001, MAJOR:MINOR). The PF's reply arrives as the GUC2VF_RELAY_FROM_PF event with the same
// id: event[1] relay id, event[2] inner response header, event[3] agreed MAJOR:MINOR. Requires a working CT.
int IntelXe::vfCtRelayHandshake(uint32_t gt) {
	const char *who = gt ? "VF media CT relay" : "VF CT relay";
	const uint32_t gi = gt ? 1 : 0;
	if (!gG2hLock || !gVfRelayLock) return ENXIO;
	IOLockLock(gVfRelayLock);   // one CT-relay mailbox (vfRelayWantId) is shared with the batched GGTT updates
	const uint32_t rid = ++vfRelayId;
	auto disarm = [&]() {
		IOLockLock(gG2hLock[gi]);
		vfRelayWantId[gi] = 0;
		vfRelayReplyN[gi] = 0;
		vfRelayDone[gi] = false;
		IOLockUnlock(gG2hLock[gi]);
	};
	auto fail = [&](int e) {
		disarm();
		IOLockUnlock(gVfRelayLock);
		return e;
	};
	IOLockLock(gG2hLock[gi]);
	vfRelayWantId[gi] = rid;
	vfRelayReplyN[gi] = 0;
	vfRelayDone[gi] = false;
	IOLockUnlock(gG2hLock[gi]);
	const uint32_t outer[4] = {VF2GUC_RELAY_TO_PF, rid, 0x0001, kIovAbiMajor << 16 | kIovAbiMinor};
	uint32_t retries = 0;
	for (;;) {
		LOG("%s: sending handshake relay id %u (ABI %u.%u)", who, rid, kIovAbiMajor, kIovAbiMinor);
		const int serr = ctSend(outer, 4, gt, true);
		if (serr) {
			LOG("%s: send failed (%d)", who, serr);
			return fail(serr);
		}
		for (;;) {
			uint32_t msg[64] = {}, n = 0;
			const int werr = vfRelayWait(rid, kRelayTimeoutMs, msg, &n, gt);
			if (werr) {
				LOG("%s: no relay reply for id %u within %u ms (%d)", who, rid, kRelayTimeoutMs, werr);
				return fail(werr);
			}
			if (n < 3) {
				LOG("%s: reply too short (%u dwords)", who, n);
				return fail(EPROTO);
			}
			if (msg[1] != rid) {
				LOG("%s: reply for relay id %u, not %u", who, msg[1], rid);
				return fail(EPROTO);
			}
			const uint32_t type = (msg[2] >> 28) & 7;
			LOG("%s: handshake reply type %u: 0x%08x 0x%08x", who, type, msg[2], n > 3 ? msg[3] : 0);
			if (type == HXG_TYPE_BUSY) continue;   // PF busy: wait for another reply with the same relay id
			if (type == HXG_TYPE_RETRY) {
				if (retries++ < (uint32_t)(gVfGucRetries > 0 ? gVfGucRetries : 0)) {
					LOG("%s: PF relay id %u answered RETRY, re-sending (%u/%d)", who, rid, retries, gVfGucRetries);
					break;
				}
				LOG("%s: PF relay id %u answered RETRY, retries exhausted (%u)", who, rid, retries);
				return fail(EIO);
			}
			if (type != HXG_TYPE_SUCCESS) {
				return fail(EIO);
			}
			if (n < 4) {   // msg[3] carries the agreed ABI version
				LOG("%s: success reply too short (%u dwords): no ABI version", who, n);
				return fail(EPROTO);
			}
			const uint32_t major = msg[3] >> 16, minor = msg[3] & 0xffff;
			if (!gt) vfPfVersion = msg[3];
			LOG("%s: VF/PF ABI %u.%u agreed", who, major, minor);
			if (!gt) vfCtUp = true;   // xe vf_uc_load_hw: submission_state.enabled before the golden LRCs
			disarm();
			IOLockUnlock(gVfRelayLock);
			return major ? 0 : ENODATA;
		}
	}
}

// VF media GT bootstrap (debug.intelxe.vf_media): the media GuC's MMIO channel (MED_VF_SW_FLAG0 /
// MED_GUC_HOST_INTERRUPT, xe_guc_comm_init_early) runs its own VF reset, version match and GMD_ID KLV; the media CT
// is then configured with the same SELF_CFG KLVs and enabled over that channel (xe_guc_enable_communication ->
// xe_guc_ct_enable, per GT), and its VF/PF relay handshake (xe_gt_sriov_vf_connect) runs over the media CT. The
// media fuses themselves come from the primary runtime query (i915 PF's mtl_runtime_regs carries 0x389140 and
// 0x38c1dc), so rd(MEDIA_GT_GSI_OFFSET + GT_VEBOX_VDBOX_DISABLE) already sees the PF's media value.
int IntelXe::vfMediaBootstrap() {
	constexpr uint32_t M = MEDIA_GT_GSI_OFFSET;
	if (!gIsVf) return EPERM;
	if (!vfGgttSize) {
		LOG("VF media: no GGTT window from the PF");
		return ENODEV;
	}
	LOG("VF media: bootstrap (media GuC MMIO channel + CT relay)");
	int err = vfGucReset(M);
	if (err) {
		LOG("VF media: GuC VF reset failed (%d)", err);
		return err;
	}
	err = vfGucMatchVersion(&vfMediaGucVersion, M);
	if (err) {
		LOG("VF media: GuC version match failed (%d)", err);
		return err;
	}
	uint32_t mg = 0;
	if (!vfQueryKLV(KLV_GLOBAL_GMD_ID, &mg, 1, M) && mg) {
		vfMediaGmdid = mg;
		LOG("VF media: GMD_ID 0x%08x (media %u.%02u rev %u)", mg, mg >> 22, (mg >> 14) & 0xff, mg & 0x3f);
	} else {
		const uint32_t mv = gXePlat ? gXePlat->mediaVerx100 : 1300;
		vfMediaGmdid = (mv / 100) << 22 | (mv % 100) << 14;
		LOG("VF media: GMD_ID KLV unavailable, platform media %u.%02u -> 0x%08x", mv / 100, mv % 100, vfMediaGmdid);
	}
	err = ctSetup(M);
	if (err) {
		LOG("VF media: CT setup failed (%d)", err);
		return err;
	}
	err = vfCtRelayHandshake(M);
	if (err) {
		LOG("VF media: CT relay handshake failed (%d)", err);
		return err;
	}
	LOG("VF media: CT up (GuC %u.%u.%u.%u); device list published after mediaGucLoad fills the engines", vfMediaGucVersion >> 24,
		(vfMediaGucVersion >> 16) & 0xff, (vfMediaGucVersion >> 8) & 0xff, vfMediaGucVersion & 0xff);
	return 0;
}

// ─── The register view of a VF ────────────────────────────────────────────────────────────────────────────────
// xe_gt_sriov_vf_read32: a register the PF owns (the runtime list it answered for) reads as the PF's value; GMD_ID
// comes from the GMD ID KLV; everything else is the MMIO read (zero on a VF for the PF-only ones). rd() routes
// here when gIsVf, so the existing bring-up code reads correct fuses without a VF branch of its own.
uint32_t IntelXe::vfRegRead(uint32_t off) {
	// Defensive: the register window must exist (vfSurvey itself reads through rd() before gDev is
	// assigned - bar0 is mapped earlier - so this checks bar0, not gDev). Callers that reach here
	// through gDev check it themselves (fuseInfoInit/deviceIdentityInit/vfDeviceInit), which is what
	// makes a future ordering mistake read as 0xffffffff instead of panicking (2026-12-20:
	// movl 0x260(%rdi) with rdi NULL).
	if (!bar0) return ~0u;
	for (uint32_t i = 0; i < vfRuntimeRegN; i++)
		if (vfRuntimeRegs[i].offset == off) return vfRuntimeRegs[i].value;
	if (off == GMD_ID && vfGmdid) return vfGmdid;
	if (off == MEDIA_GT_GSI_OFFSET + GMD_ID && vfMediaGmdid) return vfMediaGmdid;
	return *reinterpret_cast<volatile uint32_t *>(bar0->getVirtualAddress() + off);
}

// ─── Planning against the PF's provisioning (read-only) ──────────────────────────────────────────────────────
// The driver's fixed GGTT layout (IntelXe.h) against the window the PF provisions. The offsets are VF-relative
// (the relay's OFFSET field is relative to the VF's GGTT region), so only the window size limits them; vfGgttStart
// is added when an address is handed to the GuC. Pure arithmetic over the queried values, logged slot by slot.
void IntelXe::vfGgttPlan() {
	if (!vfGgttSize) {
		LOG("VF GGTT plan: no window from the PF, nothing can be placed");
		return;
	}
	LOG("VF GGTT window: 0x%llx..0x%llx (%llu MB)", (unsigned long long)vfGgttStart,
		(unsigned long long)(vfGgttStart + vfGgttSize - 1), (unsigned long long)(vfGgttSize >> 20));
	struct { const char *name; uint64_t start, size; } slots[] = {
		{"firmware", fwG, 4ull << 20},                              // the GuC image, rounded up
		{"ADS", adsG, 1ull << 20},                                  // the ADS blob and private data
		{"CT", ctG, 0x2000 + (uint64_t)kG2hDwords * 4},            // CT descriptors and both rings
		{"misc", miscG, miscSize},                                  // HWSPs and the golden contexts
		{"memirq", memirqG, kMemirqBytes},                          // VF memory-based interrupts (debug.intelxe.memirq)
		{"LRC pool", lrcPoolG, (uint64_t)(gXePlat ? xeSlotLimit(gXePlat->graphicsVerx100) : kSlotsVf) *
			(gXePlat ? xeLrcSlotBytes(gXePlat->graphicsVerx100) : kLrcSlotBytesXelpg)},   // one window per exec queue
	};
	for (auto &s : slots)
		LOG("VF GGTT plan: %-8s 0x%08llx..0x%08llx %s", s.name, (unsigned long long)s.start,
			(unsigned long long)(s.start + s.size - 1), s.start + s.size <= vfGgttSize ? "fits" : "OUTSIDE the window");
}

// The PF's context and doorbell ranges against what the driver numbers: on a VF the GuC id pool of
// queueCreate is capped at the provisioned context count (review 2.11). Doorbells are not used by this
// driver's CT/submission path, so their range is only logged.
void IntelXe::vfSubmissionPlan() {
	if (!vfNumCtxs) {
		LOG("VF submission plan: the PF gave no contexts (KLV missing)");
		return;
	}
	const uint32_t cap = vfNumCtxs < 4096 ? vfNumCtxs : 4096;
	LOG("VF submission plan: contexts %u..%u, doorbells %u..%u: driver guc ids 16..%u%s",
		vfBeginCtx, vfBeginCtx + vfNumCtxs - 1, vfBeginDb, vfBeginDb + (vfNumDbs ? vfNumDbs - 1 : 0),
		cap > 16 ? cap - 1 : 0, cap > 16 ? " (capped by the provisioning)" : " (NO IDs: contexts <= 16)");
}

// ─── VF A/B knobs: memory-based interrupts and semaphore routing ───────────────────────────────────────────────
bool IntelXe::vfMemirqActive() const {
	return gIsVf && gVfMemirq && vfMemirqMem != nullptr;
}

void IntelXe::vfSemIntrApply() {
	if (!gIsVf || !bar0) return;
	const uint32_t val = gVfSemIntr ? 0x800000ffu : 0u;   // GUC_SEM_INTR_ROUTE_TO_GUC | GUC_SEM_INTR_ENABLE_ALL
	wr(0xc71c, val);                                       // GEN12_GUC_SEM_INTR_ENABLES
	LOG("VF semaphore interrupts: GEN12_GUC_SEM_INTR_ENABLES 0xc71c = 0x%08x", val);
}

// vfGmdid is the KLV_GLOBAL_GMD_ID value (0x03118004 = graphics 12.70 rev 4). The ARL descriptor is mtl(0) because
// SKUs are 12.70 or 12.74 and only GMD_ID tells which; fill the mutable copy before any platform-version rule runs.
static void vfApplyIpVersion(uint32_t gmdid) {
	if (!gmdid || !gXePlat) return;
	const uint32_t g = gmdid;
	const uint16_t gfx = (uint16_t)(((g >> 22) & 0x3ff) * 100 + ((g >> 14) & 0xff));
	if (!gfx) return;
	gXePlatRuntime.graphicsVerx100 = gfx;
	if (gfx >= 1270 && gfx <= 1274) gXePlatRuntime.mediaVerx100 = 1300;   // xe GMDID_CASE(METEORLAKE, ..., 1300)
	gXeGfxRev = g & 0x3f;
	LOG("VF IP: graphics %u.%02u rev %u, media %u.%02u", gXePlatRuntime.graphicsVerx100 / 100,
		gXePlatRuntime.graphicsVerx100 % 100, gXeGfxRev, gXePlatRuntime.mediaVerx100 / 100,
		gXePlatRuntime.mediaVerx100 % 100);
	if (gVfDev) {
		char line[160];
		const char *sub = gXePlatRuntime.subplatform;
		snprintf(line, sizeof(line), "8086:%04x: %s%s%s, graphics %u.%02u, media %u.%02u, %s", gXePlatId,
			gXePlatRuntime.name, sub ? "-" : "", sub ? sub : "", gXePlatRuntime.graphicsVerx100 / 100,
			gXePlatRuntime.graphicsVerx100 % 100, gXePlatRuntime.mediaVerx100 / 100,
			gXePlatRuntime.mediaVerx100 % 100, gXePlatRuntime.isDgfx ? "discrete" : "integrated");
		gVfDev->setProperty("IntelXePlatform", line);
	}
}

// xe_memirq_init + xe_memirq_init_guc / i915 intel_iov_memirq_init + prepare_guc: one 4 KB page for this MSI-only VF
// (xe_memirq.c non-MSI-X layout: status at +0x0, source at +0x400, enable mask at +0x440; per-engine source/status
// offsets come from irq_offset), mapped in the GGTT with PAT 2 (UC on Xe_LPG) and CPU-mapped uncached
// (kIOMapInhibitCache) so polling/clearing cannot clobber concurrent device writes. Linux registers each GuC in the
// shared page with SELF_CFG KLVs 0x0901/0x0900 (source 0x400 + ilog2(INTR_GUC)=25 primary / INTR_MGUC=24 media;
// status vector 25*16 / 24*16) before its CTB is enabled, the primary through its VF MMIO channel and the media GuC
// through MED_VF_SW_FLAG0/MED_GUC_HOST_INTERRUPT. vfMemirqPage ensures the page; vfMemirqRegisterGt sends the two KLVs
// for one GT (primary is always registered when memirq is on; media is opt-in via intelxe_media_memirq).
int IntelXe::vfMemirqPage(bool reinit) {
	if (!gIsVf) return 0;
	if (!bar0) return ENXIO;
	const bool created = vfMemirqMem == nullptr;
	if (created) {
		vfMemirqMem = allocUC(kMemirqBytes);
		if (!vfMemirqMem) {
			LOG("VF memirq: allocation of %u bytes failed", kMemirqBytes);
			return ENOMEM;
		}
		vfMemirqLen = kMemirqBytes;
	}
	uint8_t *base = static_cast<uint8_t *>(vfMemirqMem->getBytesNoCopy());
	if (!base) {
		if (created) {
			OSSafeReleaseNULL(vfMemirqMem);
			vfMemirqLen = 0;
		}
		return ENOMEM;
	}
	if (created || reinit) {
		bzero(base, vfMemirqLen);
		*reinterpret_cast<volatile uint32_t *>(base + 0x440) = 0xffffu;   // all 16 vectors enabled (memirq_set_enable)
		__asm__ __volatile__("mfence" : : : "memory");
	}
	if (created || reinit || !vfMemirqMapped) {
		const int gerr = ggttMap(vfMemirqMem, memirqG);
		if (gerr) {
			LOG("VF memirq: GGTT map at 0x%x failed (%d)", memirqG, gerr);
			if (created || !vfMemirqMapped) {
				OSSafeReleaseNULL(vfMemirqMem);
				vfMemirqLen = 0;
			}
			return gerr;
		}
		vfMemirqMapped = true;
	}
	return 0;
}

int IntelXe::vfMemirqRegisterGt(uint32_t gt) {
	if (!vfMemirqMem || !vfMemirqMapped) return ENXIO;
	const bool media = gt != 0;
	const uint64_t addr = vfGgttStart + memirqG;
	const uint32_t off = media ? 24 : 25;   // ilog2(INTR_MGUC) / ilog2(INTR_GUC)
	const uint64_t source = addr + 0x400 + off;
	const uint64_t status = addr + (uint64_t)off * 16u;
	const struct { uint16_t key; uint64_t val; } kl[] = {{0x0901, source}, {0x0900, status}};
	int ret = 0;
	for (auto &k : kl) {
		uint32_t req[4] = {0x0508, (uint32_t)k.key << 16 | 2u, (uint32_t)k.val, (uint32_t)(k.val >> 32)}, n = 0;
		const int err = mmioSend(req, 4, &n, gt);
		if (err || n != 1) {
			LOG("VF memirq: %s GuC self-config KLV 0x%04x at 0x%llx failed (%d, reply %u)", media ? "media" : "primary",
				k.key, (unsigned long long)k.val, err, n);
			ret = err ? err : EPROTO;
			break;
		}
	}
	if (!ret)
		LOG("VF memirq: %s GuC source 0x%llx status 0x%llx (memirq GGTT 0x%llx)", media ? "media" : "primary",
			(unsigned long long)source, (unsigned long long)status, (unsigned long long)addr);
	return ret;
}

int IntelXe::vfMemirqPrepare() {
	if (!gIsVf || !gVfMemirq) return 0;
	const bool gateIrq = irqOn && irqSource;
	if (gateIrq) irqSource->disable();   // no handler may read/clear the page while it is reinitialized
	int ret = vfMemirqPage(true);
	if (!ret) ret = vfMemirqRegisterGt(0);
	if (gateIrq) irqSource->enable();
	return ret;
}

// ─── The bring-up sequence ────────────────────────────────────────────────────────────────────────────────────// Milestone B, every step logged and the first blocking failure returned: GuC MMIO VF reset and interface version,
// the VF/PF MMIO relay handshake, the self-config KLVs the PF provisions (level 2), the runtime registers (level 3),
// the CT relay path (level 4, needs the VF's GGTT window to cover our CT slot), and MSI interrupts (level 5).
// Levels: intelxe_vf_relay boot-arg or debug.intelxe.vf_relay (the sysctl exists only with the boot-arg).
int IntelXe::vfBringup(int level) {
	LOG("VF bring-up: level %d (1 GuC MMIO + PF relay, 2 + self-config KLVs, 3 + runtime regs, 4 + CT relay, 5 + MSI)", level);
	if (!vfLiveEnabled()) {
		LOG("VF bring-up refused: intelxe_vf_relay boot-arg is absent");
		return EPERM;
	}
	if (gDev && gDev->up) {
		LOG("VF bring-up refused: the device is already up");
		return EBUSY;
	}
	int firstErr = 0;
	int err = vfGucReset();
	if (err) {
		LOG("VF bring-up: stopped at the GuC VF reset (%d)", err);
		return err;
	}
	err = vfGucMatchVersion(&vfGucVersion);
	if (err) {
		LOG("VF bring-up: stopped at the GuC version match (%d)", err);
		return err;
	}
	err = vfRelayHandshake();
	if (err) {
		LOG("VF bring-up: stopped at the PF relay handshake (%d)", err);
		return err;
	}
	if (level >= 2) {
		// Every key on its own: one the PF does not provision must not hide the others.
		struct { uint32_t key; const char *name; uint32_t *v; } k32[] = {
			{KLV_NUM_CONTEXTS, "contexts", &vfNumCtxs}, {KLV_NUM_DOORBELLS, "doorbells", &vfNumDbs},
			{KLV_TILE_MASK, "tile mask", &vfTileMask}, {KLV_BEGIN_DOORBELL_ID, "first doorbell", &vfBeginDb},
			{KLV_BEGIN_CONTEXT_ID, "first context", &vfBeginCtx}, {KLV_EXEC_QUANTUM, "exec quantum", &vfExecQuantum},
			{KLV_PREEMPT_TIMEOUT, "preempt timeout", &vfPreemptTimeout}, {KLV_SCHED_PRIORITY, "sched priority", &vfSchedPriority},
			{KLV_GLOBAL_GMD_ID, "GMD_ID", &vfGmdid}, {KLV_GLOBAL_NUM_PAGING, "paging engines", &vfPagingEngines},
		};
		for (auto &k : k32) {
			uint32_t v = 0;
			const int e = vfQueryKLV(k.key, &v, 1);
			if (!e) {
				*k.v = v;
				LOG("VF self-config: %s (KLV 0x%04x) = %u", k.name, k.key, v);
			} else {
				LOG("VF self-config: %s (KLV 0x%04x) -> %d", k.name, k.key, e);
			}
		}
		uint32_t v[2] = {};
		int e = vfQueryKLV(KLV_GGTT_START, v, 2);
		if (!e) {
			vfGgttStart = (uint64_t)v[1] << 32 | v[0];
			gGgttBase = (uint32_t)vfGgttStart;   // every programmed GGTT address is absolute
			LOG("VF self-config: GGTT start 0x%llx", (unsigned long long)vfGgttStart);
		} else {
			LOG("VF self-config: GGTT start -> %d", e);
		}
		e = vfQueryKLV(KLV_GGTT_SIZE, v, 2);
		if (!e) {
			vfGgttSize = (uint64_t)v[1] << 32 | v[0];
			LOG("VF self-config: GGTT size 0x%llx", (unsigned long long)vfGgttSize);
		} else {
			LOG("VF self-config: GGTT size -> %d", e);
		}
		uint32_t sg = 0;
		const int se = vfQueryKLV(KLV_GLOBAL_SCHED_GROUPS, &sg, 1);
		if (!se) {
			vfSchedGroups = (int32_t)sg;
			LOG("VF self-config: sched groups %s", sg ? "enabled" : "disabled");
		} else {
			LOG("VF self-config: sched groups -> %d", se);
		}
		if (vfGmdid) vfApplyIpVersion(vfGmdid);
		vfGgttPlan();
		vfSubmissionPlan();
	}
	if (level >= 3) {
		err = vfQueryRuntimeMmio();
		if (err) LOG("VF bring-up: runtime register query returned %d (non-fatal)", err);
	}
	bool ctUp = false;
	if (level >= 4) {
		// The CT slot is one of our fixed GGTT offsets; relay-map it only when the VF's window covers it. The
		// offsets are VF-relative (the relay's OFFSET field is relative to the VF's GGTT region), so only the
		// window size limits them - the absolute address is vfGgttStart + offset.
		const uint64_t ctEnd = (uint64_t)ctG + 0x2000 + (uint64_t)kG2hDwords * 4;
		if (!vfGgttSize) {
			LOG("VF bring-up: no GGTT window from the PF, CT relay skipped");
			firstErr = ENXIO;
		} else if (ctEnd > vfGgttSize) {
			LOG("VF bring-up: CT slot 0x%x..0x%llx outside the VF GGTT window (%llu MB), CT relay skipped", ctG,
				(unsigned long long)ctEnd, (unsigned long long)(vfGgttSize >> 20));
			firstErr = ENXIO;
		} else {
			err = ctSetup(0);
			if (err) {
				LOG("VF bring-up: CT setup failed (%d)", err);
				firstErr = err;
			} else {
				err = vfCtRelayHandshake();
				if (err) {
					LOG("VF bring-up: CT relay handshake failed (%d)", err);
					firstErr = err;
				} else ctUp = true;
			}
		}
	}
	if (ctUp && gVfSemIntr) vfSemIntrApply();
	if (level >= 5) {
		// MSI, the source the PF bring-up installs (irqInit), then the GT interrupt enables. A VF has MSI only
		// (no MSI-X capability); writes to registers the PF did not assign to it are dropped by the VF MMIO gate.
		if (!ctUp) {
			LOG("VF bring-up: CT not up, the MSI step is left for a later run");
			if (!firstErr) firstErr = ENXIO;
		} else if (!irqInit()) {
			LOG("VF bring-up: no MSI interrupt found (irqInit failed)");
			if (!firstErr) firstErr = ENXIO;
		} else {
			irqGtEnable();
			LOG("VF bring-up: MSI source enabled, GT interrupt enables written");
		}
	}
	if (level >= 6) {
		if (firstErr) {
			LOG("VF bring-up: device init skipped after failure (%d)", firstErr);
		} else {
			const int derr = vfDeviceInit();
			LOG("VF bring-up: device init -> %d", derr);
			if (derr) firstErr = derr;
		}
	}
	// The overlay in action: these come from the PF's runtime list, not MMIO (which reads zero here).
	LOG("VF register view: GMD_ID 0x%08x FUSE4 0x%08x EU 0x%08x geometry DSS 0x%08x compute DSS 0x%08x", rd(GMD_ID),
		rd(kXeFuse4), rd(XELP_EU_ENABLE), rd(XELP_GT_GEOMETRY_DSS_ENABLE), rd(XEHP_GT_COMPUTE_DSS_ENABLE));
	if (firstErr) {
		LOG("VF bring-up FAILED at level %d: %d", level, firstErr);
		return firstErr;
	}
	char line[256] = {};
	snprintf(line, sizeof(line), "GuC %u.%u.%u.%u, PF ABI %u.%u, GGTT 0x%llx+0x%llx, contexts %u, doorbells %u, tile 0x%x, GMD_ID 0x%08x, sched groups %d, paging %u",
		vfGucVersion >> 24, (vfGucVersion >> 16) & 0xff, (vfGucVersion >> 8) & 0xff, vfGucVersion & 0xff,
		vfPfVersion >> 16, vfPfVersion & 0xffff, (unsigned long long)vfGgttStart, (unsigned long long)vfGgttSize,
		vfNumCtxs, vfNumDbs, vfTileMask, vfGmdid, vfSchedGroups, vfPagingEngines);
	LOG("VF bring-up summary: %s", line);
	setProperty("IntelXeVfBringup", line);
	return 0;
}
// Read-only VF survey, in the order of xe_gt_sriov_vf_query_config: what the PF provisioned, as far as it is safe to
// read without the GuC relay. Every value is logged - on a VF most configuration lives behind the relay, not in
// MMIO, so the log says what was read and what still needs the relay.
void IntelXe::vfSurvey() {
	const uint32_t g = rd(GMD_ID), m = rd(MEDIA_GT_GSI_OFFSET + GMD_ID);
	LOG("VF survey: GMD_ID 0x%08x (graphics %u.%02u rev %u), media 0x%08x", g, g >> 22, (g >> 14) & 0xff, g & 0x3f, m);
	LOG("VF survey: GSMBASE 0x%08x%08x DSMBASE 0x%08x%08x", rd(GSMBASE + 4), rd(GSMBASE), rd(DSMBASE + 4), rd(DSMBASE));
	const uint32_t st = rd(GUC_STATUS), ws = rd(GUC_WOPCM_SIZE), wo = rd(DMA_GUC_WOPCM_OFFSET);
	LOG("VF survey: GUC_STATUS 0x%08x WOPCM size 0x%08x offset 0x%08x", st, ws, wo);
	const uint32_t s0 = rd(PCODE_SCRATCH0);
	LOG("VF survey: PCODE_SCRATCH0 0x%08x (boot status %u), GU_CNTL 0x%08x", s0, (s0 >> 1) & 7, rd(GU_CNTL));
	// Does the VF expose the GSM/GGTT window the PTE writes go through (ggttMap uses BAR0 + 0x800000)?
	// A read is safe; this decides whether the direct PTE path could ever work here or the relay is mandatory.
	{
		const IOPhysicalLength len = bar0->getLength();
		LOG("VF survey: BAR0 length 0x%llx - GSM window at +0x800000 %s", (unsigned long long)len,
			len >= 0x800010 ? "present" : "NOT mapped");
		if (len >= 0x800010) {
			volatile uint64_t *gsm = reinterpret_cast<volatile uint64_t *>(reinterpret_cast<uint8_t *>(bar0->getVirtualAddress()) + 0x800000);
			LOG("VF survey: GGTT PTE[0] 0x%016llx PTE[1] 0x%016llx", gsm[0], gsm[1]);
		}
	}
	// Everything the PF provisions comes back through the relay (docs/design/DESIGN-vf-port.md): run as much of
	// the bring-up as asked for. The sysctl lets each level be tried after boot without rebooting (this path never
	// starts the service, so debug.intelxe is the only trigger).
	int relay = 0;
	int mm = 0;
	if (intelxeBootArg("IntelXe", "intelxe_media_memirq", &mm, sizeof mm)) {
		gVfMediaMemirqBoot = true;   // the boot-arg exposes the knob; its value is the initial setting (default 0)
		gVfMediaMemirq = mm ? 1 : 0;
		LOG("VF memirq: intelxe_media_memirq=%d%s", gVfMediaMemirq,
			gVfMediaMemirq ? " (media GuC source/status KLVs at its CT setup)" : " (media memirq off; knob exposed)");
	}
	// VF CTB memory: allocUC CPU mapping + PAT 2 UC on the GPU, like the memirq page. This VM's CPU/GuC memory path
	// does not keep the host- and GuC-written descriptor fields coherent in a WB line (0.1.97 clflush and 0.1.98
	// no-clflush both lost the media H2G tail under load); boot-arg intelxe_ct_uc=0 selects the WB path for A/B.
	int cu = 1;
	if (intelxeBootArg("IntelXe", "intelxe_ct_uc", &cu, sizeof cu)) cu = cu ? 1 : 0;
	gCtUc = cu;
	LOG("VF CTB: intelxe_ct_uc=%d (%s)", gCtUc,
		gCtUc ? "allocUC + GGTT PAT 2 (uncached, VF default)" : "WB alloc + PAT 3 (A/B path)");
	// Wa_22016122933 (media 13.00 shared memory WC CPU / PAT2 UC GPU): default on; intelxe_media_wa=0 selects the old
	// WB/PAT3 path for A/B at boot (the runtime knob is debug.intelxe.media_wa; new allocations take it).
	int mw = 1;
	if (intelxeBootArg("IntelXe", "intelxe_media_wa", &mw, sizeof mw)) mw = mw ? 1 : 0;
	gMediaWa = mw;
	LOG("media shared memory: intelxe_media_wa=%d (%s)", gMediaWa,
		gMediaWa ? "Wa_22016122933: CPU WC + GPU PAT 2 UC on media 13.00" : "old WB + PAT 3 (A/B path)");
	const bool relayArg = intelxeBootArg("IntelXe", "intelxe_vf_relay", &relay, sizeof relay);
	gVfDev = this;
	gVfLive = relayArg;   // the boot-arg present: the bring-up sysctls exist (the kill switch is its absence)
	if (!vfOidRegistered) {
		// The parent node too: the VF path returns before start() registers it, and a child under an
		// unregistered parent is invisible to sysctl.
		sysctl_register_oid(&sysctl__debug_intelxe);
		if (!gVfLive) {
			LOG("VF survey: intelxe_vf_relay is not set - read-only survey, the VF bring-up is disabled (boot intelxe_vf_relay=0 to enable it live)");
			return;
		}
		sysctl_register_oid(&sysctl__debug_intelxe_vf_relay);
		// The page-table A/B levers and the GGTT-batch test: without them a set fails silently (unknown oid) and the
		// matrix measures the baseline four times.
		sysctl_register_oid(&sysctl__debug_intelxe_pt_pat);
		sysctl_register_oid(&sysctl__debug_intelxe_pte_ae);
		sysctl_register_oid(&sysctl__debug_intelxe_bo_map);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_ggtt_batch);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_engregs);
		sysctl_register_oid(&sysctl__debug_intelxe_rpcs);
		sysctl_register_oid(&sysctl__debug_intelxe_ctx_prio);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_sem_intr);
		sysctl_register_oid(&sysctl__debug_intelxe_memirq);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_media);
		if (gVfMediaMemirqBoot) sysctl_register_oid(&sysctl__debug_intelxe_media_memirq);
		sysctl_register_oid(&sysctl__debug_intelxe_pdp_raw);
		sysctl_register_oid(&sysctl__debug_intelxe_ctx_mode);
		sysctl_register_oid(&sysctl__debug_intelxe_pdp_mode);
		sysctl_register_oid(&sysctl__debug_intelxe_ctx_restore);
		sysctl_register_oid(&sysctl__debug_intelxe_asid_write);
		sysctl_register_oid(&sysctl__debug_intelxe_force_restore);
		sysctl_register_oid(&sysctl__debug_intelxe_pt_root_level);
		sysctl_register_oid(&sysctl__debug_intelxe_batch_ggtt);
		sysctl_register_oid(&sysctl__debug_intelxe_pt_flush);
		sysctl_register_oid(&sysctl__debug_intelxe_golden_wait_ms);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_retry);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_retry_ms);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_guc_wait_ms);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_guc_busy_ms);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_reset_tries);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_reset_delay_ms);   // unregistered in vfSysctlUnregister: must be registered too
		sysctl_register_oid(&sysctl__debug_intelxe_vf_guc_retries);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_skip_reset);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_up_render_only);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_ggtt_ct);
		sysctl_register_oid(&sysctl__debug_intelxe_vf_ggtt_ct_stats);
		vfOidRegistered = true;
	}
	if (relay) {
		// NOT here: vfSurvey runs inside start(), before gDev is set (see gVfBootPending). start() enters
		// vfBootRun() on a thread call at the end of its VF path, exactly as the PF's bringUpAsync.
		gVfRelayLevel = relay;   // the deferred run reads it back (the sysctl handler writes it too)
		gVfBootPending = true;
		LOG("VF survey: intelxe_vf_relay=%d - the bring-up is deferred to after start() (vfBootRun)", relay);
	} else {
		LOG("VF survey: intelxe_vf_relay=0 - the bring-up sysctls are registered, nothing runs at boot (sudo sysctl debug.intelxe.vf_relay=1 runs it)");
	}
}

// A GT reset on a VF (xe_gt.c do_gt_reset + do_gt_restart under IS_SRIOV_VF): GDRST is PF-only and writes to it are
// dropped by the VF MMIO gate, so the reset goes through the PF's GuC: xe_gt_sriov_vf_reset -> VF2GUC_VF_RESET
// (vf_reset_guc_state), then the restart = vf_gt_restart -> xe_uc_sanitize_reset (xe_guc_reset on a VF ->
// xe_gt_sriov_vf_bootstrap: VF reset + version handshake), xe_guc_enable_communication (the CT self-config and enable)
// and xe_gt_sriov_vf_connect (the VF/PF relay handshake over the fresh CT). The VF-owned engine registers are written
// again as in firstBatchSetupOnly's VF branch. Without the VF reset the GuC keeps the old contexts registered and
// every re-registration after a reset fails (H2G 0x4502 -> error 0x101), so the GT reset loop never recovered
// (boot 14:47:45 on 2026-12-20). gDevLock held (gtReset, gpuResume).
int IntelXe::vfGtReset() {
	vfCtUp = false;   // the GuC reset drops the old CT: no invalidations until the new relay handshake
	int err = vfGucReset();
	if (err) { say("GT reset (VF): GuC VF reset failed (%d)\n", err); return err; }
	uint32_t v = 0;
	err = vfGucMatchVersion(&v);
	if (err) { say("GT reset (VF): GuC version match failed (%d)\n", err); return err; }
	// xe fails the restart if the PF's GuC version changed across the reset: the ABI the driver negotiated is gone.
	if (vfGucVersion && v != vfGucVersion) {
		say("GT reset (VF): GuC version changed after reset %u.%u.%u.%u -> %u.%u.%u.%u, refusing\n", vfGucVersion >> 24,
			(vfGucVersion >> 16) & 0xff, (vfGucVersion >> 8) & 0xff, vfGucVersion & 0xff, v >> 24, (v >> 16) & 0xff,
			(v >> 8) & 0xff, v & 0xff);
		return EPROTO;
	}
	vfGucVersion = v;
	err = ctSetup(0);
	if (err) { say("GT reset (VF): CT setup failed (%d)\n", err); return err; }
	err = vfCtRelayHandshake();
	if (err) { say("GT reset (VF): CT relay handshake failed (%d)\n", err); return err; }
	err = firstBatchSetupOnly();
	if (err) { say("GT reset (VF): engine setup failed (%d)\n", err); return err; }
	gucOptInFeatures();   // xe vf_uc_load_hw: after communication + connect, the CAT error type opt-in again
	if (gVfSemIntr) vfSemIntrApply();
	if (irqOn) irqGtEnable();
	tlbDone = tlbSeqno;
	xeTlbWordPublish();
	say("GT reset (VF): done (GuC VF reset, version %u.%u.%u.%u, CT relay and engines up)\n", v >> 24, (v >> 16) & 0xff,
		(v >> 8) & 0xff, v & 0xff);
	return 0;
}

// Whether intelxe_vf_relay boot-arg enabled the VF path. Every VF bring-up entry checks this: the compile-time
// absence of the boot-arg is the kill switch (bringUp() must not start the VF through a client ioctl).
bool vfLiveEnabled() { return gVfLive; }

// Whether start() has a deferred boot-arg bring-up to enter (read once, in its VF path).
bool vfBootPending() {
	return gVfBootPending;
}

// The deferred boot-arg bring-up (thread call entered by start): the same guarded run the sysctl does, so
// the boot run and a sysctl write never overlap.
void vfBootRun() {
	if (!gVfBootPending) return;
	gVfBootPending = false;
	if (!gVfDev) { LOG("VF bring-up (deferred from boot): no VF instance"); return; }
	// The same atomic claim the sysctl handler takes (OSCompareAndSwap, never a check-then-set): the boot
	// run and a sysctl write must never overlap.
	if (!OSCompareAndSwap(0, 1, &gVfRunning)) { LOG("VF bring-up (deferred from boot): another bring-up is running, skipped"); return; }
	const int level = gVfRelayLevel;
	const int err = gVfDev->vfRun(level);
	gVfRunning = 0;
	LOG("VF bring-up (deferred from boot): level %d -> %d", level, err);
}

// The public entry the debug.intelxe.vf_relay handler uses (vfRelayHandler above).
int IntelXe::vfRun(int level) {
	if (!gDevLock) return ENXIO;
	IOLockLock(gDevLock);
	const int err = vfBringup(level);
	IOLockUnlock(gDevLock);
	return err;
}

// stop(): the VF sysctl goes before its parent node (debug.intelxe), which start registered in the VF path too.
void vfSysctlUnregister() {
	gVfDev = nullptr;   // even when no VF OID was registered (the instance is going away)
	if (!vfOidRegistered) return;
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_skip_reset);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_up_render_only);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_ggtt_ct_stats);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_ggtt_ct);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_reset_delay_ms);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_guc_retries);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_reset_tries);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_guc_busy_ms);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_guc_wait_ms);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_retry_ms);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_retry);
	sysctl_unregister_oid(&sysctl__debug_intelxe_golden_wait_ms);
	sysctl_unregister_oid(&sysctl__debug_intelxe_pt_flush);
	sysctl_unregister_oid(&sysctl__debug_intelxe_batch_ggtt);
	sysctl_unregister_oid(&sysctl__debug_intelxe_pt_root_level);
	sysctl_unregister_oid(&sysctl__debug_intelxe_force_restore);
	sysctl_unregister_oid(&sysctl__debug_intelxe_asid_write);
	sysctl_unregister_oid(&sysctl__debug_intelxe_ctx_restore);
	sysctl_unregister_oid(&sysctl__debug_intelxe_pdp_mode);
	sysctl_unregister_oid(&sysctl__debug_intelxe_ctx_mode);
	sysctl_unregister_oid(&sysctl__debug_intelxe_pdp_raw);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_ggtt_batch);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_engregs);
	sysctl_unregister_oid(&sysctl__debug_intelxe_rpcs);
	sysctl_unregister_oid(&sysctl__debug_intelxe_ctx_prio);
	sysctl_unregister_oid(&sysctl__debug_intelxe_memirq);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_media);
	if (gVfMediaMemirqBoot) sysctl_unregister_oid(&sysctl__debug_intelxe_media_memirq);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_sem_intr);
	sysctl_unregister_oid(&sysctl__debug_intelxe_pte_ae);
	sysctl_unregister_oid(&sysctl__debug_intelxe_bo_map);
	sysctl_unregister_oid(&sysctl__debug_intelxe_pt_pat);
	sysctl_unregister_oid(&sysctl__debug_intelxe_vf_relay);
	vfOidRegistered = false;
	gVfDev = nullptr;
}
