// SPDX-License-Identifier: MIT
// waaudit (docs/design/DESIGN-wa-audit.md): the hardware workarounds the 4 Dec 2026 audit of Linux xe (v7.4 merge
// window, abf8c33; master 007722b8 checked) found missing on BMG (graphics 20.01, media 13.01), as pure functions so
// tests/waaudit_test.cpp can check them against Linux's tables and rules.
//
// debug.intelxe.wa_skip is a bitmask of the workarounds below to leave out (0 = all on, Linux's default). Boot-arg
// intelxe_wa_skip=N sets it at start. What a bit governs is read where Linux applies it: kXeWaSkipSvgState when the
// golden contexts are recorded (bring-up), kXeWaSkipWmtpLrc at each queue creation, kXeWaSkipL2VramSuspend at suspend.
//
// debug.intelxe.default_lrc (not a workaround, the mechanism Linux uses to carry the context workarounds): 1 = a new
// render queue's context image starts as a copy of the recorded golden render context (xe_lrc.c xe_lrc_ctx_init with
// gt->default_lrc[class]), restoring it on its first switch-in; 0 (default here) = as before, an empty image whose first
// switch-in skips the engine-state restore (CTX_CTRL_ENGINE_CTX_RESTORE_INHIBIT) and keeps what the previous context
// left in the engine. Boot-arg -intelxe_default_lrc starts it at 1.
#pragma once
#include <stdint.h>
#include <string.h>

enum : uint32_t {
	// Wa_14019789679 (xe_wa_oob.rules:35-36: GRAPHICS_VERSION(1255), GRAPHICS_VERSION_RANGE(1270, 2004)): the golden
	// render context is primed with the SVG 3DSTATE instructions (xe_gt.c emit_wa_job ->
	// xe_lrc.c xe_lrc_emit_hwe_state_instructions, xe_hpg_svg_state), so a context save writes their headers into the
	// image and a context created from it restores that state instead of inheriting the previous context's.
	kXeWaSkipSvgState = 1u << 0,
	// lrc_setup DISABLE_WMTP_ON_UNSUPPORTED_HW (xe_hw_engine.c:361-367: FUNC(xe_rtp_cfeg_wmtp_disabled), FOREACH_ENGINE):
	// on graphics >= 20 render/compute with XEHP_FUSE4 CFEG_WMTP_DISABLE (bit 20) set, CS_CHICKEN1(base) 0x580 GPGPU
	// preemption level = thread group, in the context image (LRI).
	kXeWaSkipWmtpLrc = 1u << 1,
	// Wa_16023588340's suspend half (xe_gt.c xe_gt_disable_host_l2_vram, from xe_gt_suspend after xe_uc_suspend):
	// XE2_GAMREQSTRM_CTRL 0x4194 CG_DIS_CNTLBUS (bit 6) cleared on the primary GT before system sleep; the resume sets it
	// again with the rest of the workaround (as bring-up). Read at each suspend.
	kXeWaSkipL2VramSuspend = 1u << 2,
	kXeWaSkipAll = kXeWaSkipSvgState | kXeWaSkipWmtpLrc | kXeWaSkipL2VramSuspend,
};

// xe_rtp.c rule_match_item, for the rules the driver evaluates (standalone media: GRAPHICS_* items match on the primary
// GT only, MEDIA_* on the media GT only).
struct XeRtpIp { uint32_t gfx, media; bool mediaGt; };
static inline bool xeRtpGfx(const XeRtpIp &ip, uint32_t lo, uint32_t hi) { return !ip.mediaGt && ip.gfx >= lo && ip.gfx <= hi; }
static inline bool xeRtpMedia(const XeRtpIp &ip, uint32_t lo, uint32_t hi) { return ip.mediaGt && ip.media >= lo && ip.media <= hi; }

// Wa_14019789679: GRAPHICS_VERSION(1255) / GRAPHICS_VERSION_RANGE(1270, 2004); xe_lrc.c:2576 adds class == RENDER
static inline bool xeWa14019789679(const XeRtpIp &ip, uint16_t drmClass) {
	return (xeRtpGfx(ip, 1255, 1255) || xeRtpGfx(ip, 1270, 2004)) && drmClass == 0;
}
// xe_rtp_cfeg_wmtp_disabled (xe_hw_engine.c:326-338): GRAPHICS_VER >= 20, render or compute, XEHP_FUSE4 bit 20
static inline bool xeWmtpLrc(const XeRtpIp &ip, uint16_t drmClass, uint32_t fuse4) {
	return !ip.mediaGt && ip.gfx >= 2000 && (drmClass == 0 || drmClass == 4) && (fuse4 >> 20 & 1);
}
// Wa_16023588340: GRAPHICS_VERSION(2001), FUNC(xe_rtp_match_not_sriov_vf) (xe_wa_oob.rules:34); a VF never here
static inline bool xeWa16023588340(const XeRtpIp &ip) { return xeRtpGfx(ip, 2001, 2001); }
static constexpr uint32_t kXeGamreqstrmCtrl = 0x4194, kXeCgDisCntlbus = 1u << 6;   // XE2_GAMREQSTRM_CTRL, CG_DIS_CNTLBUS
// CS_CHICKEN1(base) (regs/xe_engine_regs.h:212-217, masked): PREEMPT_GPGPU_LEVEL_MASK 2:1 -> THREAD_GROUP_LEVEL (0, 1).
// emit_wa_job's LRI of a masked entry: clr_bits << 16 | set_bits.
static constexpr uint32_t kXeCsChicken1 = 0x580, kXeCsChicken1WmtpVal = 0x6u << 16 | 0x2u;

// instructions/xe_gfxpipe_commands.h GFXPIPE_3D_CMD(opcode, subopcode): XE_INSTR_GFXPIPE (3 << 29) | PIPELINE_3D (3 << 27)
static constexpr uint32_t xeGfx3d(uint32_t op, uint32_t sub) { return 3u << 29 | 3u << 27 | op << 24 | sub << 16; }
struct XeSvgInstr { uint32_t instr; uint16_t numDw; };
// xe_lrc.c xe_hpg_svg_state, in its order
static constexpr XeSvgInstr kXeHpgSvgState[] = {
	{xeGfx3d(0, 0x15), 11},   // 3DSTATE_CONSTANT_VS
	{xeGfx3d(0, 0x19), 11},   // 3DSTATE_CONSTANT_HS
	{xeGfx3d(0, 0x1A), 11},   // 3DSTATE_CONSTANT_DS
	{xeGfx3d(0, 0x16), 11},   // 3DSTATE_CONSTANT_GS
	{xeGfx3d(0, 0x09), 69},   // 3DSTATE_VERTEX_ELEMENTS
	{xeGfx3d(0, 0x55), 5},    // 3DSTATE_VF_COMPONENT_PACKING
	{xeGfx3d(0, 0x4A), 2},    // 3DSTATE_VF_SGVS
	{xeGfx3d(0, 0x56), 3},    // 3DSTATE_VF_SGVS_2
	{xeGfx3d(0, 0x10), 9},    // 3DSTATE_VS
	{xeGfx3d(0, 0x26), 2},    // 3DSTATE_BINDING_TABLE_POINTERS_VS
	{xeGfx3d(0, 0x2B), 2},    // 3DSTATE_SAMPLER_STATE_POINTERS_VS
	{xeGfx3d(0, 0x58), 3},    // 3DSTATE_URB_ALLOC_VS
	{xeGfx3d(0, 0x1E), 5},    // 3DSTATE_STREAMOUT
	{xeGfx3d(0, 0x60), 8},    // 3DSTATE_SO_BUFFER_INDEX_0
	{xeGfx3d(0, 0x61), 8},    // 3DSTATE_SO_BUFFER_INDEX_1
	{xeGfx3d(0, 0x62), 8},    // 3DSTATE_SO_BUFFER_INDEX_2
	{xeGfx3d(0, 0x63), 8},    // 3DSTATE_SO_BUFFER_INDEX_3
	{xeGfx3d(0, 0x12), 4},    // 3DSTATE_CLIP
	{xeGfx3d(0, 0x6C), 6},    // 3DSTATE_PRIMITIVE_REPLICATION
	{xeGfx3d(0, 0x81), 2},    // 3DSTATE_CLIP_MESH
	{xeGfx3d(0, 0x13), 4},    // 3DSTATE_SF
	{xeGfx3d(0, 0x0F), 2},    // 3DSTATE_SCISSOR_STATE_POINTERS
	{xeGfx3d(0, 0x21), 2},    // 3DSTATE_VIEWPORT_STATE_POINTERS_SF_CLIP
	{xeGfx3d(0, 0x50), 5},    // 3DSTATE_RASTER
	{xeGfx3d(0, 0x6E), 4},    // 3DSTATE_TBIMR_TILE_PASS_INFO
	{xeGfx3d(0, 0x52), 6},    // 3DSTATE_WM_HZ_OP
	{xeGfx3d(0, 0x0D), 2},    // 3DSTATE_MULTISAMPLE
	{xeGfx3d(0, 0x1B), 9},    // 3DSTATE_HS
	{xeGfx3d(0, 0x27), 2},    // 3DSTATE_BINDING_TABLE_POINTERS_HS
	{xeGfx3d(0, 0x2C), 2},    // 3DSTATE_SAMPLER_STATE_POINTERS_HS
	{xeGfx3d(0, 0x59), 3},    // 3DSTATE_URB_ALLOC_HS
	{xeGfx3d(0, 0x7C), 3},    // 3DSTATE_TASK_CONTROL
	{xeGfx3d(0, 0x7D), 7},    // 3DSTATE_TASK_SHADER
	{xeGfx3d(0, 0x7E), 10},   // 3DSTATE_TASK_SHADER_DATA
	{xeGfx3d(0, 0x80), 3},    // 3DSTATE_URB_ALLOC_TASK
	{xeGfx3d(0, 0x1C), 5},    // 3DSTATE_TE
	{xeGfx3d(0, 0x79), 2},    // 3DSTATE_TASK_REDISTRIB
	{xeGfx3d(0, 0x1D), 11},   // 3DSTATE_DS
	{xeGfx3d(0, 0x28), 2},    // 3DSTATE_BINDING_TABLE_POINTERS_DS
	{xeGfx3d(0, 0x2D), 2},    // 3DSTATE_SAMPLER_STATE_POINTERS_DS
	{xeGfx3d(0, 0x5A), 3},    // 3DSTATE_URB_ALLOC_DS
	{xeGfx3d(0, 0x11), 10},   // 3DSTATE_GS
	{xeGfx3d(0, 0x29), 2},    // 3DSTATE_BINDING_TABLE_POINTERS_GS
	{xeGfx3d(0, 0x2E), 2},    // 3DSTATE_SAMPLER_STATE_POINTERS_GS
	{xeGfx3d(0, 0x5B), 3},    // 3DSTATE_URB_ALLOC_GS
	{xeGfx3d(0, 0x77), 3},    // 3DSTATE_MESH_CONTROL
	{xeGfx3d(0, 0x7B), 10},   // 3DSTATE_MESH_SHADER_DATA
	{xeGfx3d(0, 0x7F), 3},    // 3DSTATE_URB_ALLOC_MESH
	{xeGfx3d(0, 0x7A), 8},    // 3DSTATE_MESH_SHADER
	{xeGfx3d(1, 0x00), 4},    // 3DSTATE_DRAWING_RECTANGLE (non-pipelined); _FAST on graphics >= 20
};
static constexpr uint32_t kXeSvgCount = sizeof kXeHpgSvgState / sizeof kXeHpgSvgState[0];
static constexpr uint32_t xeSvgStateDwords() {
	uint32_t n = 0;
	for (uint32_t i = 0; i < kXeSvgCount; i++) n += kXeHpgSvgState[i].numDw;
	return n;
}

// xe_lrc_emit_hwe_state_instructions (xe_lrc.c:2549-2614) for a render engine: each instruction's header with its
// length field (num_dw - 2; none of these is PIPELINE_SINGLE_DW) and num_dw - 1 payload dwords. Linux leaves the payload
// as the batch buffer had it; here it is zero. 3DSTATE_DRAWING_RECTANGLE becomes 3DSTATE_DRAWING_RECTANGLE_FAST
// (GFXPIPE_3D_CMD(0, 0)) on graphics >= 20. Returns the dwords written, 0 if they do not fit in room.
static inline uint32_t xeSvgStateEmit(uint32_t *cs, uint32_t room, uint32_t gfx) {
	if (room < xeSvgStateDwords()) return 0;
	uint32_t n = 0;
	for (uint32_t i = 0; i < kXeSvgCount; i++) {
		uint32_t instr = kXeHpgSvgState[i].instr;
		const uint16_t numDw = kXeHpgSvgState[i].numDw;
		if (gfx >= 2000 && instr == xeGfx3d(1, 0)) instr = xeGfx3d(0, 0);
		cs[n] = instr | (uint32_t)(numDw - 2);
		memset(cs + n + 1, 0, (numDw - 1) * sizeof(uint32_t));
		n += numDw;
	}
	return n;
}

// debug.intelxe.default_lrc: a render context image made from the golden one (regs = its context register state, the
// dword after the PPHWSP). xe_lrc_ctx_init copies default_lrc minus the PPHWSP (zeroed) and then rewrites the ring
// registers, the PPGTT, the ASID, CTX_TIMESTAMP(_UDW) = 0 and CTX_BB_PER_CTX_PTR (its own WA BB); the caller does the
// ring, PPGTT and ASID as for an empty image. Here also: RING_HEAD 0 (this driver starts a ring at 0), no per-context
// or indirect BB (none is used), and CONTEXT_CONTROL with the restore enabled (Linux keeps the value the hardware saved
// in the golden image; written here so the first switch-in restores the golden state whatever that value was).
// Indices: regs/xe_lrc_layout.h.
enum : uint32_t {
	kXeCtxContextControl = 0x02 + 1, kXeCtxRingHead = 0x04 + 1, kXeCtxBbPerCtxPtr = 0x12 + 1, kXeCtxCsIndirectCtx = 0x14 + 1,
	kXeCtxTimestamp = 0x22 + 1, kXeCtxTimestampUdw = 0x24 + 1,
};
// CTX_CTRL_INHIBIT_SYN_CTX_SWITCH (bit 3) enabled, CTX_CTRL_ENGINE_CTX_RESTORE_INHIBIT (bit 0) disabled (masked).
// regs/xe_engine_regs.h: CTX_CTRL_INHIBIT_SYN_CTX_SWITCH REG_BIT(3), CTX_CTRL_ENGINE_CTX_RESTORE_INHIBIT REG_BIT(0).
// catnight fix: waaudit c8b906a had the two bit numbers swapped (value bit 0 = RESTORE_INHIBIT set, bit 3 cleared), so a
// context copied from the golden image still skipped the restore at its first switch-in and ran without
// INHIBIT_SYN_CTX_SWITCH, which Linux always sets (set_context_control; a default-LRC copy keeps the saved value).
static constexpr uint32_t kXeCtxCtrlRestoreInhibit = 1u << 0, kXeCtxCtrlInhibitSyn = 1u << 3;
static constexpr uint32_t kXeCtxCtrlFromDefault = (kXeCtxCtrlInhibitSyn | kXeCtxCtrlRestoreInhibit) << 16 | kXeCtxCtrlInhibitSyn;
// set_context_control for an empty image (both enabled)
static constexpr uint32_t kXeCtxCtrlEmpty = (1u << 3 | 1u) << 16 | (1u << 3 | 1u);
static inline void xeLrcFromDefault(uint32_t *regs, bool has64bitTimestamp = true) {
	regs[kXeCtxContextControl] = kXeCtxCtrlFromDefault;
	regs[kXeCtxRingHead] = 0;
	regs[kXeCtxBbPerCtxPtr] = 0;
	regs[kXeCtxCsIndirectCtx] = 0;
	regs[kXeCtxTimestamp] = 0;
	if (has64bitTimestamp) regs[kXeCtxTimestampUdw] = 0;   // xe has_64bit_timestamp is Xe2-only
}
