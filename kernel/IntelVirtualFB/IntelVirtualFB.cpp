// IntelVirtualFB: framebuffer for the built-in panel of laptops whose panel is wired to an Intel GPU macOS has no driver for
// (display versions 12-20: Tiger Lake, Rocket Lake, Alder Lake, Raptor Lake, Meteor Lake, Arrow Lake, Lunar Lake).
//
// Phase 1 takes over the mode the firmware already lit: it finds the pipe whose primary plane is scanning out, checks
// that the plane is linear 32-bit XRGB, and publishes that surface (through the graphics aperture, BAR2 + the plane's GGTT
// offset) as an IOFramebuffer with the panel's real size and refresh. Nothing is written to the display engine, so a
// laptop it does not understand keeps exactly the screen it had: start() fails, every reason is logged, and the firmware
// framebuffer (IONDRVFramebuffer) takes the device as before.
//
// Register layout: Linux i915/xe display headers (MIT). Plane 1 of pipe P: PLANE_CTL 0x70180 + P*0x1000, STRIDE +0x08,
// SIZE +0x10, SURF +0x1C. Transcoder T timings at 0x60000 + T*0x1000, TRANSCONF at 0x70008 + P*0x1000, PIPESRC 0x6001C.

#include <IOKit/IOLib.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/graphics/IOFramebuffer.h>
#include <libkern/OSAtomic.h>
#include "nvrm_vram_abi.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/thread_call.h>
#include <sys/sysctl.h>

#define IFBLOG(fmt, ...) IOLog("IntelVirtualFB: " fmt "\n", ##__VA_ARGS__)

// Boot guard, as NVRM's nvrm_off.h: each start counts in NVRAM, WindowServer going active clears it, two counted
// starts in a row turn the driver off so the firmware framebuffer gives the next boot a desktop.
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSData.h>
#define NMIFB_GUARD_VAR "nmintelfb-starts"
static unsigned nmifbGuardStarts(IORegistryEntry *o)
{
    OSObject *v = o->copyProperty(NMIFB_GUARD_VAR); OSData *d = OSDynamicCast(OSData, v);
    unsigned n = (d && d->getLength() >= 1) ? *(const unsigned char *)d->getBytesNoCopy() : 0;
    if (v) v->release();
    return n;
}
static bool nmifbGuardTripped()
{
    IORegistryEntry *o = IORegistryEntry::fromPath("/options", gIODTPlane); if (!o) return false;
    bool t = nmifbGuardStarts(o) >= 2; o->release(); return t;
}
static void nmifbGuardCount()
{
    IORegistryEntry *o = IORegistryEntry::fromPath("/options", gIODTPlane); if (!o) return;
    unsigned char n = (unsigned char)(nmifbGuardStarts(o) + 1);
    if (OSData *d = OSData::withBytes(&n, 1)) { if (o->setProperty(NMIFB_GUARD_VAR, d)) IFBLOG("boot guard: start %u without WindowServer so far (off after 2)", n); d->release(); }
    o->release();
}
// Step breadcrumb (I-090: a hang that left no log): each stage writes "nmintelfb-step" and syncs NVRAM at once, so the
// next boot reads the last stage reached with `nvram nmintelfb-step`. Boot-arg nmintelfbstop=N declines at stage N.
#include <IOKit/IONVRAM.h>
// The inert switch: -nmintelfboff (documented) or the shared -intelgpuoff. Every entry (loader, probe, attach, start)
// asks this BEFORE any service, buffer, NVRAM or device work, so a boot with it runs none of this driver.
static bool nmifbOff()
{
    return PE_parse_boot_argn("-nmintelfboff", nullptr, 0) || PE_parse_boot_argn("-intelgpuoff", nullptr, 0);
}
static bool nmifbStep(unsigned n, const char *tag)
{
    char b[64]; snprintf(b, sizeof b, "%u %s", n, tag);
    IFBLOG("step %s", b);
    // The NVRAM marker is for the early bring-up steps, where a silent hang leaves no log. From step 10 on (power
    // transitions, WindowServer) the log already holds the line, and the IODTNVRAM sync in the power-management
    // callout panicked (2026-12-19, at power-on: CR2 0x40000f in a vtable call out of nmifbStep), so it is not
    // written there.
    if (n < 10) {
        if (IORegistryEntry *o = IORegistryEntry::fromPath("/options", gIODTPlane)) {
            static bool kept;   // the boot after a hang overwrites the marker, so the old one moves to -prev first
            if (!kept) { kept = true; if (OSObject *old = o->copyProperty("nmintelfb-step")) { o->setProperty("nmintelfb-step-prev", old); old->release(); } }
            if (OSData *d = OSData::withBytes(b, (unsigned)strlen(b))) { o->setProperty("nmintelfb-step", d); d->release(); }
            if (IODTNVRAM *nv = OSDynamicCast(IODTNVRAM, o)) nv->sync();
            o->release();
        }
    }
    unsigned stop = 0;
    if (PE_parse_boot_argn("nmintelfbstop", &stop, sizeof stop) && stop == n) { IFBLOG("stopping at step %u by boot-arg", n); return true; }
    return false;
}
static void nmifbGuardClear()
{
    static bool done; if (done) return; done = true;
    IORegistryEntry *o = IORegistryEntry::fromPath("/options", gIODTPlane); if (!o) return;
    o->removeProperty(NMIFB_GUARD_VAR); o->release(); IFBLOG("boot guard cleared: WindowServer is active on the panel");
}

// The kext entry points: _start/_stop come from libkmod (it runs the C++ static constructors, which register the
// OSMetaClasses - defining _start here instead skips them and every class lookup fails), and it calls _realmain /
// _antimain. kmod_info itself is in IntelVirtualFB_kmod_info.c.
#include <mach/kmod.h>
extern "C" kern_return_t IntelVirtualFB_start(kmod_info_t *ki, void *d);
extern "C" kern_return_t IntelVirtualFB_stop(kmod_info_t *ki, void *d);
extern "C" kern_return_t IntelVirtualFB_start(kmod_info_t *ki, void *d) { return KERN_SUCCESS; }
extern "C" kern_return_t IntelVirtualFB_stop(kmod_info_t *ki, void *d)  { return KERN_SUCCESS; }
extern "C" __attribute__((visibility("default"))) kmod_start_func_t *_realmain = IntelVirtualFB_start;
extern "C" __attribute__((visibility("default"))) kmod_stop_func_t *_antimain = IntelVirtualFB_stop;

namespace {
// display version by PCI device ID, from Linux include/drm/intel/pciids.h (MIT); 0 = not ours
struct Id { uint16_t id; uint8_t ver; };
const Id kIds[] = {
#include "display_ids.inc"
};

uint8_t displayVersion(uint16_t dev)
{
    for (const Id &e : kIds) if (e.id == dev) return e.ver;
    return 0;
}

// Integer square root (Newton-free restoring method; no libm in the kext); used for per-mode physical size.
static uint32_t isqrt64(uint64_t v)
{
    uint64_t x = 0, bit = 1ull << 62;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= x + bit) { v -= x + bit; x = (x >> 1) + bit; }
        else x >>= 1;
        bit >>= 2;
    }
    return (uint32_t)x;
}

constexpr uint32_t PLANE_CTL(int p)    { return 0x70180u + (uint32_t)p * 0x1000u; }
constexpr uint32_t PLANE_STRIDE(int p) { return 0x70188u + (uint32_t)p * 0x1000u; }
constexpr uint32_t PLANE_SIZE(int p)   { return 0x70190u + (uint32_t)p * 0x1000u; }
constexpr uint32_t PLANE_SURF(int p)   { return 0x7019Cu + (uint32_t)p * 0x1000u; }
constexpr uint32_t TRANSCONF(int p)    { return 0x70008u + (uint32_t)p * 0x1000u; }
constexpr uint32_t HTOTAL(int t)       { return 0x60000u + (uint32_t)t * 0x1000u; }
constexpr uint32_t VTOTAL(int t)       { return 0x6000Cu + (uint32_t)t * 0x1000u; }
constexpr uint32_t HBLANK(int t)       { return 0x60004u + (uint32_t)t * 0x1000u; }
constexpr uint32_t HSYNC(int t)        { return 0x60008u + (uint32_t)t * 0x1000u; }
constexpr uint32_t VBLANK(int t)       { return 0x60010u + (uint32_t)t * 0x1000u; }
constexpr uint32_t VSYNC(int t)        { return 0x60014u + (uint32_t)t * 0x1000u; }
// one count per vblank (Linux PIPE_FRMCOUNT_G4X, 0x70040 + pipe): counting it is how the real refresh is known without
// reading the PLL and M/N values back
constexpr uint32_t FRMCOUNT(int p)     { return 0x70040u + (uint32_t)p * 0x1000u; }

// PLANE_CTL (display 11+): enable bit 31, format bits 27:23 (8 = XRGB 8:8:8:8, Linux PLANE_CTL_FORMAT_XRGB_8888 on
// ICL+), tiling bits 12:10 (0 = linear)
constexpr uint32_t kEnable = 1u << 31;
// the two power states NVRMFB registers: off, and on + usable
IOPMPowerState kPowerStates[2] = {
    { kIOPMPowerStateVersion1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { kIOPMPowerStateVersion1, kIOPMDeviceUsable, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 },
};
constexpr uint32_t fmtOf(uint32_t ctl)  { return (ctl >> 23) & 0x1F; }
constexpr uint32_t tileOf(uint32_t ctl) { return (ctl >> 10) & 0x7; }
}

class IntelVirtualFB;
class IntelVirtualFBAccelShim;
static bool nmintelfbAttachAccelShim(IntelVirtualFB *fb);
static void nmintelfbDetachAccelShim(IntelVirtualFB *fb);
static void nmintelfbShimModeChanged(IntelVirtualFBAccelShim *shim);
#ifdef NMINTELFB_VIRTUAL
static int gNmifbBuiltin = 0;   // kConnectionFlags: 0 = external (1x default), 1 = built-in (HiDPI default)
static int gNmifbModes = 11;    // modes exposed to WindowServer (1..11 of kVfModes; nmintelfb_modes boot-arg)
#endif

class IntelVirtualFB : public IOFramebuffer {
    OSDeclareDefaultStructors(IntelVirtualFB)
    IOPCIDevice *fPCI = nullptr;
    IOMemoryMap *fMMIO = nullptr;
    IOMemoryMap *fSurfMap = nullptr;   // write-combined CPU view of the scan-out surface (NVIDIA frames land here)
    // WindowServer paces an accelerated display on its VBL interrupt: the NVIDIA display pipe completes each frame on it.
    // Without one the first frame never completed and WindowServer stalled every display (in testing, the
    // virtual panel froze the Mac). A 60 Hz timer is the VBL, as NVRMFB's fallback is.
    struct Irq { IOFBInterruptProc proc = nullptr; OSObject *target = nullptr; void *ref = nullptr; };
    Irq fVbl, fConnect;
    thread_call_t fVblTimer = nullptr;
    uint64_t fVblNext = 0, fVblCalls = 0;
    volatile bool fStopping = false;
    static void vblFire(thread_call_param_t p0, thread_call_param_t) {
        IntelVirtualFB *me = (IntelVirtualFB *)p0;
        if (me->fStopping) return;
        if (me->fVbl.proc) { me->fVbl.proc(me->fVbl.target, me->fVbl.ref); me->fVblCalls++; }
        uint64_t period; nanoseconds_to_absolutetime(me->fFrameNs, &period);
        uint64_t now = mach_absolute_time();
        me->fVblNext = (me->fVblNext && me->fVblNext + period > now) ? me->fVblNext + period : now + period;
        thread_call_enter_delayed(me->fVblTimer, me->fVblNext);
    }
    void armVbl() {
        fVblTimer = thread_call_allocate(vblFire, this);
        if (fVblTimer) { uint64_t d; clock_interval_to_deadline((uint32_t)(fFrameNs / 1000), kMicrosecondScale, &d); fVblNext = d; thread_call_enter_delayed(fVblTimer, d); }
        IFBLOG("vbl timer %s", fVblTimer ? "armed (60 Hz)" : "ALLOCATE FAILED");
    }
#ifdef NMINTELFB_VIRTUAL
    IOBufferMemoryDescriptor *fVBuf = nullptr;
    bool fContiguous = false; /* vf190 */
    OSData *fEDID = nullptr;   // synthesized EDID (IODisplayEDID property + getDDCBlock)
    IOTimerEventSource *fTimer = nullptr;
    unsigned fSamples = 0;
    bool fPmRegistered = false; /* review vf184 */
    IntelVirtualFBAccelShim *fAccelShim = nullptr; /* vf185 */
    IOLock *fModeLock = nullptr;   // review 6.3: synchronises mode fields with shim flush/invalidate
    // 64 pixels across the buffer: how many are non-black and how many differ from the first, published in the registry
public:
    // 64 pixels across the buffer, read on demand through sysctl debug.nmintelfb_sample (the registry property the
    // timer set never showed up)
    void sampleInto(char *b, size_t n) {
        if (!fSurfMap) { snprintf(b, n, "no surface"); return; }
        const volatile uint32_t *px = (const volatile uint32_t *)fSurfMap->getVirtualAddress();
        unsigned nz = 0, varied = 0; uint32_t first = px[0] & 0xFFFFFF;
        for (unsigned i = 0; i < 8; i++) for (unsigned j = 0; j < 8; j++) {
            uint32_t v = px[(fHeight * (2 * i + 1) / 16) * (fRowBytes / 4) + fWidth * (2 * j + 1) / 16] & 0xFFFFFF;
            if (v) nz++; if (v != first) varied++; }
        snprintf(b, n, "sample %u: nonzero %u/64 varied %u/64 first 0x%06x", ++fSamples, nz, varied, first);
    }
    void sample() { char b[96]; sampleInto(b, sizeof b); setProperty("IntelVirtualFBSample", b); }
    /* vf185: accessors for the ported IOAccelerator shim */
    uint32_t getDisplayWidth() const { if (fModeLock) IOLockLock(fModeLock); uint32_t v = fWidth; if (fModeLock) IOLockUnlock(fModeLock); return v; }
    uint32_t getDisplayHeight() const { if (fModeLock) IOLockLock(fModeLock); uint32_t v = fHeight; if (fModeLock) IOLockUnlock(fModeLock); return v; }
    uint32_t getFBStride() const { if (fModeLock) IOLockLock(fModeLock); uint32_t v = fRowBytes / 4; if (fModeLock) IOLockUnlock(fModeLock); return v; }
    IOBufferMemoryDescriptor *getVirtualSurface() const { return fVBuf; }
    IOByteCount getVirtualSurfaceSize() const { return fVBuf ? fVBuf->getLength() : 0; }
    // review 6.3: one consistent geometry snapshot for shim flush/invalidate
    void getModeSnapshot(uint32_t *w, uint32_t *h, uint32_t *stride, IOBufferMemoryDescriptor **buf, IOByteCount *len) const {
        if (fModeLock) IOLockLock(fModeLock);
        if (w) *w = fWidth; if (h) *h = fHeight; if (stride) *stride = fRowBytes / 4;
        if (buf) *buf = fVBuf; if (len) *len = fVBuf ? fVBuf->getLength() : 0;
        if (fModeLock) IOLockUnlock(fModeLock);
    }
    /* <wtl> present counter: bumped once per thin-flush present */
    volatile uint64_t fFlips = 0;
    void noteFlip() { __sync_fetch_and_add(&fFlips, 1); }
    uint64_t getFlipCount() const {
        /* <wtl> max of shim thin-flush bumps and XeGfxAccel's published present
         * count (modern IOPresentment copy path lands frames without the shim). </wtl> */
        uint64_t v = fFlips;
        OSObject *o = const_cast<IntelVirtualFB *>(this)->copyProperty("WTLFlipCount");
        OSNumber *num = OSDynamicCast(OSNumber, o);
        if (num && num->unsigned64BitValue() > v) v = num->unsigned64BitValue();
        OSSafeReleaseNULL(o);
        return v;
    }
    IntelVirtualFBAccelShim *getAccelShim() const { return fAccelShim; }
    void setAccelShim(IntelVirtualFBAccelShim *s) { fAccelShim = s; }
    virtual IOReturn newUserClient(task_t owningTask, void *securityToken, UInt32 type, IOUserClient **handler) override;
private:
#endif   // write-combined CPU view of the scan-out surface (NVIDIA frames land here)
    volatile uint8_t *fRegs = nullptr;
    IOPhysicalAddress fApertureBase = 0;
    IOPhysicalLength fApertureLen = 0;
    uint32_t fWidth = 0, fHeight = 0, fRowBytes = 0, fSurf = 0, fRefresh16 = 60 << 16;
    uint64_t fFrameNs = 16666667ull;   // vblank period; measured from the pipe's frame counter on real hardware
    // transcoder timing (active, total, sync start/end) for getTimingInfoForDisplayMode
    uint32_t fHT = 0, fVT = 0, fHSS = 0, fHSE = 0, fVSS = 0, fVSE = 0;
    uint64_t fPclk = 0;
    int fPipe = -1;
    uint8_t fVer = 0;

    uint32_t rd(uint32_t off) const { return *(volatile uint32_t *)(fRegs + off); }
    bool adoptFirmwareMode();
    // nmintelfbcache=1 write-combined, 2 cache-inhibited, else IOKit's default for device memory
    void mapSurface() {
        unsigned c = 0; PE_parse_boot_argn("nmintelfbcache", &c, sizeof c);
        IOOptionBits mode = c == 1 ? kIOMapWriteCombineCache : c == 2 ? kIOMapInhibitCache : kIOMapDefaultCache;
        nmifbStep(8, c == 1 ? "map surface wc" : c == 2 ? "map surface uc" : "map surface default");
        if (IODeviceMemory *sm = IODeviceMemory::withRange(fApertureBase + fSurf, (IOPhysicalLength)fRowBytes * fHeight)) {
            fSurfMap = sm->map(mode); sm->release();
        }
        IFBLOG("surface map %s", fSurfMap ? "made" : "FAILED: NVIDIA rendering stays off for this panel");
        if (fSurfMap) nmifbStep(13, "surface mapped");
    }

public:
    IOService *probe(IOService *provider, SInt32 *score) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;

    IOReturn enableController() override {
#ifdef NMINTELFB_VIRTUAL
        /* vf198: vf193 PE_Video publish removed (research: the postOpen
         * memcpy is WhateverGreen's wrapFramebufferInit snapshot copy, not
         * stock initFB; publishing PE_Video cannot affect it and mutates
         * PE_state.video to a VA. Fixed properly via gfxrst=4 + open().) */
        /* vf184 (review): register PM only after open() created fController */
        if (!fPmRegistered) {
            fPmRegistered = true;
            registerPowerDriver(this, kPowerStates, 2);
        }
#endif
        return kIOReturnSuccess;
    }

    /* vf198 (R2, NVRMFB pattern): keep stock initFB from painting the boot
     * logo into our buffer. needsInit becomes 2 when IOFBNeedsRefresh is
     * false at postOpen, and initFB skips BootInitFB then. Set before and
     * after super::open (WindowServer re-reads the property ~0.3s later). */
    IOReturn open() override {
        setProperty(kIOFBNeedsRefreshKey, false);
        IOReturn r = IOFramebuffer::open();
        setProperty(kIOFBNeedsRefreshKey, false);
        return r;
    }
#ifdef NMINTELFB_VIRTUAL
    /* vf192 (review #2): false - the virtual panel is not the boot console
     * (.Display_boot is); claiming console makes the open path preserve the
     * boot console into this FB using the console base as a VA (postOpen
     * panics 210232/210846/211609). */
    bool isConsoleDevice() override { return false; }
#else
    bool isConsoleDevice() override { return true; }
#endif
    IODeviceMemory *getApertureRange(IOPixelAperture aperture) override;
    const char *getPixelFormats() override { return IO32BitDirectPixels "\0"; }
#ifdef NMINTELFB_VIRTUAL
    // Multi-resolution virtual panel: mode table (1 = default 1920x1080).
    // Panel buffer is allocated once at the largest mode; switching mode
    // only retargets fWidth/fHeight/fRowBytes/timing fields. The accel
    // copy path sizes frames from the WS-composited surface each
    // transaction, so reconfiguration stays coherent.
    struct VfModeInfo { uint32_t width, height, ht, vt, hss, hse, vss, vse; uint64_t pclk; uint32_t refresh; };
    static constexpr VfModeInfo kVfModes[] = {
        {},  // index 0 unused; mode IDs are 1-based
        { 1920, 1080, 2200, 1125, 2008, 2052, 1084, 1089, 148500000ull, 60 },
        { 1280, 720, 1650, 750, 1390, 1430, 725, 730, 74250000ull, 60 },
        { 1600, 900, 1800, 1000, 1680, 1712, 903, 908, 108000000ull, 60 },
        { 2560, 1440, 2720, 1481, 2648, 2680, 1443, 1448, 241500000ull, 60 },
        { 3840, 2160, 4400, 2250, 4136, 4176, 2165, 2170, 297000000ull, 30 },
        { 1024, 768, 1344, 806, 1048, 1184, 771, 777, 65000000ull, 60 },       // VESA DMT 1024x768@60
        { 1366, 768, 1792, 798, 1436, 1579, 771, 774, 85500000ull, 60 },       // DMT 1366x768@60
        { 1440, 900, 1600, 926, 1488, 1520, 903, 908, 88750000ull, 60 },       // CVT-RB 1440x900@60
        { 1680, 1050, 1840, 1080, 1728, 1760, 1053, 1058, 119000000ull, 60 },  // CVT-RB 1680x1050@60
        { 1920, 1200, 2080, 1235, 1968, 2000, 1203, 1209, 154000000ull, 60 },  // CVT-RB 1920x1200@60
        { 2560, 1600, 2720, 1646, 2608, 2640, 1603, 1609, 268500000ull, 60 },  // CVT-RB 2560x1600@60
    };
    static constexpr unsigned kVfModeMax = 11;
    static unsigned vfModeCount() {
#ifdef NMINTELFB_SINGLEMODE
        return 1;  // vf211-equivalent: default 1920x1080 mode only (panel frame delivery proven in vf211-213 boots)
#else
        int n = gNmifbModes;
        if (n < 1) n = 1;
        if (n > (int)kVfModeMax) n = (int)kVfModeMax;
        return (unsigned)n;
#endif
    }
    uint32_t fMode = 1;  ///< Current virtual display mode ID.
    static const VfModeInfo *vfMode(unsigned id) { return (id >= 1 && id <= vfModeCount()) ? &kVfModes[id] : nullptr; }
#endif
    IOItemCount getDisplayModeCount() override {
#ifdef NMINTELFB_VIRTUAL
        return vfModeCount();
#else
        return 1;
#endif
    }
    IOReturn getDisplayModes(IODisplayModeID *modes) override {
#ifdef NMINTELFB_VIRTUAL
        for (unsigned i = 0; i < vfModeCount(); i++) modes[i] = i + 1;
        return kIOReturnSuccess;
#else
        modes[0] = 1; return kIOReturnSuccess;
#endif
    }
    IOReturn getInformationForDisplayMode(IODisplayModeID mode, IODisplayModeInformation *info) override;
    UInt64 getPixelFormatsForDisplayMode(IODisplayModeID, IOIndex) override { return 0; }
    IOReturn getPixelInformation(IODisplayModeID mode, IOIndex depth, IOPixelAperture aperture, IOPixelInformation *pi) override;
    IOReturn getCurrentDisplayMode(IODisplayModeID *mode, IOIndex *depth) override {
#ifdef NMINTELFB_VIRTUAL
        *mode = fMode;
#else
        *mode = 1;
#endif
        *depth = 0; return kIOReturnSuccess;
    }
    IOReturn getStartupDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { return getCurrentDisplayMode(mode, depth); }
    // WindowServer showed the panel at 0.00 Hz without this (virtual panel)
    IOReturn getTimingInfoForDisplayMode(IODisplayModeID mode, IOTimingInformation *info) override {
        if (!info) return kIOReturnUnsupportedMode;
#ifdef NMINTELFB_VIRTUAL
        const VfModeInfo *m = vfMode(mode == 0 ? fMode : mode);  // <wtl> mode 0 = default </wtl>
        if (!m) return kIOReturnUnsupportedMode;
        bzero(info, sizeof(*info));
        info->appleTimingID = kIOTimingIDInvalid;
        IODetailedTimingInformationV2 &d = info->detailedInfo.v2;
        d.pixelClock = d.minPixelClock = d.maxPixelClock = m->pclk;
        d.horizontalActive = m->width; d.horizontalBlanking = m->ht - m->width;
        d.horizontalSyncOffset = m->hss > m->width ? m->hss - m->width : 0; d.horizontalSyncPulseWidth = m->hse > m->hss ? m->hse - m->hss : 0;
        d.verticalActive = m->height; d.verticalBlanking = m->vt - m->height;
        d.verticalSyncOffset = m->vss > m->height ? m->vss - m->height : 0; d.verticalSyncPulseWidth = m->vse > m->vss ? m->vse - m->vss : 0;
        info->flags = kIODetailedTimingValid;
        return kIOReturnSuccess;
#else
        if (mode != 1) return kIOReturnUnsupportedMode;
        bzero(info, sizeof(*info));
        info->appleTimingID = kIOTimingIDInvalid;
        if (!fPclk || fHT <= fWidth || fVT <= fHeight) return kIOReturnSuccess;
        IODetailedTimingInformationV2 &d = info->detailedInfo.v2;
        d.pixelClock = d.minPixelClock = d.maxPixelClock = fPclk;
        d.horizontalActive = fWidth; d.horizontalBlanking = fHT - fWidth;
        d.horizontalSyncOffset = fHSS > fWidth ? fHSS - fWidth : 0; d.horizontalSyncPulseWidth = fHSE > fHSS ? fHSE - fHSS : 0;
        d.verticalActive = fHeight; d.verticalBlanking = fVT - fHeight;
        d.verticalSyncOffset = fVSS > fHeight ? fVSS - fHeight : 0; d.verticalSyncPulseWidth = fVSE > fVSS ? fVSE - fVSS : 0;
        info->flags = kIODetailedTimingValid;
        return kIOReturnSuccess;
#endif
    }
    /* <wtl> NVRMTiming for AGDC K5 linkconfig (attempt9): without it K5 falls back to a hardcoded
     * 2560x1600 panel timing and WindowServer composites at that size. Words: TAG,PCLK,HVIS,HSS,HSE,HTOT,
     * VVIS,VSS,VSE,VTOT,REFRESH_MHZ,HSYNCPOS,VSYNCPOS (nvrm-agdc-k5.h layout). </wtl> */
    void publishTiming() {
        uint32_t t[13] = { 0x4b350001u, (uint32_t)fPclk, fWidth, fHSS, fHSE, fHT, fHeight, fVSS, fVSE, fVT, (fRefresh16 >> 16) * 1000u, 0, 1 };
        if (OSData *d = OSData::withBytes(t, sizeof t)) { setProperty("NVRMTiming", d); d->release(); }
    }
    IOReturn setDisplayMode(IODisplayModeID mode, IOIndex depth) override {
        if (depth != 0) return kIOReturnUnsupported;
#ifdef NMINTELFB_VIRTUAL
        const VfModeInfo *m = vfMode(mode);
        if (!m) return kIOReturnUnsupported;
        if (fModeLock) IOLockLock(fModeLock);
        fMode = mode;
        fWidth = m->width; fHeight = m->height; fRowBytes = m->width * 4;
        fHT = m->ht; fVT = m->vt; fHSS = m->hss; fHSE = m->hse; fVSS = m->vss; fVSE = m->vse;
        fPclk = m->pclk; fRefresh16 = m->refresh << 16;
        fFrameNs = m->refresh ? 1000000000ull / m->refresh : 16666667ull;
        if (fModeLock) IOLockUnlock(fModeLock);
        publishTiming();
        if (fVBuf) bzero(fVBuf->getBytesNoCopy(), fVBuf->getLength());
        // review 6.3: external shim surfaces (0x80000000) must pick up the new geometry/stride,
        // synchronized with any flush snapshot via fModeLock + surface locks.
        nmintelfbShimModeChanged(fAccelShim);
        IFBLOG("virtual: setDisplayMode %u -> %ux%u@%u", mode, fWidth, fHeight, m->refresh);
        return kIOReturnSuccess;
#else
        return mode == 1 ? kIOReturnSuccess : kIOReturnUnsupported;
#endif
    }
    IOItemCount getConnectionCount() override { return 1; }
#ifdef NMINTELFB_VIRTUAL
    bool hasDDCConnect(IOIndex connectIndex) override;
    IOReturn getDDCBlock(IOIndex connectIndex, UInt32 blockNumber, IOSelect blockType, IOOptionBits options,
                         UInt8 *data, IOByteCount *length) override;
#endif
    IOReturn callPlatformFunction(const OSSymbol *fn, bool wait, void *p1, void *p2, void *p3, void *p4) override;
    IOReturn registerForInterruptType(IOSelect type, IOFBInterruptProc proc, OSObject *target, void *ref, void **iref) override {
        if (type == kIOFBVBLInterruptType) { fVbl = { proc, target, ref }; if (iref) *iref = &fVbl; return kIOReturnSuccess; }
        if (type == kIOFBConnectInterruptType) { fConnect = { proc, target, ref }; if (iref) *iref = &fConnect; return kIOReturnSuccess; }
        return kIOReturnUnsupported;
    }
    IOReturn unregisterInterrupt(void *) override { return kIOReturnSuccess; }
    IOReturn setInterruptState(void *, UInt32) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *, bool) { return kIOReturnSuccess; }
    IOReturn setCLUTWithEntries(IOColorEntry *, UInt32, UInt32, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setApertureEnable(IOPixelAperture, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setStartupDisplayMode(IODisplayModeID, IOIndex) override { return kIOReturnSuccess; }
    // Power and connection handling copied from NVRMFB, which shares this controller (same IOFBDependentID). Left to
    // IOFramebuffer's base class, a power change queues on the shared controller thread and waits for an acknowledge
    // (IOFramebuffer::setPowerState returns a 45 s timeout, checkPowerWork -> setAttribute(kIOPowerStateAttribute));
    // NVRMFB acknowledges at once and answers the power attributes itself. With IntelVirtualFB under NVRM the
    // first WindowServer restart froze every display.
    IOReturn setPowerState(unsigned long ordinal, IOService *) override {
        static bool once[2]; if (ordinal < 2 && !once[ordinal]) { once[ordinal] = true; nmifbStep(10 + (unsigned)ordinal, ordinal ? "power on" : "power off"); }
        handleEvent(ordinal ? kIOFBNotifyDidPowerOn : kIOFBNotifyWillPowerOff);
        return kIOPMAckImplied;
    }
    IOReturn setAttribute(IOSelect attribute, uintptr_t value) override {
        if (attribute == kIOWindowServerActiveAttribute) { if (value) { nmifbGuardClear(); nmifbStep(12, "windowserver active"); } return kIOReturnSuccess; }
        if (attribute == kIOPowerAttribute) {
            if (value) { IOReturn r = IOFramebuffer::setAttribute(attribute, value); handleEvent(kIOFBNotifyDidPowerOn);
                         return r == kIOReturnUnsupported ? kIOReturnSuccess : r; }
            handleEvent(kIOFBNotifyWillPowerOff);
            IOReturn r = IOFramebuffer::setAttribute(attribute, value);
            return r == kIOReturnUnsupported ? kIOReturnSuccess : r;
        }
        return IOFramebuffer::setAttribute(attribute, value);
    }
    IOReturn setAttributeForConnection(IOIndex idx, IOSelect attribute, uintptr_t value) override {
        switch (attribute) {
        case kConnectionPower: case kConnectionColorModesSupported: case kConnectionColorDepthsSupported:
        case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported: case kConnectionColorMode:
        case kConnectionDisplayFlags: case kConnectionFlags:
            return kIOReturnSuccess;
        default: return IOFramebuffer::setAttributeForConnection(idx, attribute, value);
        }
    }
    IOReturn connectFlags(IOIndex, IODisplayModeID mode, IOOptionBits *flags) override {
        if (flags) {
#ifdef NMINTELFB_VIRTUAL
            *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | ((mode == 1 || mode == 0) ? kDisplayModeDefaultFlag : 0);
#else
            *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag;
#endif
        }
        return kIOReturnSuccess;
    }
    IODeviceMemory *getVRAMRange() override { return getApertureRange(kIOFBSystemAperture); }
    IOReturn getAttribute(IOSelect attribute, uintptr_t *value) override {
        if (attribute == kIOWindowServerActiveAttribute) { if (value) *value = 1; return kIOReturnSuccess; }
        return IOFramebuffer::getAttribute(attribute, value);
    }
    IOReturn getAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t *value) override;
};

OSDefineMetaClassAndStructors(IntelVirtualFB, IOFramebuffer)

/*
 * IrisXe b117 pattern: CoreDisplay's GetSystemGPUVendors scans IOFramebuffer CLASS names
 * (case-insensitive) for a vendor word (Apple's own class is AppleIntelFramebuffer); with no
 * match it reports gpuVendors=0, clears useIOP for good, and WindowServer never uses the
 * IOPresentment/Metal path. This subclass name contains the Intel words; the registry
 * service NAME stays "IntelVirtualFB" (set in init) so head-matching by name keeps working.
 */
class XeGfxAppleIntelFramebuffer : public IntelVirtualFB {
    OSDeclareDefaultStructors(XeGfxAppleIntelFramebuffer)
public:
    bool init(OSDictionary *dict) override {
        if (!IntelVirtualFB::init(dict)) return false;
        setName("IntelVirtualFB");
        return true;
    }
};
OSDefineMetaClassAndStructors(XeGfxAppleIntelFramebuffer, IntelVirtualFB)
#ifdef NMINTELFB_VIRTUAL
static IntelVirtualFB *gVirt;
// Connection type reported to WindowServer via kConnectionFlags: 0 = external display (macOS default mode is 1x,
// normal UI size, System Settings lists the IOFB modes), 1 = built-in (macOS treats the panel as a Retina internal
// display and defaults to the 2x HiDPI variant of the current mode: 1920x1080 -> "looks like" 960x540). Boot-arg
// nmintelfb_builtin=1 restores the old built-in behavior; debug.nmintelfb_builtin toggles it for later queries.
SYSCTL_INT(_debug, OID_AUTO, nmintelfb_builtin, CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN, &gNmifbBuiltin, 0,
           "1 = report the virtual panel as built-in (HiDPI/Retina default), 0 = external (1x default)");
// Number of virtual panel modes exposed (1..11: 1920x1080@60, 1280x720@60, 1600x900@60, 2560x1440@60, 3840x2160@30,
// 1024x768@60, 1366x768@60, 1440x900@60, 1680x1050@60, 1920x1200@60, 2560x1600@60).
// Boot-arg nmintelfb_modes=N; debug.nmintelfb_modes changes the count for subsequent mode-list queries.
SYSCTL_INT(_debug, OID_AUTO, nmintelfb_modes, CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN, &gNmifbModes, 11,
           "virtual panel modes exposed (1..11)");
static int nmintelfb_sample_sysctl SYSCTL_HANDLER_ARGS
{
    char b[128] = "no panel";
    if (gVirt) gVirt->sampleInto(b, sizeof b);
    return sysctl_handle_string(oidp, b, sizeof b, req);
}
SYSCTL_PROC(_debug, OID_AUTO, nmintelfb_sample, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0,
            nmintelfb_sample_sysctl, "A", "64 pixels of the virtual panel: non-black and varied counts");
// debug.nmintelfb_flips: the shim's own present counter (fFlips, bumped by noteFlip on every surface flush). It is what
// says whether WindowServer's surface traffic reaches this path at all - the sample can read black for other reasons.
static int nmintelfb_flips_sysctl SYSCTL_HANDLER_ARGS
{
    uint64_t v = gVirt ? gVirt->getFlipCount() : 0;
    return sysctl_handle_quad(oidp, &v, 0, req);
}
SYSCTL_PROC(_debug, OID_AUTO, nmintelfb_flips, CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0,
            nmintelfb_flips_sysctl, "Q", "frames the accel shim presented (its internal flip counter)");
#endif

IOService *IntelVirtualFB::probe(IOService *provider, SInt32 *score)
{
    { int off = 0; if (PE_parse_boot_argn("xegfxoff", &off, sizeof(off)) && off) { IFBLOG("xegfxoff: inert (safe mode)"); return nullptr; } }
    // Before the virtual branch below: the off switch must decline here too (it used to be checked only on the
    // real-PCI path, so a virtual build attached and ran anyway - the 2026-12-19 crash).
    if (nmifbOff()) { IFBLOG("off by boot-arg (-nmintelfboff/-intelgpuoff)"); return nullptr; }
#ifdef NMINTELFB_VIRTUAL
    if (!provider->getProperty("nm-intel-panel")) return nullptr;   // only the nub the loader published
    // test build: a virtual 1920x1080 "panel" in system memory, so the NVIDIA -> Intel frame path can be proven on a
    // machine with no Intel GPU (frames composited on the NVIDIA card must arrive in this buffer)
    fVer = 0xFF; return IOFramebuffer::probe(provider, score);
#endif
    IOPCIDevice *pci = OSDynamicCast(IOPCIDevice, provider);
    if (!pci) return nullptr;
    if (PE_parse_boot_argn("-nmintelfboff", nullptr, 0)) { IFBLOG("off by boot-arg"); return nullptr; }
    uint16_t dev = pci->configRead16(kIOPCIConfigDeviceID);
    fVer = displayVersion(dev);
    if (!fVer) return nullptr;   // an Intel GPU this driver does not know (older ones have Apple's own driver)
    if (nmifbStep(1, "probe")) return nullptr;
    if (nmifbGuardTripped()) { IFBLOG("off: two starts in a row never reached WindowServer (clear with: sudo nvram -d " NMIFB_GUARD_VAR ")"); return nullptr; }
    IFBLOG("8086:%04x display version %u", dev, fVer);
    return IOFramebuffer::probe(provider, score);
}

bool IntelVirtualFB::adoptFirmwareMode()
{
    // the panel is on whichever pipe the firmware used; take the first pipe whose transcoder and plane 1 are both on
    for (int p = 0; p < 4; p++) {
        uint32_t conf = rd(TRANSCONF(p)), ctl = rd(PLANE_CTL(p));
        if (!(conf & kEnable) || !(ctl & kEnable)) continue;
        if (fmtOf(ctl) != 8) { IFBLOG("pipe %c: plane format %u is not XRGB8888 - leaving the firmware screen", 'A' + p, fmtOf(ctl)); return false; }
        if (tileOf(ctl) != 0) { IFBLOG("pipe %c: plane is tiled (%u) - leaving the firmware screen", 'A' + p, tileOf(ctl)); return false; }
        if (nmifbStep(3, "plane regs")) return false;
        uint32_t size = rd(PLANE_SIZE(p)), stride = rd(PLANE_STRIDE(p)) & 0x7FF;
        fWidth = (size & 0xFFFF) + 1; fHeight = ((size >> 16) & 0xFFFF) + 1;
        fRowBytes = stride * 64;                     // linear planes count the stride in 64-byte units
        fSurf = rd(PLANE_SURF(p)) & ~0xFFFu;         // GGTT offset of the surface, 4 KiB aligned
        if (fWidth < 320 || fHeight < 200 || fRowBytes < fWidth * 4) {
            IFBLOG("pipe %c: plane %ux%u stride %u is not a usable surface", 'A' + p, fWidth, fHeight, fRowBytes); return false;
        }
        if ((uint64_t)fSurf + (uint64_t)fRowBytes * fHeight > fApertureLen)   // only informative: BAR2 is not used for scanout
            IFBLOG("pipe %c: surface at GGTT 0x%x lies past the %llu MiB BAR2 window", 'A' + p, fSurf, (unsigned long long)(fApertureLen >> 20));
        // the transcoder that feeds pipe p is p on these display versions (eDP on transcoder A in every recording)
        if (nmifbStep(4, "timing regs")) return false;
        fHT = (rd(HTOTAL(p)) >> 16) + 1; fVT = (rd(VTOTAL(p)) >> 16) + 1;
        fHSS = (rd(HSYNC(p)) & 0xFFFF) + 1; fHSE = (rd(HSYNC(p)) >> 16) + 1;
        fVSS = (rd(VSYNC(p)) & 0xFFFF) + 1; fVSE = (rd(VSYNC(p)) >> 16) + 1;
        // refresh: count vblanks for 250 ms (a 30-240 Hz panel gives 7-60 counts); fall back to 60 Hz if it does not move
        if (nmifbStep(5, "frame counter")) return false;
        uint32_t f0 = rd(FRMCOUNT(p)); uint64_t t0 = mach_absolute_time();
        IOSleep(250);
        uint32_t f1 = rd(FRMCOUNT(p)); uint64_t t1 = mach_absolute_time(), ns = 0;
        absolutetime_to_nanoseconds(t1 - t0, &ns);
        uint32_t frames = f1 - f0;
        if (frames >= 5 && frames <= 100 && ns) {
            fFrameNs = ns / frames;
            uint64_t mhz = (uint64_t)frames * 1000000000000ull / ns;   // refresh in milli-Hz
            fRefresh16 = (uint32_t)((mhz << 16) / 1000);
            fPclk = (uint64_t)fHT * fVT * mhz / 1000;
        } else fPclk = (uint64_t)fHT * fVT * 60;
        fPipe = p;
        IFBLOG("pipe %c: %ux%u stride %u surface 0x%x totals %ux%u, %u vblanks in %llu ms -> %u.%02u Hz, pclk %llu", 'A' + p,
               fWidth, fHeight, fRowBytes, fSurf, fHT, fVT, frames, (unsigned long long)(ns / 1000000),
               fRefresh16 >> 16, ((fRefresh16 & 0xFFFF) * 100) >> 16, (unsigned long long)fPclk);
        return true;
    }
    IFBLOG("no pipe is scanning out - the firmware left the panel off; leaving it to the firmware framebuffer");
    return false;
}

#ifdef NMINTELFB_VIRTUAL
/*
 * Synthesized EDID 1.4 for the virtual panel: manufacturer "WTL",
 * product 0x7d67 (the VF PCI ID), detailed timings for the default
 * 1920x1080@60 and 1280x720@60 modes, name + range descriptors.
 * Published as IODisplayEDID so CoreDisplay/Settings see a named
 * display with the advertised mode list.
 */
static void edid_detailed_timing(uint8_t *p, uint64_t pclk_hz, uint32_t ha, uint32_t hb, uint32_t hso, uint32_t hsw,
                                 uint32_t va, uint32_t vb, uint32_t vso, uint32_t vsw, uint32_t hmm, uint32_t vmm)
{
    const uint32_t pc10 = (uint32_t)(pclk_hz / 10000);
    p[0] = (uint8_t)(pc10 & 0xFF);
    p[1] = (uint8_t)((pc10 >> 8) & 0xFF);
    p[2] = (uint8_t)(ha & 0xFF);
    p[3] = (uint8_t)(hb & 0xFF);
    p[4] = (uint8_t)((((ha >> 8) & 0xF) << 4) | ((hb >> 8) & 0xF));
    p[5] = (uint8_t)(va & 0xFF);
    p[6] = (uint8_t)(vb & 0xFF);
    p[7] = (uint8_t)((((va >> 8) & 0xF) << 4) | ((vb >> 8) & 0xF));
    p[8] = (uint8_t)(hso & 0xFF);
    p[9] = (uint8_t)(hsw & 0xFF);
    p[10] = (uint8_t)(((vso & 0xF) << 4) | (vsw & 0xF));
    p[11] = (uint8_t)((((hso >> 8) & 0x3) << 6) | (((hsw >> 8) & 0x3) << 4) |
                      (((vso >> 4) & 0x3) << 2) | ((vsw >> 4) & 0x3));
    p[12] = (uint8_t)(hmm & 0xFF);                          // width_mm_lo
    p[13] = (uint8_t)(vmm & 0xFF);                          // height_mm_lo
    p[14] = (uint8_t)((((hmm >> 8) & 0xF) << 4) | ((vmm >> 8) & 0xF));  // width/height_mm_hi
    p[15] = 0; p[16] = 0;   // horizontal/vertical border
    p[17] = 0x1E;           // separate sync, +hsync/+vsync
}

static OSData *make_virtual_edid()
{
    uint8_t e[128] = { 0 };
    e[0] = 0x00; e[1] = 0xFF; e[2] = 0xFF; e[3] = 0xFF; e[4] = 0xFF; e[5] = 0xFF; e[6] = 0xFF; e[7] = 0x00;
    e[8] = 0x5E; e[9] = 0x8C;                       // "WTL"
    e[10] = 0x67; e[11] = 0x7D;                     // product code 0x7d67 (LE)
    e[12] = 0x01; e[13] = 0x00; e[14] = 0x00; e[15] = 0x00;  // serial 1
    e[16] = 24;                                     // week
    e[17] = 36;                                     // year 2026 - 1990
    e[18] = 1; e[19] = 4;                           // EDID 1.4
    e[20] = 0xA5;                                   // digital input, 8 bits/color, DisplayPort
    e[21] = 54; e[22] = 30;                         // max image size cm (24" 16:9)
    e[23] = 0x78;                                   // gamma 2.20
    e[24] = 0x0A;                                   // RGB color, preferred timing mode
    // chromaticity: standard sRGB primaries/white point
    const uint8_t srgb[10] = { 0xEE, 0x91, 0xA3, 0x54, 0x4C, 0x99, 0x26, 0x0F, 0x50, 0x54 };
    memcpy(e + 25, srgb, 10);
    // e[35..37] established timings: none
    e[35] = 0x00; e[36] = 0x00; e[37] = 0x00;
    // standard timings: 1920x1080@60, 1280x720@60 (16:9 aspect bits 11), rest unused
    e[38] = 0xD1; e[39] = 0xC0;
    e[40] = 0x81; e[41] = 0xC0;
    for (int i = 42; i < 54; i += 2) { e[i] = 0x01; e[i + 1] = 0x01; }
    edid_detailed_timing(e + 54, 148500000ull, 1920, 280, 88, 44, 1080, 45, 4, 5, 527, 296);
    edid_detailed_timing(e + 72, 74250000ull, 1280, 370, 110, 40, 720, 30, 5, 5, 527, 296);
    // monitor name descriptor (0xFC): "WTL Intel VF\n" in 13 bytes
    uint8_t *nm = e + 90;
    nm[0] = 0x00; nm[1] = 0x00; nm[2] = 0x00; nm[3] = 0xFC; nm[4] = 0x00;
    memcpy(nm + 5, "WTL Intel VF\n", 13);
    // range limits descriptor (0xFD)
    uint8_t *rl = e + 108;
    rl[0] = 0x00; rl[1] = 0x00; rl[2] = 0x00; rl[3] = 0xFD; rl[4] = 0x00;
    rl[5] = 30;   // min vertical Hz
    rl[6] = 75;   // max vertical Hz
    rl[7] = 30;   // min horizontal kHz
    rl[8] = 140;  // max horizontal kHz
    rl[9] = 30;   // max pixel clock 10MHz units (300 MHz)
    rl[10] = 0x01; // range limits only (EDID 1.4)
    // review 6.7: EDID 1.4 range descriptor trailing bytes 11..17 are 0A 20 20 20 20 20 20
    rl[11] = 0x0A;
    for (int i = 12; i < 18; i++) rl[i] = 0x20;
    e[126] = 0;   // no extensions
    unsigned sum = 0;
    for (int i = 0; i < 127; i++) sum += e[i];
    e[127] = (uint8_t)(0 - (sum & 0xFF));
    return OSData::withBytes(e, sizeof(e));
}
#endif

bool IntelVirtualFB::start(IOService *provider)
{
    if (nmifbOff()) { IFBLOG("off by boot-arg (-nmintelfboff/-intelgpuoff): not starting"); return false; }
#ifdef NMINTELFB_VIRTUAL
    if (!fModeLock) fModeLock = IOLockAlloc();
    if (!fModeLock) { IFBLOG("virtual: no mode lock"); return false; }
    { int b = 0; if (PE_parse_boot_argn("nmintelfb_builtin", &b, sizeof b)) gNmifbBuiltin = b ? 1 : 0;
      int nm = 11; if (PE_parse_boot_argn("nmintelfb_modes", &nm, sizeof nm)) { if (nm < 1) nm = 1; if (nm > (int)kVfModeMax) nm = (int)kVfModeMax; gNmifbModes = nm; }
      IFBLOG("virtual: connection %s (nmintelfb_builtin=%d), %u modes", gNmifbBuiltin ? "built-in (HiDPI)" : "external (1x)", gNmifbBuiltin, vfModeCount()); }
    fWidth = 1920; fHeight = 1080; fRowBytes = 7680; fSurf = 0; fPipe = 0;
    fHT = 2200; fVT = 1125; fHSS = 2008; fHSE = 2052; fVSS = 1084; fVSE = 1089; fPclk = 148500000ull;   // CEA 1080p60
    /* vf190: prefer physically-contiguous panel (original design; postOpen
     * copies panel bytes via the aperture phys range - non-contiguous
     * descriptor return faults there, panics 210232/210846). Fall back to
     * plain buffer if contiguous allocation fails in the fragmented VM. */
    /* Panel buffer sized for the largest mode (3840x2160); mode switches
     * only retarget width/height/rowBytes into this allocation. */
    fVBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous,
                                                             (mach_vm_size_t)3840 * 2160 * 4, 0xFFFFFFFFFFFFF000ull);
    if (fVBuf && fVBuf->prepare() == kIOReturnSuccess) {
        fContiguous = true;
        IFBLOG("virtual: contiguous panel buffer ok");
    } else {
        IFBLOG("virtual: contiguous alloc failed, plain buffer fallback");
        OSSafeReleaseNULL(fVBuf);
        fContiguous = false;
        fVBuf = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut,
                                                            (mach_vm_size_t)3840 * 2160 * 4, PAGE_SIZE);
        if (!fVBuf || fVBuf->prepare() != kIOReturnSuccess) { IFBLOG("virtual: no buffer"); OSSafeReleaseNULL(fVBuf); return false; }
    }
    bzero(fVBuf->getBytesNoCopy(), fVBuf->getLength());
    fApertureBase = fVBuf->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone); fApertureLen = fVBuf->getLength();
    /* vf184 (review): standalone DependentID BEFORE super start so
     * copyController(1) creates fController+fWorkLoop immediately */
    publishTiming();
    setProperty("IOFBDependentID", provider->getRegistryEntryID(), 64);
    setProperty("IOFBDependentIndex", 0ull, 32);
#ifndef NMINTELFB_SINGLEMODE
    // Publish the EDID before IOFramebuffer::start(): IODisplayConnect/AppleDisplay are created inside the base start
    // and read the display identity then. getDDCBlock() answers the same EDID for AppleDisplay's DDC path.
    if (!fEDID) fEDID = make_virtual_edid();
    if (fEDID) setProperty(kIODisplayEDIDKey, fEDID);
#endif
    if (!IOFramebuffer::start(provider)) { fVBuf->complete(); OSSafeReleaseNULL(fVBuf); return false; }
    fSurfMap = fVBuf->map();
    if (IOWorkLoop *wl = getWorkLoop()) {
        fTimer = IOTimerEventSource::timerEventSource(this, [](OSObject *o, IOTimerEventSource *t) {
            ((IntelVirtualFB *)o)->sample(); t->setTimeoutMS(2000); });
        if (fTimer && wl->addEventSource(fTimer) == kIOReturnSuccess) fTimer->setTimeoutMS(2000);
    }
    armVbl();
    /* vf184: registerPowerDriver moved to enableController() */
    gVirt = this; sysctl_register_oid(&sysctl__debug_nmintelfb_sample); sysctl_register_oid(&sysctl__debug_nmintelfb_flips);
    sysctl_register_oid(&sysctl__debug_nmintelfb_builtin); sysctl_register_oid(&sysctl__debug_nmintelfb_modes);
    /* vf192 (review #2): do NOT set AAPL,boot-display on the provider - all
     * three postOpen panics had it set; it may gate the boot-image copy. */
#ifndef NMINTELFB_NOSHIM
    /* vf185: IOAccelerator shim for WS adoption. Live knob (debug.nmintelfb / boot-arg): with the shim
     * published, WindowServer opens its user clients on it (13 confirmed 2026-12-20) and NMXAccel - the
     * accelerator that actually owns the display pipe - gets none; the old working stack required
     * "no-shim FB so wrangler accel = NMXAccel". nmintelfb_shim=0 leaves it out for that A/B. */
    { int shim = 1; PE_parse_boot_argn("nmintelfb_shim", &shim, sizeof shim);
      if (shim) nmintelfbAttachAccelShim(this);
      else {
          IFBLOG("accel shim skipped by nmintelfb_shim=0 (WS should adopt NMXAccel)");
          /* Without the shim child, IOAccelFindAccelerator(fb) finds nothing: the FB carries no
           * IOAccelTypes (verified live 2026-12-20) and WindowServer aborts in
           * CoreDisplay_CreateDisplayForCGXDisplayDevice while creating this display. The old stack
           * got IOAccelTypes=.../IGPU@4/NMXAccel index 1 set on the FB by the framework's fbopen
           * path after a manual open (virtual-panel-gl-handoff.md:33-34). Set it here, derived from
           * our own registry path (the PCI ancestor + /NMXAccel); it resolves when NMXAccel exists. */
          char path[512];
          int plen = (int)sizeof(path) - 1;
          if (getPath(path, &plen, gIOServicePlane)) {
              path[plen >= 0 && plen < (int)sizeof(path) ? plen : (int)sizeof(path) - 1] = '\0';
              char *cut = nullptr;
              for (char *p = path; *p; p++)
                  if (!strncmp(p, "/IntelVirtualFBVirtualNub", 25)) { cut = p; break; }
              if (cut) {
                  *cut = '\0';
                  strlcat(path, "/NMXAccel", sizeof(path));
                  setProperty("IOAccelTypes", path);
                  setProperty("IOAccelIndex", (uint64_t)1, 32U);
                  IFBLOG("accel shim skipped: FB IOAccelTypes=%s index 1 (NMXAccel)", path);
              } else IFBLOG("accel shim skipped: own path %s has no virtual-nub component", path);
          }
      } }
#endif
    /* WTL: accel registration gate - the accelerator must not deliver
     * mode changes to this framebuffer until start() has fully run
     * (getAttributeExt faults on a half-started FB, panics 15:30/17:06). */
    setProperty("IntelVirtualFBStarted", kOSBooleanTrue);
    // NMXAGDC arms the display machine only for a framebuffer that publishes IntelXeFBAccelAllowed (its
    // boot-guard contract). The virtual panel is the VM's display engine: it is allowed once it is up.
    setProperty("IntelXeFBAccelAllowed", kOSBooleanTrue);
    IFBLOG("virtual panel published (1920x1080 at phys 0x%llx)", (unsigned long long)fApertureBase);
    return true;
#endif
    fPCI = OSDynamicCast(IOPCIDevice, provider);
    if (!fPCI) return false;
    if (nmifbStep(2, "map bar0")) return false;
    fPCI->setMemoryEnable(true);
    fMMIO = fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
    IODeviceMemory *ap = fPCI->getDeviceMemoryWithRegister(kIOPCIConfigBaseAddress2);
    if (!fMMIO || !ap) { IFBLOG("BAR0 or BAR2 is not mapped - leaving the firmware screen"); OSSafeReleaseNULL(fMMIO); return false; }
    fRegs = (volatile uint8_t *)fMMIO->getVirtualAddress();
    fApertureBase = ap->getPhysicalAddress(); fApertureLen = ap->getLength();
    if (!adoptFirmwareMode()) { OSSafeReleaseNULL(fMMIO); fRegs = nullptr; return false; }
    // Scan out at the boot console's address (what IONDRV uses), never BAR2 + PLANE_SURF: on display 14 CPU access to
    // stolen memory through the BAR can hang the machine (Linux i915 Wa_22018444074).
    {
        if (nmifbStep(6, "console info")) { OSSafeReleaseNULL(fMMIO); fRegs = nullptr; return false; }
        PE_Video v; bzero(&v, sizeof v);
        bool cons = getPlatform() && getPlatform()->getConsoleInfo(&v) == kIOReturnSuccess && v.v_baseAddr && v.v_depth == 32;
        uint64_t cbase = cons ? ((uint64_t)v.v_baseAddr & ~3ull) : 0;
        IFBLOG("scanout: console 0x%llx %lux%lu rowBytes %lu, BAR2 0x%llx + PLANE_SURF 0x%x = 0x%llx (not used)",
               (unsigned long long)cbase, cons ? v.v_width : 0, cons ? v.v_height : 0, cons ? v.v_rowBytes : 0,
               (unsigned long long)fApertureBase, fSurf, (unsigned long long)(fApertureBase + fSurf));
        if (!cons || v.v_width != fWidth || v.v_height != fHeight || v.v_rowBytes != fRowBytes) {
            IFBLOG("the boot console does not match the lit plane - leaving the firmware screen");
            OSSafeReleaseNULL(fMMIO); fRegs = nullptr; return false;
        }
        fApertureBase = cbase; fSurf = 0; fApertureLen = (IOPhysicalLength)fRowBytes * fHeight;
    }
    if (nmifbStep(7, "framebuffer start")) { OSSafeReleaseNULL(fMMIO); fRegs = nullptr; return false; }
    nmifbGuardCount();   // only a start that is about to publish can fail WindowServer; a clean decline is not a strike
    if (!IOFramebuffer::start(provider)) { OSSafeReleaseNULL(fMMIO); fRegs = nullptr; return false; }
    // Head 4 of the NVIDIA accelerator (NVAccel): WindowServer composites this panel on the NVIDIA card and the
    // display pipe copies each frame into fSurfMap. Without NVAccel the panel stays a plain framebuffer.
    // The kernel mapping of the surface is made only when NVAccel asks for the scanout (head 4 copy path): a
    // write-combined map of the DSM framebuffer in start() hung the machine twice (I-090, stage 8).
    setProperty("IOFBDependentID", 0x4E56524D00000001ull, 64);
    setProperty("IOFBDependentIndex", 4ull, 32);
    setProperty("IntelVirtualFBPipe", fPipe, 32);
    setProperty("IntelVirtualFBDisplayVersion", fVer, 32);
    setProperty("built-in", kOSBooleanTrue);   // the panel is the laptop's own (kConnectionFlags says so too)
    armVbl();
    registerPowerDriver(this, kPowerStates, 2);
    IFBLOG("built-in panel published (%ux%u)", fWidth, fHeight);
    nmifbStep(9, "published");
    return true;
}

void IntelVirtualFB::stop(IOService *provider)
{
    fStopping = true;
#ifdef NMINTELFB_VIRTUAL
    nmintelfbDetachAccelShim(this); /* vf185 */
    if (gVirt == this) { sysctl_unregister_oid(&sysctl__debug_nmintelfb_modes); sysctl_unregister_oid(&sysctl__debug_nmintelfb_builtin); sysctl_unregister_oid(&sysctl__debug_nmintelfb_flips); sysctl_unregister_oid(&sysctl__debug_nmintelfb_sample); gVirt = nullptr; }
    if (fTimer) {
        fTimer->cancelTimeout();
        if (IOWorkLoop *wl = getWorkLoop()) wl->removeEventSource(fTimer);
        OSSafeReleaseNULL(fTimer);
    }
#endif
    // thread_call_cancel_wait is not exported to kexts: cancel and retry the free until the callback is out (as NVRMFB)
    if (fVblTimer) { thread_call_cancel(fVblTimer); while (!thread_call_free(fVblTimer)) { thread_call_cancel(fVblTimer); IOSleep(5); } fVblTimer = nullptr; }
    OSSafeReleaseNULL(fSurfMap); OSSafeReleaseNULL(fMMIO); fRegs = nullptr;
#ifdef NMINTELFB_VIRTUAL
    if (fEDID) { fEDID->release(); fEDID = nullptr; }
    if (fVBuf) { fVBuf->complete(); OSSafeReleaseNULL(fVBuf); }
    if (fModeLock) { IOLockFree(fModeLock); fModeLock = nullptr; }
#endif
    IOFramebuffer::stop(provider);
}

IODeviceMemory *IntelVirtualFB::getApertureRange(IOPixelAperture aperture)
{
#ifdef NMINTELFB_VIRTUAL
    /* Both apertures describe the same live buffer as a real contiguous physical range (6.4): an
     * IODeviceMemory, not an IOBufferMemoryDescriptor* cast to one. The plain-buffer fallback in
     * start() is not physically contiguous, so it has no single aperture range and is refused. */
    if (!fVBuf || !fContiguous || !fApertureBase) return nullptr;
    if (aperture != kIOFBSystemAperture && aperture != 1) return nullptr; /* 1 = kIOFBVRAMAperture (internal, no public constant) */
    return IODeviceMemory::withRange(fApertureBase, (IOPhysicalLength)fVBuf->getLength());
#else
    if (aperture != kIOFBSystemAperture) return nullptr;
    return IODeviceMemory::withRange(fApertureBase + fSurf, (IOPhysicalLength)fRowBytes * fHeight);
#endif
}

IOReturn IntelVirtualFB::getInformationForDisplayMode(IODisplayModeID mode, IODisplayModeInformation *info)
{
    if (!info) return kIOReturnBadArgument;
#ifdef NMINTELFB_VIRTUAL
    /* <wtl> Mode 0 is the default/current-mode query WindowServer always makes first
     * (IOFBGetDisplayModeInformation(0)); rejecting it killed Metal display bring-up
     * (plugin start failed, display offline, no planes) though SW recovered via mode 1.
     * Map 0 to the current mode like Apple/supstream 0-based drivers do. </wtl> */
    const VfModeInfo *m = vfMode(mode == 0 ? fMode : mode);
    if (!m) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    info->maxDepthIndex = 0; info->nominalWidth = m->width; info->nominalHeight = m->height;
    // review 6.7: physical size followed the 16:9 panel for every mode (4:3/16:10 reported distorted DPI). Keep the
    // 24" panel's 605 mm diagonal and derive each mode's aspect-correct mm size (1920x1080 still 527x296).
    {
        const uint32_t dp = isqrt64((uint64_t)m->width * m->width + (uint64_t)m->height * m->height);
        info->imageWidth = dp ? (uint32_t)((605ull * m->width) / dp) : 527;
        info->imageHeight = dp ? (uint32_t)((605ull * m->height) / dp) : 296;
    }
    info->refreshRate = m->refresh << 16;
    info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeAcceleratorBackedFlag | (mode == 1 || mode == 0 ? kDisplayModeDefaultFlag : 0);
    return kIOReturnSuccess;
#else
    if (mode != 1 && mode != 0) return kIOReturnBadArgument;
    bzero(info, sizeof(*info));
    info->maxDepthIndex = 0; info->nominalWidth = fWidth; info->nominalHeight = fHeight;
    info->refreshRate = fRefresh16; info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeAcceleratorBackedFlag | kDisplayModeDefaultFlag;
    return kIOReturnSuccess;
#endif
}

IOReturn IntelVirtualFB::getPixelInformation(IODisplayModeID mode, IOIndex depth, IOPixelAperture aperture, IOPixelInformation *pi)
{
    if (depth != 0 || (aperture != kIOFBSystemAperture && aperture != 1) || !pi) return kIOReturnUnsupportedMode; /* vf192: VRAM aperture (1) too */
#ifdef NMINTELFB_VIRTUAL
    const VfModeInfo *m = vfMode(mode == 0 ? fMode : mode);  // <wtl> mode 0 = default, see getInformationForDisplayMode </wtl>
    if (!m) return kIOReturnUnsupportedMode;
    bzero(pi, sizeof(*pi));
    pi->bytesPerRow = m->width * 4; pi->bytesPerPlane = 0; pi->bitsPerPixel = 32; pi->pixelType = kIORGBDirectPixels;
    pi->componentCount = 3; pi->bitsPerComponent = 8;
    pi->componentMasks[0] = 0x00FF0000; pi->componentMasks[1] = 0x0000FF00; pi->componentMasks[2] = 0x000000FF;
    strlcpy(pi->pixelFormat, IO32BitDirectPixels, sizeof(pi->pixelFormat));
    pi->activeWidth = m->width; pi->activeHeight = m->height;
    return kIOReturnSuccess;
#else
    if (mode != 1 && mode != 0) return kIOReturnUnsupportedMode;
    bzero(pi, sizeof(*pi));
    pi->bytesPerRow = fRowBytes; pi->bytesPerPlane = 0; pi->bitsPerPixel = 32; pi->pixelType = kIORGBDirectPixels;
    pi->componentCount = 3; pi->bitsPerComponent = 8;
    pi->componentMasks[0] = 0x00FF0000; pi->componentMasks[1] = 0x0000FF00; pi->componentMasks[2] = 0x000000FF;
    strlcpy(pi->pixelFormat, IO32BitDirectPixels, sizeof(pi->pixelFormat));
    pi->activeWidth = fWidth; pi->activeHeight = fHeight;
    return kIOReturnSuccess;
#endif
}

#ifdef NMINTELFB_VIRTUAL
bool IntelVirtualFB::hasDDCConnect(IOIndex connectIndex) { return connectIndex == 0; }
IOReturn IntelVirtualFB::getDDCBlock(IOIndex connectIndex, UInt32 blockNumber, IOSelect blockType, IOOptionBits options,
                                     UInt8 *data, IOByteCount *length) {
    if (connectIndex != 0 || !data || !length) return kIOReturnBadArgument;
    if (blockType != kIODDCBlockTypeEDID || blockNumber != 1) return kIOReturnUnsupported;
    if (!fEDID) fEDID = make_virtual_edid();
    if (!fEDID) return kIOReturnNoMemory;
    IOByteCount n = fEDID->getLength();
    if (n > *length) n = *length;
    memcpy(data, fEDID->getBytesNoCopy(), n);
    *length = n;
    return kIOReturnSuccess;
}
#endif

IOReturn IntelVirtualFB::getAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t *value)
{
    if (idx != 0) return kIOReturnBadArgument;
#ifdef NMINTELFB_VIRTUAL
    // capability question, asked without a value pointer: the EDID is there to read (see NMXVGAFB)
    if (attr == kConnectionSupportsHLDDCSense) return fEDID ? kIOReturnSuccess : kIOReturnUnsupported;
#endif
    if (!value) return kIOReturnBadArgument;
    switch (attr) {
    case kConnectionEnable: *value = 1; return kIOReturnSuccess;
    case kConnectionCheckEnable: *value = 1; return kIOReturnSuccess;
    case kConnectionFlags:
#ifdef NMINTELFB_VIRTUAL
        *value = gNmifbBuiltin ? kIOConnectionBuiltIn : 0;
#else
        *value = kIOConnectionBuiltIn;
#endif
        return kIOReturnSuccess;
    // the colour answers NVRMFB gives (RGB, 8 bits per component), which WindowServer asks before compositing
    case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
    case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
        *value = 0x00000002; return kIOReturnSuccess;
    default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
    }
}

// NVAccel's display pipe asks every head for its scan-out (NVRM_VRAM_FN_SCANOUT). This head answers with a CPU mapping and
// no VRAM address: phys 0 keeps NVAccel from treating Intel memory as NVIDIA VRAM (it is not in the NVIDIA card's BAR1),
// so frames reach the panel only through the copy into kva.
IOReturn IntelVirtualFB::callPlatformFunction(const OSSymbol *fn, bool wait, void *p1, void *p2, void *p3, void *p4)
{
    if (fn && fn->isEqualTo(NVRM_VRAM_FN_SCANOUT)) {
        NVRMVramRequest *r = (NVRMVramRequest *)p1;
        if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
        if (!fSurfMap) mapSurface();
        if (!fSurfMap) return kIOReturnNotReady;
        r->kva = (void *)fSurfMap->getVirtualAddress();
        r->phys = 0; r->actualSize = 0;
        r->width = fWidth; r->height = fHeight; r->pitch = fRowBytes;
        return kIOReturnSuccess;
    }
    return IOFramebuffer::callPlatformFunction(fn, wait, p1, p2, p3, p4);
}

#ifdef NMINTELFB_VIRTUAL
// vf181: nub class for the virtual panel under the Intel VF PCI device (no NVRM here).
class IntelVirtualFBVirtualNub : public IOService {
    OSDeclareDefaultStructors(IntelVirtualFBVirtualNub)
};
OSDefineMetaClassAndStructors(IntelVirtualFBVirtualNub, IOService)

// Test loader: attaches a virtual panel under the NVIDIA PCI device on demand, the way the real driver will place the
// Intel panel so WindowServer composites it on the NVIDIA accelerator.
class IntelVirtualFBLoader : public IOService {
    OSDeclareDefaultStructors(IntelVirtualFBLoader)
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
};
OSDefineMetaClassAndStructors(IntelVirtualFBLoader, IOService)
static int gAttach = 0;
/*
 * Attach the virtual panel nub under the Intel PCI device (idempotent).
 * Called by the debug.nmintelfb_attach sysctl and, when the
 * nmintelfb_attach=1 boot arg is present, by IntelVirtualFBLoader::start so
 * the framebuffer exists BEFORE WindowServer init enumerates GPUs
 * (late attach after WS init is never adopted as a CG display).
 */
static int attach_virtual_panel()
{
    // review 6.7: atomic claim (the loader and the sysctl can race); reset on every failure path.
    if (!OSCompareAndSwap(0, 1, (volatile UInt32 *)&gAttach)) return 0;
    { int off = 0; if (PE_parse_boot_argn("xegfxoff", &off, sizeof(off)) && off) { IFBLOG("xegfxoff: inert (safe mode) -- panel not attached"); gAttach = 0; return -1; } }
    if (nmifbOff()) { IFBLOG("off by boot-arg (-nmintelfboff/-intelgpuoff) -- panel not attached"); gAttach = 0; return -1; }
    // A spare NVRMDisplay nub under NVRM (NVRM's own class), marked as the Intel panel: IntelVirtualFB claims it ahead of
    // NVRMFB, so the panel sits where NVRMFB does (GPU -> NVRM -> NVRMDisplay -> framebuffer). Starting a framebuffer
    // directly on the NVIDIA PCI device hung the kernel.
    // vf181: find the Intel VF PCI device; review 6.7: any Intel display device this driver supports (display_ids.inc),
    // not a hardcoded 8086:7d67.
    IOPCIDevice *pci = nullptr;
    if (OSDictionary *m = IOService::serviceMatching("IOPCIDevice")) {
        if (OSIterator *it = IOService::getMatchingServices(m)) {
            while (OSObject *o = it->getNextObject()) {
                IOPCIDevice *d = OSDynamicCast(IOPCIDevice, o);

                if (d && d->configRead16(kIOPCIConfigVendorID) == 0x8086 &&
                    displayVersion(d->configRead16(kIOPCIConfigDeviceID))) {
                    pci = d; pci->retain();
                    IFBLOG("attach: Intel display PCI device 8086:%04x (display version %u)",
                           d->configRead16(kIOPCIConfigDeviceID), displayVersion(d->configRead16(kIOPCIConfigDeviceID)));
                    break;
                }
            }
            it->release();
        }
        m->release();
    }
    if (!pci) { IFBLOG("attach: no supported Intel display PCI device"); gAttach = 0; return ENODEV; }
    /* vf184 (review): dedicated nub under IGPU@4 (PM joins via IGPU@4;
     * avoids colliding with IGPU@4's existing IONDRVFramebuffer and
     * re-registering the live PCI device). PM panic root cause was
     * IOFBDependentID ordering, not the nub. */
    IOService *nub = OSDynamicCast(IOService, OSMetaClass::allocClassWithName("IntelVirtualFBVirtualNub"));
    if (!nub || !nub->init()) { OSSafeReleaseNULL(nub); pci->release(); gAttach = 0; return ENOMEM; }
    nub->setProperty("nm-intel-panel", kOSBooleanTrue);
    if (!nub->attach(pci)) { nub->release(); pci->release(); gAttach = 0; return EIO; }
    pci->release();
    nub->registerService();
    nub->release();
    IFBLOG("attach: IntelVirtualFBVirtualNub published under Intel PCI device");
    return 0;
}
static int nmintelfb_attach_sysctl SYSCTL_HANDLER_ARGS
{
    int v = gAttach, err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr || v != 1 || gAttach == 1) return err;
    return attach_virtual_panel();
}
SYSCTL_PROC(_debug, OID_AUTO, nmintelfb_attach, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN, nullptr, 0,
            nmintelfb_attach_sysctl, "I", "1 = attach the virtual panel under the NVIDIA display device (test build)");
bool IntelVirtualFBLoader::start(IOService *provider)
{
    // review 6.7: check the inert switches before IOService::start, so a disabled loader never leaves the
    // superclass started without a stop.
    if (nmifbOff()) { IFBLOG("off by boot-arg (-nmintelfboff/-intelgpuoff): loader inert"); return false; }
    if (!IOService::start(provider)) return false;
    sysctl_register_oid(&sysctl__debug_nmintelfb_attach);
    // Boot-arg auto-attach: publish the virtual panel during kext load,
    // before WindowServer init enumerates GPUs (~8s after kext load at
    // boot). Late attach (minutes later) is never adopted as a display.
    uint32_t boot_arg = 0;
    if (PE_parse_boot_argn("nmintelfb_attach", &boot_arg, sizeof(boot_arg)) && boot_arg) {
        int rc = attach_virtual_panel();
        IFBLOG("loader boot-arg auto-attach rc=%d", rc);
    } else {
        IFBLOG("loader idle until debug.nmintelfb_attach=1");
    }
    return true;
}
void IntelVirtualFBLoader::stop(IOService *provider)
{
    sysctl_unregister_oid(&sysctl__debug_nmintelfb_attach);
    IOService::stop(provider);
}
#endif

#ifdef NMINTELFB_VIRTUAL
/* vf185: IOAccelerator shim ported from virtio-gpu-osx (BSD 3-clause,
 * virtio-gpu-osx contributors) - minimal IOAccelSurface user-client so
 * WindowServer adopts the virtual panel via its software-compositing
 * path (dirty-rect flush into fVBuf). Adaptations: IntelVirtualFB provider,
 * Intel identity, flush blits into the virtual surface (no host transfer). */
#include <IOKit/graphics/IOAccelerator.h>
#include <IOKit/graphics/IOAccelSurfaceConnect.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/graphics/IOGraphicsInterfaceTypes.h>
/* <wtl> Runtime log level (debug.nmintelfb_loglevel, default 1): raise to 3 to
 * see flush-rect traffic (NMIFBLOG2(3,...) sites were compile-time eliminated
 * under the old <=1 gate). </wtl> */
static int gNMIFBLogLevel = 1;
#define NMIFBLOG2(level, ...) do { if ((level) <= gNMIFBLogLevel) IOLog("IntelVirtualFB: " __VA_ARGS__); } while (0)
SYSCTL_INT(_debug, OID_AUTO, nmintelfb_loglevel, CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN, &gNMIFBLogLevel, 1,
           "IntelVirtualFB shim log level (1=normal, 3=flush rects)");
/*
 * IntelVirtualFBAccelUserClient.h — minimal IOAccelerator user-client stubs
 */



class IntelVirtualFBAccelShim;

/* Maximum number of visible rects stored from setShape.
 * The IOAccelDeviceRegion struct has no defined upper limit on num_rects.
 * WindowServer has been observed sending up to 8 rects; 16 provides headroom.
 * Rects beyond this limit are silently dropped (with a warning log). */
#define VGPU_MAX_SURFACE_RECTS 16

/* ── IntelVirtualFBSurface — surface with real backing memory ───────────────── */
class IntelVirtualFBSurface : public OSObject
{
    OSDeclareDefaultStructors(IntelVirtualFBSurface);
public:
    static IntelVirtualFBSurface* withID(IOAccelID id);
    virtual void free() override;

    /* Allocate backing memory for the surface dimensions.
     * Surfaces are software-only (guest RAM). On flush, their content
     * is blitted to the FB at (m_pos_x, m_pos_y) before host transfer. */
    bool ensureBacking(class IntelVirtualFBAccelShim* shim);

    /* Use an external descriptor as backing (e.g., the framebuffer).
     * The surface RETAINS it for its lifetime (review 1.7) and releases
     * that reference in free(). */
    void setExternalBacking(IOBufferMemoryDescriptor* ext, IOByteCount len);

    /* Map backing into a client task. Returns mapped address or 0.
     * Keeps one mapping per task (review 1.2), all released by unmapFromTask. */
    mach_vm_address_t mapInTask(task_t task);
    mach_vm_address_t mappedAddressLocked(task_t task) const;

    /* Unmap from all client tasks. */
    void unmapFromTask();

    /* review 1.1/6.3: snapshot rectangle blit to the live framebuffer. Returns
     * true if pixels were copied; takes m_lock for the metadata snapshot and
     * validates backing length/stride/bounds (never reads/writes out of range). */
    bool flushTo(IntelVirtualFB* fb);

    void lock() { if (m_lock) IORecursiveLockLock(m_lock); }
    void unlock() { if (m_lock) IORecursiveLockUnlock(m_lock); }

    IOAccelID                  m_id;
    UInt32                     m_mode;
    UInt32                     m_width, m_height, m_row_bytes;
    SInt16                     m_pos_x, m_pos_y; /* position on display from setShape bounds */
    uint32_t                   m_num_rects;      /* visible rects from setShape (0=full bounds) */
    IOAccelBounds              m_rects[VGPU_MAX_SURFACE_RECTS]; /* visible rect array */
    IOBufferMemoryDescriptor*  m_backing;
    IOByteCount                m_length;
    bool                       m_external_backing; /* if true, don't complete backing (we still retain it) */
    struct TaskMap { task_t task; IOMemoryMap* map; TaskMap* next; };
    TaskMap*                   m_maps;            /* one mapping per task, released in unmapFromTask/free */
    IORecursiveLock*           m_lock;            /* review 1.2/6.3: metadata/backing lock */
    class IntelVirtualFBAccelShim* m_shim;        /* for budget release (review 1.2) */
    void*                      m_owner;           /* user client that created it (review 1.2) */
};

/* ── IntelVirtualFBContext — minimal context state tracking ─────────────────── */
class IntelVirtualFBContext : public OSObject
{
    OSDeclareDefaultStructors(IntelVirtualFBContext);
public:
    static IntelVirtualFBContext* withID(uint32_t id);
    uint32_t m_id;
};

class IntelVirtualFBAccelUserClient : public IOUserClient
{
    OSDeclareDefaultStructors(IntelVirtualFBAccelUserClient);

private:
    IntelVirtualFBAccelShim* m_shim;
    task_t              m_owning_task;
    UInt32              m_type;
    IOAccelID           m_surface_id;   /* Surface owned by this client */
    OSDictionary*       m_contexts;
    uint32_t            m_next_context_id;

    /* Safe teardown (pattern from AppleIntelTGLIOAccelerator).
     * Prevents panics if WindowServer crashes during a lock/flush. */
    volatile bool       m_terminated;
#if defined(VGPU_ZEROCOPY_FLUSH) || defined(VGPU_THIN_SURFACE)
    IOMemoryMap*        m_fb_map;       /* FB mapped into client task for zero-copy */
#endif
#ifdef VGPU_THIN_SURFACE
    /* Lightweight surface state — no OSObject, no backing allocation.
     * WindowServer writes directly into the FB via the offset address
     * returned from lock. Only position, size, and visible rects needed. */
    struct {
        SInt16      pos_x, pos_y;
        uint32_t    width, height;
        uint32_t    num_rects;
        IOAccelBounds rects[VGPU_MAX_SURFACE_RECTS];
    } m_thin;
#endif

    static const char* typeName(UInt32 type);
    const char* selectorName(uint32_t selector);
    IntelVirtualFBSurface* findSurface(IOAccelID id);

public:
    virtual void free() override;

    virtual bool initWithTask(task_t owningTask, void* securityID,
                              UInt32 type, OSDictionary* properties) override;
    virtual bool start(IOService* provider) override;
    virtual void stop(IOService* provider) override;
    virtual IOReturn clientClose() override;
    virtual IOReturn clientDied() override;
    virtual IOExternalMethod* getTargetAndMethodForIndex(IOService** targetP,
                                                         UInt32 index) override;
    virtual IOReturn externalMethod(uint32_t selector,
                                    IOExternalMethodArguments* arguments,
                                    IOExternalMethodDispatch* dispatch,
                                    OSObject* target,
                                    void* reference) override;

    virtual IOReturn clientMemoryForType(UInt32 type, IOOptionBits* options,
                                         IOMemoryDescriptor** memory) override;

    IOReturn extCreate(IOOptionBits options, IOAccelID requestedID, IOAccelID* idOut);
    IOReturn extDestroy(IOOptionBits options, IOAccelID id);
};


/*
 * IntelVirtualFBAccelShim.h — optional IOAccelerator shim for diagnostics
 */



class IntelVirtualFB;

class IntelVirtualFBAccelShim : public IOAccelerator
{
    OSDeclareDefaultStructors(IntelVirtualFBAccelShim);

private:
    IntelVirtualFB* m_framebuffer;
    OSDictionary*         m_surfaces;
    IOAccelID             m_fb_surface_id; /* Surface currently using FB backing (0=none) */
    char                  m_types[512];
    uint64_t              m_total_surface_memory;
    uint64_t              m_allocated_memory;
    IOLock*               m_mem_lock;
    IOLock*               m_surface_lock;   /* review 1.2: guards m_surfaces and ownership */

public:
    IntelVirtualFB* getFramebuffer() const { return m_framebuffer; }
    OSDictionary*         getSurfaceRegistry() const { return m_surfaces; }
    IOLock*               getSurfaceLock() const { return m_surface_lock; }

    /* review 1.2: registry helpers; all return/insert RETAINED surfaces. */
    IntelVirtualFBSurface* surfaceLookup(IOAccelID id) {
        if (!m_surfaces || !m_surface_lock) return nullptr;
        char key[16]; snprintf(key, sizeof(key), "%u", (uint32_t)id);
        IOLockLock(m_surface_lock);
        IntelVirtualFBSurface* s = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject(key));
        if (s) s->retain();
        IOLockUnlock(m_surface_lock);
        return s;
    }
    /* Get existing (retained) or create with owner; fails if another owner holds it. */
    IntelVirtualFBSurface* surfaceGetOrCreate(IOAccelID id, void* owner) {
        if (!m_surfaces || !m_surface_lock) return nullptr;
        char key[16]; snprintf(key, sizeof(key), "%u", (uint32_t)id);
        IOLockLock(m_surface_lock);
        IntelVirtualFBSurface* s = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject(key));
        if (s) {
            if (s->m_owner && owner && s->m_owner != owner) { IOLockUnlock(m_surface_lock); return nullptr; }
            s->retain();
            IOLockUnlock(m_surface_lock);
            return s;
        }
        IOLockUnlock(m_surface_lock);
        s = IntelVirtualFBSurface::withID(id);
        if (!s) return nullptr;
        s->m_owner = owner;
        IOLockLock(m_surface_lock);
        IntelVirtualFBSurface* ex = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject(key));
        if (ex) {
            if (ex->m_owner && owner && ex->m_owner != owner) { IOLockUnlock(m_surface_lock); s->release(); return nullptr; }
            ex->retain();
            IOLockUnlock(m_surface_lock);
            s->release();
            return ex;
        }
        m_surfaces->setObject(key, s);   // registry retains; caller keeps the original +1
        IOLockUnlock(m_surface_lock);
        return s;
    }
    IntelVirtualFBSurface* surfaceTake(IOAccelID id) {
        if (!m_surfaces || !m_surface_lock) return nullptr;
        char key[16]; snprintf(key, sizeof(key), "%u", (uint32_t)id);
        IOLockLock(m_surface_lock);
        IntelVirtualFBSurface* s = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject(key));
        if (s) { s->retain(); m_surfaces->removeObject(key); }
        IOLockUnlock(m_surface_lock);
        return s;
    }
    IntelVirtualFBSurface* surfaceTakeOwned(IOAccelID id, void* owner, bool* denied) {
        if (denied) *denied = false;
        if (!m_surfaces || !m_surface_lock) return nullptr;
        char key[16]; snprintf(key, sizeof(key), "%u", (uint32_t)id);
        IOLockLock(m_surface_lock);
        IntelVirtualFBSurface* s = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject(key));
        if (!s) { IOLockUnlock(m_surface_lock); return nullptr; }
        if (s->m_owner && s->m_owner != owner) {
            if (denied) *denied = true;
            IOLockUnlock(m_surface_lock);
            return nullptr;
        }
        s->retain();
        m_surfaces->removeObject(key);
        IOLockUnlock(m_surface_lock);
        return s;
    }
    void surfaceRemoveOwner(void* owner) {
        if (!m_surfaces || !m_surface_lock || !owner) return;
        IOLockLock(m_surface_lock);
        OSCollectionIterator* it = OSCollectionIterator::withCollection(m_surfaces);
        if (it) {
            OSArray* keys = OSArray::withCapacity(m_surfaces->getCount());
            if (keys) {
                while (OSString* key = OSDynamicCast(OSString, it->getNextObject())) {
                    IntelVirtualFBSurface* s = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject(key));
                    if (s && s->m_owner == owner) keys->setObject(key);
                }
                for (uint32_t i = 0; i < keys->getCount(); i++)
                    if (OSString* k = OSDynamicCast(OSString, keys->getObject(i))) m_surfaces->removeObject(k);
                keys->release();
            }
            it->release();
        }
        IOLockUnlock(m_surface_lock);
    }

    bool reserveMemory(uint64_t size) {
        IOLockLock(m_mem_lock);
        if (m_allocated_memory + size > m_total_surface_memory) {
            IOLockUnlock(m_mem_lock);
            return false;
        }
        m_allocated_memory += size;
        IOLockUnlock(m_mem_lock);
        return true;
    }
    void releaseMemory(uint64_t size) {
        IOLockLock(m_mem_lock);
        if (size > m_allocated_memory) m_allocated_memory = 0;
        else m_allocated_memory -= size;
        IOLockUnlock(m_mem_lock);
    }

    /* Only one surface may use framebuffer backing at a time. Thread-safe. */
    bool claimFBBacking(IOAccelID id) {
        IOLockLock(m_mem_lock);
        if (m_fb_surface_id == 0 || m_fb_surface_id == id) {
            m_fb_surface_id = id;
            IOLockUnlock(m_mem_lock);
            return true;
        }
        IOLockUnlock(m_mem_lock);
        return false;
    }
    void releaseFBBacking(IOAccelID id) {
        IOLockLock(m_mem_lock);
        if (m_fb_surface_id == id) m_fb_surface_id = 0;
        IOLockUnlock(m_mem_lock);
    }

    /* Invalidate all surfaces with external (framebuffer) backing.
     * Called from setDisplayMode when the framebuffer layout changes. */
    void invalidateExternalSurfaces();
    virtual bool init(OSDictionary* dictionary = nullptr) override;
    virtual void free() override;
    virtual bool start(IOService* provider) override;
    virtual void stop(IOService* provider) override;
    virtual IOReturn newUserClient(task_t owningTask, void* securityID,
                                   UInt32 type, IOUserClient** handler) override;
};


/*
 * IntelVirtualFBAccelShim.cpp — optional IOAccelerator shim for diagnostics
 */



#define CLASS IntelVirtualFBAccelShim
#define super IOAccelerator
OSDefineMetaClassAndStructors(IntelVirtualFBAccelShim, IOAccelerator);

bool CLASS::init(OSDictionary* dictionary)
{
    if (!super::init(dictionary)) return false;
    m_framebuffer = nullptr;
    m_surfaces = OSDictionary::withCapacity(16);
    m_fb_surface_id = 0;

    /* Default limit: 1024MB. Can be overridden via nmintelfb_surface_mem=N boot-arg. */
    uint32_t mem_mb = 1024;
    PE_parse_boot_argn("nmintelfb_surface_mem", &mem_mb, sizeof(mem_mb));
    m_total_surface_memory = (uint64_t)mem_mb * 1024 * 1024;

    m_allocated_memory = 0;
    m_mem_lock = IOLockAlloc();
    m_surface_lock = IOLockAlloc();
    bzero(m_types, sizeof(m_types));
    return (m_surfaces != nullptr && m_mem_lock != nullptr && m_surface_lock != nullptr);
}

void CLASS::free()
{
    if (m_surfaces) {
        m_surfaces->release();
        m_surfaces = nullptr;
    }
    if (m_surface_lock) {
        IOLockFree(m_surface_lock);
        m_surface_lock = nullptr;
    }
    if (m_mem_lock) {
        IOLockFree(m_mem_lock);
        m_mem_lock = nullptr;
    }
    super::free();
}

bool CLASS::start(IOService* provider)
{
    IFBLOG("accel-shim: start provider=%s", provider ? provider->getMetaClass()->getClassName() : "<null>");
    if (!super::start(provider)) { IFBLOG("accel-shim: super::start failed"); return false; }

    m_framebuffer = OSDynamicCast(IntelVirtualFB, provider);
    if (!m_framebuffer) {
        NMIFBLOG2(1, "accel-shim: provider is not IntelVirtualFB");
        return false;
    }

    int path_len = (int)sizeof(m_types) - 1;
    if (!getPath(m_types, &path_len, gIOServicePlane))
        m_types[0] = '\0';
    else
        m_types[(path_len >= 0 && path_len < (int)sizeof(m_types)) ? path_len : (int)sizeof(m_types) - 1] = '\0';

    /* ── Identity ─────────────────────────────────────────────────────── */
    setProperty("IOClass", "IntelVirtualFBAccelShim");
    setProperty("IOMatchCategory", "IOAccelerator");

    /* IOAccelTypes must be the IOService path string — IOAccelFindAccelerator()
     * reads this to locate the accelerator from the framebuffer. */
    setProperty("IOAccelTypes", m_types);
    setProperty("IOAccelIndex", (uint64_t)0, 32U);         /* first (only) accelerator */
    setProperty("IOAccelRevision", (uint64_t)kCurrentGraphicsInterfaceRevision, 32U);

    /* ── Supported client types bitmask (from AppleIntelTGLIOAccelerator) ─
     * Tells WindowServer/SkyLight which newUserClient types we handle.
     *   Bit 0  (0x001) = IOAccelSurface          (Type 0) — surface lock/unlock/flush
     *   Bit 1  (0x002) = IOAccelContext2          (Type 1) — rendering context
     *   Bit 4  (0x010) = IOAccelDisplayPipe       (Type 4) — device/caps
     * We handle types 0, 1, and 4. */
    enum {
        kAccelTypeSurface     = (1 << 0),   /* Type 0: IOAccelSurface */
        kAccelTypeContext      = (1 << 1),   /* Type 1: IOAccelContext2 */
        kAccelTypeDisplayPipe  = (1 << 4),   /* Type 4: display/device */
    };
    setProperty("IOAcceleratorTypes", (uint64_t)(kAccelTypeSurface | kAccelTypeContext | kAccelTypeDisplayPipe), 32U);

    /* ── Capabilities ─────────────────────────────────────────────────── */
    enum {
        kAccelCapBlit  = (1 << 0),  /* surface blit */
        kAccelCapFill  = (1 << 1),  /* surface fill */
        kAccelCapAlpha = (1 << 2),  /* alpha compositing */
    };
    setProperty("IOAccelCaps", (uint64_t)(kAccelCapBlit | kAccelCapFill | kAccelCapAlpha), 32U);

    /* ── Surface support flags ────────────────────────────────────────── */
    setProperty("IOAccelSurfaceSupported", kOSBooleanTrue);
    setProperty("IOSurfaceSupported", kOSBooleanTrue);

    /* ── Memory info ──────────────────────────────────────────────────── */
    IntelVirtualFB* fb = OSDynamicCast(IntelVirtualFB, provider);
    if (fb) {
        setProperty("IOAccelVideoMemorySize", (uint64_t)fb->getVirtualSurfaceSize(), 64U);
    }
    setProperty("IOAccelMemorySize", (uint64_t)m_total_surface_memory, 64U);

    /* ── GPU identification ───────────────────────────────────────────── */
    setProperty("model", "Intel Arrow Lake VF (virtual)");
    setProperty("vendor-id", (uint64_t)0x8086, 32U);
    setProperty("device-id", (uint64_t)0x7D67, 32U);

    /* ── Internal marker ──────────────────────────────────────────────── */
    setProperty("IntelVirtualFBAccelShim", kOSBooleanTrue);

    /* Do NOT set IOGLBundleName, IOOpenGLRenderer, MetalPluginName, or
     * IOGPUAcceleratorPresent — we don't provide GL/Metal rendering.
     * Setting these causes Core Animation to attempt GPU rendering
     * (CARenderOGLNew) which crashes. We only provide surface management
     * for WindowServer's software compositing path. */
    /* Opt-in exception for bringing the Metal path up: with nmintelfb_metal=1
     * the plugin name is published so Metal enumerates this accelerator and
     * loads /Library/GPUBundles/NVMTLDriver.bundle. Default off: the
     * software-compositing path above is what works today. */
    {
        int metal = 0;
        if (PE_parse_boot_argn("nmintelfb_metal", &metal, sizeof metal) && metal) {
            // What the Metal framework reads from an accelerator, exactly as the working XeGfxAccel plist had it:
            // MetalPluginName is a PATH relative to /System/Library/GPUBundles (../../../Library/GPUBundles/NVMTLDriver
            // resolves to /Library/GPUBundles/NVMTLDriver), not the bare bundle name, plus the class inside it.
            setProperty("MetalPluginName", "../../../Library/GPUBundles/NVMTLDriver");
            setProperty("MetalPluginClassName", "NVMTLDevice");
            IFBLOG("accel-shim: MetalPluginName/ClassName published by boot-arg nmintelfb_metal=1 (GPU rendering - the documented Core Animation crash risk)");
        }
    }

    NMIFBLOG2(1, "accel-shim: start provider=%s path=%s",
            provider ? provider->getMetaClass()->getClassName() : "<null>",
            m_types[0] ? m_types : "<none>");
    sysctl_register_oid(&sysctl__debug_nmintelfb_loglevel);
    return true;
}

void CLASS::invalidateExternalSurfaces()
{
    if (!m_surfaces || !m_surface_lock) return;
    IntelVirtualFB *fb = m_framebuffer;
    uint32_t fb_w = 0, fb_h = 0, fb_stride = 0;
    IOBufferMemoryDescriptor *fb_buf = nullptr;
    IOByteCount fb_len = 0;
    if (fb) fb->getModeSnapshot(&fb_w, &fb_h, &fb_stride, &fb_buf, &fb_len);
    uint32_t count = 0;
    IOLockLock(m_surface_lock);
    OSCollectionIterator* iter = OSCollectionIterator::withCollection(m_surfaces);
    if (iter) {
        while (OSString* key = OSDynamicCast(OSString, iter->getNextObject())) {
            IntelVirtualFBSurface* surface = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject(key));
            if (!surface || !surface->m_external_backing) continue;
            surface->lock();
            surface->unmapFromTask();   // maps the old geometry? unmap for safety; next lock remaps
            if (surface->m_id == 0x80000000U && fb_buf && fb_stride) {
                // review 6.3: keep the global FB surface attached, with the new geometry/stride
                surface->setExternalBacking(fb_buf, fb_len);
                surface->m_width = fb_w;
                surface->m_height = fb_h;
                surface->m_row_bytes = fb_stride * 4U;
            } else {
                if (surface->m_backing && surface->m_external_backing) surface->m_backing->release();
                surface->m_backing = nullptr;
                surface->m_length = 0;
                surface->m_external_backing = false;
                surface->m_width = 0;
                surface->m_height = 0;
                surface->m_row_bytes = 0;
            }
            surface->unlock();
            count++;
        }
        iter->release();
    }
    IOLockUnlock(m_surface_lock);
    // keep m_fb_surface_id for the still-attached 0x80000000 surface; zero only if none external
    bool anyFb = false;
    IOLockLock(m_surface_lock);
    if (IntelVirtualFBSurface *g = OSDynamicCast(IntelVirtualFBSurface, m_surfaces->getObject("2147483648")))
        anyFb = g->m_external_backing;
    IOLockUnlock(m_surface_lock);
    if (!anyFb) m_fb_surface_id = 0;
    if (count)
        NMIFBLOG2(2, "accel-shim: invalidated %u external surfaces", count);
}

void CLASS::stop(IOService* provider)
{
    NMIFBLOG2(1, "accel-shim: stop");
    sysctl_unregister_oid(&sysctl__debug_nmintelfb_loglevel);
    super::stop(provider);
}

IOReturn IntelVirtualFB::newUserClient(task_t owningTask, void *securityToken, UInt32 type, IOUserClient **handler)
{
    { static int n = 0; if (n++ < 80) IFBLOG("newUserClient: type %u this %p [%d/80]", (unsigned)type, this, n); }  // <wtl> RE probe attempt6: type5 opens began failing 0xe00002c7 mid-boot </wtl>
    return IOFramebuffer::newUserClient(owningTask, securityToken, type, handler);
}

IOReturn CLASS::newUserClient(task_t owningTask, void* securityID,
                              UInt32 type, IOUserClient** handler)
{
    char procname[64];
    IOReturn ret;
    IntelVirtualFBAccelUserClient* client;

    bzero(procname, sizeof(procname));
    proc_selfname(procname, sizeof(procname));

    NMIFBLOG2(1, "accel-shim: newUserClient proc=%s pid=%d type=%u owningTask=%p securityID=%p handler_out=%p",
            procname, proc_selfpid(), (uint32_t)type, owningTask, securityID, handler);

    if (!handler)
        return kIOReturnBadArgument;

    switch (type) {
        case 0:  /* IOAccelSurface — surface lock/unlock/flush (WindowServer compositing) */
        case 1:  /* IOAccelContext2 — rendering context (Metal/GL stub) */
        case 4:  /* device/caps — GetAcceleratorInfo, context management (type meaning may differ from Intel) */
            client = OSTypeAlloc(IntelVirtualFBAccelUserClient);
            if (!client) {
                NMIFBLOG2(1, "accel-shim: failed to allocate user client for type=%u", (uint32_t)type);
                return kIOReturnNoMemory;
            }

            if (!client->initWithTask(owningTask, securityID, type, nullptr)) {
                NMIFBLOG2(1, "accel-shim: initWithTask failed for type=%u", (uint32_t)type);
                client->release();
                return kIOReturnError;
            }

            if (!client->attach(this)) {
                NMIFBLOG2(1, "accel-shim: attach failed for type=%u", (uint32_t)type);
                client->release();
                return kIOReturnError;
            }

            if (!client->start(this)) {
                NMIFBLOG2(1, "accel-shim: start failed for type=%u", (uint32_t)type);
                client->detach(this);
                client->release();
                return kIOReturnError;
            }

            *handler = client;
            ret = kIOReturnSuccess;
            break;
        default:
            ret = kIOReturnBadArgument;
            break;
    }

    NMIFBLOG2(1, "accel-shim: newUserClient proc=%s pid=%d type=%u ret=0x%x handler=%p class=%s",
            procname, proc_selfpid(), (uint32_t)type,
            ret,
            handler ? *handler : nullptr,
            (handler && *handler && (*handler)->getMetaClass())
                ? (*handler)->getMetaClass()->getClassName()
                : "<null>");

    return ret;
}

/*
 * IntelVirtualFBAccelUserClient.cpp — minimal IOAccelerator user-client stubs
 */



#define CLASS IntelVirtualFBAccelUserClient
#define super IOUserClient

static volatile SInt32 s_next_surface_id = 100; /* global surface ID counter */

OSDefineMetaClassAndStructors(IntelVirtualFBSurface, OSObject);

IntelVirtualFBSurface* IntelVirtualFBSurface::withID(IOAccelID id)
{
    IntelVirtualFBSurface* me = OSTypeAlloc(IntelVirtualFBSurface);
    if (me && !me->init()) {
        me->release();
        return nullptr;
    }
    if (me) {
        me->m_lock = IORecursiveLockAlloc();
        if (!me->m_lock) { me->release(); return nullptr; }
        me->m_id = id;
        me->m_mode = 0;
        me->m_width = 0;
        me->m_height = 0;
        me->m_row_bytes = 0;
        me->m_pos_x = 0;
        me->m_pos_y = 0;
        me->m_num_rects = 0;
        bzero(me->m_rects, sizeof(me->m_rects));
        me->m_backing = nullptr;
        me->m_length = 0;
        me->m_external_backing = false;
        me->m_maps = nullptr;
        me->m_shim = nullptr;
        me->m_owner = nullptr;
    }
    return me;
}

void IntelVirtualFBSurface::free()
{
    unmapFromTask();
    lock();
    if (m_backing) {
        if (!m_external_backing) {
            if (m_shim) m_shim->releaseMemory(m_length);   // review 1.2: return budget on destroy
            m_backing->complete();
        }
        m_backing->release();
        m_backing = nullptr;
    }
    m_length = 0;
    unlock();
    if (m_lock) { IORecursiveLockFree(m_lock); m_lock = nullptr; }
    OSObject::free();
}

void IntelVirtualFBSurface::setExternalBacking(IOBufferMemoryDescriptor* ext, IOByteCount len)
{
    lock();
    unmapFromTask();
    if (m_backing) {
        if (!m_external_backing) {
            if (m_shim) m_shim->releaseMemory(m_length);
            m_backing->complete();
        }
        m_backing->release();
    }
    m_backing = ext;
    if (ext) ext->retain();   // review 1.7: the surface holds its own reference (fVBuf may go first)
    m_length = len;
    m_external_backing = (ext != nullptr);
    unlock();
    NMIFBLOG2(3, "surface %u: using external backing (%u bytes)",
            (uint32_t)m_id, (uint32_t)len);
}

bool IntelVirtualFBSurface::ensureBacking(IntelVirtualFBAccelShim* shim)
{
    lock();
    if (m_width == 0 || m_height == 0 || m_row_bytes == 0 || m_row_bytes < (uint64_t)m_width * 4U) {
        unlock();
        return false;
    }
    IOByteCount needed = (IOByteCount)m_row_bytes * m_height;

    /* External backing (e.g., FB surface 0x80000000): must be large enough (review 1.1). */
    if (m_external_backing && m_backing) {
        bool ok = m_length >= needed;
        unlock();
        return ok;
    }

    /* Already have memory large enough */
    if (m_backing && m_length >= needed) { unlock(); return true; }

    /* Release old backing if too small */
    unmapFromTask();
    if (m_backing) {
        if (!m_external_backing) {
            if (m_shim) m_shim->releaseMemory(m_length);
            m_backing->complete();
        }
        m_backing->release();
    }
    m_backing = nullptr;
    m_length = 0;
    m_external_backing = false;

    /* Check memory budget (needed computed from validated geometry above) */
    if (shim && !shim->reserveMemory(needed)) {
        unlock();
        NMIFBLOG2(1, "surface %u: memory limit exceeded (%ux%u stride=%u, requested %u bytes)",
                (uint32_t)m_id, m_width, m_height, m_row_bytes, (uint32_t)needed);
        return false;
    }

    /* Allocate guest RAM (software-only, no VirtIO resource needed).
     * Flush will blit this to the FB at (m_pos_x, m_pos_y). */
    m_backing = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared,
        needed, page_size);
    if (!m_backing) {
        if (shim) shim->releaseMemory(needed);
        unlock();
        return false;
    }

    if (m_backing->prepare() != kIOReturnSuccess) {
        if (shim) shim->releaseMemory(needed);
        m_backing->release();
        m_backing = nullptr;
        unlock();
        return false;
    }

    bzero(m_backing->getBytesNoCopy(), needed);
    m_length = needed;
    m_shim = shim;
    unlock();

    NMIFBLOG2(2, "surface %u: allocated %u bytes backing (%ux%u stride=%u pos=%d,%d)",
            (uint32_t)m_id, (uint32_t)needed, m_width, m_height, m_row_bytes,
            m_pos_x, m_pos_y);
    return true;
}

mach_vm_address_t IntelVirtualFBSurface::mappedAddressLocked(task_t task) const
{
    for (TaskMap* m = m_maps; m; m = m->next)
        if (m->task == task) return m->map->getAddress();
    return 0;
}

mach_vm_address_t IntelVirtualFBSurface::mapInTask(task_t task)
{
    lock();
    if (!m_backing) { unlock(); return 0; }
    /* review 1.2: one mapping per task; never release another task's live mapping. */
    for (TaskMap* m = m_maps; m; m = m->next)
        if (m->task == task) {
            mach_vm_address_t a = m->map->getAddress();
            unlock();
            return a;
        }
    IOMemoryMap* map = m_backing->createMappingInTask(task, 0, kIOMapAnywhere | kIOMapDefaultCache);
    if (!map) { unlock(); return 0; }
    TaskMap* tm = static_cast<TaskMap*>(IOMalloc(sizeof(TaskMap)));
    if (!tm) { map->release(); unlock(); return 0; }
    tm->task = task; tm->map = map; tm->next = m_maps;
    m_maps = tm;
    mach_vm_address_t addr = map->getAddress();
    unlock();
    NMIFBLOG2(3, "surface %u: mapped at 0x%llx in task",
            (uint32_t)m_id, (uint64_t)addr);
    return addr;
}

void IntelVirtualFBSurface::unmapFromTask()
{
    lock();
    TaskMap* m = m_maps;
    m_maps = nullptr;
    while (m) {
        TaskMap* nx = m->next;
        if (m->map) m->map->release();
        IOFree(m, sizeof(TaskMap));
        m = nx;
    }
    unlock();
}

bool IntelVirtualFBSurface::flushTo(IntelVirtualFB* fb)
{
    if (!fb) return false;
    IOBufferMemoryDescriptor* backing = nullptr;
    uint32_t w = 0, h = 0, row_bytes = 0, nrects = 0;
    SInt16 bx = 0, by = 0;
    IOAccelBounds rects[VGPU_MAX_SURFACE_RECTS];
    IOByteCount len = 0;
    bool external = false;
    lock();
    backing = m_backing;
    if (backing) backing->retain();
    w = m_width; h = m_height; row_bytes = m_row_bytes;
    bx = m_pos_x; by = m_pos_y; nrects = m_num_rects;
    memcpy(rects, m_rects, sizeof(rects));
    len = m_length; external = m_external_backing;
    unlock();
    bool did = false;
    if (!backing || external || w <= 1 || h <= 1 || row_bytes < (uint64_t)w * 4U ||
        (uint64_t)len < (uint64_t)row_bytes * h) {
        if (backing) backing->release();
        return false;
    }
    uint32_t fb_w = 0, fb_h = 0, fb_stride = 0;
    IOBufferMemoryDescriptor* fb_buf = nullptr;
    IOByteCount fb_len = 0;
    fb->getModeSnapshot(&fb_w, &fb_h, &fb_stride, &fb_buf, &fb_len);
    if (!fb_buf || fb_w == 0 || fb_h == 0 || fb_stride < fb_w ||
        (uint64_t)fb_len < (uint64_t)fb_stride * 4U * fb_h) {
        backing->release();
        return false;
    }
    uint8_t* src = static_cast<uint8_t*>(backing->getBytesNoCopy());
    uint8_t* dst = static_cast<uint8_t*>(fb_buf->getBytesNoCopy());
    if (!src || !dst) { backing->release(); return false; }
    IOAccelBounds local[VGPU_MAX_SURFACE_RECTS];
    const IOAccelBounds* list = rects;
    if (nrects == 0 || (nrects == 1 && rects[0].x == bx && rects[0].y == by &&
        rects[0].w == (SInt16)w && rects[0].h == (SInt16)h)) {
        local[0].x = bx; local[0].y = by; local[0].w = (SInt16)w; local[0].h = (SInt16)h;
        list = local; nrects = 1;
    } else if (nrects > VGPU_MAX_SURFACE_RECTS) {
        nrects = VGPU_MAX_SURFACE_RECTS;
    }
    const int64_t sx_bounds = bx, sy_bounds = by, sw = w, sh = h;
    for (uint32_t ri = 0; ri < nrects; ri++) {
        const int64_t rx = list[ri].x, ry = list[ri].y, rw = list[ri].w, rh = list[ri].h;
        if (rw <= 0 || rh <= 0) continue;
        int64_t x0 = rx, x1 = rx + rw, y0 = ry, y1 = ry + rh;
        if (x0 < 0) x0 = 0;
        if (y0 < 0) y0 = 0;
        if (x1 > (int64_t)fb_w) x1 = fb_w;
        if (y1 > (int64_t)fb_h) y1 = fb_h;
        if (x0 < sx_bounds) x0 = sx_bounds;
        if (y0 < sy_bounds) y0 = sy_bounds;
        if (x1 > sx_bounds + sw) x1 = sx_bounds + sw;
        if (y1 > sy_bounds + sh) y1 = sy_bounds + sh;
        if (x1 <= x0 || y1 <= y0) continue;   // fully outside / empty (signed 64-bit)
        const int64_t sx = x0 - sx_bounds, sy = y0 - sy_bounds;
        const uint32_t copy_w = (uint32_t)(x1 - x0), copy_h = (uint32_t)(y1 - y0);
        if (sx < 0 || sy < 0 || (uint64_t)sx + copy_w > w || (uint64_t)sy + copy_h > h) continue;
        const uint64_t src_off = (uint64_t)sy * row_bytes + (uint64_t)sx * 4U;
        const uint64_t dst_off = (uint64_t)y0 * fb_stride * 4U + (uint64_t)x0 * 4U;
        const uint64_t row_bytes_u = (uint64_t)row_bytes, fb_row = (uint64_t)fb_stride * 4U;
        if (src_off + row_bytes_u * (copy_h - 1U) + copy_w * 4U > len) continue;
        if (dst_off + fb_row * (copy_h - 1U) + copy_w * 4U > fb_len) continue;
        for (uint32_t row = 0; row < copy_h; row++)
            __builtin_memcpy(dst + dst_off + row * fb_row, src + src_off + row * row_bytes_u, copy_w * 4U);
        did = true;
        NMIFBLOG2(3, "accel-uc: blit rect %u/%u (%lld,%lld,%u,%u) sx=%lld sy=%lld",
                ri + 1, nrects, (long long)x0, (long long)y0, copy_w, copy_h, (long long)sx, (long long)sy);
    }
    backing->release();
    return did;
}

OSDefineMetaClassAndStructors(IntelVirtualFBContext, OSObject);

IntelVirtualFBContext* IntelVirtualFBContext::withID(uint32_t id)
{
    IntelVirtualFBContext* me = OSTypeAlloc(IntelVirtualFBContext);
    if (me && !me->init()) {
        me->release();
        return nullptr;
    }
    if (me) {
        me->m_id = id;
    }
    return me;
}

OSDefineMetaClassAndStructors(IntelVirtualFBAccelUserClient, IOUserClient);

void CLASS::free()
{
    if (m_contexts) {
        m_contexts->release();
        m_contexts = nullptr;
    }
#if defined(VGPU_ZEROCOPY_FLUSH) || defined(VGPU_THIN_SURFACE)
    if (m_fb_map) {
        m_fb_map->release();
        m_fb_map = nullptr;
    }
#endif
    super::free();
}

static const IOExternalMethod s_type0_methods[] = {
    /* 0 */ { nullptr, (IOMethod)&CLASS::extCreate,  kIOUCScalarIScalarO, 2, 1 },
    /* 1 */ { nullptr, (IOMethod)&CLASS::extDestroy, kIOUCScalarIScalarO, 2, 0 },
};

const char* CLASS::typeName(UInt32 type)
{
    /* Apple IOAccelerator client types.
     * Only type 0 is standardized in the public IOAccelClientConnect.h header.
     * Types 1+ are internal to Apple's IOAccelerator framework. The names below
     * are from AppleIntelTGLIOAccelerator (decompiled) and may not map 1:1 to
     * what WindowServer requests from a minimal shim like ours.
     *
     * Intel TGL internal enum:
     *   0  = IOAccelSurface               — surface management (lock/unlock/flush)
     *   1  = IOAccelContext2               — general rendering (Metal)
     *   2  = IOAccelGLContext2             — OpenGL context
     *   3  = IOAccel2DContext2             — 2D operations (WindowServer compositing)
     *   4  = IOAccelDisplayPipeUserClient2 — display pipeline
     *   5  = IOAccelDevice2                — device configuration / capabilities
     *   6  = IOAccelSharedUserClient2      — shared resources
     *   7  = IOAccelVideoContext           — video decode/encode
     *   8  = IOAccelCommandQueue           — Metal command queues
     *   9  = IOAccelGLDrawableUserClient   — GL drawables
     *   32 = IOAccelSurfaceMTL             — Metal surface
     *
     * Our driver receives types 0, 1, and 4 from WindowServer.
     * Type 0 matches the Intel mapping (surface management).
     * Type 1 and 4 may serve different roles in our minimal shim than in
     * a full Intel driver — e.g., our type 4 handles GetAcceleratorInfo
     * and context management, which is IOAccelDevice2 (type 5) on Intel. */
    switch (type) {
        case 0:  return "IOAccelSurface";          /* standardized: surface management */
        case 1:  return "IOAccelContext2";          /* rendering context (GL/Metal stub) */
        case 2:  return "IOAccelGLContext2";        /* Intel: OpenGL context */
        case 3:  return "IOAccel2DContext2";        /* Intel: WindowServer 2D */
        case 4:  return "IOAccelDeviceOrPipe";     /* our driver: device/caps; Intel: display pipe */
        case 5:  return "IOAccelDevice2";           /* Intel: device configuration */
        case 6:  return "IOAccelSharedUserClient2"; /* Intel: shared resources */
        case 7:  return "IOAccelVideoContext";      /* Intel: video decode/encode */
        case 8:  return "IOAccelCommandQueue";      /* Intel: Metal command queues */
        case 9:  return "IOAccelGLDrawableUC";      /* Intel: GL drawables */
        case 32: return "IOAccelSurfaceMTL";        /* Intel: Metal surface */
        default: return "unknown";
    }
}

bool CLASS::initWithTask(task_t owningTask, void* securityID,
                         UInt32 type, OSDictionary* properties)
{
    if (!super::initWithTask(owningTask, securityID, type, properties))
        return false;

    m_shim = nullptr;
    m_owning_task = owningTask;
    m_type = type;
    m_surface_id = 0;
    m_next_context_id = 1;
    m_terminated = false;
#if defined(VGPU_ZEROCOPY_FLUSH) || defined(VGPU_THIN_SURFACE)
    m_fb_map = nullptr;
#endif
#ifdef VGPU_THIN_SURFACE
    bzero(&m_thin, sizeof(m_thin));
#endif

    m_contexts = OSDictionary::withCapacity(8);

    NMIFBLOG2(3, "accel-uc: initWithTask type=%u (%s) owningTask=%p securityID=%p",
            (uint32_t)m_type, typeName(m_type), m_owning_task, securityID);

    return (m_contexts != nullptr);
}

static void nmintelfbShimModeChanged(IntelVirtualFBAccelShim *shim)
{
    if (shim) shim->invalidateExternalSurfaces();
}

IntelVirtualFBSurface* CLASS::findSurface(IOAccelID id)
{
    if (!m_shim) return nullptr;
    return m_shim->surfaceLookup(id);   // review 1.2: returns a retained surface
}

bool CLASS::start(IOService* provider)
{
    if (!super::start(provider))
        return false;

    m_shim = OSDynamicCast(IntelVirtualFBAccelShim, provider);
    if (!m_shim) return false;

    NMIFBLOG2(2, "accel-uc: sizeof(IOAccelSurfaceInformation)=%lu sizeof(IOAccelDeviceRegion)=%lu sizeof(IOAccelBounds)=%lu",
            (unsigned long)sizeof(IOAccelSurfaceInformation),
            (unsigned long)sizeof(IOAccelDeviceRegion),
            (unsigned long)sizeof(IOAccelBounds));

    /* Register the global FB surface (ID 0x80000000) in the shared registry.
     * This surface uses the framebuffer's backing directly (external). */
    {
        IntelVirtualFB* fb = m_shim->getFramebuffer();
        if (fb && fb->getVirtualSurface()) {
            IntelVirtualFBSurface* fb_surface = m_shim->surfaceGetOrCreate(0x80000000U, nullptr);
            if (fb_surface) {
                fb_surface->lock();
                if (!fb_surface->m_backing) {
                    uint32_t fw = 0, fh = 0, fstride = 0;
                    IOBufferMemoryDescriptor *fbuf = nullptr; IOByteCount flen = 0;
                    fb->getModeSnapshot(&fw, &fh, &fstride, &fbuf, &flen);
                    fb_surface->m_width = fw;
                    fb_surface->m_height = fh;
                    fb_surface->m_row_bytes = fstride * 4U;
                    fb_surface->setExternalBacking(fbuf, flen);
                }
                fb_surface->unlock();
                fb_surface->release();   // registry keeps its reference
            }
        }
    }

    NMIFBLOG2(3, "accel-uc: start type=%u (%s) provider=%s",
            (uint32_t)m_type, typeName(m_type),
            provider && provider->getMetaClass() ? provider->getMetaClass()->getClassName() : "<null>");
#ifdef VGPU_THIN_SURFACE
    NMIFBLOG2(1, "accel-uc: flush mode: THIN-SURFACE (minimal, direct FB write)");
#elif defined(VGPU_ZEROCOPY_FLUSH)
    NMIFBLOG2(1, "accel-uc: flush mode: ZERO-COPY (direct FB write)");
#else
    NMIFBLOG2(1, "accel-uc: flush mode: BLIT (surface -> FB copy)");
#endif
    return true;
}

void CLASS::stop(IOService* provider)
{
    NMIFBLOG2(3, "accel-uc: stop type=%u (%s)", (uint32_t)m_type, typeName(m_type));
    m_shim = nullptr;
    super::stop(provider);
}

IOReturn CLASS::clientClose()
{
    NMIFBLOG2(3, "accel-uc: clientClose type=%u (%s)", (uint32_t)m_type, typeName(m_type));
    /* Mark terminated FIRST so any in-flight lock/flush returns early.
     * Pattern from AppleIntelTGLIOAccelerator (activeCallCount + isTerminated). */
    m_terminated = true;
    // review 1.2: drop the client's surfaces (and their memory budget) on close/died.
    if (m_shim) m_shim->surfaceRemoveOwner(this);
    m_surface_id = 0;
    if (!isInactive())
        terminate();
    return kIOReturnSuccess;
}

IOReturn CLASS::clientDied()
{
    NMIFBLOG2(1, "accel-uc: clientDied type=%u (%s)", (uint32_t)m_type, typeName(m_type));
    return clientClose();
}

IOReturn CLASS::clientMemoryForType(UInt32 type, IOOptionBits* options,
                                     IOMemoryDescriptor** memory)
{
    NMIFBLOG2(2, "accel-uc: clientMemoryForType type=%u", (uint32_t)type);

    if (!m_shim || !memory)
        return kIOReturnBadArgument;

    IntelVirtualFB* fb = m_shim->getFramebuffer();
    if (!fb)
        return kIOReturnNotReady;

    /* Type 0 is usually the primary framebuffer/VRAM mapping.
     * getVRAMRange() returns a +1 retained object — do NOT retain again. */
    if (type == 0) {
        IOMemoryDescriptor* fb_mem = (IOMemoryDescriptor*)fb->getApertureRange(kIOFBSystemAperture);
        if (!fb_mem) return kIOReturnNoMemory;

        *memory = fb_mem;  /* already +1 retained from getVRAMRange */

        if (options) {
            *options = kIOMapDefaultCache;
        }
        NMIFBLOG2(3, "accel-uc: clientMemoryForType returning framebuffer memory");
        return kIOReturnSuccess;
    }

    return kIOReturnUnsupported;
}

IOExternalMethod* CLASS::getTargetAndMethodForIndex(IOService** targetP, UInt32 index)
{
    if (m_type != 0 || index >= (sizeof(s_type0_methods) / sizeof(s_type0_methods[0])))
        return nullptr;

    *targetP = this;
    NMIFBLOG2(4, "accel-uc: getTargetAndMethodForIndex type=0 index=%u", (uint32_t)index);
    return (IOExternalMethod*)&s_type0_methods[index];
}

const char* CLASS::selectorName(uint32_t selector)
{
    if (m_type == 0) {
        switch (selector) {
            case 0:  return "kIOAccelSurfaceReadLockOptions";
            case 1:  return "kIOAccelSurfaceReadUnlockOptions";
            case 2:  return "kIOAccelSurfaceGetState";
            case 3:  return "kIOAccelSurfaceWriteLockOptions";
            case 4:  return "kIOAccelSurfaceWriteUnlockOptions";
            case 7:  return "kIOAccelSurfaceSetIDMode";
            case 9:  return "kIOAccelSurfaceSetShape";
            case 10: return "kIOAccelSurfaceFlush";
            case 11: return "kIOAccelSurfaceQueryLock";
            case 12: return "kIOAccelSurfaceReadLock";
            case 13: return "kIOAccelSurfaceReadUnlock";
            case 14: return "kIOAccelSurfaceWriteLock";
            case 15: return "kIOAccelSurfaceWriteUnlock";
            case 16: return "kIOAccelSurfaceControl";
            case 17: return "kIOAccelSurfaceSetShapeBackingAndLength";
            default: return "unknown";
        }
    } else if (m_type == 4) {
        switch (selector) {
            case 0:  return "GetAcceleratorInfo";
            case 1:  return "createContext";
            case 2:  return "destroyContext";
            case 4:  return "setupSurfaceContext";
            case 7:  return "getSurfaceOrCreate";
            case 8:  return "finalizeSurfaceContext";
            default: return "unknown";
        }
    }
    return "unknown";
}

IOReturn CLASS::externalMethod(uint32_t selector,
                               IOExternalMethodArguments* arguments,
                               IOExternalMethodDispatch* dispatch,
                               OSObject* target,
                               void* reference)
{
    /* Bail early if client is being torn down (WindowServer crashed or closed).
     * Prevents accessing freed shim/surface/FB state during teardown. */
    if (m_terminated)
        return kIOReturnOffline;

    uint32_t scalar_in = arguments ? arguments->scalarInputCount : 0;
    size_t struct_in = arguments ? arguments->structureInputSize : 0;
    uint32_t scalar_out = arguments ? arguments->scalarOutputCount : 0;
    size_t struct_out = arguments ? arguments->structureOutputSize : 0;

    bool is_known = false;
    if (m_type == 0) {
        if (selector <= 4 || selector == 7 || selector == 9 ||
            selector == 10 || selector == 11 || (selector >= 12 && selector <= 17)) is_known = true;
    }
    if (m_type == 1) {
        /* CGL context — treat all selectors as known for logging purposes */
        is_known = true;
    }
    if (m_type == 4) {
        if (selector <= 2 || selector == 4 || selector == 7 || selector == 8) is_known = true;
    }

    /* Use level 2 for all selectors during debugging */
    int log_level = 2;

    NMIFBLOG2(log_level, "accel-uc: externalMethod type=%u (%s) selector=%u (%s) scalar_in=%u struct_in=%lu scalar_out=%u struct_out=%lu",
            (uint32_t)m_type, typeName(m_type), selector, selectorName(selector), scalar_in,
            (unsigned long)struct_in, scalar_out, (unsigned long)struct_out);

    /* Log scalar inputs */
    if (scalar_in > 0 && arguments->scalarInput) {
        char dump[128];
        char* p = dump;
        uint32_t len = (scalar_in > 8) ? 8 : scalar_in;
        for (uint32_t i = 0; i < len; i++) {
            p += snprintf(p, 16, "%llX ", arguments->scalarInput[i]);
        }
        NMIFBLOG2(log_level, "accel-uc: scalar_in[%u]: %s%s",
                scalar_in, dump, (scalar_in > 8) ? "..." : "");
    }

    /* Log structure input for unknown or complex selectors */
    if (struct_in > 0 && arguments->structureInput) {
        char dump[128];
        uint8_t const* data = (uint8_t const*)arguments->structureInput;
        size_t len = (struct_in > 32) ? 32 : struct_in;
        char* p = dump;
        for (size_t i = 0; i < len; i++) {
            p += snprintf(p, 4, "%02X ", data[i]);
        }
        NMIFBLOG2(log_level, "accel-uc: struct_in[%lu]: %s%s",
                (unsigned long)struct_in, dump, (struct_in > 32) ? "..." : "");
    }

    if (m_type == 0 && selector == 2) {
        /* kIOAccelSurfaceGetState: returns IOAccelSurfaceInformation (88 bytes)
         * The surface is implicitly the one owned by this client connection. */
        if (struct_out >= 88 && arguments->structureOutput) {
            IOAccelID id = m_surface_id;
            IntelVirtualFBSurface* surface = findSurface(id);
            if (surface) {
                surface->lock();   // review 1.2/6.3: snapshot under surface lock
                /* Apply framebuffer defaults if no dimensions yet */
                if (surface->m_width == 0 || surface->m_height == 0) {
                    uint32_t dw = 1280, dh = 800, fstride = 0;
                    IOBufferMemoryDescriptor* fbuf = nullptr; IOByteCount flen = 0;
                    IntelVirtualFB* fb = m_shim ? m_shim->getFramebuffer() : nullptr;
                    if (fb) fb->getModeSnapshot(&dw, &dh, &fstride, &fbuf, &flen);
                    if (dw == 0) dw = 1280;
                    if (dh == 0) dh = 800;
                    surface->m_width = dw;
                    surface->m_height = dh;
                    surface->m_row_bytes = (fstride ? fstride : dw) * 4U;
                }
                IOAccelSurfaceInformation* info = (IOAccelSurfaceInformation*)arguments->structureOutput;
                bzero(info, sizeof(*info));
                info->width = surface->m_width;
                info->height = surface->m_height;
                info->rowBytes = surface->m_row_bytes;
                info->pixelFormat = kIOAccelSurfaceModeColorDepth8888;

                /* Return mapped address if available */
                info->address[0] = surface->mappedAddressLocked(m_owning_task);

                NMIFBLOG2(2, "accel-uc: surface %u getState: %ux%u stride=%u addr=0x%llx ext=%d",
                        (uint32_t)id, info->width, info->height, info->rowBytes,
                        (uint64_t)info->address[0], surface->m_external_backing ? 1 : 0);
                surface->unlock();
                surface->release();
                return kIOReturnSuccess;
            }
        }
        NMIFBLOG2(1, "accel-uc: kIOAccelSurfaceGetState failed (surface not found or invalid args)");
        return kIOReturnBadArgument;
    }

#ifdef VGPU_THIN_SURFACE
    if (m_type == 0 && (selector == 0 || selector == 3 ||
                        selector == 12 || selector == 14)) {
        /* Thin surface lock: return a pointer directly into the FB at the
         * surface's setShape position. No backing allocation needed. */
        if (struct_out >= sizeof(IOAccelSurfaceInformation) && arguments->structureOutput) {
            IntelVirtualFB* fb = m_shim ? m_shim->getFramebuffer() : nullptr;
            if (fb && fb->getVirtualSurface()) {
                /* Map the FB into this client's task (once) */
                if (!m_fb_map) {
                    m_fb_map = fb->getVirtualSurface()->createMappingInTask(
                        m_owning_task, 0, kIOMapAnywhere | kIOMapDefaultCache);
                }
                if (m_fb_map) {
                    uint32_t fb_stride = fb->getFBStride() * 4;
                    uint32_t fb_w = fb->getDisplayWidth();
                    uint32_t fb_h = fb->getDisplayHeight();
                    mach_vm_address_t fb_base = m_fb_map->getAddress();

                    /* Clamp position to FB bounds to avoid out-of-range address */
                    uint32_t px = (m_thin.pos_x >= 0 && (uint32_t)m_thin.pos_x < fb_w)
                                  ? (uint32_t)m_thin.pos_x : 0;
                    uint32_t py = (m_thin.pos_y >= 0 && (uint32_t)m_thin.pos_y < fb_h)
                                  ? (uint32_t)m_thin.pos_y : 0;

                    mach_vm_address_t addr = fb_base + py * fb_stride + px * 4;

                    IOAccelSurfaceInformation* info = (IOAccelSurfaceInformation*)arguments->structureOutput;
                    bzero(info, sizeof(*info));
                    info->address[0] = addr;
                    info->width = m_thin.width;
                    info->height = m_thin.height;
                    info->rowBytes = fb_stride;
                    info->pixelFormat = kIOAccelSurfaceModeColorDepth8888;
                    NMIFBLOG2(3, "accel-uc: thin lock (sel=%u): %ux%u stride=%u pos=(%d,%d)",
                            selector, m_thin.width, m_thin.height, fb_stride,
                            m_thin.pos_x, m_thin.pos_y);
                    return kIOReturnSuccess;
                }
            }
        }
        /* Fallback: FB not available — return valid zero-sized info.
         * MUST still return a non-NULL address to prevent WindowServer
         * blit workers from crashing on NULL dereference. */
        NMIFBLOG2(1, "accel-uc: thin lock FALLBACK (no FB) sel=%u", selector);
        if (struct_out >= sizeof(IOAccelSurfaceInformation) && arguments->structureOutput)
            bzero(arguments->structureOutput, sizeof(IOAccelSurfaceInformation));
        return kIOReturnSuccess;
    }
#endif /* VGPU_THIN_SURFACE */

    if (m_type == 0 && (selector == 0 || selector == 3 ||
                        selector == 12 || selector == 14)) {
        /* Surface Read/Write Lock — expose memory to WindowServer.
         * NOTE: scalar_in[0] is lock OPTIONS, not the surface ID.
         * The surface is implicitly the one owned by this client connection. */
        IOAccelID id = m_surface_id;
        IntelVirtualFBSurface* surface = findSurface(id);
        if (surface) {
            if (struct_out >= sizeof(IOAccelSurfaceInformation) && arguments->structureOutput) {
                IntelVirtualFB* fb = m_shim ? m_shim->getFramebuffer() : nullptr;
                surface->lock();
                /* If surface has no dimensions yet (locked before set_shape),
                 * default to framebuffer dimensions. */
                if (surface->m_width == 0 || surface->m_height == 0) {
                    uint32_t dw = 1280, dh = 800, fstride = 0;
                    IOBufferMemoryDescriptor* fbuf = nullptr; IOByteCount flen = 0;
                    if (fb) fb->getModeSnapshot(&dw, &dh, &fstride, &fbuf, &flen);
                    if (dw == 0) dw = 1280;
                    if (dh == 0) dh = 800;
                    surface->m_width = dw;
                    surface->m_height = dh;
                    surface->m_row_bytes = (fstride ? fstride : dw) * 4U;
                }
                uint32_t sw = surface->m_width, sh = surface->m_height, sr = surface->m_row_bytes;
                SInt16 px = surface->m_pos_x, py = surface->m_pos_y;
                (void)px; (void)py;
                surface->unlock();

                IOAccelSurfaceInformation* info = (IOAccelSurfaceInformation*)arguments->structureOutput;
                bzero(info, sizeof(*info));

#ifdef VGPU_ZEROCOPY_FLUSH
                if (fb && fb->getVirtualSurface()) {
                    if (!m_fb_map) {
                        m_fb_map = fb->getVirtualSurface()->createMappingInTask(
                            m_owning_task, 0, kIOMapAnywhere | kIOMapDefaultCache);
                    }
                    if (m_fb_map) {
                        uint32_t fb_stride = fb->getFBStride() * 4;
                        mach_vm_address_t addr = m_fb_map->getAddress() + (uint32_t)py * fb_stride + (uint32_t)px * 4;
                        info->address[0] = addr; info->width = sw; info->height = sh; info->rowBytes = fb_stride;
                        info->pixelFormat = kIOAccelSurfaceModeColorDepth8888;
                        NMIFBLOG2(2, "accel-uc: surface %u lock ZC (sel=%u): %ux%u stride=%u addr=0x%llx pos=(%d,%d)",
                                (uint32_t)id, selector, sw, sh, fb_stride, (uint64_t)addr, px, py);
                        surface->release();
                        return kIOReturnSuccess;
                    }
                }
#endif /* VGPU_ZEROCOPY_FLUSH */

                /* Private backing: allocate a surface-sized buffer, blit to FB on flush. */
                if (!surface->ensureBacking(m_shim)) {
                    NMIFBLOG2(1, "accel-uc: surface %u lock failed — ensureBacking failed", (uint32_t)id);
                    surface->release();
                    return kIOReturnNoMemory;
                }
                mach_vm_address_t addr = surface->mapInTask(m_owning_task);
                if (!addr) {
                    NMIFBLOG2(1, "accel-uc: surface %u lock failed — mapInTask failed", (uint32_t)id);
                    surface->release();
                    return kIOReturnNoMemory;
                }
                surface->lock();
                sw = surface->m_width; sh = surface->m_height; sr = surface->m_row_bytes;
                const bool ext = surface->m_external_backing;
                surface->unlock();
                info->address[0] = addr;
                info->width = sw;
                info->height = sh;
                info->rowBytes = sr;
                info->pixelFormat = kIOAccelSurfaceModeColorDepth8888;
                NMIFBLOG2(2, "accel-uc: surface %u lock (sel=%u): %ux%u stride=%u addr=0x%llx ext=%d",
                        (uint32_t)id, selector, info->width, info->height,
                        info->rowBytes, (uint64_t)addr, ext ? 1 : 0);
                surface->release();
                return kIOReturnSuccess;
            }
            surface->release();
        }
        /* No surface or no output buffer — still return success for stubs */
        return kIOReturnSuccess;
    }

    if (m_type == 0 && (selector == 1 || selector == 4 ||
                        selector == 13 || selector == 15)) {
        /* Surface Read/Write Unlock — do NOT unmap here.
         * WindowServer dispatches blit work to worker threads after
         * unlocking. If we unmap, the worker thread gets a stale address.
         * Keep the mapping alive for the surface lifetime (freed in
         * IntelVirtualFBSurface::free). */
        return kIOReturnSuccess;
    }

#ifdef VGPU_THIN_SURFACE
    if (m_type == 0 && selector == 10) {
        /* Thin surface flush: transfer only the visible rect bbox to host.
         * WindowServer already wrote directly into the FB via the offset
         * address from lock — no blit needed. */
        IOAccelID id = (scalar_in >= 1) ? (IOAccelID)arguments->scalarInput[0] : m_surface_id;
        if (id == 0x80000000U && m_thin.width > 1 && m_thin.height > 1) {
            IntelVirtualFB* fb = m_shim ? m_shim->getFramebuffer() : nullptr;
                        if (fb && fb->getVirtualSurface()) {
                uint32_t fb_stride = fb->getFBStride() * 4;
                uint32_t fb_w = fb->getDisplayWidth();
                uint32_t fb_h = fb->getDisplayHeight();

                /* Transfer each visible rect individually to the host.
                 * Per-rect transfer avoids sending unchanged pixels
                 * in the gaps between rects. */
                uint32_t nr = m_thin.num_rects;
                if (nr == 0) {
                    /* No rects — transfer full bounds */
                    uint32_t bx = (m_thin.pos_x >= 0) ? (uint32_t)m_thin.pos_x : 0;
                    uint32_t by = (m_thin.pos_y >= 0) ? (uint32_t)m_thin.pos_y : 0;
                    uint32_t bw = m_thin.width;
                    uint32_t bh = m_thin.height;
                    if (bx + bw > fb_w) bw = fb_w - bx;
                    if (by + bh > fb_h) bh = fb_h - by;
                    if (bw > 0 && bh > 0) {
                        /* vf185: no host transfer - guest RAM surface is scanned out in place */
                        (void)0; /* vf185: no host flush needed */
                        NMIFBLOG2(3, "accel-uc: thin xfer bounds (%u,%u,%u,%u)", bx, by, bw, bh);
                    }
                } else {
                    for (uint32_t i = 0; i < nr; i++) {
                        /* rect is in device (display) coords */
                        uint32_t rx = (m_thin.rects[i].x >= 0) ? (uint32_t)m_thin.rects[i].x : 0;
                        uint32_t ry = (m_thin.rects[i].y >= 0) ? (uint32_t)m_thin.rects[i].y : 0;
                        uint32_t rw = (uint32_t)m_thin.rects[i].w;
                        uint32_t rh = (uint32_t)m_thin.rects[i].h;

                        /* Clip to FB bounds */
                        if (rx + rw > fb_w) rw = fb_w - rx;
                        if (ry + rh > fb_h) rh = fb_h - ry;
                        if (rw == 0 || rh == 0) continue;

                        /* Transfer this rect to host */
                        /* vf185: no host transfer - guest RAM surface is scanned out in place */
                        (void)0; /* vf185: no host flush needed */

                        NMIFBLOG2(3, "accel-uc: thin xfer rect %u/%u (%u,%u,%u,%u)",
                                i + 1, nr, rx, ry, rw, rh);
                    }
                }
            }
        }
        if (m_shim && m_shim->getFramebuffer()) m_shim->getFramebuffer()->noteFlip();   /* <wtl> capture flip counter */
        return kIOReturnSuccess;
    }
#endif /* VGPU_THIN_SURFACE */

    if (m_type == 0 && selector == 10) {
        /* kIOAccelSurfaceFlush: scalar_in[0]=ID
         * When ID is 0x80000000, this is the "present" signal.
         * We blit this client's compositing surface to the FB at its
         * setShape position, then transfer the FB to the host. */
        IOAccelID id = (scalar_in >= 1) ? (IOAccelID)arguments->scalarInput[0] : m_surface_id;

        if (id == 0x80000000U) {
            IntelVirtualFB* fb = m_shim ? m_shim->getFramebuffer() : nullptr;
            bool did_blit = false;
            if (fb) {
                IntelVirtualFBSurface* surface = findSurface(m_surface_id);
                if (surface) {
                    // review 1.1/6.3: validated signed-intersection blit inside flushTo
                    did_blit = surface->flushTo(fb);
                    surface->release();
                }
                // capture flip counter: bump once per present flush that landed pixels
                if (did_blit) fb->noteFlip();
            }
        } else {
            NMIFBLOG2(3, "accel-uc: flush surface %u (software-only, no-op)", (uint32_t)id);
        }
        return kIOReturnSuccess;
    }

    if (m_type == 0 && selector == 11) {
        /* kIOAccelSurfaceQueryLock — return 0 (not locked) */
        if (scalar_out >= 1 && arguments->scalarOutput)
            arguments->scalarOutput[0] = 0;
        return kIOReturnSuccess;
    }

    if (m_type == 0 && selector == 16) {
        /* kIOAccelSurfaceControl: the window server sends {0x10, 0xFFFFFFFF} with one scalar
         * output reserved. The working NVIDIA legacy accelerator answers scalarOutput[0] = 0
         * and sets scalarOutputCount = 1 (NMLegacyAccel.cpp, case kIOAccelSurfaceControl);
         * the old bare success left the output unwritten, so WS read garbage back and never
         * went on to create/lock/flush a real surface (observed 2026-12-20: only this poll,
         * 13 clients, flips 0, panel black). */
        if (arguments && arguments->scalarOutput && arguments->scalarOutputCount >= 1) {
            arguments->scalarOutput[0] = 0;
            arguments->scalarOutputCount = 1;
        }
        return kIOReturnSuccess;
    }

    if (m_type == 4 && selector == 1) {
        /* createContext: scalar_out[0]=new context ID */
        uint32_t id = m_next_context_id++;
        IntelVirtualFBContext* ctx = IntelVirtualFBContext::withID(id);
        if (ctx && arguments->scalarOutput && arguments->scalarOutputCount >= 1) {
            char key[16];
            snprintf(key, sizeof(key), "%u", id);
            m_contexts->setObject(key, ctx);
            ctx->release();
            arguments->scalarOutput[0] = id;
            NMIFBLOG2(2, "accel-uc: created context %u", id);
            return kIOReturnSuccess;
        }
        NMIFBLOG2(1, "accel-uc: createContext failed (no memory or invalid args)");
        return kIOReturnNoMemory;
    }

    if (m_type == 4 && selector == 2) {
        /* destroyContext: scalar_in[0]=ID */
        if (scalar_in >= 1) {
            uint32_t id = (uint32_t)arguments->scalarInput[0];
            char key[16];
            snprintf(key, sizeof(key), "%u", id);
            m_contexts->removeObject(key);
            NMIFBLOG2(2, "accel-uc: destroyed context %u", id);
            return kIOReturnSuccess;
        }
        return kIOReturnBadArgument;
    }

    if (m_type == 4 && selector == 0) {
        /* Get accelerator capabilities — CRITICAL FOR WINDOWSERVER.
         * Match the 184-byte structure used by VMQemuVGA to ensure stability. */
        struct GPUCapabilities {
            uint32_t version;           /* Driver version - must be non-zero */
            uint32_t vendor_id;         /* 0x8086 = VirtIO */
            uint32_t device_id;         /* 0x7D67 = VirtIO GPU */
            uint32_t revision;          /* Driver revision */
            uint64_t vram_size;         /* VRAM in bytes */
            uint32_t max_width;         /* Max framebuffer width */
            uint32_t max_height;        /* Max framebuffer height */
            uint32_t num_surfaces;      /* Max concurrent surfaces */
            uint32_t supports_3d;       /* 0 = no, 1 = yes */
            uint32_t supports_metal;    /* 0 = no */
            uint32_t supports_opengl;   /* 0 = no */
            uint32_t max_texture_size;  /* Max texture dimension */
            uint32_t num_queues;        /* Command queue count */
            uint32_t reserved[32];      /* Padding for future extensions */
        };
        GPUCapabilities caps = {};
        caps.version = 0x00010000;
        caps.vendor_id = 0x8086;
        caps.device_id = 0x7D67;
        caps.revision = 2;
        caps.vram_size = 128 * 1024 * 1024;
        /* Report max dimensions matching our mode list (max 3840x2160).
         * WindowServer creates surfaces at these dimensions, so keep them
         * reasonable to avoid 141MB+ allocations per surface. */
        caps.max_width = 3840;
        caps.max_height = 2160;
        caps.num_surfaces = 16;
        caps.supports_3d = 0;
        caps.supports_metal = 0;
        caps.supports_opengl = 0;
        caps.max_texture_size = 0;
        caps.num_queues = 1;

        if (arguments->structureOutputDescriptor) {
            arguments->structureOutputDescriptor->writeBytes(0, &caps, sizeof(caps));
            return kIOReturnSuccess;
        } else if (arguments->structureOutput && arguments->structureOutputSize >= sizeof(caps)) {
            __builtin_memcpy(arguments->structureOutput, &caps, sizeof(caps));
            arguments->structureOutputSize = sizeof(caps);
            return kIOReturnSuccess;
        } else if (arguments->scalarOutput && arguments->scalarOutputCount >= 1) {
            /* If WindowServer only asks for a scalar, return the accelerator ID */
            arguments->scalarOutput[0] = 0x80867D67U;
            NMIFBLOG2(3, "accel-uc: GetAcceleratorInfo scalar path returning accel id 0x1af41050");
            return kIOReturnSuccess;
        }

        NMIFBLOG2(1, "accel-uc: GetAcceleratorInfo failed (out_size=%lu descriptor=%p, expected %zu)",
                (unsigned long)arguments->structureOutputSize, 
                arguments->structureOutputDescriptor,
                sizeof(caps));
        return kIOReturnBadArgument;
    }

    if (m_type == 4 && (selector == 4 || selector == 7 || selector == 8)) {
        /* setupSurfaceContext / getSurfaceOrCreate / finalizeSurfaceContext
         * Return success to satisfy WindowServer's state machine. */
        if (selector == 4 && scalar_in >= 1 && scalar_out >= 1 && arguments->scalarOutput) {
            /* Echo back the surface ID as the handle (matches VMVirtIOGPU case 4) */
            arguments->scalarOutput[0] = arguments->scalarInput[0];
            NMIFBLOG2(3, "accel-uc: setupSurfaceContext echoing handle 0x%llx", 
                    arguments->scalarOutput[0]);
        }
        return kIOReturnSuccess;
    }

    if (m_type == 0 && selector == 7) {
        /* kIOAccelSurfaceSetIDMode: scalar_in[0]=ID, scalar_in[1]=mode */
        if (scalar_in >= 2 && m_shim) {
            IOAccelID id = (IOAccelID)arguments->scalarInput[0];
            UInt32 mode = (UInt32)arguments->scalarInput[1];
            // review 1.2: get-or-create with ownership; refuses another client's surface
            IntelVirtualFBSurface* surface = m_shim->surfaceGetOrCreate(id, this);
            if (surface) {
                surface->lock();
                surface->m_mode = mode;
                surface->unlock();
                m_surface_id = id;
                surface->release();
                NMIFBLOG2(4, "accel-uc: surface %u mode set to 0x%x", (uint32_t)id, mode);
                return kIOReturnSuccess;
            }
            NMIFBLOG2(1, "accel-uc: surface %u belongs to another client", (uint32_t)id);
            return kIOReturnNotPermitted;
        }
        NMIFBLOG2(1, "accel-uc: kIOAccelSurfaceSetIDMode failed (invalid arguments or shim missing)");
        return kIOReturnBadArgument;
    }

    if (m_type == 0 && selector == 17) {
        /* kIOAccelSurfaceSetShapeBackingAndLength: scalar_in[3]=rowbytes, struct_in=IOAccelDeviceRegion */
        uint32_t rowbytes = (scalar_in >= 4) ? (uint32_t)arguments->scalarInput[3] : 0;
        int32_t bw = 0, bh = 0;
        if (struct_in >= sizeof(IOAccelDeviceRegion) && arguments->structureInput) {
            IOAccelDeviceRegion const* rgn = (IOAccelDeviceRegion const*)arguments->structureInput;
            NMIFBLOG2(3, "accel-uc: sel17 region raw: num_rects=%u bounds=(%d,%d,%d,%d) struct_size=%lu",
                    rgn->num_rects, rgn->bounds.x, rgn->bounds.y,
                    rgn->bounds.w, rgn->bounds.h, (unsigned long)struct_in);
            bw = rgn->bounds.w;
            bh = rgn->bounds.h;
        }
        // review 1.1: signed bounds; reject non-positive geometry and short stride
        if (bw <= 0 || bh <= 0) return kIOReturnBadArgument;
        uint32_t rw = (uint32_t)bw, rh = (uint32_t)bh;
        IOAccelID id = m_surface_id;
        if (!m_shim || !id) return kIOReturnBadArgument;
        IntelVirtualFBSurface* surface = m_shim->surfaceGetOrCreate(id, this);
        if (!surface) return kIOReturnNotPermitted;

        /* Clamp to max supported dimensions (our mode list max is 3840x2160) */
        uint32_t max_w = 3840, max_h = 2160;
        IntelVirtualFB* fb = m_shim->getFramebuffer();
        uint32_t dw = 0, dh = 0, dstride = 0;
        IOBufferMemoryDescriptor *fbuf = nullptr; IOByteCount flen = 0;
        if (fb) {
            fb->getModeSnapshot(&dw, &dh, &dstride, &fbuf, &flen);
            if (dw > max_w) max_w = dw;
            if (dh > max_h) max_h = dh;
        }
        if (rw > max_w) rw = max_w;
        if (rh > max_h) rh = max_h;
        uint32_t stride = rw * 4U;
        if (id == 0x80000000U && fb) {
            stride = dstride * 4U;
        } else if (rowbytes) {
            // review 1.1: require rowbytes >= width*4 and a sane upper bound
            if (rowbytes < stride || rowbytes > max_w * 4U) {
                surface->release();
                return kIOReturnBadArgument;
            }
            stride = rowbytes;
        }
        surface->lock();
        surface->m_width = rw;
        surface->m_height = rh;
        surface->m_row_bytes = stride;
        surface->unlock();
        NMIFBLOG2(3, "accel-uc: surface %u setShapeBacking: %ux%u stride=%u",
                (uint32_t)id, rw, rh, stride);
        surface->release();
        return kIOReturnSuccess;
    }

#ifdef VGPU_THIN_SURFACE
    if (m_type == 0 && selector == 9) {
        /* Thin surface setShape: just store position, size, and visible rects. */
        if (struct_in >= sizeof(IOAccelDeviceRegion)) {
            IOAccelDeviceRegion const* rgn = (IOAccelDeviceRegion const*)arguments->structureInput;
            m_thin.pos_x = rgn->bounds.x;
            m_thin.pos_y = rgn->bounds.y;
            m_thin.width = (uint32_t)rgn->bounds.w;
            m_thin.height = (uint32_t)rgn->bounds.h;

            /* Clamp to display bounds */
            IntelVirtualFB* fb = m_shim ? m_shim->getFramebuffer() : nullptr;
            if (fb) {
                uint32_t dw = fb->getDisplayWidth();
                uint32_t dh = fb->getDisplayHeight();
                if (m_thin.width > dw) m_thin.width = dw;
                if (m_thin.height > dh) m_thin.height = dh;
            }

            /* Store visible rects for flush transfer clipping */
            uint32_t nr = rgn->num_rects;
            size_t rects_avail = (struct_in - sizeof(IOAccelDeviceRegion)) / sizeof(IOAccelBounds);
            if (nr > rects_avail) nr = (uint32_t)rects_avail;
            if (nr > VGPU_MAX_SURFACE_RECTS) {
                NMIFBLOG2(1, "accel-uc: thin setShape: clamping %u rects to %u", nr, VGPU_MAX_SURFACE_RECTS);
                nr = VGPU_MAX_SURFACE_RECTS;
            }
            m_thin.num_rects = nr;
            for (uint32_t i = 0; i < nr; i++)
                m_thin.rects[i] = rgn->rect[i];

            NMIFBLOG2(3, "accel-uc: thin setShape: pos=(%d,%d) size=%ux%u nrects=%u",
                    m_thin.pos_x, m_thin.pos_y, m_thin.width, m_thin.height, nr);
        }
        return kIOReturnSuccess;
    }
#endif /* VGPU_THIN_SURFACE */

    if (m_type == 0 && selector == 9) {
        /* kIOAccelSurfaceSetShape (IOAccelSurfaceConnect.h): bounds position+size and visible rects. */
        IOAccelID id = m_surface_id;
        if (struct_in >= sizeof(IOAccelDeviceRegion) && id && m_shim) {
            IOAccelDeviceRegion const* rgn = (IOAccelDeviceRegion const*)arguments->structureInput;
            int32_t bw = rgn->bounds.w, bh = rgn->bounds.h;
            // review 1.1: signed geometry; reject empty/negative bounds instead of wrapping to uint32
            if (bw <= 0 || bh <= 0) return kIOReturnBadArgument;
            uint32_t rw = (uint32_t)bw, rh = (uint32_t)bh;

            NMIFBLOG2(2, "accel-uc: surface %u setShape: pos=(%d,%d) size=%ux%u nrects=%u opts=0x%x",
                    (uint32_t)id, rgn->bounds.x, rgn->bounds.y, rw, rh,
                    rgn->num_rects, (scalar_in >= 1) ? (uint32_t)arguments->scalarInput[0] : 0);

            IntelVirtualFBSurface* surface = m_shim->surfaceGetOrCreate(id, this);
            if (surface) {
                uint32_t max_w = 3840, max_h = 2160, dstride = 0;
                IOBufferMemoryDescriptor *fbuf = nullptr; IOByteCount flen = 0;
                IntelVirtualFB* fb = m_shim->getFramebuffer();
                if (fb) {
                    fb->getModeSnapshot(&max_w, &max_h, &dstride, &fbuf, &flen);
                    if (max_w < 3840) max_w = 3840;
                    if (max_h < 2160) max_h = 2160;
                }
                if (rw > max_w) rw = max_w;
                if (rh > max_h) rh = max_h;

                uint32_t nr = rgn->num_rects;
                size_t rects_avail = (struct_in - sizeof(IOAccelDeviceRegion)) / sizeof(IOAccelBounds);
                if (nr > rects_avail) nr = (uint32_t)rects_avail;
                if (nr > VGPU_MAX_SURFACE_RECTS) {
                    NMIFBLOG2(1, "accel-uc: surface %u setShape: clamping %u rects to %u",
                            (uint32_t)id, nr, VGPU_MAX_SURFACE_RECTS);
                    nr = VGPU_MAX_SURFACE_RECTS;
                }
                surface->lock();
                surface->m_pos_x = rgn->bounds.x;
                surface->m_pos_y = rgn->bounds.y;
                surface->m_width = rw;
                surface->m_height = rh;
                surface->m_row_bytes = (id == 0x80000000U && fb && dstride) ? dstride * 4U : rw * 4U;
                surface->m_num_rects = nr;
                if (nr) memcpy(surface->m_rects, rgn->rect, nr * sizeof(IOAccelBounds));
                surface->unlock();
                surface->release();
            }
        }
        return kIOReturnSuccess;
    }

    /* Type 1 (CGL context): return success for all selectors to let
     * WindowServer proceed through its initialization sequence.
     * Without real GL, compositing falls back to software rendering. */
    if (m_type == 1)
        return kIOReturnSuccess;

    NMIFBLOG2(2, "accel-uc: unsupported selector %u", selector);
    return kIOReturnUnsupported;
}

IOReturn CLASS::extCreate(IOOptionBits options, IOAccelID requestedID, IOAccelID* idOut)
{
    if (!idOut)
        return kIOReturnBadArgument;

    /* Allocate a surface for this client if we don't have one yet */
    if (!m_surface_id && m_shim) {
        IOAccelID new_id = (IOAccelID)OSIncrementAtomic(&s_next_surface_id);
        IntelVirtualFBSurface* surface = m_shim->surfaceGetOrCreate(new_id, this);
        if (surface) {
            m_surface_id = new_id;
            surface->release();   // registry holds its reference
            NMIFBLOG2(2, "accel-uc: extCreate allocated surface %u", (uint32_t)new_id);
        }
    }

    *idOut = m_surface_id;
    NMIFBLOG2(3, "accel-uc: extCreate options=0x%x requested=0x%x returning=0x%x",
            (uint32_t)options, (uint32_t)requestedID, (uint32_t)m_surface_id);
    return kIOReturnSuccess;
}

IOReturn CLASS::extDestroy(IOOptionBits options, IOAccelID id)
{
    NMIFBLOG2(2, "accel-uc: extDestroy options=0x%x id=0x%x",
            (uint32_t)options, (uint32_t)id);

    if (m_shim) {
        // review 1.2: only the owner may destroy a surface; check under the registry lock
        bool denied = false;
        IntelVirtualFBSurface* surface = m_shim->surfaceTakeOwned(id, this, &denied);
        if (surface) {
            if (id == m_surface_id) m_surface_id = 0;
            m_shim->releaseFBBacking(id);
            surface->release();   // registry removed; free when last ref goes
        } else if (denied) {
            return kIOReturnNotPermitted;
        }
    }
    return kIOReturnSuccess;
}

/* vf185: shim attach/detach helpers (called from IntelVirtualFB VIRTUAL start/stop) */
static bool nmintelfbAttachAccelShim(IntelVirtualFB *fb)
{
    IntelVirtualFBAccelShim *shim = OSTypeAlloc(IntelVirtualFBAccelShim);
    if (!shim) return false;
    if (!shim->init()) { shim->release(); return false; }
    /* vf187: start explicitly (no personality matches this class, so
     * registerService alone never calls start - virtio-gpu-osx pattern) */
    if (!shim->attach(fb) || !shim->start(fb)) {
        IFBLOG("accel-shim: attach/start failed");
        shim->detach(fb);
        shim->release();
        return false;
    }
    shim->registerService();
    fb->setAccelShim(shim); /* our reference */
    IFBLOG("accel shim published under virtual panel");
    return true;
}

static void nmintelfbDetachAccelShim(IntelVirtualFB *fb)
{
    IntelVirtualFBAccelShim *shim = fb->getAccelShim();
    if (!shim) return;
    fb->setAccelShim(nullptr);
    shim->terminate();
    OSSafeReleaseNULL(shim);
}
#endif /* NMINTELFB_VIRTUAL */
