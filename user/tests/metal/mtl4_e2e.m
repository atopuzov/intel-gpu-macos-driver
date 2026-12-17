// SPDX-License-Identifier: MIT
// mtl4_e2e: Metal 4 end to end on the Arc B580 driver (nullmoth/plugin/NVMTLMetal4.m, NVMTL_PROCESS_ENV=1 NVMTL_METAL4=1),
// and a Metal 3 / Metal 4 benchmark of the same workloads in one process.
//
// Each case records real work into MTL4 command buffers, runs it and reads the result back exactly (no tolerance):
//   queue      MTL4CommandQueue / MTL4CommandAllocator from descriptors, labels, an empty command buffer committed
//   compute    a compute pipeline from MTL4Compiler; buffers bound through an MTL4ArgumentTable (dispatchThreads with a
//              partial threadgroup, dispatchThreadgroups); a kernel writing a texture bound through the table
//   blit       copies and fills in an MTL4ComputeCommandEncoder (Metal 4 merged blit into compute): fillBuffer,
//              buffer->buffer, buffer->texture, texture->texture, texture->buffer, with encoder barriers between them
//   render     render pipelines from MTL4Compiler; a triangle (positions and colour through the table) and an indexed
//              textured quad (texture and sampler through the table, index buffer by GPU address) into offscreen
//              textures; the texture upload, the passes and the readback in one command buffer, ordered by queue barriers
//   snapshot   one table changed between the draws of one render pass (Metal 4 copies the bindings at each draw):
//              four quadrants, four rects, four colours, each from a GPU address plus an offset
//   barriers   producer/consumer: fill -> produce -> consume -> copy, where every step reads what the previous one wrote;
//              ordered by encoder barriers, by queue barriers between encoders, by fences, by queue barriers between
//              command buffers committed together, and between command buffers committed one by one
//   multi      several command buffers in one commit, each depending on the previous one; two commits in a row
//   events     MTLSharedEvent: the queue signals after work; the queue waits for a CPU signal (the work must not run
//              before it); two MTL4 queues, the consumer committed first and waiting for the producer's signal
//   feedback   MTL4CommitOptions feedback handlers: called once per commit, no error, GPU start/end times; a queue
//              made with a feedbackQueue runs them there
//   residency  MTLResidencySet on the queue and per command buffer (useResidencySet:), its allocation bookkeeping
//   frames     three frames in flight: three allocators, one command buffer object reused, a shared event per frame,
//              the CPU rewriting a frame's constants only after the GPU finished that slot (Apple's Metal 4 sample loop)
//   indirect   dispatchThreadgroupsWithIndirectBuffer and drawPrimitives:indirectBuffer: with GPU addresses
//   bindless   an argument buffer holding a texture resource ID and a buffer GPU address, read by a kernel
//   counters   MTL4CounterHeap timestamps: command buffer and encoder level, CPU resolve and resolveCounterHeap
//   depth      a render pass with a depth attachment (Depth32Float, less): Metal 4 pipelines carry no depth format; the
//              plugin binds a variant of the pipeline made with the pass's formats (mtl4gaps)
//   suspend    a render pass suspended in one command buffer and resumed in the next, one commit: both halves kept
//              (the plugin stores and loads the attachments between the parts, mtl4gaps)
//   allocsize  MTL4CommandAllocator allocatedSize grows while recording and reset gives the memory back (the plugin's
//              figure is an estimate of the commands recorded, mtl4gaps)
//   accel      ray tracing through Metal 4: an MTL4 primitive acceleration structure (indexed triangles, buffer ranges with
//              offsets) sized by the device, built in a compute encoder, its 64-bit compacted size, copy-and-compact, and a
//              kernel tracing a 4x4 grid of rays against both structures (SKIP-pass without supportsRaytracing, and on Apple
//              GPUs before Apple9: the M1 has no Metal 4 ray tracing)
// Known gaps of NVMTLMetal4.m, kept out of `all` (run them with `gaps`):
//   dtindirect dispatchThreadsWithIndirectBuffer: (not implemented in the plugin: the dispatch is dropped; the threadgroup
//              size is in GPU memory, and the plugin's pipelines take it at encode time)
//   mtl4_e2e [all|gaps|list|bench [N]|<case> ...]        default: all
//   NVMTL_PROCESS_ENV=1 NVMTL_METAL4=1 ./mtl4_e2e all    (B580; plain, Metal 4 is not offered and the run SKIPs)
// The device is the B580 (NMXAccel's registry ID, or the NVMTLDevice class) when there is one, else the system default
// (an Apple GPU Mac is the reference: every case passes there).
// Exit: 0 all pass, 1 no Metal device, 2 setup failure (library / pipeline), 3 SKIP (no Metal 4: supportsFamily
// MTLGPUFamilyMetal4 or newMTL4CommandQueue), 4 a FAIL.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <IOKit/IOKitLib.h>
#import <objc/message.h>
#include <dlfcn.h>
#include <mach/mach_time.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static NSString *const kSource =
    @"#include <metal_stdlib>\n"
     "using namespace metal;\n"
     "kernel void k_pattern(device uint *o [[buffer(0)]], constant uint &seed [[buffer(1)]], constant uint &n [[buffer(2)]],\n"
     "                      uint i [[thread_position_in_grid]]) { if (i < n) o[i] = (i * 2654435761u) ^ seed; }\n"
     "kernel void k_store(device uint *o [[buffer(0)]], constant uint &v [[buffer(1)]], constant uint &at [[buffer(2)]],\n"
     "                    uint i [[thread_position_in_grid]]) { if (i == 0) o[at] = v; }\n"
     "kernel void k_tex(texture2d<uint, access::write> t [[texture(0)]], uint2 p [[thread_position_in_grid]]) {\n"
     "    t.write(uint4(p.x, p.y, p.x ^ p.y, 7u), p); }\n"
     // producer/consumer chain: every step reads what the previous step wrote
     "kernel void k_produce(device uint *a [[buffer(0)]], constant uint &iters [[buffer(1)]], uint i [[thread_position_in_grid]]) {\n"
     "    uint x = a[i] == 0xffffffffu ? i : (0x80000000u | i);\n"
     "    for (uint k = 0; k < iters; k++) x = x * 1664525u + 1013904223u;\n"
     "    a[i] = x; }\n"
     "kernel void k_consume(const device uint *a [[buffer(0)]], device uint *b [[buffer(1)]], uint i [[thread_position_in_grid]]) {\n"
     "    b[i] = a[i] ^ 0x5a5a5a5au; }\n"
     "kernel void k_step(device uint *x [[buffer(0)]], constant uint &add [[buffer(1)]], uint i [[thread_position_in_grid]]) {\n"
     "    x[i] = x[i] * 3u + add; }\n"
     "kernel void k_copy(const device uint *s [[buffer(0)]], device uint *d [[buffer(1)]], uint i [[thread_position_in_grid]]) { d[i] = s[i]; }\n"
     "struct Bind { texture2d<uint, access::read> t; device uint *o; };\n"
     "kernel void k_bindless(constant Bind &b [[buffer(0)]], uint2 p [[thread_position_in_grid]]) {\n"
     "    uint4 v = b.t.read(p); b.o[p.y * 8 + p.x] = v.x | (v.y << 8) | (v.z << 16) | (v.w << 24); }\n"
     "kernel void k_bench(device uint *o [[buffer(0)]], uint i [[thread_position_in_grid]]) { o[i] = i; }\n"
     "struct VO { float4 p [[position]]; float2 uv; };\n"
     "vertex VO v_pos(uint vid [[vertex_id]], const device float4 *pos [[buffer(0)]]) { VO o; o.p = pos[vid]; o.uv = 0; return o; }\n"
     "fragment float4 f_col(VO in [[stage_in]], constant float4 &c [[buffer(1)]]) { return c; }\n"
     "struct QV { float2 p; float2 uv; };\n"
     "vertex VO v_quad(uint vid [[vertex_id]], const device QV *v [[buffer(0)]]) { VO o; o.p = float4(v[vid].p, 0, 1); o.uv = v[vid].uv; return o; }\n"
     "fragment float4 f_tex(VO in [[stage_in]], texture2d<float> t [[texture(0)]], sampler s [[sampler(0)]]) { return t.sample(s, in.uv); }\n"
     "struct Rect { float4 r; float z; float pad0, pad1, pad2; };\n"
     "vertex VO v_rect(uint vid [[vertex_id]], constant Rect &R [[buffer(0)]]) {\n"
     "    VO o; o.p = float4((vid & 1) ? R.r.z : R.r.x, (vid & 2) ? R.r.w : R.r.y, R.z, 1); o.uv = 0; return o; }\n";

// ---- harness --------------------------------------------------------------------------------------------------------
static int npass, nfail;
static const char *gcase = "";
static void check(int ok, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void check(int ok, const char *fmt, ...)
{
    va_list ap; va_start(ap, fmt);
    printf("%s %s: ", ok ? "PASS" : "FAIL", gcase); vprintf(fmt, ap); printf("\n");
    va_end(ap);
    if (ok) npass++; else nfail++;
}
static const char *say(NSError *e) { return e ? [NSString stringWithFormat:@"%@ %ld: %@", e.domain, (long)e.code, e.localizedDescription].UTF8String : "(no error)"; }
static double now_ms(void)
{
    static mach_timebase_info_data_t tb; if (!tb.denom) mach_timebase_info(&tb);
    return (double)mach_absolute_time() * tb.numer / tb.denom / 1e6;
}
static uint64_t nmx_registry_id(void)
{
    io_service_t s = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("NMXAccel"));
    if (!s) return 0;
    uint64_t id = 0;
    IORegistryEntryGetRegistryEntryID(s, &id);
    IOObjectRelease(s);
    return id;
}

// The Metal 4 objects are macOS 26 types; the binary runs from macOS 13, so the globals are plain ids and every function
// below is marked macOS 26 (main reaches them only under @available).
static id<MTLDevice> dev;
static id gQ4, gComp, gRS, gAlloc;
static id<MTLLibrary> lib;
static id<MTLSharedEvent> ev;
static uint64_t evv;
static BOOL rsDirty;
static int timeouts;
#define Q4 ((id<MTL4CommandQueue>)gQ4)
#define COMP ((id<MTL4Compiler>)gComp)
#define RS ((id<MTLResidencySet>)gRS)
#define ALLOC ((id<MTL4CommandAllocator>)gAlloc)

#pragma clang attribute push (__attribute__((availability(macos, introduced = 26.0))), apply_to = function)

static id<MTLBuffer> buf(NSUInteger len, uint8_t fill)
{
    id<MTLBuffer> b = [dev newBufferWithLength:len options:MTLResourceStorageModeShared];
    memset(b.contents, fill, len);
    [RS addAllocation:b]; rsDirty = YES;
    return b;
}
static id<MTLBuffer> bufWith(const void *p, NSUInteger len)
{
    id<MTLBuffer> b = buf(len, 0); memcpy(b.contents, p, len); return b;
}
static id<MTLTexture> tex(MTLPixelFormat f, NSUInteger w, NSUInteger h, MTLTextureUsage u)
{
    MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:f width:w height:h mipmapped:NO];
    d.usage = u; d.storageMode = MTLStorageModePrivate;
    id<MTLTexture> t = [dev newTextureWithDescriptor:d];
    [RS addAllocation:t]; rsDirty = YES;
    return t;
}
static id<MTL4ArgumentTable> table(NSUInteger nb, NSUInteger nt, NSUInteger ns)
{
    MTL4ArgumentTableDescriptor *d = [MTL4ArgumentTableDescriptor new];
    d.maxBufferBindCount = nb; d.maxTextureBindCount = nt; d.maxSamplerStateBindCount = ns;
    NSError *e = nil;
    id<MTL4ArgumentTable> t = [dev newArgumentTableWithDescriptor:d error:&e];
    if (!t) printf("  argument table (%lu/%lu/%lu): %s\n", (unsigned long)nb, (unsigned long)nt, (unsigned long)ns, say(e));
    return t;
}
static MTL4LibraryFunctionDescriptor *fn(NSString *name)
{
    MTL4LibraryFunctionDescriptor *d = [MTL4LibraryFunctionDescriptor new]; d.library = lib; d.name = name; return d;
}
static id<MTLComputePipelineState> cpipe(NSString *name)
{
    MTL4ComputePipelineDescriptor *d = [MTL4ComputePipelineDescriptor new]; d.computeFunctionDescriptor = fn(name);
    NSError *e = nil;
    id<MTLComputePipelineState> p = [COMP newComputePipelineStateWithDescriptor:d compilerTaskOptions:nil error:&e];
    if (!p) printf("  compute pipeline %s: %s\n", name.UTF8String, say(e));
    return p;
}
static id<MTLRenderPipelineState> rpipe(NSString *vs, NSString *fs, MTLPixelFormat f)
{
    MTL4RenderPipelineDescriptor *d = [MTL4RenderPipelineDescriptor new];
    d.vertexFunctionDescriptor = fn(vs); d.fragmentFunctionDescriptor = fn(fs);
    d.colorAttachments[0].pixelFormat = f;
    NSError *e = nil;
    id<MTLRenderPipelineState> p = [COMP newRenderPipelineStateWithDescriptor:d compilerTaskOptions:nil error:&e];
    if (!p) printf("  render pipeline %s/%s: %s\n", vs.UTF8String, fs.UTF8String, say(e));
    return p;
}
static id<MTL4CommandBuffer> begin(id<MTL4CommandAllocator> a)
{
    id<MTL4CommandBuffer> cb = [dev newCommandBuffer];
    [cb beginCommandBufferWithAllocator:a ?: ALLOC];
    return cb;
}
// Waits for everything committed to `q` so far: the queue signals the shared event after it (Apple's Metal 4 pattern).
static BOOL waitq(id<MTL4CommandQueue> q, uint32_t ms)
{
    const uint64_t v = ++evv;
    [q signalEvent:ev value:v];
    if ([ev waitUntilSignaledValue:v timeoutMS:ms]) return YES;
    printf("  GPU wait timed out after %u ms (event at %llu, want %llu)\n", ms, (unsigned long long)ev.signaledValue, (unsigned long long)v);
    timeouts++;
    return NO;
}
static void commitResidency(void) { if (rsDirty) { [RS commit]; rsDirty = NO; } }
// Commits `n` ended command buffers in one commit and waits; the shared allocator is reset after.
static BOOL submitN(id<MTL4CommandBuffer> __unsafe_unretained *cbs, NSUInteger n, MTL4CommitOptions *o)
{
    commitResidency();
    if (o) [Q4 commit:cbs count:n options:o]; else [Q4 commit:cbs count:n];
    BOOL ok = waitq(Q4, 10000);
    if (ok) [ALLOC reset];
    return ok;
}
static BOOL submit(id<MTL4CommandBuffer> cb)
{
    [cb endCommandBuffer];
    __unsafe_unretained id<MTL4CommandBuffer> a[1] = { cb };
    return submitN(a, 1, nil);
}
static void readback(id<MTL4ComputeCommandEncoder> ce, id<MTLTexture> t, id<MTLBuffer> b, NSUInteger bpp)
{
    [ce copyFromTexture:t sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0) sourceSize:MTLSizeMake(t.width, t.height, 1)
               toBuffer:b destinationOffset:0 destinationBytesPerRow:t.width * bpp destinationBytesPerImage:t.width * t.height * bpp];
}
static MTL4RenderPassDescriptor *pass(id<MTLTexture> t, MTLClearColor c)
{
    MTL4RenderPassDescriptor *p = [MTL4RenderPassDescriptor new];
    p.colorAttachments[0].texture = t; p.colorAttachments[0].loadAction = MTLLoadActionClear;
    p.colorAttachments[0].clearColor = c; p.colorAttachments[0].storeAction = MTLStoreActionStore;
    return p;
}
static uint32_t rgba(uint32_t r, uint32_t g, uint32_t b, uint32_t a) { return r | g << 8 | b << 16 | a << 24; }
// First mismatch of a w*h RGBA8 image against `want`, or -1.
static int img_diff(const uint32_t *got, const uint32_t *want, int n) { for (int i = 0; i < n; i++) if (got[i] != want[i]) return i; return -1; }
static void dump_img(const uint32_t *p, int w, int h)
{
    for (int y = 0; y < h; y++) { printf("    "); for (int x = 0; x < w; x++) printf("%08x ", p[y * w + x]); printf("\n"); }
}
static uint32_t lcg(uint32_t x, uint32_t iters) { for (uint32_t k = 0; k < iters; k++) x = x * 1664525u + 1013904223u; return x; }

// ---- cases ----------------------------------------------------------------------------------------------------------
static void case_queue(void)
{
    MTL4CommandQueueDescriptor *qd = [MTL4CommandQueueDescriptor new]; qd.label = @"e2e queue";
    NSError *e = nil;
    id<MTL4CommandQueue> q = [dev newMTL4CommandQueueWithDescriptor:qd error:&e];
    check(q && [q.label isEqualToString:@"e2e queue"] && q.device == dev, "newMTL4CommandQueueWithDescriptor: %s, label \"%s\" %s",
          q ? NSStringFromClass([(id)q class]).UTF8String : "nil", q.label.UTF8String ?: "(nil)", q ? "" : say(e));
    MTL4CommandAllocatorDescriptor *ad = [MTL4CommandAllocatorDescriptor new]; ad.label = @"e2e allocator";
    id<MTL4CommandAllocator> a = [dev newCommandAllocatorWithDescriptor:ad error:&e];
    check(a && a.device == dev, "newCommandAllocatorWithDescriptor: %s, label \"%s\" (not checked: Metal's debug layer drops it)",
          a ? NSStringFromClass([(id)a class]).UTF8String : "nil", a.label.UTF8String ?: "(nil)");
    id<MTL4CommandBuffer> cb = [dev newCommandBuffer];
    check(cb && cb.device == dev, "newCommandBuffer: %s", cb ? NSStringFromClass([(id)cb class]).UTF8String : "nil");
    if (!q || !a || !cb) return;
    [cb beginCommandBufferWithAllocator:a];
    cb.label = @"empty"; [cb pushDebugGroup:@"nothing"]; [cb popDebugGroup];
    [cb endCommandBuffer];
    __unsafe_unretained id<MTL4CommandBuffer> l[1] = { cb };
    [q commit:l count:1];
    check(waitq(q, 5000), "an empty command buffer (begin, debug group, end) commits and the queue's signal after it arrives");
    [a reset];
}

static void case_compute(void)
{
    id<MTLComputePipelineState> p = cpipe(@"k_pattern"), pt = cpipe(@"k_tex");
    if (!p || !pt) { check(0, "pipelines from MTL4Compiler"); return; }
    check(1, "compute pipelines from MTL4Compiler (k_pattern %s, threadExecutionWidth %lu)", NSStringFromClass([(id)p class]).UTF8String,
          (unsigned long)p.threadExecutionWidth);
    enum { N = 1000 };
    id<MTLBuffer> o1 = buf(N * 4, 0xee), o2 = buf(1024 * 4, 0xee);
    const uint32_t seed1 = 0x12345678, seed2 = 0xabcdef01, n1 = N, n2 = 1024;
    id<MTLBuffer> c = bufWith((uint32_t[]){ seed1, n1, seed2, n2 }, 16);
    id<MTLTexture> t = tex(MTLPixelFormatRGBA8Uint, 16, 8, MTLTextureUsageShaderWrite | MTLTextureUsageShaderRead);
    id<MTLBuffer> rb = buf(16 * 8 * 4, 0xee);
    id<MTL4ArgumentTable> at = table(4, 2, 0);
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:p];
    [ce setArgumentTable:at];
    [at setAddress:o1.gpuAddress atIndex:0]; [at setAddress:c.gpuAddress atIndex:1]; [at setAddress:c.gpuAddress + 4 atIndex:2];
    [ce dispatchThreads:MTLSizeMake(N, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];          // 1000: a partial last group
    [at setAddress:o2.gpuAddress atIndex:0]; [at setAddress:c.gpuAddress + 8 atIndex:1]; [at setAddress:c.gpuAddress + 12 atIndex:2];
    [ce dispatchThreadgroups:MTLSizeMake(16, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [ce setComputePipelineState:pt];
    [at setTexture:t.gpuResourceID atIndex:0];
    [ce dispatchThreads:MTLSizeMake(16, 8, 1) threadsPerThreadgroup:MTLSizeMake(8, 4, 1)];
    [ce barrierAfterEncoderStages:MTLStageDispatch beforeEncoderStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    readback(ce, t, rb, 4);
    [ce endEncoding];
    if (!submit(cb)) { check(0, "compute command buffer completes"); return; }
    const uint32_t *a = o1.contents, *b = o2.contents, *r = rb.contents;
    int bad1 = -1, bad2 = -1, bad3 = -1;
    for (int i = 0; i < N && bad1 < 0; i++) if (a[i] != ((uint32_t)i * 2654435761u ^ seed1)) bad1 = i;
    for (int i = 0; i < 1024 && bad2 < 0; i++) if (b[i] != ((uint32_t)i * 2654435761u ^ seed2)) bad2 = i;
    for (int i = 0; i < 128 && bad3 < 0; i++) { uint32_t x = i % 16, y = i / 16; if (r[i] != rgba(x, y, x ^ y, 7)) bad3 = i; }
    check(bad1 < 0, "dispatchThreads 1000 (table: buffer + constants by GPU address + offset): %s%s", bad1 < 0 ? "all exact" : "first bad index ",
          bad1 < 0 ? "" : [NSString stringWithFormat:@"%d = 0x%08x", bad1, a[bad1]].UTF8String);
    check(bad2 < 0, "dispatchThreadgroups 16x64 after rebinding the same table: %s%s", bad2 < 0 ? "all exact" : "first bad index ",
          bad2 < 0 ? "" : [NSString stringWithFormat:@"%d = 0x%08x", bad2, b[bad2]].UTF8String);
    check(bad3 < 0, "kernel writes a texture bound by resource ID (16x8 RGBA8Uint), read back by the encoder's copy: %s%s",
          bad3 < 0 ? "all exact" : "first bad texel ", bad3 < 0 ? "" : [NSString stringWithFormat:@"%d = 0x%08x", bad3, r[bad3]].UTF8String);
}

static void case_blit(void)
{
    enum { W = 8, H = 4 };
    uint32_t src[W * H]; for (int i = 0; i < W * H; i++) src[i] = 0x01020304u * (uint32_t)(i + 1);
    id<MTLBuffer> s = bufWith(src, sizeof src), d = buf(4096, 0x11), f = buf(256, 0x22), tb = buf(sizeof src, 0x33);
    id<MTLTexture> t1 = tex(MTLPixelFormatRGBA8Unorm, W, H, MTLTextureUsageShaderRead), t2 = tex(MTLPixelFormatRGBA8Unorm, W, H, MTLTextureUsageShaderRead);
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce fillBuffer:f range:NSMakeRange(16, 64) value:0xa7];
    check((ce.stages & MTLStageBlit) != 0, "compute encoder stages after a fill: 0x%lx, has MTLStageBlit", (unsigned long)ce.stages);
    [ce copyFromBuffer:s sourceOffset:0 toBuffer:d destinationOffset:100 size:sizeof src];
    [ce copyFromBuffer:s sourceOffset:0 sourceBytesPerRow:W * 4 sourceBytesPerImage:sizeof src sourceSize:MTLSizeMake(W, H, 1)
             toTexture:t1 destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
    [ce barrierAfterEncoderStages:MTLStageBlit beforeEncoderStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    [ce copyFromTexture:t1 toTexture:t2];
    [ce barrierAfterEncoderStages:MTLStageBlit beforeEncoderStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    readback(ce, t2, tb, 4);
    [ce endEncoding];
    if (!submit(cb)) { check(0, "blit command buffer completes"); return; }
    const uint8_t *fp = f.contents; int fb = -1;
    for (int i = 0; i < 256 && fb < 0; i++) if (fp[i] != ((i >= 16 && i < 80) ? 0xa7 : 0x22)) fb = i;
    check(fb < 0, "fillBuffer range 16..80 = 0xa7, the rest untouched%s", fb < 0 ? "" : [NSString stringWithFormat:@" - byte %d = 0x%02x", fb, fp[fb]].UTF8String);
    const uint8_t *dp = d.contents;
    int cbad = memcmp(dp + 100, src, sizeof src) != 0 || dp[99] != 0x11 || dp[100 + sizeof src] != 0x11;
    check(!cbad, "copyFromBuffer:toBuffer: 128 bytes at offset 100, neighbours untouched");
    int tbad = img_diff(tb.contents, src, W * H);
    check(tbad < 0, "buffer -> texture -> texture -> buffer round trip (8x4 RGBA8, encoder barriers between): %s", tbad < 0 ? "exact" : "differs");
    if (tbad >= 0) dump_img(tb.contents, W, H);
}

// The render case's expected images.
static void tri_expect(uint32_t *img, uint32_t in, uint32_t out)
{   // triangle (0,0) (8.4,0) (0,8.4) in pixels (y down): pixel centres i+j+1 < 8.4
    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) img[y * 8 + x] = (x + y + 1 < 8.4) ? in : out;
}
static void case_render(void)
{
    id<MTLRenderPipelineState> rt = rpipe(@"v_pos", @"f_col", MTLPixelFormatRGBA8Unorm), rq = rpipe(@"v_quad", @"f_tex", MTLPixelFormatRGBA8Unorm);
    if (!rt || !rq) { check(0, "render pipelines from MTL4Compiler"); return; }
    check(1, "render pipelines from MTL4Compiler (%s)", NSStringFromClass([(id)rt class]).UTF8String);
    // triangle: pixel space (0,0) (8.4,0) (0,8.4) of an 8x8 target
    const float tri[12] = { -1, 1, 0, 1,   8.4f / 4 - 1, 1, 0, 1,   -1, 1 - 8.4f / 4, 0, 1 };
    const float red[4] = { 1, 0, 1, 1 };
    // quad: two triangles over the whole target, uv (0,0) at the top left; indices by GPU address
    const float quad[16] = { -1, 1, 0, 0,   1, 1, 1, 0,   -1, -1, 0, 1,   1, -1, 1, 1 };
    const uint16_t idx[6] = { 0, 1, 2, 2, 1, 3 };
    uint32_t texels[16]; for (int i = 0; i < 16; i++) texels[i] = rgba(i * 16, 255 - i * 16, (i * 37) & 255, 255);
    id<MTLBuffer> vb = bufWith(tri, sizeof tri), cbuf = bufWith(red, sizeof red), qb = bufWith(quad, sizeof quad), ib = bufWith(idx, sizeof idx);
    id<MTLBuffer> up = bufWith(texels, sizeof texels), r1 = buf(256, 0x55), r2 = buf(256, 0x55);
    id<MTLTexture> src = tex(MTLPixelFormatRGBA8Unorm, 4, 4, MTLTextureUsageShaderRead);
    id<MTLTexture> t1 = tex(MTLPixelFormatRGBA8Unorm, 8, 8, MTLTextureUsageRenderTarget), t2 = tex(MTLPixelFormatRGBA8Unorm, 8, 8, MTLTextureUsageRenderTarget);
    MTLSamplerDescriptor *sd = [MTLSamplerDescriptor new];
    sd.minFilter = sd.magFilter = MTLSamplerMinMagFilterNearest; sd.supportArgumentBuffers = YES;
    id<MTLSamplerState> smp = [dev newSamplerStateWithDescriptor:sd];
    id<MTL4ArgumentTable> at = table(4, 2, 2);
    id<MTL4CommandBuffer> cb = begin(nil);
    // 1. upload the 4x4 source texture
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce copyFromBuffer:up sourceOffset:0 sourceBytesPerRow:16 sourceBytesPerImage:64 sourceSize:MTLSizeMake(4, 4, 1)
             toTexture:src destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
    [ce endEncoding];
    // 2. triangle
    id<MTL4RenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:pass(t1, MTLClearColorMake(0, 0, 1, 1))];
    [re setRenderPipelineState:rt];
    [re setArgumentTable:at atStages:MTLRenderStageVertex | MTLRenderStageFragment];
    [at setAddress:vb.gpuAddress atIndex:0]; [at setAddress:cbuf.gpuAddress atIndex:1];
    [re drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [re endEncoding];
    // 3. textured quad, after the upload
    re = [cb renderCommandEncoderWithDescriptor:pass(t2, MTLClearColorMake(0, 0, 0, 0))];
    [re barrierAfterQueueStages:MTLStageBlit beforeStages:MTLStageFragment visibilityOptions:MTL4VisibilityOptionDevice];
    [re setRenderPipelineState:rq];
    [re setArgumentTable:at atStages:MTLRenderStageVertex | MTLRenderStageFragment];
    [at setAddress:qb.gpuAddress atIndex:0]; [at setTexture:src.gpuResourceID atIndex:0]; [at setSamplerState:smp.gpuResourceID atIndex:0];
    [re drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:6 indexType:MTLIndexTypeUInt16 indexBuffer:ib.gpuAddress indexBufferLength:sizeof idx];
    [re endEncoding];
    // 4. read both targets back, after the passes
    ce = [cb computeCommandEncoder];
    [ce barrierAfterQueueStages:MTLStageFragment beforeStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    readback(ce, t1, r1, 4); readback(ce, t2, r2, 4);
    [ce endEncoding];
    if (!submit(cb)) { check(0, "render command buffer completes"); return; }
    uint32_t want[64]; tri_expect(want, rgba(255, 0, 255, 255), rgba(0, 0, 255, 255));
    int d1 = img_diff(r1.contents, want, 64);
    check(d1 < 0, "triangle (positions + colour through the table) into a cleared 8x8 target: %s", d1 < 0 ? "every pixel exact" : "differs");
    if (d1 >= 0) dump_img(r1.contents, 8, 8);
    for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) want[y * 8 + x] = texels[(y / 2) * 4 + x / 2];
    int d2 = img_diff(r2.contents, want, 64);
    check(d2 < 0, "indexed textured quad (index buffer by GPU address; texture + nearest sampler through the table), 4x4 texels -> 8x8: %s",
          d2 < 0 ? "every pixel exact" : "differs");
    if (d2 >= 0) dump_img(r2.contents, 8, 8);
}

static void case_snapshot(void)
{
    id<MTLRenderPipelineState> rp = rpipe(@"v_rect", @"f_col", MTLPixelFormatRGBA8Unorm);
    if (!rp) { check(0, "render pipeline"); return; }
    struct { float r[4]; float z, pad[3]; } rects[4] = {
        { { -1, 1, 0, 0 }, 0 }, { { 0, 1, 1, 0 }, 0 }, { { -1, 0, 0, -1 }, 0 }, { { 0, 0, 1, -1 }, 0 } };
    const float cols[16] = { 1, 0, 0, 1,   0, 1, 0, 1,   0, 0, 1, 1,   1, 1, 1, 1 };
    id<MTLBuffer> rb = bufWith(rects, sizeof rects), cbuf = bufWith(cols, sizeof cols), out = buf(256, 0x55);
    id<MTLTexture> t = tex(MTLPixelFormatRGBA8Unorm, 8, 8, MTLTextureUsageRenderTarget);
    id<MTL4ArgumentTable> at = table(2, 0, 0);
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4RenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:pass(t, MTLClearColorMake(0, 0, 0, 0))];
    [re setRenderPipelineState:rp];
    [re setArgumentTable:at atStages:MTLRenderStageVertex | MTLRenderStageFragment];
    for (int k = 0; k < 4; k++) {
        [at setAddress:rb.gpuAddress + 32 * k atIndex:0]; [at setAddress:cbuf.gpuAddress + 16 * k atIndex:1];
        [re drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
    }
    [re endEncoding];
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce barrierAfterQueueStages:MTLStageFragment beforeStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    readback(ce, t, out, 4);
    [ce endEncoding];
    if (!submit(cb)) { check(0, "command buffer completes"); return; }
    const uint32_t q[4] = { rgba(255, 0, 0, 255), rgba(0, 255, 0, 255), rgba(0, 0, 255, 255), rgba(255, 255, 255, 255) };
    uint32_t want[64]; for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) want[y * 8 + x] = q[(y >= 4) * 2 + (x >= 4)];
    int d = img_diff(out.contents, want, 64);
    check(d < 0, "four draws, the table's two addresses changed before each (one buffer, offsets 32k / 16k): %s", d < 0 ? "four quadrants exact" : "differs");
    if (d >= 0) dump_img(out.contents, 8, 8);
}

// ---- barriers ---------------------------------------------------------------------------------------------------------
enum { PN = 16384, PITERS = 2048 };
static id<MTLComputePipelineState> pProduce, pConsume;
static int chain_ok(id<MTLBuffer> c, int *bad)
{
    const uint32_t *p = c.contents;
    for (int i = 0; i < PN; i++) if (p[i] != (lcg((uint32_t)i, PITERS) ^ 0x5a5a5a5au)) { *bad = i; return 0; }
    return 1;
}
// One step of the chain into encoder `ce`: 0 fill a, 1 produce a, 2 consume a -> b, 3 copy b -> c.
static void chain_step(id<MTL4ComputeCommandEncoder> ce, id<MTL4ArgumentTable> at, int step, id<MTLBuffer> a, id<MTLBuffer> b, id<MTLBuffer> c, id<MTLBuffer> k)
{
    switch (step) {
    case 0: [ce fillBuffer:a range:NSMakeRange(0, PN * 4) value:0xff]; break;
    case 1: [ce setComputePipelineState:pProduce]; [ce setArgumentTable:at];
            [at setAddress:a.gpuAddress atIndex:0]; [at setAddress:k.gpuAddress atIndex:1];
            [ce dispatchThreads:MTLSizeMake(PN, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)]; break;
    case 2: [ce setComputePipelineState:pConsume]; [ce setArgumentTable:at];
            [at setAddress:a.gpuAddress atIndex:0]; [at setAddress:b.gpuAddress atIndex:1];
            [ce dispatchThreads:MTLSizeMake(PN, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)]; break;
    case 3: [ce copyFromBuffer:b sourceOffset:0 toBuffer:c destinationOffset:0 size:PN * 4]; break;
    }
}
static MTLStages step_stage(int s) { return (s == 0 || s == 3) ? MTLStageBlit : MTLStageDispatch; }
static void case_barriers(void)
{
    pProduce = cpipe(@"k_produce"); pConsume = cpipe(@"k_consume");
    if (!pProduce || !pConsume) { check(0, "pipelines"); return; }
    const uint32_t iters = PITERS;
    id<MTLBuffer> k = bufWith(&iters, 4);
    const char *names[5] = { "one encoder, encoder barriers", "four encoders in one command buffer, queue barriers",
                             "four encoders in one command buffer, fences", "four command buffers in one commit, queue barriers",
                             "four command buffers, four commits, queue barriers" };
    for (int v = 0; v < 5; v++) {
        id<MTLBuffer> a = buf(PN * 4, 0x00), b = buf(PN * 4, 0x11), c = buf(PN * 4, 0x22);
        id<MTL4ArgumentTable> at = table(2, 0, 0);
        BOOL ok = YES;
        if (v == 0) {
            id<MTL4CommandBuffer> cb = begin(nil);
            id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
            for (int s = 0; s < 4; s++) {
                if (s) [ce barrierAfterEncoderStages:step_stage(s - 1) beforeEncoderStages:step_stage(s) visibilityOptions:MTL4VisibilityOptionDevice];
                chain_step(ce, at, s, a, b, c, k);
            }
            [ce endEncoding];
            ok = submit(cb);
        } else if (v == 1 || v == 2) {
            id<MTL4CommandBuffer> cb = begin(nil);
            id<MTLFence> fence[3] = { [dev newFence], [dev newFence], [dev newFence] };
            for (int s = 0; s < 4; s++) {
                id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
                if (s && v == 1) [ce barrierAfterQueueStages:step_stage(s - 1) beforeStages:step_stage(s) visibilityOptions:MTL4VisibilityOptionDevice];
                if (s && v == 2) [ce waitForFence:fence[s - 1] beforeEncoderStages:step_stage(s)];
                chain_step(ce, at, s, a, b, c, k);
                if (s < 3 && v == 2) [ce updateFence:fence[s] afterEncoderStages:step_stage(s)];
                [ce endEncoding];
            }
            ok = submit(cb);
        } else {
            id<MTL4CommandAllocator> al[4]; id<MTL4CommandBuffer> cbs[4]; __unsafe_unretained id<MTL4CommandBuffer> l[4];
            id<MTL4ArgumentTable> ats[4];
            for (int s = 0; s < 4; s++) {
                al[s] = [dev newCommandAllocator]; cbs[s] = begin(al[s]); l[s] = cbs[s]; ats[s] = table(2, 0, 0);
                id<MTL4ComputeCommandEncoder> ce = [cbs[s] computeCommandEncoder];
                if (s) [ce barrierAfterQueueStages:step_stage(s - 1) beforeStages:step_stage(s) visibilityOptions:MTL4VisibilityOptionDevice];
                chain_step(ce, ats[s], s, a, b, c, k);
                [ce endEncoding];
                [cbs[s] endCommandBuffer];
            }
            commitResidency();
            if (v == 3) [Q4 commit:l count:4];
            else for (int s = 0; s < 4; s++) [Q4 commit:&l[s] count:1];
            ok = waitq(Q4, 10000);
        }
        int bad = -1;
        if (!ok) check(0, "%s: did not complete", names[v]);
        else {
            const int good = chain_ok(c, &bad);
            check(good, "fill -> produce -> consume -> copy (%d threads, %d LCG steps each), %s: %s", PN, PITERS, names[v],
                  good ? "every value as the CPU computes it" : [NSString stringWithFormat:@"first bad index %d = 0x%08x", bad, ((uint32_t *)c.contents)[bad]].UTF8String);
        }
    }
}

static void case_multi(void)
{
    id<MTLComputePipelineState> p = cpipe(@"k_step");
    if (!p) { check(0, "pipeline"); return; }
    enum { N = 256, K = 5 };
    id<MTLBuffer> x = buf(N * 4, 0), adds = buf(K * 4, 0);
    for (int i = 0; i < K; i++) ((uint32_t *)adds.contents)[i] = (uint32_t)(i + 1);
    for (int round = 0; round < 2; round++) {
        memset(x.contents, 0, N * 4);
        id<MTL4CommandAllocator> al[K]; id<MTL4CommandBuffer> cbs[K]; __unsafe_unretained id<MTL4CommandBuffer> l[K]; id<MTL4ArgumentTable> ats[K];
        for (int i = 0; i < K; i++) {
            al[i] = [dev newCommandAllocator]; cbs[i] = begin(al[i]); l[i] = cbs[i]; ats[i] = table(2, 0, 0);
            cbs[i].label = [NSString stringWithFormat:@"step %d", i];
            id<MTL4ComputeCommandEncoder> ce = [cbs[i] computeCommandEncoder];
            if (i) [ce barrierAfterQueueStages:MTLStageDispatch beforeStages:MTLStageDispatch visibilityOptions:MTL4VisibilityOptionDevice];
            [ce setComputePipelineState:p]; [ce setArgumentTable:ats[i]];
            [ats[i] setAddress:x.gpuAddress atIndex:0]; [ats[i] setAddress:adds.gpuAddress + 4 * i atIndex:1];
            [ce dispatchThreads:MTLSizeMake(N, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
            [ce endEncoding]; [cbs[i] endCommandBuffer];
        }
        commitResidency();
        if (round == 0) [Q4 commit:l count:K];
        else { [Q4 commit:l count:2]; [Q4 commit:l + 2 count:K - 2]; }
        BOOL ok = waitq(Q4, 10000);
        uint32_t want = 0; for (int i = 0; i < K; i++) want = want * 3 + (uint32_t)(i + 1);
        const uint32_t *px = x.contents; int bad = -1;
        for (int i = 0; i < N && bad < 0; i++) if (px[i] != want) bad = i;
        check(ok && bad < 0, "%d command buffers %s, each x = 3x + k after the previous: x = %u (want %u)", K,
              round ? "in two commits (2 + 3)" : "in one commit", px[bad < 0 ? 0 : bad], want);
    }
}

static void case_events(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_store");
    if (!ps) { check(0, "pipeline"); return; }
    id<MTLSharedEvent> e = [dev newSharedEvent];
    id<MTLBuffer> out = buf(64, 0), vals = bufWith((uint32_t[]){ 0xc0ffee01, 0, 0xc0ffee02, 1, 0xc0ffee03, 2 }, 24);
    id<MTL4ArgumentTable> at = table(3, 0, 0);
    // (a) the queue signals the event after the work
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:out.gpuAddress atIndex:0]; [at setAddress:vals.gpuAddress atIndex:1]; [at setAddress:vals.gpuAddress + 4 atIndex:2];
    [ce dispatchThreads:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
    [ce endEncoding]; [cb endCommandBuffer];
    commitResidency();
    __unsafe_unretained id<MTL4CommandBuffer> l[1] = { cb };
    [Q4 commit:l count:1];
    [Q4 signalEvent:e value:5];
    BOOL got = [e waitUntilSignaledValue:5 timeoutMS:5000];
    const uint32_t *o = out.contents;
    check(got && o[0] == 0xc0ffee01, "queue signalEvent after a dispatch: event %llu, the dispatch's write is visible to the CPU then (0x%08x)",
          (unsigned long long)e.signaledValue, o[0]);
    [ALLOC reset];
    // (b) the queue waits for a CPU signal: the work after the wait must not run before it
    [Q4 waitForEvent:e value:6];
    cb = begin(nil); ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:out.gpuAddress atIndex:0]; [at setAddress:vals.gpuAddress + 8 atIndex:1]; [at setAddress:vals.gpuAddress + 12 atIndex:2];
    [ce dispatchThreads:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
    [ce endEncoding]; [cb endCommandBuffer];
    l[0] = cb; [Q4 commit:l count:1];
    [Q4 signalEvent:e value:7];
    usleep(300000);
    const uint32_t early = o[1]; const uint64_t mid = e.signaledValue;
    e.signaledValue = 6;                                    // the CPU's signal
    got = [e waitUntilSignaledValue:7 timeoutMS:5000];
    check(early == 0 && mid == 5, "queue waitForEvent 6: 300 ms before the CPU signals, the dispatch after the wait has not run (slot 0x%08x, event %llu)",
          early, (unsigned long long)mid);
    check(got && o[1] == 0xc0ffee02, "after the CPU sets 6: the dispatch runs and the queue's signal 7 arrives (slot 0x%08x, event %llu)",
          o[1], (unsigned long long)e.signaledValue);
    [ALLOC reset];
    // (c) two queues: the consumer (queue B, waits for 8) is committed before the producer (queue A, signals 8)
    NSError *err = nil;
    id<MTL4CommandQueue> qa = [dev newMTL4CommandQueueWithDescriptor:[MTL4CommandQueueDescriptor new] error:&err];
    id<MTL4CommandQueue> qb = [dev newMTL4CommandQueueWithDescriptor:[MTL4CommandQueueDescriptor new] error:&err];
    if (!qa || !qb) { check(0, "two more queues: %s", say(err)); return; }
    [qa addResidencySet:RS]; [qb addResidencySet:RS];
    id<MTLComputePipelineState> pc = cpipe(@"k_copy");
    id<MTLBuffer> src = buf(256, 0), dst = buf(256, 0x99), v2 = bufWith((uint32_t[]){ 0xfeed0008, 5 }, 8);
    id<MTL4CommandAllocator> aa = [dev newCommandAllocator], ab = [dev newCommandAllocator];
    id<MTL4ArgumentTable> ta = table(3, 0, 0), tb = table(2, 0, 0);
    commitResidency();
    id<MTL4CommandBuffer> cbB = begin(ab);
    ce = [cbB computeCommandEncoder];
    [ce setComputePipelineState:pc]; [ce setArgumentTable:tb];
    [tb setAddress:src.gpuAddress atIndex:0]; [tb setAddress:dst.gpuAddress atIndex:1];
    [ce dispatchThreads:MTLSizeMake(64, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [ce endEncoding]; [cbB endCommandBuffer];
    id<MTLSharedEvent> e2 = [dev newSharedEvent];             // B's completion: its own event, so e only ever rises
    [qb waitForEvent:e value:8];
    l[0] = cbB; [qb commit:l count:1];
    [qb signalEvent:e2 value:1];
    id<MTL4CommandBuffer> cbA = begin(aa);
    ce = [cbA computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:ta];
    [ta setAddress:src.gpuAddress atIndex:0]; [ta setAddress:v2.gpuAddress atIndex:1]; [ta setAddress:v2.gpuAddress + 4 atIndex:2];
    [ce dispatchThreads:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
    [ce endEncoding]; [cbA endCommandBuffer];
    l[0] = cbA; [qa commit:l count:1];
    [qa signalEvent:e value:8];
    got = [e2 waitUntilSignaledValue:1 timeoutMS:3000];
    if (!got) {   // deadlocked (B's wait holds A's signal back): release it from the CPU with A's value so the process can finish
        printf("  two-queue wait did not finish in 3 s (event %llu): the CPU sets 8 to release it\n", (unsigned long long)e.signaledValue);
        e.signaledValue = 8;
        [e2 waitUntilSignaledValue:1 timeoutMS:3000];
    }
    const uint32_t *d = dst.contents;
    check(got && d[5] == 0xfeed0008 && d[0] == 0, "two MTL4 queues: B waits for 8 then copies, committed first; A writes then signals 8: B copied A's value (dst[5] 0x%08x)",
          d[5]);
    waitq(qa, 3000); waitq(qb, 3000);
}

static void case_feedback(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_produce");
    if (!ps) { check(0, "pipeline"); return; }
    const uint32_t iters = 4096;
    id<MTLBuffer> a = buf(PN * 4, 0xff), k = bufWith(&iters, 4);
    id<MTL4ArgumentTable> at = table(2, 0, 0);
    for (int variant = 0; variant < 2; variant++) {
        id<MTL4CommandQueue> q = Q4;
        static dispatch_queue_t fq;   // the descriptor holds it unretained (assign): it must outlive the queue
        static id<MTL4CommandQueue> fbq;
        static char key;
        if (variant == 1) {
            if (!fq) fq = dispatch_queue_create("e2e.feedback", DISPATCH_QUEUE_SERIAL);
            dispatch_queue_set_specific(fq, &key, &key, NULL);
            MTL4CommandQueueDescriptor *qd = [MTL4CommandQueueDescriptor new]; qd.feedbackQueue = fq;
            NSError *e = nil;
            q = fbq = [dev newMTL4CommandQueueWithDescriptor:qd error:&e];
            if (!q) { check(0, "queue with a feedbackQueue: %s", say(e)); return; }
            [q addResidencySet:RS];
        }
        id<MTL4CommandAllocator> al[2] = { [dev newCommandAllocator], [dev newCommandAllocator] };
        id<MTL4CommandBuffer> c0 = begin(al[0]), c1 = begin(al[1]);
        for (int j = 0; j < 2; j++) {
            id<MTL4CommandBuffer> cb = j ? c1 : c0;
            id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
            if (j) [ce barrierAfterQueueStages:MTLStageDispatch beforeStages:MTLStageDispatch visibilityOptions:MTL4VisibilityOptionDevice];
            [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
            [at setAddress:a.gpuAddress atIndex:0]; [at setAddress:k.gpuAddress atIndex:1];
            [ce dispatchThreads:MTLSizeMake(PN, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
            [ce endEncoding]; [cb endCommandBuffer];
        }
        __block int calls = 0, onQueue = -1; __block double t0 = 0, t1 = 0; __block NSError *ferr = nil;
        dispatch_semaphore_t sem = dispatch_semaphore_create(0);
        MTL4CommitOptions *o = [MTL4CommitOptions new];
        [o addFeedbackHandler:^(id<MTL4CommitFeedback> f) {
            calls++; t0 = f.GPUStartTime; t1 = f.GPUEndTime; ferr = f.error;
            onQueue = dispatch_get_specific(&key) == &key;
            dispatch_semaphore_signal(sem);
        }];
        commitResidency();
        __unsafe_unretained id<MTL4CommandBuffer> l[2] = { c0, c1 };
        const double host0 = (now_ms() / 1e3);
        [q commit:l count:2 options:o];
        const long timedOut = dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC));
        const double host1 = (now_ms() / 1e3);
        usleep(100000);   // a second (wrong) call would land here
        waitq(q, 5000);
        check(!timedOut && calls == 1 && !ferr, "%s: one commit of two command buffers -> handler called %d time(s) in 5 s, error %s",
              variant ? "queue with a feedbackQueue" : "default queue", calls, say(ferr));
        check(!timedOut && t0 > 0 && t1 >= t0 && t0 >= host0 - 1.0 && t1 <= host1 + 1.0,
              "%s: GPUStartTime %.6f GPUEndTime %.6f (%.3f ms), within the host's commit..handler window %.6f..%.6f", variant ? "feedbackQueue" : "default queue",
              t0, t1, (t1 - t0) * 1e3, host0, host1);
        if (variant == 1) check(onQueue == 1, "the handler ran on the descriptor's feedbackQueue (%d)", onQueue);
    }
}

static void case_residency(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_pattern");
    if (!ps) { check(0, "pipeline"); return; }
    NSError *e = nil;
    MTLResidencySetDescriptor *rd = [MTLResidencySetDescriptor new]; rd.label = @"e2e per-cb"; rd.initialCapacity = 4;
    id<MTLResidencySet> s1 = [dev newResidencySetWithDescriptor:rd error:&e], s2 = [dev newResidencySetWithDescriptor:rd error:&e];
    if (!s1 || !s2) { check(0, "newResidencySetWithDescriptor: %s", say(e)); return; }
    // buffers in no set but their own
    id<MTLBuffer> b1 = [dev newBufferWithLength:4096 options:MTLResourceStorageModeShared], b2 = [dev newBufferWithLength:4096 options:MTLResourceStorageModeShared];
    id<MTLBuffer> c = [dev newBufferWithLength:16 options:MTLResourceStorageModeShared];
    memcpy(c.contents, (uint32_t[]){ 0x0badf00d, 1024 }, 8);
    [s1 addAllocation:b1]; [s1 addAllocation:c]; [s1 commit];
    [s2 addAllocation:b2]; [s2 addAllocation:c]; [s2 commit];
    check(s1.allocationCount == 2 && [s1 containsAllocation:b1] && ![s1 containsAllocation:b2] && s1.allocatedSize >= 4096,
          "residency set bookkeeping: count %lu, contains b1 %d / b2 %d, allocatedSize %llu", (unsigned long)s1.allocationCount,
          [s1 containsAllocation:b1], [s1 containsAllocation:b2], (unsigned long long)s1.allocatedSize);
    [s1 requestResidency];
    id<MTL4ArgumentTable> at = table(3, 0, 0);
    // set 1 through the command buffer, set 2 through the queue
    id<MTL4CommandBuffer> cb = begin(nil);
    [cb useResidencySet:s1];
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:b1.gpuAddress atIndex:0]; [at setAddress:c.gpuAddress atIndex:1]; [at setAddress:c.gpuAddress + 4 atIndex:2];
    [ce dispatchThreads:MTLSizeMake(1024, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [ce endEncoding];
    [Q4 addResidencySet:s2];
    ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:b2.gpuAddress atIndex:0];
    [ce dispatchThreads:MTLSizeMake(1024, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [ce endEncoding];
    BOOL ok = submit(cb);
    [Q4 removeResidencySet:s2];
    int bad1 = -1, bad2 = -1;
    for (int i = 0; i < 1024; i++) {
        const uint32_t w = (uint32_t)i * 2654435761u ^ 0x0badf00d;
        if (bad1 < 0 && ((uint32_t *)b1.contents)[i] != w) bad1 = i;
        if (bad2 < 0 && ((uint32_t *)b2.contents)[i] != w) bad2 = i;
    }
    check(ok && bad1 < 0, "a buffer resident through the command buffer's useResidencySet: written exactly");
    check(ok && bad2 < 0, "a buffer resident through the queue's addResidencySet: written exactly");
    [s1 removeAllocation:b1]; [s1 commit];
    check(s1.allocationCount == 1 && ![s1 containsAllocation:b1], "removeAllocation + commit: count %lu", (unsigned long)s1.allocationCount);
    [s1 removeAllAllocations]; [s1 commit];
    check(s1.allocationCount == 0, "removeAllAllocations: count %lu", (unsigned long)s1.allocationCount);
}

static void case_frames(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_store");
    if (!ps) { check(0, "pipeline"); return; }
    enum { F = 3, FRAMES = 12 };
    id<MTLSharedEvent> fe = [dev newSharedEvent];
    id<MTL4CommandAllocator> al[F]; id<MTL4ArgumentTable> at[F]; id<MTLBuffer> consts[F];
    for (int i = 0; i < F; i++) { al[i] = [dev newCommandAllocator]; at[i] = table(3, 0, 0); consts[i] = buf(8, 0); }
    id<MTLBuffer> out = buf(FRAMES * 4, 0);
    commitResidency();
    id<MTL4CommandBuffer> cb = [dev newCommandBuffer];          // one command buffer object, reused every frame
    BOOL ok = YES;
    for (uint32_t f = 0; f < FRAMES && ok; f++) {
        const int slot = f % F;
        if (f >= F) ok = [fe waitUntilSignaledValue:f - F + 1 timeoutMS:5000];   // the GPU has finished frame f - 3
        if (!ok) break;
        [al[slot] reset];
        uint32_t *cp = consts[slot].contents; cp[0] = 0x1000 + f * 7; cp[1] = f;   // safe to rewrite: that frame is done
        [cb beginCommandBufferWithAllocator:al[slot]];
        id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
        [ce setComputePipelineState:ps]; [ce setArgumentTable:at[slot]];
        [at[slot] setAddress:out.gpuAddress atIndex:0]; [at[slot] setAddress:consts[slot].gpuAddress atIndex:1];
        [at[slot] setAddress:consts[slot].gpuAddress + 4 atIndex:2];
        [ce dispatchThreads:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(1, 1, 1)];
        [ce endEncoding]; [cb endCommandBuffer];
        __unsafe_unretained id<MTL4CommandBuffer> l[1] = { cb };
        [Q4 commit:l count:1];
        [Q4 signalEvent:fe value:f + 1];
    }
    if (ok) ok = [fe waitUntilSignaledValue:FRAMES timeoutMS:5000];
    const uint32_t *o = out.contents; int bad = -1;
    for (int f = 0; f < FRAMES && bad < 0; f++) if (o[f] != 0x1000u + (uint32_t)f * 7) bad = f;
    check(ok && bad < 0, "%d frames, %d in flight (allocator per slot, one command buffer reused, shared event per frame): %s", FRAMES, F,
          !ok ? "a frame's event did not arrive in 5 s" : bad < 0 ? "every frame's value exact" : [NSString stringWithFormat:@"frame %d wrote 0x%x", bad, o[bad]].UTF8String);
}

static void case_indirect(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_pattern");
    id<MTLRenderPipelineState> rp = rpipe(@"v_pos", @"f_col", MTLPixelFormatRGBA8Unorm);
    if (!ps || !rp) { check(0, "pipelines"); return; }
    id<MTLBuffer> o = buf(1024 * 4, 0xee), c = bufWith((uint32_t[]){ 0x5eed, 1024 }, 8);
    MTLDispatchThreadgroupsIndirectArguments da = { { 5, 1, 1 } };
    MTLDrawPrimitivesIndirectArguments dr = { 3, 1, 0, 0 };
    id<MTLBuffer> args = buf(64, 0);
    memcpy(args.contents, &da, sizeof da); memcpy((uint8_t *)args.contents + 32, &dr, sizeof dr);
    const float tri[12] = { -1, 1, 0, 1,   8.4f / 4 - 1, 1, 0, 1,   -1, 1 - 8.4f / 4, 0, 1 };
    const float col[4] = { 0, 1, 0, 1 };
    id<MTLBuffer> vb = bufWith(tri, sizeof tri), cb4 = bufWith(col, sizeof col), rb = buf(256, 0);
    id<MTLTexture> t = tex(MTLPixelFormatRGBA8Unorm, 8, 8, MTLTextureUsageRenderTarget);
    id<MTL4ArgumentTable> at = table(3, 0, 0), rt = table(2, 0, 0);
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:o.gpuAddress atIndex:0]; [at setAddress:c.gpuAddress atIndex:1]; [at setAddress:c.gpuAddress + 4 atIndex:2];
    [ce dispatchThreadgroupsWithIndirectBuffer:args.gpuAddress threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [ce endEncoding];
    id<MTL4RenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:pass(t, MTLClearColorMake(0, 0, 0, 1))];
    [re setRenderPipelineState:rp]; [re setArgumentTable:rt atStages:MTLRenderStageVertex | MTLRenderStageFragment];
    [rt setAddress:vb.gpuAddress atIndex:0]; [rt setAddress:cb4.gpuAddress atIndex:1];
    [re drawPrimitives:MTLPrimitiveTypeTriangle indirectBuffer:args.gpuAddress + 32];
    [re endEncoding];
    ce = [cb computeCommandEncoder];
    [ce barrierAfterQueueStages:MTLStageFragment beforeStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    readback(ce, t, rb, 4);
    [ce endEncoding];
    if (!submit(cb)) { check(0, "command buffer completes"); return; }
    const uint32_t *p = o.contents; int bad = -1;
    for (int i = 0; i < 1024 && bad < 0; i++) {
        const uint32_t w = i < 320 ? ((uint32_t)i * 2654435761u ^ 0x5eed) : 0xeeeeeeeeu;
        if (p[i] != w) bad = i;
    }
    check(bad < 0, "dispatchThreadgroupsWithIndirectBuffer (5 groups from a GPU address): threads 0..319 written, the rest untouched%s",
          bad < 0 ? "" : [NSString stringWithFormat:@" - index %d = 0x%08x", bad, p[bad]].UTF8String);
    uint32_t want[64]; tri_expect(want, rgba(0, 255, 0, 255), rgba(0, 0, 0, 255));
    int d = img_diff(rb.contents, want, 64);
    check(d < 0, "drawPrimitives:indirectBuffer: (GPU address + 32): %s", d < 0 ? "triangle exact" : "differs");
    if (d >= 0) dump_img(rb.contents, 8, 8);
}

static void case_bindless(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_bindless"), pt = cpipe(@"k_tex");
    if (!ps || !pt) { check(0, "pipelines"); return; }
    id<MTLTexture> t = tex(MTLPixelFormatRGBA8Uint, 8, 8, MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite);
    id<MTLBuffer> out = buf(256, 0xee), ab = buf(16, 0);
    struct { MTLResourceID t; uint64_t o; } bind = { t.gpuResourceID, out.gpuAddress };
    memcpy(ab.contents, &bind, sizeof bind);
    id<MTL4ArgumentTable> at = table(1, 1, 0);
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:pt]; [ce setArgumentTable:at]; [at setTexture:t.gpuResourceID atIndex:0];
    [ce dispatchThreads:MTLSizeMake(8, 8, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
    [ce barrierAfterEncoderStages:MTLStageDispatch beforeEncoderStages:MTLStageDispatch visibilityOptions:MTL4VisibilityOptionDevice];
    [ce setComputePipelineState:ps]; [at setAddress:ab.gpuAddress atIndex:0];
    [ce dispatchThreads:MTLSizeMake(8, 8, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
    [ce endEncoding];
    if (!submit(cb)) { check(0, "command buffer completes"); return; }
    const uint32_t *o = out.contents; int bad = -1;
    for (int i = 0; i < 64 && bad < 0; i++) { uint32_t x = i % 8, y = i / 8; if (o[i] != rgba(x, y, x ^ y, 7)) bad = i; }
    check(bad < 0, "argument buffer {texture resource ID, buffer GPU address} read by a kernel (the table holds only its address): %s",
          bad < 0 ? "64 texels exact" : [NSString stringWithFormat:@"texel %d = 0x%08x", bad, o[bad]].UTF8String);
}

static void case_counters(void)
{
    const NSUInteger esz = [dev sizeOfCounterHeapEntry:MTL4CounterHeapTypeTimestamp];
    const uint64_t freq = [dev queryTimestampFrequency];
    check(esz == 8 && freq > 0, "sizeOfCounterHeapEntry(timestamp) %lu, queryTimestampFrequency %llu Hz", (unsigned long)esz, (unsigned long long)freq);
    MTL4CounterHeapDescriptor *hd = [MTL4CounterHeapDescriptor new]; hd.type = MTL4CounterHeapTypeTimestamp; hd.count = 8;
    NSError *e = nil;
    id<MTL4CounterHeap> h = [dev newCounterHeapWithDescriptor:hd error:&e];
    check(h && h.count == 8 && h.type == MTL4CounterHeapTypeTimestamp, "timestamp counter heap of 8: %s", h ? "made" : say(e));
    if (!h) return;
    id<MTLComputePipelineState> ps = cpipe(@"k_produce");
    const uint32_t iters = 4096;
    id<MTLBuffer> a = buf(PN * 4, 0xff), k = bufWith(&iters, 4), res = buf(64, 0);
    id<MTL4ArgumentTable> at = table(2, 0, 0);
    id<MTL4CommandBuffer> cb = begin(nil);
    [cb writeTimestampIntoHeap:h atIndex:0];
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce writeTimestampWithGranularity:MTL4TimestampGranularityPrecise intoHeap:h atIndex:1];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:a.gpuAddress atIndex:0]; [at setAddress:k.gpuAddress atIndex:1];
    [ce dispatchThreads:MTLSizeMake(PN, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [ce writeTimestampWithGranularity:MTL4TimestampGranularityPrecise intoHeap:h atIndex:2];
    [ce endEncoding];
    [cb writeTimestampIntoHeap:h atIndex:3];
    [cb resolveCounterHeap:h withRange:NSMakeRange(0, 4) intoBuffer:MTL4BufferRangeMake(res.gpuAddress, 32) waitFence:nil updateFence:nil];
    if (!submit(cb)) { check(0, "command buffer completes"); return; }
    NSData *d = [h resolveCounterRange:NSMakeRange(0, 4)];
    const uint64_t *ts = d.length >= 32 ? d.bytes : NULL;
    check(ts && ts[0] && ts[0] <= ts[1] && ts[1] <= ts[2] && ts[2] <= ts[3],
          "CPU resolve: command buffer / encoder / encoder / command buffer timestamps %llu %llu %llu %llu, non-decreasing (%lu bytes)",
          ts ? ts[0] : 0, ts ? ts[1] : 0, ts ? ts[2] : 0, ts ? ts[3] : 0, (unsigned long)d.length);
    if (ts) printf("  the dispatch took %.3f ms by the encoder timestamps\n", (double)(ts[2] - ts[1]) / (double)freq * 1e3);
    const uint64_t *r = res.contents;
    check(ts && !memcmp(r, ts, 32), "resolveCounterHeap into a buffer (GPU address range) holds the same four values (%llu %llu %llu %llu)",
          r[0], r[1], r[2], r[3]);
}

// ---- the gaps closed on mtl4gaps (depth, suspend, allocsize, accel) and the one left (dtindirect) ----------------------
static void case_depth(void)
{
    id<MTLRenderPipelineState> rp = rpipe(@"v_rect", @"f_col", MTLPixelFormatRGBA8Unorm);
    if (!rp) { check(0, "pipeline"); return; }
    MTLDepthStencilDescriptor *dd = [MTLDepthStencilDescriptor new]; dd.depthCompareFunction = MTLCompareFunctionLess; dd.depthWriteEnabled = YES;
    id<MTLDepthStencilState> ds = [dev newDepthStencilStateWithDescriptor:dd];
    struct { float r[4]; float z, pad[3]; } rects[2] = { { { -1, 1, 0.5f, -1 }, 0.25f }, { { -1, 1, 1, -1 }, 0.75f } };   // near: columns 0..5
    const float cols[8] = { 0, 1, 0, 1,   1, 0, 0, 1 };
    id<MTLBuffer> rb = bufWith(rects, sizeof rects), cbuf = bufWith(cols, sizeof cols), out = buf(256, 0);
    id<MTLTexture> t = tex(MTLPixelFormatRGBA8Unorm, 8, 8, MTLTextureUsageRenderTarget), z = tex(MTLPixelFormatDepth32Float, 8, 8, MTLTextureUsageRenderTarget);
    MTL4RenderPassDescriptor *p = pass(t, MTLClearColorMake(0, 0, 0, 1));
    p.depthAttachment.texture = z; p.depthAttachment.loadAction = MTLLoadActionClear; p.depthAttachment.clearDepth = 1.0;
    p.depthAttachment.storeAction = MTLStoreActionDontCare;
    id<MTL4ArgumentTable> at = table(2, 0, 0);
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4RenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:p];
    [re setRenderPipelineState:rp]; [re setDepthStencilState:ds];
    [re setArgumentTable:at atStages:MTLRenderStageVertex | MTLRenderStageFragment];
    for (int k = 0; k < 2; k++) {
        [at setAddress:rb.gpuAddress + 32 * k atIndex:0]; [at setAddress:cbuf.gpuAddress + 16 * k atIndex:1];
        [re drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
    }
    [re endEncoding];
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce barrierAfterQueueStages:MTLStageFragment beforeStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    readback(ce, t, out, 4);
    [ce endEncoding];
    if (!submit(cb)) { check(0, "command buffer completes"); return; }
    uint32_t want[64]; for (int i = 0; i < 64; i++) want[i] = (i % 8) < 6 ? rgba(0, 255, 0, 255) : rgba(255, 0, 0, 255);
    int d = img_diff(out.contents, want, 64);
    check(d < 0, "depth test (Depth32Float attachment, less): near green over columns 0..5 survives the far red drawn after: %s", d < 0 ? "exact" : "differs");
    if (d >= 0) dump_img(out.contents, 8, 8);
}

static void case_suspend(void)
{
    id<MTLRenderPipelineState> rp = rpipe(@"v_rect", @"f_col", MTLPixelFormatRGBA8Unorm);
    if (!rp) { check(0, "pipeline"); return; }
    struct { float r[4]; float z, pad[3]; } rects[2] = { { { -1, 1, 0, -1 }, 0 }, { { 0, 1, 1, -1 }, 0 } };
    const float cols[8] = { 1, 0, 0, 1,   0, 0, 1, 1 };
    id<MTLBuffer> rb = bufWith(rects, sizeof rects), cbuf = bufWith(cols, sizeof cols), out = buf(256, 0);
    id<MTLTexture> t = tex(MTLPixelFormatRGBA8Unorm, 8, 8, MTLTextureUsageRenderTarget);
    id<MTL4CommandAllocator> a0 = [dev newCommandAllocator], a1 = [dev newCommandAllocator];
    id<MTL4ArgumentTable> t0 = table(2, 0, 0), t1 = table(2, 0, 0);
    id<MTL4CommandBuffer> c0 = begin(a0), c1 = begin(a1);
    id<MTL4RenderCommandEncoder> re = [c0 renderCommandEncoderWithDescriptor:pass(t, MTLClearColorMake(0, 0, 0, 1)) options:MTL4RenderEncoderOptionSuspending];
    [re setRenderPipelineState:rp]; [re setArgumentTable:t0 atStages:MTLRenderStageVertex | MTLRenderStageFragment];
    [t0 setAddress:rb.gpuAddress atIndex:0]; [t0 setAddress:cbuf.gpuAddress atIndex:1];
    [re drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
    [re endEncoding]; [c0 endCommandBuffer];
    re = [c1 renderCommandEncoderWithDescriptor:pass(t, MTLClearColorMake(0, 0, 0, 1)) options:MTL4RenderEncoderOptionResuming];
    [re setRenderPipelineState:rp]; [re setArgumentTable:t1 atStages:MTLRenderStageVertex | MTLRenderStageFragment];
    [t1 setAddress:rb.gpuAddress + 32 atIndex:0]; [t1 setAddress:cbuf.gpuAddress + 16 atIndex:1];
    [re drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4];
    [re endEncoding]; [c1 endCommandBuffer];
    id<MTL4CommandAllocator> a2 = [dev newCommandAllocator];
    id<MTL4CommandBuffer> c2 = begin(a2);
    id<MTL4ComputeCommandEncoder> ce = [c2 computeCommandEncoder];
    [ce barrierAfterQueueStages:MTLStageFragment beforeStages:MTLStageBlit visibilityOptions:MTL4VisibilityOptionDevice];
    readback(ce, t, out, 4);
    [ce endEncoding]; [c2 endCommandBuffer];
    __unsafe_unretained id<MTL4CommandBuffer> l[3] = { c0, c1, c2 };
    if (!submitN(l, 3, nil)) { check(0, "command buffers complete"); return; }
    uint32_t want[64]; for (int i = 0; i < 64; i++) want[i] = (i % 8) < 4 ? rgba(255, 0, 0, 255) : rgba(0, 0, 255, 255);
    int d = img_diff(out.contents, want, 64);
    check(d < 0, "a render pass suspended in one command buffer and resumed in the next (one commit): both halves kept: %s", d < 0 ? "exact" : "differs");
    if (d >= 0) dump_img(out.contents, 8, 8);
}

// Ray tracing through Metal 4 (mtl4gaps): two triangles in z = 0, indexed (UInt16) and placed at offsets inside their
// buffers, so every MTL4BufferRange is an address plus an offset. Triangle 0 covers x + y < -0.1, triangle 1 x + y > 0.1;
// a 4x4 grid of rays along +z at x, y in {-0.75, -0.25, 0.25, 0.75} hits 0 (o = 1), 1 (o = 2) or nothing (o = 0, x + y = 0).
static NSString *const kRTSource =
    @"#include <metal_stdlib>\n"
     "#include <metal_raytracing>\n"
     "using namespace metal;\n"
     "using namespace raytracing;\n"
     "kernel void k_rt(primitive_acceleration_structure as [[buffer(0)]], device uint *o [[buffer(1)]], uint i [[thread_position_in_grid]]) {\n"
     "    if (i >= 16) return;\n"
     "    ray r; r.origin = float3((float(i % 4) + 0.5f) * 0.5f - 1.0f, (float(i / 4) + 0.5f) * 0.5f - 1.0f, -1.0f);\n"
     "    r.direction = float3(0.0f, 0.0f, 1.0f); r.min_distance = 0.0f; r.max_distance = 10.0f;\n"
     "    intersector<triangle_data> it; it.assume_geometry_type(geometry_type::triangle);\n"
     "    intersection_result<triangle_data> h = it.intersect(r, as);\n"
     "    o[i] = h.type == intersection_type::triangle ? 1u + h.primitive_id : 0u; }\n";
static void case_accel(void)
{
    // Apple's M1 runs Metal 3 ray tracing but not Metal 4's (the API validation layer: "this device does not support Metal 4
    // ray tracing"; without it the build silently does nothing); Apple GPUs before Apple9 skip this case
    const BOOL ours = [NSStringFromClass([dev class]) isEqualToString:@"NVMTLDevice"];
    if (![dev supportsRaytracing] || (!ours && ![dev supportsFamily:MTLGPUFamilyApple9])) {
        check(1, "SKIP: %s does not support Metal 4 ray tracing", dev.name.UTF8String); return; }
    NSError *e = nil;
    MTL4LibraryDescriptor *ld = [MTL4LibraryDescriptor new]; ld.source = kRTSource; ld.name = @"mtl4_e2e_rt";
    id<MTLLibrary> rl = [COMP newLibraryWithDescriptor:ld error:&e];
    if (!rl) { check(0, "ray tracing library: %s", say(e)); return; }
    MTL4LibraryFunctionDescriptor *f = [MTL4LibraryFunctionDescriptor new]; f.library = rl; f.name = @"k_rt";
    MTL4ComputePipelineDescriptor *pdsc = [MTL4ComputePipelineDescriptor new]; pdsc.computeFunctionDescriptor = f;
    id<MTLComputePipelineState> ps = [COMP newComputePipelineStateWithDescriptor:pdsc compilerTaskOptions:nil error:&e];
    if (!ps) { check(0, "ray tracing pipeline: %s", say(e)); return; }
    const float v[18] = { -1, -1, 0,   0.9f, -1, 0,   -1, 0.9f, 0,     1, 1, 0,   1, -0.9f, 0,   -0.9f, 1, 0 };
    const uint16_t ix[6] = { 0, 1, 2, 3, 4, 5 };
    id<MTLBuffer> vb = buf(1024, 0), ibf = buf(256, 0), sizes = buf(64, 0), out = buf(256, 0xee);
    memcpy((uint8_t *)vb.contents + 256, v, sizeof v); memcpy((uint8_t *)ibf.contents + 16, ix, sizeof ix);
    MTL4AccelerationStructureTriangleGeometryDescriptor *g = [MTL4AccelerationStructureTriangleGeometryDescriptor new];
    g.vertexBuffer = MTL4BufferRangeMake(vb.gpuAddress + 256, sizeof v); g.vertexFormat = MTLAttributeFormatFloat3; g.vertexStride = 12;
    g.indexBuffer = MTL4BufferRangeMake(ibf.gpuAddress + 16, sizeof ix); g.indexType = MTLIndexTypeUInt16; g.triangleCount = 2; g.opaque = YES;
    MTL4PrimitiveAccelerationStructureDescriptor *pd = [MTL4PrimitiveAccelerationStructureDescriptor new]; pd.geometryDescriptors = @[g];
    const MTLAccelerationStructureSizes sz = [dev accelerationStructureSizesWithDescriptor:pd];
    check(sz.accelerationStructureSize > 0 && sz.buildScratchBufferSize > 0, "accelerationStructureSizesWithDescriptor: of an MTL4 descriptor: %lu bytes, scratch %lu",
          (unsigned long)sz.accelerationStructureSize, (unsigned long)sz.buildScratchBufferSize);
    if (!sz.accelerationStructureSize) return;
    id<MTLAccelerationStructure> as = [dev newAccelerationStructureWithSize:sz.accelerationStructureSize];
    id<MTLBuffer> scratch = [dev newBufferWithLength:MAX(sz.buildScratchBufferSize, (NSUInteger)256) options:MTLResourceStorageModePrivate];
    if (!as || !scratch) { check(0, "acceleration structure (%lu B) and scratch buffer", (unsigned long)sz.accelerationStructureSize); return; }
    [RS addAllocation:as]; [RS addAllocation:scratch]; rsDirty = YES;
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce buildAccelerationStructure:as descriptor:pd scratchBuffer:MTL4BufferRangeMake(scratch.gpuAddress, scratch.length)];
    [ce barrierAfterEncoderStages:MTLStageAccelerationStructure beforeEncoderStages:MTLStageAccelerationStructure visibilityOptions:MTL4VisibilityOptionDevice];
    [ce writeCompactedAccelerationStructureSize:as toBuffer:MTL4BufferRangeMake(sizes.gpuAddress + 8, 8)];
    [ce endEncoding];
    if (!submit(cb)) { check(0, "build: command buffer completes"); return; }
    const uint64_t csz = ((const uint64_t *)sizes.contents)[1], above = ((const uint64_t *)sizes.contents)[2];
    check(csz > 0 && csz <= sz.accelerationStructureSize && !above, "writeCompactedAccelerationStructureSize: %llu bytes as a 64-bit value (of %lu; the next word untouched)",
          (unsigned long long)csz, (unsigned long)sz.accelerationStructureSize);
    if (!csz || csz > sz.accelerationStructureSize) return;
    id<MTLAccelerationStructure> small = [dev newAccelerationStructureWithSize:(NSUInteger)csz];
    if (!small) { check(0, "compacted acceleration structure (%llu B)", (unsigned long long)csz); return; }
    [RS addAllocation:small]; rsDirty = YES;
    id<MTL4ArgumentTable> at = table(2, 0, 0);
    cb = begin(nil);
    ce = [cb computeCommandEncoder];
    [ce copyAndCompactAccelerationStructure:as toAccelerationStructure:small];
    [ce barrierAfterEncoderStages:MTLStageAccelerationStructure beforeEncoderStages:MTLStageDispatch visibilityOptions:MTL4VisibilityOptionDevice];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setResource:as.gpuResourceID atBufferIndex:0]; [at setAddress:out.gpuAddress atIndex:1];
    [ce dispatchThreads:MTLSizeMake(16, 1, 1) threadsPerThreadgroup:MTLSizeMake(16, 1, 1)];
    [at setResource:small.gpuResourceID atBufferIndex:0]; [at setAddress:out.gpuAddress + 64 atIndex:1];
    [ce dispatchThreads:MTLSizeMake(16, 1, 1) threadsPerThreadgroup:MTLSizeMake(16, 1, 1)];
    [ce endEncoding];
    if (!submit(cb)) { check(0, "trace: command buffer completes"); return; }
    const uint32_t *o = out.contents;
    for (int k = 0; k < 2; k++) {
        int bad = -1;
        for (int i = 0; i < 16 && bad < 0; i++) {
            const int s2 = 2 * (i % 4) + 2 * (i / 4) - 6;   // 4 (x + y), x, y = -0.75 + 0.5 * cell
            if (o[16 * k + i] != (s2 < 0 ? 1u : s2 > 0 ? 2u : 0u)) bad = i;
        }
        check(bad < 0, "rays against the %s structure: 16 rays hit triangle 0, triangle 1 or nothing as their cell says%s", k ? "compacted copy of the" : "built",
              bad < 0 ? "" : [NSString stringWithFormat:@" - ray %d got %u", bad, o[16 * k + bad]].UTF8String);
    }
}

static void case_dtindirect(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_pattern");
    if (!ps) { check(0, "pipeline"); return; }
    id<MTLBuffer> o = buf(1024 * 4, 0xee), c = bufWith((uint32_t[]){ 0x5eed, 1024 }, 8);
    MTLDispatchThreadsIndirectArguments da = { { 300, 1, 1 }, { 64, 1, 1 } };
    id<MTLBuffer> args = bufWith(&da, sizeof da);
    id<MTL4ArgumentTable> at = table(3, 0, 0);
    id<MTL4CommandBuffer> cb = begin(nil);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:o.gpuAddress atIndex:0]; [at setAddress:c.gpuAddress atIndex:1]; [at setAddress:c.gpuAddress + 4 atIndex:2];
    [ce dispatchThreadsWithIndirectBuffer:args.gpuAddress];
    [ce endEncoding];
    if (!submit(cb)) { check(0, "command buffer completes"); return; }
    const uint32_t *p = o.contents; int bad = -1;
    for (int i = 0; i < 1024 && bad < 0; i++) if (p[i] != (i < 300 ? ((uint32_t)i * 2654435761u ^ 0x5eed) : 0xeeeeeeeeu)) bad = i;
    check(bad < 0, "dispatchThreadsWithIndirectBuffer (300 threads, groups of 64): threads 0..299 written, the rest untouched%s",
          bad < 0 ? "" : [NSString stringWithFormat:@" - index %d = 0x%08x", bad, p[bad]].UTF8String);
}

static void case_allocsize(void)
{
    id<MTLComputePipelineState> ps = cpipe(@"k_pattern");
    if (!ps) { check(0, "pipeline"); return; }
    id<MTL4CommandAllocator> a = [dev newCommandAllocator];
    const uint64_t s0 = a.allocatedSize;
    id<MTLBuffer> o = buf(4096, 0), c = bufWith((uint32_t[]){ 1, 1024 }, 8);
    id<MTL4ArgumentTable> at = table(3, 0, 0);
    id<MTL4CommandBuffer> cb = begin(a);
    id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
    [ce setComputePipelineState:ps]; [ce setArgumentTable:at];
    [at setAddress:o.gpuAddress atIndex:0]; [at setAddress:c.gpuAddress atIndex:1]; [at setAddress:c.gpuAddress + 4 atIndex:2];
    for (int i = 0; i < 2000; i++) [ce dispatchThreads:MTLSizeMake(1024, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
    [ce endEncoding]; [cb endCommandBuffer];
    const uint64_t s1 = a.allocatedSize;
    commitResidency();
    __unsafe_unretained id<MTL4CommandBuffer> l[1] = { cb };
    [Q4 commit:l count:1];
    waitq(Q4, 10000);
    [a reset];
    const uint64_t s2 = a.allocatedSize;
    check(s1 > s0, "allocatedSize grows while 2000 dispatches are recorded: %llu -> %llu bytes (after reset %llu)", (unsigned long long)s0,
          (unsigned long long)s1, (unsigned long long)s2);
}

// ---- bench ----------------------------------------------------------------------------------------------------------
static double median(double *v, int n)
{
    for (int i = 1; i < n; i++) for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { double t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    return n ? (n & 1 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2) : 0;
}
enum { NB = 64 };
static id<MTLRenderPipelineState> bRp3, bRp4;
static id<MTLComputePipelineState> bCp3, bCp4;
static id<MTLBuffer> bVb[NB], bOut[NB];
static uint64_t bVa[NB], bOa[NB];
static id<MTLTexture> bRt;
static id<MTLBuffer> bCol;
static id gFragTable;
static id<MTLCommandQueue> bQ3;
static id gHeap;
static uint64_t bFreq;

// Encodes `n` draws (or dispatches) with Metal 3 into a new command buffer; returns it uncommitted.
static id<MTLCommandBuffer> m3_encode(int n, BOOL draws)
{
    id<MTLCommandBuffer> cb = [bQ3 commandBuffer];
    if (draws) {
        MTLRenderPassDescriptor *p = [MTLRenderPassDescriptor renderPassDescriptor];
        p.colorAttachments[0].texture = bRt; p.colorAttachments[0].loadAction = MTLLoadActionClear; p.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLRenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:p];
        [re setRenderPipelineState:bRp3];
        [re setFragmentBuffer:bCol offset:0 atIndex:1];
        for (int i = 0; i < n; i++) { [re setVertexBuffer:bVb[i % NB] offset:0 atIndex:0]; [re drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3]; }
        [re endEncoding];
    } else {
        id<MTLComputeCommandEncoder> ce = [cb computeCommandEncoder];
        [ce setComputePipelineState:bCp3];
        for (int i = 0; i < n; i++) { [ce setBuffer:bOut[i % NB] offset:0 atIndex:0]; [ce dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(32, 1, 1)]; }
        [ce endEncoding];
    }
    return cb;
}
// The same with Metal 4 into `cb` (begun with `a`), a timestamp before and after the encoder when `ts`.
static void m4_encode(id<MTL4CommandBuffer> cb, id<MTL4CommandAllocator> a, id<MTL4ArgumentTable> at, int n, BOOL draws, BOOL ts)
{
    id<MTL4CounterHeap> h = gHeap;
    [cb beginCommandBufferWithAllocator:a];
    if (ts && h) [cb writeTimestampIntoHeap:h atIndex:0];
    if (draws) {
        MTL4RenderPassDescriptor *p = [MTL4RenderPassDescriptor new];
        p.colorAttachments[0].texture = bRt; p.colorAttachments[0].loadAction = MTLLoadActionClear; p.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTL4RenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:p];
        [re setRenderPipelineState:bRp4];
        [re setArgumentTable:at atStages:MTLRenderStageVertex];
        [re setArgumentTable:(id<MTL4ArgumentTable>)gFragTable atStages:MTLRenderStageFragment];   // the colour, bound once
        for (int i = 0; i < n; i++) { [at setAddress:bVa[i % NB] atIndex:0]; [re drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3]; }
        [re endEncoding];
    } else {
        id<MTL4ComputeCommandEncoder> ce = [cb computeCommandEncoder];
        [ce setComputePipelineState:bCp4]; [ce setArgumentTable:at];
        for (int i = 0; i < n; i++) { [at setAddress:bOa[i % NB] atIndex:0]; [ce dispatchThreadgroups:MTLSizeMake(1, 1, 1) threadsPerThreadgroup:MTLSizeMake(32, 1, 1)]; }
        [ce endEncoding];
    }
    if (ts && h) [cb writeTimestampIntoHeap:h atIndex:1];
    [cb endCommandBuffer];
}
static double heap_ms(void)
{
    id<MTL4CounterHeap> h = gHeap;
    if (!h || !bFreq) return -1;
    NSData *d = [h resolveCounterRange:NSMakeRange(0, 2)];
    if (d.length < 16) return -1;
    const uint64_t *t = d.bytes;
    return t[1] >= t[0] ? (double)(t[1] - t[0]) / (double)bFreq * 1e3 : -1;
}
static int bench(int n, int reps)
{
    gcase = "bench";
    NSError *e = nil;
    bQ3 = [dev newCommandQueue];
    id<MTLFunction> vs = [lib newFunctionWithName:@"v_pos"], fs = [lib newFunctionWithName:@"f_col"], kb = [lib newFunctionWithName:@"k_bench"];
    MTLRenderPipelineDescriptor *rd = [MTLRenderPipelineDescriptor new];
    rd.vertexFunction = vs; rd.fragmentFunction = fs; rd.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
    bRp3 = [dev newRenderPipelineStateWithDescriptor:rd error:&e];
    bCp3 = [dev newComputePipelineStateWithFunction:kb error:&e];
    bRp4 = rpipe(@"v_pos", @"f_col", MTLPixelFormatRGBA8Unorm); bCp4 = cpipe(@"k_bench");
    if (!bRp3 || !bCp3 || !bRp4 || !bCp4) { printf("FAIL bench: pipelines (%s)\n", say(e)); return 2; }
    bRt = tex(MTLPixelFormatRGBA8Unorm, 64, 64, MTLTextureUsageRenderTarget);
    for (int i = 0; i < NB; i++) {   // a small triangle per buffer, somewhere in the target
        const float x = -1 + (i % 8) * 0.25f, y = -1 + (i / 8) * 0.25f;
        const float v[12] = { x, y, 0, 1,   x + 0.2f, y, 0, 1,   x, y + 0.2f, 0, 1 };
        bVb[i] = bufWith(v, sizeof v); bOut[i] = buf(32 * 4, 0);
        bVa[i] = bVb[i].gpuAddress; bOa[i] = bOut[i].gpuAddress;
    }
    bCol = bufWith((float[]){ 1, 1, 1, 1 }, 16);
    id<MTL4ArgumentTable> ftab = table(2, 0, 0); gFragTable = ftab;
    [ftab setAddress:bCol.gpuAddress atIndex:1];
    MTL4CounterHeapDescriptor *hd = [MTL4CounterHeapDescriptor new]; hd.type = MTL4CounterHeapTypeTimestamp; hd.count = 2;
    gHeap = [dev newCounterHeapWithDescriptor:hd error:&e];
    bFreq = [dev queryTimestampFrequency];
    if (!gHeap) printf("  (no counter heap: %s - Metal 4 GPU time not measured)\n", say(e));
    id<MTL4CommandAllocator> a = [dev newCommandAllocator];
    id<MTL4CommandBuffer> cb4 = [dev newCommandBuffer];
    id<MTL4ArgumentTable> at = table(4, 0, 0);
    commitResidency();
    const char *rows[2] = { "draws", "dispatches" };
    double res[2][4];   // cpu3 gpu3 cpu4 gpu4
    for (int w = 0; w < 2; w++) {
        const BOOL draws = w == 0;
        double c3[16], g3[16], c4[16], g4[16]; int k3 = 0, k4 = 0;
        for (int r = -1; r < reps; r++) {   // r = -1: warm-up
            double t0 = now_ms();
            id<MTLCommandBuffer> cb = m3_encode(n, draws);
            double t1 = now_ms();
            [cb commit]; [cb waitUntilCompleted];
            if (cb.status != MTLCommandBufferStatusCompleted) { printf("FAIL bench: Metal 3 %s: %s\n", rows[w], say(cb.error)); return 4; }
            if (r >= 0) { c3[k3] = t1 - t0; g3[k3] = (cb.GPUEndTime - cb.GPUStartTime) * 1e3; k3++; }
            t0 = now_ms();
            m4_encode(cb4, a, at, n, draws, YES);
            t1 = now_ms();
            __unsafe_unretained id<MTL4CommandBuffer> l[1] = { cb4 };
            [Q4 commit:l count:1];
            if (!waitq(Q4, 20000)) { printf("FAIL bench: Metal 4 %s did not complete\n", rows[w]); return 4; }
            [a reset];
            if (r >= 0) { c4[k4] = t1 - t0; g4[k4] = heap_ms(); k4++; }
        }
        res[w][0] = median(c3, k3); res[w][1] = median(g3, k3); res[w][2] = median(c4, k4); res[w][3] = median(g4, k4);
    }
    // the dispatch outputs: o[i] = i in every buffer
    int dbad = 0; for (int b = 0; b < NB; b++) for (int i = 0; i < 32; i++) dbad += ((uint32_t *)bOut[b].contents)[i] != (uint32_t)i;
    // frames: FR draws per frame, FRAMES frames, 3 in flight
    enum { FR = 1000, FRAMES = 200, INF = 3 };
    double t0 = now_ms();
    dispatch_semaphore_t sem = dispatch_semaphore_create(INF);
    for (int f = 0; f < FRAMES; f++) {
        if (dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC))) { printf("FAIL bench: Metal 3 frame %d timed out\n", f); return 4; }
        id<MTLCommandBuffer> cb = m3_encode(FR, YES);
        [cb addCompletedHandler:^(id<MTLCommandBuffer> c) { dispatch_semaphore_signal(sem); }];
        [cb commit];
    }
    for (int i = 0; i < INF; i++) dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC));
    const double f3 = (now_ms() - t0) / FRAMES;
    for (int i = 0; i < INF; i++) dispatch_semaphore_signal(sem);   // libdispatch traps on a semaphore freed below its initial value
    id<MTLSharedEvent> fe = [dev newSharedEvent];
    id<MTL4CommandAllocator> fa[INF]; id<MTL4ArgumentTable> ft[INF];
    for (int i = 0; i < INF; i++) { fa[i] = [dev newCommandAllocator]; ft[i] = table(4, 0, 0); }
    t0 = now_ms();
    for (int f = 0; f < FRAMES; f++) {
        if (f >= INF && ![fe waitUntilSignaledValue:f - INF + 1 timeoutMS:5000]) { printf("FAIL bench: Metal 4 frame %d timed out\n", f); return 4; }
        [fa[f % INF] reset];
        m4_encode(cb4, fa[f % INF], ft[f % INF], FR, YES, NO);
        __unsafe_unretained id<MTL4CommandBuffer> l[1] = { cb4 };
        [Q4 commit:l count:1];
        [Q4 signalEvent:fe value:f + 1];
    }
    if (![fe waitUntilSignaledValue:FRAMES timeoutMS:5000]) { printf("FAIL bench: Metal 4 frames did not finish\n"); return 4; }
    const double f4 = (now_ms() - t0) / FRAMES;
    printf("\nbench on %s, median of %d (after one warm-up); GPU time: Metal 3 GPUStart/EndTime, Metal 4 timestamp heap\n", dev.name.UTF8String, reps);
    printf("  %-40s %12s %12s %8s\n", "", "Metal 3", "Metal 4", "M4/M3");
    for (int w = 0; w < 2; w++) {
        char lab[64];
        snprintf(lab, sizeof lab, "%d %s: CPU encode ms", n, rows[w]);
        printf("  %-40s %12.3f %12.3f %8.2f\n", lab, res[w][0], res[w][2], res[w][2] / res[w][0]);
        snprintf(lab, sizeof lab, "%d %s: CPU us per call", n, rows[w]);
        printf("  %-40s %12.3f %12.3f\n", lab, res[w][0] * 1e3 / n, res[w][2] * 1e3 / n);
        snprintf(lab, sizeof lab, "%d %s: GPU ms", n, rows[w]);
        if (res[w][3] >= 0) printf("  %-40s %12.3f %12.3f %8.2f\n", lab, res[w][1], res[w][3], res[w][3] / res[w][1]);
        else printf("  %-40s %12.3f %12s\n", lab, res[w][1], "n/a");
    }
    char lab[64]; snprintf(lab, sizeof lab, "frame (%d draws) x%d, %d in flight: ms", FR, FRAMES, INF);
    printf("  %-40s %12.3f %12.3f %8.2f\n", lab, f3, f4, f4 / f3);
    check(dbad == 0, "the benchmark's dispatches wrote o[i] = i into all %d buffers (%d wrong words)", NB, dbad);
    return 0;
}

#pragma clang attribute pop

// ---- main -----------------------------------------------------------------------------------------------------------
typedef void (*case_fn)(void);
static const struct { const char *name; BOOL gap; } kCases[] = {
    { "queue", 0 }, { "compute", 0 }, { "blit", 0 }, { "render", 0 }, { "snapshot", 0 }, { "barriers", 0 }, { "multi", 0 },
    { "events", 0 }, { "feedback", 0 }, { "residency", 0 }, { "frames", 0 }, { "indirect", 0 }, { "bindless", 0 }, { "counters", 0 },
    { "depth", 0 }, { "suspend", 0 }, { "allocsize", 0 }, { "accel", 0 }, { "dtindirect", 1 },
};
enum { NCASES = sizeof kCases / sizeof kCases[0] };

API_AVAILABLE(macos(26.0))
static case_fn case_for(const char *n)
{
    static const struct { const char *n; case_fn f; } t[] = {
        { "queue", case_queue }, { "compute", case_compute }, { "blit", case_blit }, { "render", case_render }, { "snapshot", case_snapshot },
        { "barriers", case_barriers }, { "multi", case_multi }, { "events", case_events }, { "feedback", case_feedback },
        { "residency", case_residency }, { "frames", case_frames }, { "indirect", case_indirect }, { "bindless", case_bindless },
        { "counters", case_counters }, { "depth", case_depth }, { "suspend", case_suspend }, { "dtindirect", case_dtindirect },
        { "allocsize", case_allocsize }, { "accel", case_accel },
    };
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) if (!strcmp(t[i].n, n)) return t[i].f;
    return NULL;
}

API_AVAILABLE(macos(26.0))
static int run(int argc, char **argv)
{
    const BOOL fam = [dev supportsFamily:MTLGPUFamilyMetal4];
    id q = [dev newMTL4CommandQueue];
    if (!fam || !q) {
        printf("SKIP: Metal 4 is not offered by %s (supportsFamily MTLGPUFamilyMetal4 = %d, newMTL4CommandQueue = %s). "
               "B580: NVMTL_PROCESS_ENV=1 NVMTL_METAL4=1\n", dev.name.UTF8String, fam, q ? "made" : "nil");
        return 3;
    }
    gQ4 = q;
    NSError *e = nil;
    gComp = [dev newCompilerWithDescriptor:[MTL4CompilerDescriptor new] error:&e];
    if (!gComp) { printf("FAIL setup: newCompilerWithDescriptor: %s\n", say(e)); return 2; }
    MTL4LibraryDescriptor *ld = [MTL4LibraryDescriptor new]; ld.source = kSource; ld.name = @"mtl4_e2e";
    lib = [COMP newLibraryWithDescriptor:ld error:&e];
    if (!lib) { printf("FAIL setup: MTL4Compiler newLibraryWithDescriptor: %s\n", say(e)); return 2; }
    MTLResidencySetDescriptor *rd = [MTLResidencySetDescriptor new]; rd.label = @"mtl4_e2e"; rd.initialCapacity = 256;
    gRS = [dev newResidencySetWithDescriptor:rd error:&e];
    if (!gRS) { printf("FAIL setup: newResidencySetWithDescriptor: %s\n", say(e)); return 2; }
    [Q4 addResidencySet:RS];
    gAlloc = [dev newCommandAllocator];
    ev = [dev newSharedEvent];
    printf("Metal 4: queue %s, compiler %s, library %lu functions\n", NSStringFromClass([q class]).UTF8String,
           NSStringFromClass([gComp class]).UTF8String, (unsigned long)lib.functionNames.count);

    const char *what = argc > 1 ? argv[1] : "all";
    if (!strcmp(what, "bench")) {
        const int n = argc > 2 ? atoi(argv[2]) : 10000;
        const int rc = bench(n > 0 ? n : 10000, 5);
        if (rc) return rc;
    } else if (!strcmp(what, "all") || !strcmp(what, "gaps")) {
        const BOOL gaps = !strcmp(what, "gaps");
        for (int i = 0; i < NCASES; i++) {
            if (kCases[i].gap != gaps) continue;
            gcase = kCases[i].name; printf("== %s\n", gcase);
            @autoreleasepool { case_for(gcase)(); }
        }
    } else {
        for (int a = 1; a < argc; a++) {
            case_fn f = case_for(argv[a]);
            if (!f) { printf("unknown case %s (list: mtl4_e2e list)\n", argv[a]); return 2; }
            gcase = argv[a]; printf("== %s\n", gcase);
            @autoreleasepool { f(); }
        }
    }
    printf("%d PASS, %d FAIL%s\n", npass, nfail, timeouts ? [NSString stringWithFormat:@" (%d GPU wait timeout(s))", timeouts].UTF8String : "");
    return nfail ? 4 : 0;
}

int main(int argc, char **argv)
{
    @autoreleasepool {
        setvbuf(stdout, NULL, _IOLBF, 0);
        if (argc > 1 && !strcmp(argv[1], "list")) {
            for (int i = 0; i < NCASES; i++) printf("%s%s\n", kCases[i].name, kCases[i].gap ? " (gaps)" : "");
            return 0;
        }
        const uint64_t nmx = nmx_registry_id();
        /* NM_TEST_PLUGIN=<NVMTLDriver binary>: that plugin build in this process only (dlopen + the NMXAccel port),
           the same injection the WTL probe tools use - for A/B runs of the plugin against the same kernel stack. */
        const char *plugin = getenv("NM_TEST_PLUGIN");
        if (plugin) {
            if (!dlopen(plugin, RTLD_NOW | RTLD_LOCAL)) { printf("FAIL: dlopen %s: %s\n", plugin, dlerror()); return 1; }
            io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("NMXAccel"));
            if (!svc) { printf("FAIL: no NMXAccel service\n"); return 1; }
            dev = ((id (*)(id, SEL, mach_port_t))objc_msgSend)([NSClassFromString(@"NVMTLDevice") alloc],
                                                              NSSelectorFromString(@"initWithAcceleratorPort:"), svc);
        } else
        for (id<MTLDevice> d in MTLCopyAllDevices())
            if ((nmx && d.registryID == nmx) || [NSStringFromClass([d class]) isEqualToString:@"NVMTLDevice"]) { dev = d; break; }
        if (!dev) dev = MTLCreateSystemDefaultDevice();
        if (!dev) { printf("FAIL: no Metal device\n"); return 1; }
        printf("device: %s (%s, registry 0x%llx)\n", dev.name.UTF8String, NSStringFromClass([dev class]).UTF8String, (unsigned long long)dev.registryID);
        if (@available(macOS 26.0, *)) return run(argc, argv);
        printf("SKIP: Metal 4 needs macOS 26 (this is %s)\n", NSProcessInfo.processInfo.operatingSystemVersionString.UTF8String);
        return 3;
    }
}
