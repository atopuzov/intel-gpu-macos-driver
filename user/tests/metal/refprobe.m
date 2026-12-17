// refprobe.m - load another NVMTLDriver build in this process and create its NVMTLDevice on our NMXAccel,
// the way mtlprobe's NM_TEST_PLUGIN does, then walk the Metal surface step by step: buffers, textures,
// render-pass clears, compute, and IOSurface-backed textures. Each step prints PASS/FAIL so the first
// kernel-interface gap shows up by name.
// build: clang -fobjc-arc -framework Metal -framework Foundation -framework IOKit -framework IOSurface -o refprobe refprobe.m
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>
#import <IOKit/IOKitLib.h>
#import <IOSurface/IOSurface.h>
#import <objc/message.h>
#import <dlfcn.h>

static int fails;
static void step(const char *name, int ok) { printf("%-28s %s\n", name, ok ? "PASS" : "FAIL"); if (!ok) fails++; }

int main(int argc, char **argv) { @autoreleasepool {
    const char *plugin = argc > 1 ? argv[1] : NULL;
    if (!plugin) { printf("usage: refprobe <NVMTLDriver binary>\n"); return 2; }
    if (!dlopen(plugin, RTLD_NOW | RTLD_LOCAL)) { printf("dlopen: %s\n", dlerror()); return 3; }
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("NMXAccel"));
    if (!svc) { printf("no NMXAccel service\n"); return 2; }
    Class cls = NSClassFromString(@"NVMTLDevice");
    if (!cls) { printf("no NVMTLDevice class after dlopen\n"); return 4; }
    id<MTLDevice> dev = ((id (*)(id, SEL, mach_port_t))objc_msgSend)([cls alloc], NSSelectorFromString(@"initWithAcceleratorPort:"), svc);
    printf("device: %s\n", dev ? [[dev name] UTF8String] : "nil");
    if (!dev) return 5;
    id<MTLCommandQueue> q = [dev newCommandQueue];
    step("queue", q != nil);

    // 1. private buffer fill + copy back
    {
        id<MTLBuffer> b = [dev newBufferWithLength:65536 options:MTLResourceStorageModePrivate];
        id<MTLBuffer> s = [dev newBufferWithLength:4096 options:MTLResourceStorageModeShared];
        id<MTLCommandBuffer> cb = [q commandBuffer];
        id<MTLBlitCommandEncoder> bl = [cb blitCommandEncoder];
        [bl fillBuffer:b range:NSMakeRange(0, 4096) value:0x5A];
        [bl copyFromBuffer:b sourceOffset:0 toBuffer:s destinationOffset:0 size:4096];
        [bl endEncoding]; [cb commit]; [cb waitUntilCompleted];
        step("buffer fill+copy", cb.status == MTLCommandBufferStatusCompleted && ((uint32_t *)s.contents)[0] == 0x5a5a5a5a);
    }
    // 2. texture create + CPU upload + blit readback
    {
        MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:64 height:64 mipmapped:NO];
        td.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead; td.storageMode = MTLStorageModePrivate;
        id<MTLTexture> t = [dev newTextureWithDescriptor:td];
        MTLTextureDescriptor *sd = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:64 height:64 mipmapped:NO];
        sd.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead; sd.storageMode = MTLStorageModeShared;
        id<MTLTexture> st = [dev newTextureWithDescriptor:sd];
        uint32_t px[64 * 64]; for (int i = 0; i < 64 * 64; i++) px[i] = 0xFF00FF00;
        [st replaceRegion:MTLRegionMake2D(0, 0, 64, 64) mipmapLevel:0 withBytes:px bytesPerRow:64 * 4];
        uint32_t rb[64 * 64];
        id<MTLCommandBuffer> cb = [q commandBuffer];
        id<MTLBlitCommandEncoder> bl = [cb blitCommandEncoder];
        [bl copyFromTexture:st sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0) sourceSize:MTLSizeMake(64, 64, 1)
                  toTexture:t destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
        [bl copyFromTexture:t sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0) sourceSize:MTLSizeMake(64, 64, 1)
                  toTexture:st destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
        [bl endEncoding]; [cb commit]; [cb waitUntilCompleted];
        [st getBytes:rb bytesPerRow:64 * 4 fromRegion:MTLRegionMake2D(0, 0, 64, 64) mipmapLevel:0];
        step("texture upload+readback", cb.status == MTLCommandBufferStatusCompleted && rb[0] == 0xFF00FF00);
        // 3. render pass clear + readback
        MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
        rp.colorAttachments[0].texture = t; rp.colorAttachments[0].loadAction = MTLLoadActionClear;
        rp.colorAttachments[0].clearColor = MTLClearColorMake(1, 0, 0, 1); rp.colorAttachments[0].storeAction = MTLStoreActionStore;
        cb = [q commandBuffer];
        id<MTLRenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:rp];
        [re endEncoding];
        bl = [cb blitCommandEncoder];
        [bl copyFromTexture:t sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0) sourceSize:MTLSizeMake(64, 64, 1)
                  toTexture:st destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
        [bl endEncoding]; [cb commit]; [cb waitUntilCompleted];
        [st getBytes:rb bytesPerRow:64 * 4 fromRegion:MTLRegionMake2D(0, 0, 64, 64) mipmapLevel:0];
        step("render-pass clear", cb.status == MTLCommandBufferStatusCompleted && (rb[0] & 0x00FFFFFF) == 0xFF0000);
    }
    // 4. compute from runtime-compiled MSL
    {
        const char *src = "#include <metal_stdlib>\nusing namespace metal;\n"
            "kernel void addone(device uint *p [[buffer(0)]], uint i [[thread_position_in_grid]]) { p[i] = p[i] + 1; }\n";
        NSError *err = nil;
        id<MTLLibrary> lib = [dev newLibraryWithSource:[NSString stringWithUTF8String:src] options:nil error:&err];
        step("compute library", lib != nil);
        if (lib) {
            id<MTLFunction> fn = [lib newFunctionWithName:@"addone"];
            id<MTLComputePipelineState> ps = [dev newComputePipelineStateWithFunction:fn error:&err];
            step("compute pipeline", ps != nil);
            if (ps) {
                id<MTLBuffer> b = [dev newBufferWithLength:4096 options:MTLResourceStorageModeShared];
                for (int i = 0; i < 1024; i++) ((uint32_t *)b.contents)[i] = 41;
                id<MTLCommandBuffer> cb = [q commandBuffer];
                id<MTLComputeCommandEncoder> ce = [cb computeCommandEncoder];
                [ce setComputePipelineState:ps]; [ce setBuffer:b offset:0 atIndex:0];
                [ce dispatchThreads:MTLSizeMake(1024, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
                [ce endEncoding]; [cb commit]; [cb waitUntilCompleted];
                step("compute dispatch", cb.status == MTLCommandBufferStatusCompleted && ((uint32_t *)b.contents)[0] == 42);
            }
        }
    }
    // 5. IOSurface-backed texture (the surface path the kernel ABI carries)
    {
        IOSurfaceRef io = IOSurfaceCreate((__bridge CFDictionaryRef)@{(id)kIOSurfaceWidth: @128, (id)kIOSurfaceHeight: @128,
            (id)kIOSurfaceBytesPerElement: @4, (id)kIOSurfacePixelFormat: @((uint32_t)'BGRA')});
        step("IOSurface create", io != NULL);
        if (io) {
            MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:128 height:128 mipmapped:NO];
            td.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead; td.storageMode = MTLStorageModeManaged;
            id<MTLTexture> t = [dev newTextureWithDescriptor:td iosurface:io plane:0];
            step("IOSurface texture", t != nil);
            if (t) {
                MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
                rp.colorAttachments[0].texture = t; rp.colorAttachments[0].loadAction = MTLLoadActionClear;
                rp.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 1, 1); rp.colorAttachments[0].storeAction = MTLStoreActionStore;
                id<MTLCommandBuffer> cb = [q commandBuffer];
                id<MTLRenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:rp];
                [re endEncoding]; [cb commit]; [cb waitUntilCompleted];
                uint32_t v = 0; IOSurfaceLock(io, kIOSurfaceLockReadOnly, NULL);
                v = *(volatile uint32_t *)IOSurfaceGetBaseAddress(io); IOSurfaceUnlock(io, kIOSurfaceLockReadOnly, NULL);
                step("IOSurface clear+read", cb.status == MTLCommandBufferStatusCompleted && (v & 0x00FFFFFF) == 0x0000FF);
            }
        }
    }
    // 6. CAMetalLayer drawable + present (the present path to the accelerator)
    {
        CAMetalLayer *layer = [CAMetalLayer layer];
        layer.device = dev; layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
        layer.frame = CGRectMake(0, 0, 256, 256); layer.drawableSize = CGSizeMake(256, 256);
        id<CAMetalDrawable> dr = [layer nextDrawable];
        step("layer nextDrawable", dr != nil);
        if (dr) {
            MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
            rp.colorAttachments[0].texture = dr.texture; rp.colorAttachments[0].loadAction = MTLLoadActionClear;
            rp.colorAttachments[0].clearColor = MTLClearColorMake(0, 1, 0, 1); rp.colorAttachments[0].storeAction = MTLStoreActionStore;
            id<MTLCommandBuffer> cb = [q commandBuffer];
            id<MTLRenderCommandEncoder> re = [cb renderCommandEncoderWithDescriptor:rp];
            [re endEncoding];
            [cb presentDrawable:dr];
            [cb commit]; [cb waitUntilCompleted];
            step("present drawable", cb.status == MTLCommandBufferStatusCompleted);
        }
    }
    printf("refprobe: %d step(s) failed\n", fails);
} return fails ? 1 : 0; }
