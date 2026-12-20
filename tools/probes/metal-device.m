// Device-only Metal probe: lists every Metal device with its registry id and
// the system default device. No command buffer, so nothing is submitted.
// Build: clang -fobjc-arc -o metal-device metal-device.m -framework Metal -framework Foundation
#import <Metal/Metal.h>
#import <Foundation/Foundation.h>
#include <stdio.h>

int main(void) {
	@autoreleasepool {
		NSArray<id<MTLDevice>> *all = MTLCopyAllDevices();
		printf("devices %lu\n", (unsigned long)all.count);
		for (id<MTLDevice> d in all)
			printf("  %s registry %llu\n", d.name.UTF8String, (unsigned long long)d.registryID);
		id<MTLDevice> def = MTLCreateSystemDefaultDevice();
		printf("default: %s\n", def ? def.name.UTF8String : "(nil)");
	}
	return 0;
}
