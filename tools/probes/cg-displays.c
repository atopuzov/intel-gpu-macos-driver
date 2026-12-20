// Read-only CoreGraphics display probe: online displays, which is main,
// and each one's vendor/model plus whether it is built-in.
// Build: clang -o cg-displays cg-displays.c -framework CoreGraphics -framework Foundation
#include <CoreGraphics/CoreGraphics.h>
#include <stdio.h>

int main(void) {
	CGDirectDisplayID ids[16];
	uint32_t n = 0;
	CGGetOnlineDisplayList(16, ids, &n);
	CGDirectDisplayID main = CGMainDisplayID();
	printf("main display: 0x%x, online %u\n", main, n);
	for (uint32_t i = 0; i < n; i++) {
		CGRect b = CGDisplayBounds(ids[i]);
		printf("display 0x%x: main=%d active=%d builtin=%d vendor=0x%x model=0x%x bounds=%.0fx%.0f at %.0f,%.0f\n",
		       ids[i], ids[i] == main, CGDisplayIsActive(ids[i]), CGDisplayIsBuiltin(ids[i]),
		       CGDisplayVendorNumber(ids[i]), CGDisplayModelNumber(ids[i]),
		       b.size.width, b.size.height, b.origin.x, b.origin.y);
	}
	return 0;
}
