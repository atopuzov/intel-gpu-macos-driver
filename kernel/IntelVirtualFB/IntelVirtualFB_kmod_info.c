#include <mach/kmod.h>
extern kern_return_t _start(kmod_info_t *, void *);
extern kern_return_t _stop(kmod_info_t *, void *);
__attribute__((visibility("default"))) KMOD_EXPLICIT_DECL(com.aco.IntelVirtualFB, "0.11", _start, _stop)
__private_extern__ int _kext_apple_cc = __APPLE_CC__;
