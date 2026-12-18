#include <mach/kmod.h>
extern kern_return_t _start(kmod_info_t *, void *);
extern kern_return_t _stop(kmod_info_t *, void *);
extern kern_return_t IntelVirtualFB_start(kmod_info_t *, void *);
extern kern_return_t IntelVirtualFB_stop(kmod_info_t *, void *);
__attribute__((visibility("default"))) KMOD_EXPLICIT_DECL(com.aco.IntelVirtualFB, "0.1", _start, _stop)
__private_extern__ kmod_start_func_t *_realmain = IntelVirtualFB_start;
__private_extern__ kmod_stop_func_t *_antimain = IntelVirtualFB_stop;
__private_extern__ int _kext_apple_cc = __APPLE_CC__;
