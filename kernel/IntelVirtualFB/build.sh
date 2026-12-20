#!/bin/bash
# Build IntelVirtualFB.kext - the virtual framebuffer for the VF - against the MacKernelSDK.
# Ported from the old stack's NMIntelFB (WTLIntelGfx/kexts/NMIntelFB/intelfb.cpp), renamed.
# It needs only IOGraphicsFamily/IOPCIFamily/kpi (kernel libraries, resolved at load time).
set -e
cd "$(dirname "$0")"
SDK=${MACKERNELSDK:-/Users/aco/devel/virt/Meteor-Lake-Xe-LPG-Metal-Graphics/MacKernelSDK}
NAME=IntelVirtualFB
KEXT=$NAME.kext
mkdir -p "$KEXT/Contents/MacOS"

COMMON="-arch x86_64 -g -fno-stack-protector -fno-builtin -mno-red-zone -nostdinc -DKERNEL -DKERNEL_PRIVATE \
	-D__APPLE__ -D__MACH__ -I$SDK/Headers -mmacosx-version-min=10.6 -DDRIVER_PRIVATE -DAPPLE -DNeXT \
	-DNMINTELFB_VIRTUAL -fno-common -Wall -Wno-unused-parameter -Wno-deprecated-declarations -O2"
CXXFLAGS="$COMMON -std=c++17 -fapple-kext -fno-exceptions -fno-rtti -fno-asynchronous-unwind-tables"

xcrun clang++ $CXXFLAGS -c "$NAME.cpp" -o "$NAME.o"

VER=$(/usr/libexec/PlistBuddy -c 'Print :CFBundleVersion' Info.plist)
cat > "${NAME}_kmod_info.c" <<EOF
#include <mach/kmod.h>
extern kern_return_t _start(kmod_info_t *, void *);
extern kern_return_t _stop(kmod_info_t *, void *);
__attribute__((visibility("default"))) KMOD_EXPLICIT_DECL(com.aco.${NAME}, "${VER}", _start, _stop)
__private_extern__ int _kext_apple_cc = __APPLE_CC__;
EOF
xcrun clang $COMMON -std=c11 -c "${NAME}_kmod_info.c" -o "${NAME}_kmod_info.o"

xcrun ld -arch x86_64 -kext -undefined dynamic_lookup -no_fixup_chains -macos_version_min 10.6 \
	-o "$KEXT/Contents/MacOS/$NAME" "$NAME.o" "${NAME}_kmod_info.o" "$SDK/Library/x86_64/libkmod.a"
xcrun strip -S "$KEXT/Contents/MacOS/$NAME"
cp Info.plist "$KEXT/Contents/Info.plist"
echo "$PWD/$KEXT"
