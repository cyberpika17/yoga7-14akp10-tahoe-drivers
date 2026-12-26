#!/bin/bash
# Builds one driver folder into build/<name>.kext and signs it ad hoc. Installs nothing. Needs Xcode or its Command Line Tools.
#   bash build-kext.sh YogaBacklight          bash build-kext.sh experimental/YogaMic
# General version of the project's own build scripts; this combined script itself has not been run on a Mac yet. SPDX-License-Identifier: MIT
set -eu; export LC_ALL=C; cd "$(dirname "$0")"
D="${1:?give a driver folder}"; N="$(basename "$D")"; [ -f "$D/$N.cpp" ] && [ -f "$D/Info.plist" ] || { echo "no driver in $D"; exit 1; }
[ "$N" != YogaRtlBtFw ] || [ -f "$D/fw_rtl8922au.h" ] || { echo "first: python3 $D/make-firmware-header.py rtl8922au_fw.bin"; exit 1; }
INC="$(xcrun --show-sdk-path)/System/Library/Frameworks/Kernel.framework/Versions/A/Headers"; O="build/obj-$N"; K="build/$N.kext"
rm -rf "$O" "$K"; mkdir -p "$O" "$K/Contents/MacOS"
CF=(-arch x86_64 -mmacosx-version-min=11.0 -mkernel -fno-builtin -fno-common -nostdinc -fno-vectorize -fno-slp-vectorize "-I$INC" "-I$D" -DKERNEL -DKERNEL_PRIVATE -DDRIVER_PRIVATE -DAPPLE -DNeXT -Os)
clang -x c "${CF[@]}" -c "$D/kmod_info.c" -o "$O/kmod_info.o"
clang++ "${CF[@]}" -std=c++17 -fapple-kext -fno-rtti -fno-exceptions -c "$D/$N.cpp" -o "$O/$N.o"
clang++ -arch x86_64 -mmacosx-version-min=11.0 -nostdlib -Xlinker -kext -Wl,-undefined,dynamic_lookup "$O/kmod_info.o" "$O/$N.o" -o "$K/Contents/MacOS/$N"
cp "$D/Info.plist" "$K/Contents/"; plutil -lint "$K/Contents/Info.plist"; codesign --force --sign - "$K"; codesign -v "$K"; echo "built: $K"
