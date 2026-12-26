BlueToolFixup, Yoga 7 14AKP10 build (2026-12-17)

Source: acidanthera/BrcmPatchRAM at 18786ab
  + the RTL8922 Tahoe patch used since r6 (BlueToolFixup-RTL8922-Tahoe.patch, 9 bluetoothd fixes)
  + upstream 9fa6e54 (fast-connect A2DP patch, off unless -btlfxa2dpcheck) and eea2846 (changelog)
  + draft PR #44 00d4827 (APFS page-in guard: before a page-in of bluetoothd/BlueTool, cached pages this
    kext patched in the same 16 KiB verification block are dropped with ubc_msync(UBC_INVALIDATE) and
    re-patched when loaded again; acidanthera/bugtracker#2575)
  + Yoga changes: scan-stopped call displacement 0xFFC54175 for 26.7.3 25G342 (as in r6/r8), page guard
    on by default on macOS 26 (off: -btlfxnoevict).
changes-vs-upstream.patch = all four commits on top of 18786ab.
Lilu 1.7.2 headers (lilu-1.7.2-headers.tgz) and MacKernelSDK headers (MacKernelSDK-headers.tgz, acidanthera
3f75008) are what it compiles against. Built on the laptop and loaded by OpenCore.
