YogaBacklight - brightness control for the built-in OLED panel of the Lenovo Yoga 7 2-in-1 14AKP10 under macOS
(Samsung ATNA40CT03 behind a Radeon 860M, display controller DCN 3.5.1), for use next to the PhxAMDFB display
driver of krackan-radeon-macos.

What it does
  The panel has no backlight; its brightness is a luminance value the source sends over the eDP AUX channel:
  six bytes to DPCD 0x320 (millinits, 32 bit little endian; transition time in ms, 16 bit little endian), then
  1 to DPCD 0x32E. That is what Linux does on AMD laptops with OLED panels (edp_set_backlight_level_nits,
  BACKLIGHT_CONTROL_AMD_AUX), and it was tried on this laptop on 2026-12-12 with krackan-radeon-macos' mesboot.
  The kext offers that to macOS as the usual display parameters (brightness 0..1024, linear-brightness and
  usable-linear-brightness 0..65535, brightness-probe, linear-brightness-probe, commit).

How
  YogaBacklightDisplay (an IOBacklightDisplay) matches IODisplayConnect with a probe score above Apple's
  generic classes. Its probe() declines unless the framebuffer is PhxAMDFB, the connection is the built-in
  one, the GPU is AMD, and the panel says in DPCD 0x317 that brightness goes over AUX. When it declines,
  AppleDisplay attaches as before (a start from the firmware framebuffer or from a rescue stick is unchanged).
  In start() it puts a YogaBacklightHandler (an IODisplayParameterHandler) under itself and then lets
  IODisplay::start() run, which collects the handlers below the framebuffer - once, at that moment.
  A new value is sent to the panel right in the call (two AUX writes, then 0x320 and 0x32E are read back;
  about a millisecond, busy-waited, no sleeping and no extra thread). A panel that stops answering costs one
  bounded 20 ms wait per request once two requests in a row have failed.
  Kernel calls are kept to ones the PhxAccel kext next to it already links against (thread_call_cancel_wait,
  for one, is not available to a kext in the auxiliary collection on macOS 26).
  The registers: its own mapping of the GPU's BAR 5, DP_AUX0 only (0x5411..0x5416 as dword indexes).
  Boot argument -yogabloff makes probe() decline. Range and start value: YogaMinNits / YogaMaxNits /
  YogaStartNits in the personality (4 / 400 / 250).

Files
  yogabl_core.h      AUX transaction, DPCD read/write, panel detection, brightness set, the scales. No kernel
                     dependencies.
  YogaBacklight.cpp  the two IOKit classes
  kmod_info.c        the kext start record
  Info.plist
  hosttest.cpp, sim_engine.h   host test of yogabl_core.h against a simulated AUX engine and panel
                     (clang++ -std=c++17 -O1 -o hosttest hosttest.cpp && ./hosttest); not part of the kext

Licence: MIT. The AUX engine sequence follows mesboot.c of krackan-radeon-macos ("MIT or GPL-2.0-only"), which
follows Linux DC's dce_aux.c; the brightness sequence is Linux DC's (MIT, Advanced Micro Devices); the parameter
set follows StrixBacklightHandler of the same project.
