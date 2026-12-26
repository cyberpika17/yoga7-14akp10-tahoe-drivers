YogaRtlBtFw - Bluetooth firmware loader for the Lenovo Yoga 7 14AKP10 (Realtek RTL8922AE, USB 0bda:d922)

What it is
  A small kernel extension. When the laptop's Bluetooth controller appears on USB, it sends
  Realtek's patch firmware to it (the same file Linux uses, rtl_bt/rtl8922au_fw.bin, version
  0x41C0_C905), marks the device, and lets go of it. macOS's own Bluetooth service does the rest.
  It is loaded by OpenCore from the internal EFI partition; it is not installed into macOS.

Where it comes from
  RealtekBluetoothFirmware 1.0.3 by thegwchr (GPL-2.0-or-later), which in turn follows the
  Linux driver drivers/bluetooth/btrtl.c and the USB code of IntelBluetoothFirmware (zxystd).
  The source was taken from a public fork (github.com/eallsion/RealtekBluetoothFirmware,
  commit 184705f8) on 2026-12-12, because the original repository is no longer online.

What was changed (2026-12-12, for this laptop)
  - only this controller is matched (the original lists 83 USB IDs, but not 0bda:d922)
  - only the RTL8922A firmware is included, uncompressed (the original embeds 18 files with zlib)
  - a controller that still runs a patch after a warm restart is reset and loaded again, as
    Linux does (the original gives up with "unsupported controller")
  - waiting for the controller's answer cannot miss an early answer any more, and a wait
    that times out stops the pending read before returning
  - USB interface 0 is picked by number
  - the outcome is published on the USB device (YogaRtlBtFw-result, -steps, -version)
  - the protocol logic (rtlbt_core.h) is separate from the kernel code and has a test
    program (hosttest.cpp) that runs it against a pretend controller

Files
  YogaRtlBtFw.cpp     the kernel extension
  rtlbt_core.h        the download sequence, independent of the operating system
  RtlFwParse.h        firmware file parser, unchanged from RealtekBluetoothFirmware 1.0.3
  fw_rtl8922au.h      the firmware file as a C array (71360 bytes, SHA-256 112290ca...1c35a79)
  kmod_info.c         the fixed start/stop record every kernel extension needs
  Info.plist          bundle description and the one device it matches
  hosttest.cpp, sim_controller.h   the test program

Licence
  GPL-2.0-or-later for the code (see the notices at the top of each file). The firmware is
  Realtek's and is redistributable under the terms in linux-firmware (LICENCE.rtlwifi_firmware.txt).

Build
  bt-install.sh in the folder above does it. By hand (Command Line Tools are enough):
    see the three compiler lines in that script.
