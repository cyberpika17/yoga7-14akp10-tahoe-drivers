# Yoga 7 14AKP10 drivers for macOS Tahoe

Drivers and OpenCore patches that make the **Lenovo Yoga 7 2-in-1 14AKP10** (Ryzen AI 7 350 "Krackan Point", Radeon 860M, Realtek RTL8922AE) more usable as a Hackintosh with **macOS Tahoe 26.7.3 (25G342)**. They may help with related laptops too.

> **Experimental. One laptop, one macOS version.** A faulty kernel driver can stop macOS from starting. Keep a tested OpenCore USB stick and a backup. No warranty.

## What works
| Part | Hardware | Result on the laptop |
|---|---|---|
| `YogaBacklight` 1.2.0 | OLED panel, brightness over eDP AUX | Slider and brightness keys work. Needs the `PhxAMDFB` display driver of [krackan-radeon-macos](https://github.com/m7hta/krackan-radeon-macos) |
| `YogaRtlBtFw` 1.2.0 | RTL8922AE Bluetooth, USB `0bda:d922` | Loads the chip's firmware; Bluetooth and Bluetooth audio work together with the next two |
| `BlueToolFixup-RTL8922` | same | Patch for acidanthera's BlueToolFixup, made for exactly 26.7.3 (25G342) |
| `YogaXhciKick` 1.4.0 | AMD USB controllers | Works around lost USB interrupts. The OpenCore patches below fix the same cause and are the better way |
| `YogaSDHC` 1.1.0 | O2 Micro microSD reader, PCI `1217:8621` | Reads about 24 MB/s, writes about 20 MB/s, checksums matched. No sleep support |
| `opencore/kernel-patches.plist` | USB and PCI | 8 `AppleUSBXHCI` patches (interrupter 1 to 0, for controllers with only one MSI-X vector) and one that turns off 10-bit PCI tags. Limited to Darwin 25 |

## OpenCore folder
[`opencore/`](opencore/) has the cleaned OpenCore settings, ACPI tables and source changes this laptop starts with, and a list of the drivers to add.

## Written but never run on hardware
> **Do not build or load `experimental/YogaMic` and `experimental/YogaFold` (both 1.0.0).** Reviews found faults in them; the YogaFold one can leave the keyboard switched off. Corrected versions exist and have passed reviews and simulated tests, but they are published here only after they have been seen working on the laptop. Progress: [issue 1](../../issues/1) and [issue 2](../../issues/2).

## Known problems, and where they are tracked
| Problem | State | Issue |
|---|---|---|
| Built-in microphones do not work | driver written and reviewed, not yet run on hardware | [#1](../../issues/1) |
| Keyboard and touchpad stay active when folded; some special keys do nothing | drivers written and reviewed, not yet run on hardware | [#2](../../issues/2) |
| Touchpad and touchscreen sometimes dead after a start | likely cause found, small patch prepared | [#3](../../issues/3) |
| Long copies to external USB disks can reset the USB controller | likely cause found, driver written and reviewed, not yet run on hardware | [#4](../../issues/4) |
| No sleep | known limitation; a screen-only rest is prepared | [#5](../../issues/5) |
| High idle power | measurement first | [#6](../../issues/6) |

- AirDrop and external displays do not work. The graphics side (external displays, video decoding) belongs to the display driver project.
- Setting your own serial numbers is up to you; none are in here.

## Build
`bash build-kext.sh YogaBacklight` builds a driver into `build/` and installs nothing. For `YogaRtlBtFw`, first take `rtl_bt/rtl8922au_fw.bin` (version 0x41C0_C905) from [linux-firmware](https://git.kernel.org/pub/scm/linux/kernel/git/firmware/linux-firmware.git) and run `make-firmware-header.py` on it.
`hosttest.cpp` in a driver folder runs its logic on any computer: `clang++ -std=c++17 hosttest.cpp && ./a.out`.

The drivers were loaded from the auxiliary kernel collection (`/Library/Extensions` plus `kmutil`), with SIP off. There is no general installer here, because the original ones only fit one laptop.

## Licences
- `YogaRtlBtFw` and `BlueToolFixup-RTL8922`: GPL. They derive from RealtekBluetoothFirmware 1.0.3 by thegwchr (GPL-2.0-or-later, [fork](https://github.com/eallsion/RealtekBluetoothFirmware)), IntelBluetoothFirmware by zxystd, and [BrcmPatchRAM](https://github.com/acidanthera/BrcmPatchRAM) by acidanthera (GPL-2.0).
- `opencore/`: see its [README](opencore/README.md). The settings are for noncommercial use only.
- The rest: MIT. See `LICENSES/`. The kernel patch for 10-bit tags is based on the AMD-OSX community's work ([AMD_Vanilla](https://github.com/AMD-OSX/AMD_Vanilla)).

Not made by or affiliated with Apple, Lenovo, AMD or Realtek.
