# OpenCore folder for the Yoga 7 14AKP10 (cleaned)

The settings that start **macOS Tahoe 26.7.3** on this laptop (BIOS QXCN21WW), with all personal values removed. **It does not start as it is:** you have to build OpenCore, add the drivers and put in your own serial numbers.

> Try it from a USB stick first. Do not replace a working EFI folder with it.

## What is here
| Path | What |
|---|---|
| `EFI/OC/config.plist` | Full settings. Checked with `ocvalidate` for OpenCore 1.0.9: no issues |
| `EFI/OC/ACPI/` | Five small tables. `SSDT-ACPSR` repairs the charger state, `SSDT-S3-FAKE` is switched off |
| `source-changes/yoga7-opencore-fixes.diff` | Changes to OpenCore. **Unmodified OpenCore froze on this laptop** |
| `kernel-patches.plist` | Only the USB and PCI patches, for use in another config |

## 1. Build OpenCore
Take [OpenCorePkg](https://github.com/acidanthera/OpenCorePkg) at commit `963025f1382eca619412d527ad82b6d19bee70d9`, run `git apply yoga7-opencore-fixes.diff` and build it as its documentation describes. The changes are:
- the Zen 5 bus clock fix from [ga403um-hackintosh](https://github.com/silvergrenade/ga403um-hackintosh)
- room for 1024 instead of 64 runtime memory descriptors
- a work-around for a firmware driver that hangs while macOS takes over the memory map. It may no longer be needed; that was not tested

Copy `BOOTx64.efi`, `OpenCore.efi`, `OpenRuntime.efi`, `OpenHfsPlus.efi`, `ResetNvramEntry.efi` and `OpenShell.efi` from your build.

## 2. Add the drivers to `EFI/OC/Kexts`
They are not included. Some are Apple's, the others belong to their own projects.

| Driver | Version used | From |
|---|---|---|
| Lilu, VirtualSMC + SMCBatteryManager, NVMeFix, RestrictEvents | 1.7.2, 1.3.8, 1.1.3, 1.1.6 | [acidanthera](https://github.com/acidanthera) |
| VoodooPS2Controller | 2.3.7 | acidanthera |
| VoodooI2C + VoodooI2CHID | 2.9.1 | [VoodooI2C](https://github.com/VoodooI2C/VoodooI2C) |
| ECEnabler | 1.0.6 | [1Revenger1](https://github.com/1Revenger1/ECEnabler) |
| AirPort_RTW89 | 0.8.0 | its own project |
| AMFIPass, IOSkywalkFamily, IO80211FamilyLegacy | 1.4.1, 1.2.0, 1.0.0 | [OpenCore Legacy Patcher](https://github.com/dortania/OpenCore-Legacy-Patcher) |
| AppleMCEReporterDisabler | 1.2 | the AMD-OSX community |
| BlueToolFixup | 2.7.3 | [BrcmPatchRAM](https://github.com/acidanthera/BrcmPatchRAM) plus the patch in `../BlueToolFixup-RTL8922` |
| PhxBringup | 1.0.83 | [krackan-radeon-macos](https://github.com/m7hta/krackan-radeon-macos) plus the [860M patches](https://github.com/cyberpika17/krackan-860m-macos-patches). Leave it off for a first start |

In VoodooI2CHID's `Info.plist`, limit the entries to `Transport = I2C`. Without that, this laptop panicked at every shutdown.

## 3. Put in your own identity
`PlatformInfo > Generic` holds sample values. Make your own `SystemSerialNumber`, `MLB` and `SystemUUID` for `MacBookPro16,1` with OpenCore's `macserial`, and set `ROM`. Never share a config after that.

## Good to know
- The config turns off System Integrity Protection and loads AMFIPass, which weakens macOS security.
- The AMD kernel patches are set for **8 cores** and end at Tahoe.
- This is an example from one machine. No warranty.

## Licence
Treat `config.plist` and the ACPI tables as **noncommercial use only** ([PolyForm Noncommercial 1.0.0](../LICENSES/PolyForm-Noncommercial-1.0.0.txt)). Parts may go back to NullMoth's published configuration through the projects above.

`Required Notice: Copyright (c) 2026 NullMoth Systems (https://nullmothsystems.com)`

The OpenCore changes are under OpenCorePkg's [BSD 3-Clause licence](../LICENSES/OpenCorePkg-BSD-3-Clause.txt).
