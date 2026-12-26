#!/usr/bin/env python3
"""Turns rtl_bt/rtl8922au_fw.bin from linux-firmware (version 0x41C0_C905) into fw_rtl8922au.h. SPDX-License-Identifier: MIT
Usage: python3 make-firmware-header.py rtl8922au_fw.bin"""
import hashlib, os, sys
WANT, SIZE = "112290ca9dc3985034f572594812f0deb8530dd031686461b55cac43a1c35a79", 71360
b = open(sys.argv[1], "rb").read()
if len(b) != SIZE or hashlib.sha256(b).hexdigest() != WANT:
    sys.exit("This is not the firmware version the driver was tested with; nothing was written.")
rows = ["    " + "".join("0x%02x," % c for c in b[i:i + 16]) for i in range(0, SIZE, 16)]
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fw_rtl8922au.h")
open(out, "w").write("#ifndef fw_rtl8922au_h\n#define fw_rtl8922au_h\n\n#define FW_RTL8922AU_LEN %du\n\nstatic const unsigned char fw_rtl8922au[FW_RTL8922AU_LEN] = {\n%s\n};\n\n#endif\n" % (SIZE, "\n".join(rows)))
print("written:", out)
