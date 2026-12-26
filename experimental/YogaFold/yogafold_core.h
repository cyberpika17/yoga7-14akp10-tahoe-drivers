// yogafold_core.h - the decisions of YogaFold, without any macOS in them (the kext and the tests share this file).
// SPDX-License-Identifier: MIT
#ifndef YOGAFOLD_CORE_H
#define YOGAFOLD_CORE_H

namespace yf {

// What the firmware's mode byte means (Linux drivers/platform/x86/lenovo/ymc.c, lenovo_ymc_keymap)
enum { kUnset = 0, kLaptop = 1, kTablet = 2, kStand = 3, kTent = 4 };

enum Action { kNothing, kInputOff, kInputOn };

// Milliseconds until the next look. 0 = none: wait for the firmware to report something.
enum { kSettleMs = 150, kConfirmMs = 100, kWatchMs = 1000 };
enum { kMaxBad = 3, kMaxLooks = 20 };

inline bool folded(unsigned mode) { return mode >= kTablet && mode <= kTent; }

inline const char *name(unsigned mode)
{
    switch (mode) {
    case kUnset:  return "not reported yet";
    case kLaptop: return "laptop";
    case kTablet: return "tablet";
    case kStand:  return "stand";
    case kTent:   return "tent";
    }
    return "unknown";
}

struct State {
    bool trusted;       // the firmware has given a normal "laptop" (or "nothing yet") answer since the start
    bool off;           // keyboard and trackpad are off because of us
    unsigned last;      // previous answer, ~0u = none or no good
    unsigned bad;       // answers in a row that were failures or nonsense
    unsigned looks;     // looks since the last report without coming to a decision
};

inline void reset(State &s) { s.trusted = false; s.off = false; s.last = ~0u; s.bad = 0; s.looks = 0; }

// The firmware reported a change: decide afresh.
inline void event(State &s) { s.last = ~0u; s.bad = 0; s.looks = 0; }

// One look at the mode. `ok` = the firmware answered. Sets the time of the next look.
// Rules: off only after two equal "folded" answers in a row, and only if a normal answer was seen before;
// on at the first "laptop"; on again too when the firmware stops giving sensible answers.
inline Action look(State &s, bool ok, unsigned mode, unsigned &nextMs)
{
    if (!ok || mode == kUnset || mode > kTent) {
        if (ok && mode == kUnset && !s.off)
            s.trusted = true;
        s.last = ~0u;
        nextMs = 0;
        if (++s.bad >= kMaxBad) {
            s.bad = 0;
            if (s.off) {
                s.off = false;
                return kInputOn;
            }
            return kNothing;
        }
        nextMs = kConfirmMs;
        return kNothing;
    }
    s.bad = 0;
    const bool same = (s.last == mode);
    s.last = mode;
    if (mode == kLaptop) {
        s.trusted = true;
        nextMs = 0;
        if (s.off) {
            s.off = false;
            return kInputOn;
        }
        // straight after a report the byte can still be the old one: look once more
        if (!same)
            nextMs = kConfirmMs;
        return kNothing;
    }
    if (s.off) {                    // folded and off: keep watching, so a missed report cannot leave the keyboard dead
        nextMs = kWatchMs;
        return kNothing;
    }
    nextMs = 0;
    if (!s.trusted)
        return kNothing;
    if (!same) {
        if (++s.looks < kMaxLooks)
            nextMs = kConfirmMs;
        return kNothing;
    }
    s.off = true;
    s.looks = 0;
    nextMs = kWatchMs;
    return kInputOff;
}

// \_SB.WMIY._WDG lists the firmware's WMI blocks, 20 bytes each. The device is the right one only if it has
// Lenovo's mode query (method "AB") and mode event (notification 0xD0). Same GUIDs as in ymc.c.
inline bool wdgIsYogaMode(const unsigned char *p, unsigned len)
{
    static const unsigned char query[18] = { 0x6e, 0xee, 0xb0, 0x09, 0xfd, 0xc3, 0x43, 0x42, 0x8d, 0xa1, 0x79, 0x11, 0xff, 0x80, 0xbb, 0x8c, 'A', 'B' };
    static const unsigned char event[17] = { 0x99, 0x9d, 0x12, 0x06, 0x83, 0x60, 0x64, 0x41, 0x81, 0xad, 0xf0, 0x92, 0xf9, 0xd7, 0x73, 0xa6, 0xd0 };
    bool q = false, e = false;
    if (!p || !len || len % 20)
        return false;
    for (unsigned i = 0; i < len; i += 20) {
        bool a = true, b = true;
        for (unsigned k = 0; k < sizeof query; k++)
            a = a && p[i + k] == query[k];
        for (unsigned k = 0; k < sizeof event; k++)
            b = b && p[i + k] == event[k];
        q = q || a;
        e = e || b;
    }
    return q && e;
}

} // namespace yf
#endif
