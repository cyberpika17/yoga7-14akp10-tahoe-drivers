// yogabl_core.h - brightness of an eDP OLED panel on AMD DCN 3.5 / 3.5.1, through the eDP AUX channel.
//
// No kernel dependencies: register access and delays come in through ybl::Io, so the same code runs in the
// kext (YogaBacklight.cpp) and in the host test (hosttest.cpp, against a simulated AUX engine and panel).
//
// SPDX-License-Identifier: MIT
// The AUX engine sequence follows mesboot.c of krackan-radeon-macos ("MIT or GPL-2.0-only"), which follows
// Linux DC's dce_aux.c and was run on this laptop (Yoga 7 14AKP10, Radeon 860M, DCN 3.5.1) on 2026-12-12.
// The brightness sequence is the one of Linux DC, edp_set_backlight_level_nits(), BACKLIGHT_CONTROL_AMD_AUX
// (MIT, Advanced Micro Devices): six bytes to DPCD 0x320 (millinits, 32 bit little endian, then the
// transition time in ms, 16 bit little endian), then 1 to DPCD 0x32E.

#ifndef YOGABL_CORE_H
#define YOGABL_CORE_H

namespace ybl {

typedef unsigned char u8;
typedef unsigned int u32;
typedef unsigned long long u64;

struct Io {
    void *ctx;
    u32 (*rd)(void *ctx, u32 reg);
    void (*wr)(void *ctx, u32 reg, u32 val);
    void (*delayUs)(void *ctx, u32 us);
    u32 tries;            // attempts per DPCD read or write; 0 = the default (kTries)
};

// DP_AUX0 registers as dword indexes into the register BAR (segment base 0x34C0 + offset; the offsets are
// the same in Linux's dcn_3_5_0_offset.h and dcn_3_5_1_offset.h). kRegSpan: one past the highest index used.
enum : u32 {
    kAuxSwControl = 0x5411,
    kAuxArb       = 0x5412,
    kAuxInt       = 0x5413,
    kAuxSwStatus  = 0x5414,
    kAuxSwData    = 0x5416,
    kRegSpan      = 0x5417
};

// results of one AUX transaction: the reply code (0 ACK, 0x10 NACK, 0x20 DEFER) or a negative failure
enum { kOk = 0, kNack = 0x10, kDefer = 0x20, kNoGrant = -1, kNoReply = -2, kRxError = -3, kBadArg = -9 };

enum : u32 { kPollUs = 20, kWaitUs = 20000, kRetryGapUs = 500, kTries = 7 };

// DPCD addresses
enum : u32 {
    kDpcdRev            = 0x000,
    kDpcdSourceOui      = 0x300,   // 3 bytes; 00 00 1a = AMD. The panel answers 0x317/0x320.. only with it in place
    kDpcdSinkCaps       = 0x317,   // bit 0 SDR brightness over AUX, bit 1 HDR over AUX, bit 4 OLED
    kDpcdBacklightLevel = 0x320,   // 4 bytes millinits + 2 bytes transition ms
    kDpcdBacklightNow   = 0x326,   // 4 bytes average + 4 bytes peak, millinits
    kDpcdBacklightCtl   = 0x32e,   // 1 = the source sets the brightness
    kDpcdSinkId         = 0x400,   // 3 bytes OUI + 6 bytes name
    kDpcdEdpRev         = 0x700,
    kDpcdEdpModeSet     = 0x721    // bit 7: VESA panel luminance control (must be off for the AMD way)
};

// One AUX transaction. action 0x80 = native write, 0x90 = native read. len 1..16.
static inline int auxXfer(const Io &io, u8 action, u32 addr, const u8 *wrData, u32 len, u8 *rdData)
{
    const bool write = (action & 0x10) == 0;
    if (len < 1 || len > 16 || (write && !wrData) || (!write && !rdData))
        return kBadArg;

    io.wr(io.ctx, kAuxArb, 1u << 16);                                   // AUX_SW_USE_AUX_REG_REQ
    u32 waited = 0;
    while (((io.rd(io.ctx, kAuxArb) >> 2) & 3) != 1) {                  // AUX_REG_RW_CNTL_STATUS: 1 = software owns it
        if (waited >= kWaitUs) { io.wr(io.ctx, kAuxArb, 1u << 17); return kNoGrant; }
        io.delayUs(io.ctx, kPollUs); waited += kPollUs;
    }
    io.wr(io.ctx, kAuxInt, io.rd(io.ctx, kAuxInt) | 2u);                // AUX_SW_DONE_ACK

    const u32 nreq = 4 + (write ? len : 0);
    io.wr(io.ctx, kAuxSwControl, nreq << 16);                           // AUX_SW_WR_BYTES
    const u8 hdr[4] = { (u8)(action | ((addr >> 16) & 0xf)), (u8)(addr >> 8), (u8)addr, (u8)(len - 1) };
    for (u32 i = 0; i < nreq; i++) {
        const u8 b = i < 4 ? hdr[i] : wrData[i - 4];
        io.wr(io.ctx, kAuxSwData, (i == 0 ? 0x80000000u : 0u) | ((u32)b << 8));   // index 0 first, then auto-increment
    }
    io.wr(io.ctx, kAuxSwControl, (nreq << 16) | 1u);                    // AUX_SW_GO

    u32 st = 0;
    waited = 0;
    while (!((st = io.rd(io.ctx, kAuxSwStatus)) & 1u)) {                // AUX_SW_DONE
        if (waited >= kWaitUs) { io.wr(io.ctx, kAuxArb, 1u << 17); return kNoReply; }
        io.delayUs(io.ctx, kPollUs); waited += kPollUs;
    }

    int ret;
    if (st & ((1u << 7) | (1u << 8) | (1u << 10) | (1u << 12) | (1u << 14) | (0xfu << 17) | (3u << 22))) {
        ret = (st & (1u << 7)) ? kNoReply : kRxError;                   // bit 7: the sink did not answer in time
    } else {
        const u32 n = (st >> 24) & 0x1f;                                // reply bytes: the reply code, then the data
        u8 buf[32];
        for (u32 i = 0; i < 32; i++) buf[i] = 0;
        io.wr(io.ctx, kAuxSwData, 0x80000001u);                         // index 0, read
        u32 seen = 0;
        const u32 want = (n >= 32) ? 0xffffffffu : ((1u << n) - 1);
        for (u32 k = 0; k < n + 2 && k < 34; k++) {
            const u32 v = io.rd(io.ctx, kAuxSwData), idx = (v >> 16) & 0x1f;   // each read reports its index
            if (idx < n && !(seen & (1u << idx))) { buf[idx] = (u8)(v >> 8); seen |= 1u << idx; }
            if (seen == want) break;
        }
        if (!n) ret = kNoReply;
        else if (seen & 1u) ret = buf[0] & 0x30;
        else ret = kOk;
        if (ret == kOk && !write) {
            // The data bytes are indexes 1..len. Index 0 (the reply code) may not come back: on this engine the
            // first read after the index write can already report index 1; no error flag then means ACK.
            const u32 need = ((1u << (len + 1)) - 1) & ~1u;
            if (n < len + 1 || (seen & need) != need) ret = kRxError;   // short or incomplete answer
            else for (u32 i = 0; i < len; i++) rdData[i] = buf[1 + i];
        }
    }
    io.wr(io.ctx, kAuxInt, io.rd(io.ctx, kAuxInt) | 2u);
    io.wr(io.ctx, kAuxArb, 1u << 17);                                   // AUX_SW_DONE_USING_AUX_REG
    return ret;
}

static inline int dpcdRead(const Io &io, u32 addr, u8 *buf, u32 len)
{
    int r = kNoReply;
    const u32 tries = io.tries ? io.tries : (u32)kTries;
    for (u32 t = 0; t < tries; t++) {
        r = auxXfer(io, 0x90, addr, 0, len, buf);
        if (r == kOk || r == kNack || r == kBadArg) break;
        io.delayUs(io.ctx, kRetryGapUs);
    }
    return r;
}

static inline int dpcdWrite(const Io &io, u32 addr, const u8 *buf, u32 len)
{
    int r = kNoReply;
    const u32 tries = io.tries ? io.tries : (u32)kTries;
    for (u32 t = 0; t < tries; t++) {
        r = auxXfer(io, 0x80, addr, buf, len, 0);
        if (r == kOk || r == kNack || r == kBadArg) break;
        io.delayUs(io.ctx, kRetryGapUs);
    }
    return r;
}

struct Panel {
    bool answered;        // the panel answers DPCD reads
    bool amdOui;          // source OUI 00 00 1a in place (the firmware writes it; written here if it is missing)
    bool oled;            // 0x317 bit 4
    bool auxBrightness;   // 0x317 bit 0 or bit 4: brightness is set over AUX
    bool controlOn;       // 0x32e == 1 already
    u8 dpcdRev, edpRev, sinkCaps;
    u8 sinkOui[3];
    char name[7];         // DPCD 0x403..0x408, printable characters only
    u32 millinits;        // 0x320 as read
    bool usable() const { return answered && amdOui && auxBrightness; }
};

static inline bool probePanel(const Io &io, Panel &p)
{
    p.answered = p.amdOui = p.oled = p.auxBrightness = p.controlOn = false;
    p.dpcdRev = p.edpRev = p.sinkCaps = 0;
    p.sinkOui[0] = p.sinkOui[1] = p.sinkOui[2] = 0;
    for (u32 i = 0; i < 7; i++) p.name[i] = 0;
    p.millinits = 0;

    u8 b[16];
    if (dpcdRead(io, kDpcdRev, b, 1) != kOk) return false;
    p.answered = true;
    p.dpcdRev = b[0];

    if (dpcdRead(io, kDpcdSourceOui, b, 3) != kOk) return false;
    p.amdOui = (b[0] == 0x00 && b[1] == 0x00 && b[2] == 0x1a);
    if (!p.amdOui) {
        const u8 amd[3] = { 0x00, 0x00, 0x1a };
        if (dpcdWrite(io, kDpcdSourceOui, amd, 3) != kOk) return false;
        io.delayUs(io.ctx, 30000);
        if (dpcdRead(io, kDpcdSourceOui, b, 3) != kOk) return false;
        p.amdOui = (b[0] == 0x00 && b[1] == 0x00 && b[2] == 0x1a);
        if (!p.amdOui) return false;
    }

    if (dpcdRead(io, kDpcdSinkCaps, b, 1) != kOk) return false;
    p.sinkCaps = b[0];
    p.oled = (b[0] & 0x10) != 0;
    p.auxBrightness = (b[0] & 0x11) != 0;

    if (dpcdRead(io, kDpcdSinkId, b, 9) == kOk) {
        p.sinkOui[0] = b[0]; p.sinkOui[1] = b[1]; p.sinkOui[2] = b[2];
        for (u32 i = 0; i < 6; i++) p.name[i] = (b[3 + i] >= 0x20 && b[3 + i] < 0x7f) ? (char)b[3 + i] : (b[3 + i] ? '?' : 0);
    }
    if (dpcdRead(io, kDpcdEdpRev, b, 1) == kOk) p.edpRev = b[0];
    if (dpcdRead(io, kDpcdBacklightCtl, b, 1) == kOk) p.controlOn = (b[0] & 1) != 0;
    if (dpcdRead(io, kDpcdBacklightLevel, b, 4) == kOk)
        p.millinits = (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) | ((u32)b[3] << 24);
    return p.usable();
}

// Before the first brightness write: the VESA luminance control bit has to be off for the AMD way.
static inline int prepareControl(const Io &io)
{
    u8 m = 0;
    int r = dpcdRead(io, kDpcdEdpModeSet, &m, 1);
    if (r != kOk) return r;
    if (m & 0x80) { m &= 0x7f; r = dpcdWrite(io, kDpcdEdpModeSet, &m, 1); }
    return r;
}

static inline int setMillinits(const Io &io, u32 millinits, u32 transitionMs)
{
    const u8 pkt[6] = { (u8)millinits, (u8)(millinits >> 8), (u8)(millinits >> 16), (u8)(millinits >> 24),
                        (u8)transitionMs, (u8)(transitionMs >> 8) };
    int r = dpcdWrite(io, kDpcdBacklightLevel, pkt, 6);
    if (r != kOk) return r;
    const u8 one = 1;
    return dpcdWrite(io, kDpcdBacklightCtl, &one, 1);
}

// Set and check: the level register reads back what was written, so a write the panel deferred (which this
// engine cannot always tell from an acknowledged one) is caught and repeated. Returns kOk, a failure code of
// the write, or kUnverified when the writes were acknowledged but the read-back never matched.
enum { kUnverified = 0x100 };

static inline int applyMillinits(const Io &io, u32 millinits, u32 transitionMs)
{
    int r = kNoReply;
    for (u32 t = 0; t < 3; t++) {
        r = setMillinits(io, millinits, transitionMs);
        if (r != kOk) return r;
        u8 b[4] = { 0, 0, 0, 0 };
        u8 c = 0;
        if (dpcdRead(io, kDpcdBacklightLevel, b, 4) == kOk && dpcdRead(io, kDpcdBacklightCtl, &c, 1) == kOk) {
            const u32 got = (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) | ((u32)b[3] << 24);
            if (got == millinits && (c & 1)) return kOk;
        }
        r = kUnverified;
    }
    return r;
}

// ---- scales (integers only) --------------------------------------------------------------------------------
// "brightness": the slider, 0..kMaxLevel, quadratic so that equal steps look about equally big.
// "linear-brightness": 0..kMaxLinear, proportional to the luminance, kMaxLinear = maxMn.
enum : u32 { kMaxLevel = 1024, kMaxLinear = 65535 };

struct Range {
    u32 minMn, maxMn;     // millinits; minMn >= 1000, maxMn > minMn
    bool valid() const { return minMn >= 1000 && maxMn > minMn && maxMn <= 2000000; }
    u32 clamp(u32 mn) const { return mn < minMn ? minMn : (mn > maxMn ? maxMn : mn); }
};

static inline u32 isqrt64(u64 n)
{
    if (n == 0) return 0;
    u64 x = n, y = (x >> 1) + (x & 1);
    while (y < x) { x = y; y = (x + n / x) >> 1; }
    return (u32)x;
}

static inline u32 levelToMn(const Range &r, u32 level)
{
    if (level == 0) return r.minMn;
    if (level >= kMaxLevel) return r.maxMn;
    const u64 span = r.maxMn - r.minMn, den = (u64)kMaxLevel * kMaxLevel;
    return r.minMn + (u32)((span * level * level + den / 2) / den);
}

static inline u32 mnToLevel(const Range &r, u32 mn)
{
    if (mn <= r.minMn) return 0;
    if (mn >= r.maxMn) return kMaxLevel;
    // nearest position: round(sqrt(x)) = (floor(sqrt(4x)) + 1) / 2, with x = (mn - min) * kMaxLevel^2 / span
    const u64 span = r.maxMn - r.minMn, den = (u64)kMaxLevel * kMaxLevel;
    u32 lv = (isqrt64(((u64)(mn - r.minMn) * den * 4 + span * 2) / span) + 1) / 2;
    return lv > kMaxLevel ? kMaxLevel : lv;
}

static inline u32 linearToMn(const Range &r, u32 lin)
{
    if (lin >= kMaxLinear) return r.maxMn;
    return r.clamp((u32)(((u64)lin * r.maxMn + kMaxLinear / 2) / kMaxLinear));
}

static inline u32 mnToLinear(const Range &r, u32 mn)
{
    mn = r.clamp(mn);
    u32 lin = (u32)(((u64)mn * kMaxLinear + r.maxMn / 2) / r.maxMn);
    return lin < 1 ? 1 : (lin > kMaxLinear ? kMaxLinear : lin);
}

} // namespace ybl

#endif
