/*
 * YogaSDHC - driver for the built-in microSD reader of the Lenovo Yoga 7 2-in-1 14AKP10:
 * O2 Micro "SEABIRD1" SD host controller, PCI 1217:8621 (standard SDHCI register set).
 *
 * Stage 1 (1.0.0-1.0.3) was read-only. Stage 2 (1.1.0) writes too, only by DMA, only when the card's lock
 * switch is off and its CSD has no write protection; -yogasdro keeps it read-only. No interrupts (everything is polled). 1.0.0-1.0.2 moved data by
 * CPU only (PIO); 1.0.3 adds DMA into one private buffer (see below). Card insertion and removal are noticed by polling once a second.
 *
 * Controller set-up specific to this chip follows Linux's drivers/mmc/host/sdhci-pci-o2micro.c (SEABIRD1):
 * config-space write-protect unlock/lock (0xD3 bit 7), PLL/base clock (0x304), clock-source switch (0x354),
 * card-detect debounce (0xF0, 0x324) and the PLL/DLL control register 0x1CC in the controller window.
 * Independent implementation. Off with boot argument -yogasdoff.
 * 1.0.1: after set-up, checks with CMD13 that the card still answers and steps the clock down if not;
 * more detail when a command fails (log limited to 12 lines per card).
 * 1.0.2: base clock read AFTER the chip set-up (it reports 50 MHz before, 200 MHz after - 1.0.0 ran the card at
 * 100 MHz on a cold start); faster polling; SD high speed (50 MHz) when the card offers it and still answers.
 * 1.0.3: SDMA reads (256 KB per command into a contiguous bounce buffer below 4 GB; the controller writes only
 * into that buffer), checked against PIO at three places on the card before use; PIO stays as the fallback.
 * Still no interrupts and still read-only. Boot argument -yogasdpio turns DMA off.
 * 1.1.0: writes (CMD24/CMD25 + auto CMD12 by SDMA from the bounce buffer; CMD13 afterwards until the card is
 * back in transfer state, its error bits checked). Without DMA the card stays read-only.
 * Written 2026-12-17. SPDX-License-Identifier: MIT
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODMACommand.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>

#define KLog(fmt, x...) IOLog("YogaSDHC: " fmt, ##x)

/* SDHCI registers */
enum {
    R_BLKSIZE = 0x04, R_BLKCNT = 0x06, R_ARG = 0x08, R_XFER = 0x0C, R_CMD = 0x0E, R_RESP = 0x10, R_BUF = 0x20,
    R_PRESENT = 0x24, R_HOSTCTL = 0x28, R_POWER = 0x29, R_CLOCK = 0x2C, R_TIMEOUT = 0x2E, R_RESET = 0x2F,
    R_INTSTS = 0x30, R_INTEN = 0x34, R_SIGEN = 0x38, R_CAPS = 0x40, R_VERSION = 0xFE,
    O2_PLLDLL = 0x1CC, O2_VENDOR = 0x110,
};
enum {
    PS_CMD_INHIBIT = 1u << 0, PS_DAT_INHIBIT = 1u << 1, PS_CARD = 1u << 16, PS_STABLE = 1u << 17,
    PS_CDLVL = 1u << 18, PS_WP = 1u << 19,
    IS_CMD = 1u << 0, IS_XFER = 1u << 1, IS_RDRDY = 1u << 5, IS_WRRDY = 1u << 4, IS_ERR = 1u << 15, IS_ERRMASK = 0xFFFF0000u,
    CLK_INT_EN = 1u << 0, CLK_INT_STABLE = 1u << 1, CLK_SD_EN = 1u << 2,
    XM_BLKCNT = 1u << 1, XM_ACMD12 = 1u << 2, XM_READ = 1u << 4, XM_MULTI = 1u << 5,
    CM_NONE = 0, CM_136 = 1, CM_48 = 2, CM_48B = 3, CM_CRC = 1u << 3, CM_IDX = 1u << 4, CM_DATA = 1u << 5,
};
#define RSP_R1   (CM_48 | CM_CRC | CM_IDX)
#define RSP_R1B  (CM_48B | CM_CRC | CM_IDX)
#define RSP_R2   (CM_136 | CM_CRC)
#define RSP_R3   (CM_48)
#define RSP_R6   (CM_48 | CM_CRC | CM_IDX)
#define RSP_R7   (CM_48 | CM_CRC | CM_IDX)

/* O2 Micro config-space registers (sdhci-pci-o2micro.c) */
enum { O2_LOCK_WP = 0xD3, O2_TUNING = 0x300, O2_PLL = 0x304, O2_MISC2 = 0xF0, O2_DETECT = 0x324,
       O2_CLKSRC = 0x354, O2_FUNC4 = 0x3E4 };

#define MAX_CHUNK 128u      /* blocks per read command (PIO) */
#define DMA_CHUNK 512u      /* blocks per read command (DMA): 256 KB bounce buffer */
#define DMA_BYTES (DMA_CHUNK * 512u)
#define R_SDMA    0x00
#define IS_DMA    (1u << 3)
#define XM_DMA    (1u << 0)

class YogaSDCard;

class YogaSDHC : public IOService {
    OSDeclareDefaultStructors(YogaSDHC)
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn readBlocks(IOMemoryDescriptor *buf, UInt64 block, UInt64 nblks, UInt64 *done);   /* via the gate; reads or writes by the buffer's direction */
    bool     writable() const { return mWritable; }
    UInt64 cardBlocks() const { return mBlocks; }
    const char *cardName() const { return mName; }

private:
    IOPCIDevice        *mPci = nullptr;
    IOMemoryMap        *mMap = nullptr;
    volatile uint8_t   *mRegs = nullptr;
    IOWorkLoop         *mWL = nullptr;
    IOCommandGate      *mGate = nullptr;
    IOTimerEventSource *mTimer = nullptr;
    YogaSDCard         *mCard = nullptr;
    uint32_t            mCaps = 0, mBaseHz = 0;
    uint16_t            mVersion = 0;
    bool                mCardOK = false, mCCS = false, mStopping = false;
    uint32_t            mRCA = 0, mFailCount = 0, mClockHz = 0, mLogged = 0;
    UInt64              mBlocks = 0;
    uint32_t            mResp[4] = {0, 0, 0, 0};
    char                mName[64] = {0};
    IOBufferMemoryDescriptor *mBounce = nullptr;   /* 256 KB, contiguous, below 4 GB, 256 KB aligned */
    IODMACommand       *mDMA = nullptr;
    uint8_t            *mBounceVA = nullptr;
    uint32_t            mBounceIO = 0;
    bool                mDMAReady = false, mUseDMA = false, mWritable = false, mCsdWP = false, mNoWrite = false;
    uint32_t            mWriteErrors = 0;

    uint8_t  r8(unsigned o)  { return *(volatile uint8_t  *)(mRegs + o); }
    uint16_t r16(unsigned o) { return *(volatile uint16_t *)(mRegs + o); }
    uint32_t r32(unsigned o) { return *(volatile uint32_t *)(mRegs + o); }
    void     w8(unsigned o, uint8_t v)   { *(volatile uint8_t  *)(mRegs + o) = v; }
    void     w16(unsigned o, uint16_t v) { *(volatile uint16_t *)(mRegs + o) = v; }
    void     w32(unsigned o, uint32_t v) { *(volatile uint32_t *)(mRegs + o) = v; }

    void     o2Unlock() { mPci->configWrite8((IOByteCount)O2_LOCK_WP, (UInt8)(mPci->configRead8((IOByteCount)O2_LOCK_WP) & 0x7f)); }
    void     o2Lock()   { mPci->configWrite8((IOByteCount)O2_LOCK_WP, (UInt8)(mPci->configRead8((IOByteCount)O2_LOCK_WP) | 0x80)); }
    void     chipInit();
    bool     hostReset(uint8_t what);
    void     hostInit();
    void     o2InternalClock();
    void     setClock(uint32_t hz);
    void     powerOn();
    void     powerOff();
    IOReturn command(uint8_t idx, uint32_t arg, uint16_t rsp, uint16_t xfer = 0, uint32_t timeoutMS = 1000);
    IOReturn appCommand(uint8_t idx, uint32_t arg, uint16_t rsp);
    bool     waitFlag(uint32_t mask, uint32_t timeoutMS, uint32_t *status);
    IOReturn cardInit();
    int      cardState();
    void     dumpRegs(const char *why);
    void     cardAdd();
    void     cardRemove();
    IOReturn readChunk(IOMemoryDescriptor *buf, UInt64 offset, UInt64 block, uint32_t count);
    IOReturn readPIO(UInt64 block, uint32_t count, IOMemoryDescriptor *buf, UInt64 offset, uint8_t *plain);
    IOReturn readDMA(UInt64 block, uint32_t count);
    IOReturn writeDMA(UInt64 block, uint32_t count);
    void     dmaSetup();
    void     dmaRelease();
    bool     dmaSelfTest();
    IOReturn readSmall(uint8_t idx, uint32_t arg, uint8_t *out, uint16_t len);
    bool     tryHighSpeed();
    static void timerFired(OSObject *owner, IOTimerEventSource *sender);
    static IOReturn gatedRead(OSObject *owner, void *a0, void *a1, void *a2, void *a3);
    void     poll();
};

class YogaSDCard : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(YogaSDCard)
public:
    bool init(YogaSDHC *host, UInt64 blocks, const char *name);
    bool attach(IOService *provider) override;
    IOReturn doEjectMedia() override { return kIOReturnSuccess; }
    IOReturn doFormatMedia(UInt64) override { return kIOReturnUnsupported; }
    UInt32   doGetFormatCapacities(UInt64 *caps, UInt32 n) const override { if (caps && n) caps[0] = mBlocks * 512; return 1; }
    char    *getVendorString() override { return (char *)"Yoga 7"; }
    char    *getProductString() override { return (char *)"microSD Reader"; }
    char    *getRevisionString() override { return (char *)"1.0"; }
    char    *getAdditionalDeviceInfoString() override { return mName; }
    IOReturn reportBlockSize(UInt64 *bs) override { *bs = 512; return kIOReturnSuccess; }
    IOReturn reportEjectability(bool *e) override { *e = true; return kIOReturnSuccess; }
    IOReturn reportMaxValidBlock(UInt64 *m) override { *m = mBlocks ? mBlocks - 1 : 0; return kIOReturnSuccess; }
    IOReturn reportMediaState(bool *present, bool *changed) override { *present = true; if (changed) *changed = false; return kIOReturnSuccess; }
    IOReturn reportRemovability(bool *r) override { *r = true; return kIOReturnSuccess; }
    IOReturn reportWriteProtection(bool *wp) override { *wp = !mHost->writable(); return kIOReturnSuccess; }
    IOReturn doSynchronize(UInt64, UInt64, IOStorageSynchronizeOptions) override { return kIOReturnSuccess; }  /* no write cache: done = on the card */
    IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                              IOStorageAttributes *attributes, IOStorageCompletion *completion) override;
private:
    YogaSDHC *mHost = nullptr;
    UInt64    mBlocks = 0;
    char      mName[64] = {0};
};

OSDefineMetaClassAndStructors(YogaSDHC, IOService)
OSDefineMetaClassAndStructors(YogaSDCard, IOBlockStorageDevice)

/* ------------------------------------------------------------------ controller */

void YogaSDHC::chipInit()
{
    /* SEABIRD0/1 part of sdhci_pci_o2_probe() */
    o2Unlock();
    uint32_t v = mPci->configRead32((IOByteCount)O2_PLL);
    if ((v & 0xff000000u) == 0x01000000u) {
        v = (v & 0x0000ffffu) | 0x1f340000u;
        mPci->configWrite32((IOByteCount)O2_PLL, v);
    } else {
        v = (v & 0x0000ffffu) | 0x25100000u;
        mPci->configWrite32((IOByteCount)O2_PLL, v);
        uint32_t f = mPci->configRead32((IOByteCount)O2_FUNC4);
        mPci->configWrite32((IOByteCount)O2_FUNC4, f | (1u << 22));
    }
    mPci->configWrite8((IOByteCount)O2_TUNING, 0x55);
    uint32_t m = mPci->configRead32((IOByteCount)O2_MISC2);
    mPci->configWrite32((IOByteCount)O2_MISC2, (m & 0xffe7ffffu) | 0x00180000u);
    mPci->configWrite32((IOByteCount)O2_DETECT, 1);
    o2Lock();
}

bool YogaSDHC::hostReset(uint8_t what)
{
    w8(R_RESET, what);
    for (int i = 0; i < 1000; i++) {
        if ((r8(R_RESET) & what) == 0) return true;
        IODelay(100);
    }
    KLog("reset 0x%x did not finish\n", what);
    return false;
}

void YogaSDHC::hostInit()
{
    hostReset(0x01);
    w32(R_INTEN, 0xffff00ffu);          /* status latched for everything ... */
    w32(R_SIGEN, 0);                    /* ... but no interrupt is ever raised: the driver polls */
    w32(R_INTSTS, 0xffffffffu);
    w8(R_TIMEOUT, 0x0e);
}

/* sdhci_o2_enable_internal_clock(): PLL soft reset, force PLL active, wait for lock and a stable card-detect */
void YogaSDHC::o2InternalClock()
{
    uint32_t v = r32(O2_PLLDLL);
    w32(O2_PLLDLL, v | (1u << 12));
    IODelay(1);
    v &= ~(1u << 12);
    w32(O2_PLLDLL, v);
    w32(O2_PLLDLL, v | (1u << 18));
    for (int i = 0; i < 2000 && !(r16(O2_PLLDLL) & (1u << 14)); i++) IODelay(10);
    IODelay(1);
    for (int i = 0; i < 5000; i++) {                      /* card detect debounce, max 50 ms */
        uint32_t ps = r32(R_PRESENT);
        if (((ps & PS_CARD) != 0) == ((ps & PS_CDLVL) != 0)) break;
        IODelay(10);
    }
    w32(O2_PLLDLL, r32(O2_PLLDLL) & ~(1u << 18));
}

void YogaSDHC::setClock(uint32_t hz)
{
    w16(R_CLOCK, 0);
    o2Unlock();
    uint32_t pll = mPci->configRead32((IOByteCount)O2_PLL);
    if ((pll & 0xffff0000u) != 0x25100000u)
        mPci->configWrite32((IOByteCount)O2_PLL, (pll & 0x0000ffffu) | 0x25100000u);
    uint32_t cs = mPci->configRead32((IOByteCount)O2_CLKSRC);
    mPci->configWrite32((IOByteCount)O2_CLKSRC, cs & ~((1u << 16) | (0xfu << 20)));
    o2Lock();

    uint32_t div = 0;
    if (hz < mBaseHz) {
        div = (mBaseHz + 2 * hz - 1) / (2 * hz);
        if (div > 1023) div = 1023;
    }
    uint16_t clk = (uint16_t)(((div & 0xff) << 8) | (((div >> 8) & 0x3) << 6) | CLK_INT_EN);
    w16(R_CLOCK, clk);
    o2InternalClock();
    for (int i = 0; i < 2000 && !(r16(R_CLOCK) & CLK_INT_STABLE); i++) IODelay(10);
    if (r32(R_PRESENT) & PS_CARD)
        w16(R_CLOCK, clk | CLK_SD_EN);
    IODelay(100);
}

void YogaSDHC::powerOn()
{
    w8(R_POWER, 0x0e);                  /* 3.3 V */
    w8(R_POWER, 0x0f);                  /* + power on */
    IOSleep(20);
}

void YogaSDHC::powerOff()
{
    w16(R_CLOCK, 0);
    o2Unlock();
    uint32_t cs = mPci->configRead32((IOByteCount)O2_CLKSRC);
    mPci->configWrite32((IOByteCount)O2_CLKSRC, cs & ~(1u << 16));
    o2Lock();
    w8(R_POWER, 0);
}

bool YogaSDHC::waitFlag(uint32_t mask, uint32_t timeoutMS, uint32_t *status)
{
    uint64_t spent = 0, limit = (uint64_t)timeoutMS * 1000;
    for (uint32_t i = 0; spent <= limit; i++) {
        uint32_t s = r32(R_INTSTS);
        if (s == 0xffffffffu) { *status = s; return false; }
        if (s & (IS_ERR | IS_ERRMASK)) { *status = s; return false; }
        if (s & mask) { *status = s; return true; }
        uint32_t d = i < 100 ? 2 : 20;
        IODelay(d);
        spent += d;
    }
    *status = 0;
    return false;
}

IOReturn YogaSDHC::command(uint8_t idx, uint32_t arg, uint16_t rsp, uint16_t xfer, uint32_t timeoutMS)
{
    uint32_t need = PS_CMD_INHIBIT | ((rsp & 3) == CM_48B || (rsp & CM_DATA) ? PS_DAT_INHIBIT : 0);
    for (int i = 0; i < 1000 && (r32(R_PRESENT) & need); i++) IODelay(100);
    if (r32(R_PRESENT) & need) { KLog("CMD%u: lines busy (0x%08x)\n", idx, r32(R_PRESENT)); return kIOReturnBusy; }
    w32(R_INTSTS, 0xffffffffu);
    w32(R_ARG, arg);
    w32(R_XFER, ((uint32_t)((idx << 8) | rsp) << 16) | xfer);   /* transfer mode written with the command (0 if none) */
    uint32_t s;
    if (!waitFlag(IS_CMD, timeoutMS, &s)) {
        IOReturn r = (s & (1u << 16)) ? kIOReturnTimeout : kIOReturnIOError;
        if (idx != 8 && idx != 55 && idx != 41 && idx != 13 && mLogged < 12) {
            mLogged++;
            KLog("CMD%u arg 0x%08x failed, status 0x%08x (present 0x%08x, host 0x%02x, clock 0x%04x)\n",
                 idx, arg, s, r32(R_PRESENT), r8(R_HOSTCTL), r16(R_CLOCK));
        }
        w32(R_INTSTS, 0xffffffffu);
        hostReset(0x02 | 0x04);
        return s ? r : kIOReturnTimeout;
    }
    w32(R_INTSTS, IS_CMD);
    for (int i = 0; i < 4; i++) mResp[i] = r32(R_RESP + 4 * i);
    if ((rsp & 3) == CM_48B) {                                   /* busy: wait for transfer complete */
        if (!waitFlag(IS_XFER, 1000, &s)) { w32(R_INTSTS, 0xffffffffu); hostReset(0x02 | 0x04); return kIOReturnTimeout; }
        w32(R_INTSTS, IS_XFER);
    }
    return kIOReturnSuccess;
}

IOReturn YogaSDHC::appCommand(uint8_t idx, uint32_t arg, uint16_t rsp)
{
    IOReturn r = command(55, mRCA << 16, RSP_R1);
    if (r) return r;
    return command(idx, arg, rsp);
}

/* CMD13: the card's current state (4 = transfer, 3 = stand-by), or -1 when it does not answer */
int YogaSDHC::cardState()
{
    if (command(13, mRCA << 16, RSP_R1) != kIOReturnSuccess) return -1;
    return (int)((mResp[0] >> 9) & 0xf);
}

void YogaSDHC::dumpRegs(const char *why)
{
    KLog("%s: present 0x%08x host 0x%02x power 0x%02x clock 0x%04x ints 0x%08x host2 0x%04x\n", why,
         r32(R_PRESENT), r8(R_HOSTCTL), r8(R_POWER), r16(R_CLOCK), r32(R_INTSTS), r16(0x3E));
}

/* SD card bring-up at 400 kHz, then 4-bit, 25 MHz (default speed) */
IOReturn YogaSDHC::cardInit()
{
    mCardOK = false; mRCA = 0; mBlocks = 0; mCCS = false; mLogged = 0;
    hostInit();
    powerOn();
    w8(R_HOSTCTL, 0);
    setClock(400000);
    IOSleep(5);

    command(0, 0, CM_NONE);
    IOSleep(2);
    bool v2 = command(8, 0x1aa, RSP_R7) == kIOReturnSuccess && (mResp[0] & 0xfff) == 0x1aa;
    uint32_t ocr = 0;
    for (int i = 0; i < 100; i++) {                              /* up to ~1 s */
        if (appCommand(41, (v2 ? 0x40000000u : 0) | 0x00ff8000u, RSP_R3) == kIOReturnSuccess) {
            ocr = mResp[0];
            if (ocr & 0x80000000u) break;
        }
        IOSleep(10);
    }
    if (!(ocr & 0x80000000u)) { KLog("card did not leave its power-up state (OCR 0x%08x)\n", ocr); return kIOReturnNotResponding; }
    mCCS = (ocr & 0x40000000u) != 0;
    if (command(2, 0, RSP_R2)) return kIOReturnIOError;
    uint32_t cid[4]; memcpy(cid, mResp, sizeof(cid));
    if (command(3, 0, RSP_R6)) return kIOReturnIOError;
    mRCA = mResp[0] >> 16;
    if (command(9, mRCA << 16, RSP_R2)) return kIOReturnIOError;

    /* CSD: the controller drops the CRC byte, so the 128-bit register is (RESP << 8) */
    uint32_t w[4] = { mResp[0] << 8, (mResp[1] << 8) | (mResp[0] >> 24), (mResp[2] << 8) | (mResp[1] >> 24), (mResp[3] << 8) | (mResp[2] >> 24) };
    auto bits = [&](unsigned lo, unsigned len) -> uint32_t {
        uint64_t v = 0;
        for (unsigned b = 0; b < len; b++) { unsigned p = lo + b; if ((w[p / 32] >> (p % 32)) & 1) v |= 1ull << b; }
        return (uint32_t)v;
    };
    unsigned structure = bits(126, 2);
    if (structure == 1) {
        mBlocks = ((UInt64)bits(48, 22) + 1) * 1024;              /* (C_SIZE + 1) * 512 KiB */
    } else if (structure == 0) {
        UInt64 csize = bits(62, 12), mult = bits(47, 3), bl = bits(80, 4);
        mBlocks = ((csize + 1) << (mult + 2)) << bl >> 9;
    } else {
        KLog("unknown CSD structure %u\n", structure);
        return kIOReturnUnsupported;
    }
    mCsdWP = bits(12, 2) != 0;                                     /* TMP / PERM_WRITE_PROTECT */
    /* CID product name: bits 103..64, five ASCII characters */
    uint32_t c[4] = { cid[0] << 8, (cid[1] << 8) | (cid[0] >> 24), (cid[2] << 8) | (cid[1] >> 24), (cid[3] << 8) | (cid[2] >> 24) };
    char pnm[6];
    for (int i = 0; i < 5; i++) {
        unsigned p = 96 - 8 * i;    /* byte starting at bit p (103..96 is the first character) */
        char ch = (char)((c[p / 32] >> (p % 32)) & 0xff);
        pnm[i] = (ch >= 0x20 && ch < 0x7f) ? ch : '?';
    }
    pnm[5] = 0;
    unsigned mid = (c[3] >> 24) & 0xff;
    snprintf(mName, sizeof(mName), "SD card \"%s\", maker 0x%02x, %llu MB%s", pnm, mid, mBlocks / 2048, mCCS ? " (SDHC/SDXC)" : "");

    if (command(7, mRCA << 16, RSP_R1B)) return kIOReturnIOError;
    int st = cardState();
    KLog("selected: card state %d (4 = ready for transfers)\n", st);
    if (appCommand(6, 2, RSP_R1) == kIOReturnSuccess)            /* 4-bit bus */
        w8(R_HOSTCTL, r8(R_HOSTCTL) | 0x02);
    else
        KLog("4-bit bus refused, staying 1-bit\n");
    command(16, 512, RSP_R1);
    /* fastest clock at which the card still answers (25 MHz is the normal speed) */
    static const uint32_t speeds[] = { 25000000, 12500000, 6250000, 3125000, 400000 };
    mClockHz = 0;
    for (unsigned i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
        setClock(speeds[i]);
        IOSleep(2);
        st = cardState();
        if (st == 4) { mClockHz = speeds[i]; break; }
        KLog("at %u kHz the card answers with state %d\n", speeds[i] / 1000, st);
        dumpRegs("after clock change");
    }
    if (!mClockHz) { KLog("the card does not answer at any speed after set-up\n"); return kIOReturnNotResponding; }
    if (mClockHz == 25000000 && tryHighSpeed()) mClockHz = 50000000;
    mCardOK = true;
    KLog("%s ready at %u kHz, %s bus (%llu blocks, RCA 0x%04x)\n", mName, mClockHz / 1000,
         (r8(R_HOSTCTL) & 0x02) ? "4-bit" : "1-bit", mBlocks, mRCA);
    {
        char line[200];
        snprintf(line, sizeof(line), "%s; %u kHz %s bus; stage 2, DMA reads and writes", mName, mClockHz / 1000, (r8(R_HOSTCTL) & 0x02) ? "4-bit" : "1-bit");
        setProperty("YogaSDHC-card", line);
    }
    return kIOReturnSuccess;
}

/* one short data block (for CMD6's 64-byte status) into a local buffer */
IOReturn YogaSDHC::readSmall(uint8_t idx, uint32_t arg, uint8_t *out, uint16_t len)
{
    uint32_t s, data[16];
    if (len > sizeof(data) || (len & 3)) return kIOReturnBadArgument;
    w16(R_BLKSIZE, len);
    w16(R_BLKCNT, 1);
    IOReturn r = command(idx, arg, RSP_R1 | CM_DATA, XM_READ);
    if (r) return r;
    if (!waitFlag(IS_RDRDY, 500, &s)) { w32(R_INTSTS, 0xffffffffu); hostReset(0x02 | 0x04); return kIOReturnIOError; }
    w32(R_INTSTS, IS_RDRDY);
    for (unsigned i = 0; i < len / 4u; i++) data[i] = r32(R_BUF);
    if (!waitFlag(IS_XFER, 500, &s)) { w32(R_INTSTS, 0xffffffffu); hostReset(0x02 | 0x04); return kIOReturnIOError; }
    w32(R_INTSTS, 0xffffffffu);
    memcpy(out, data, len);
    return kIOReturnSuccess;
}

/* SD "high speed" (50 MHz): CMD6 switch, function group 1 -> 1; then host high-speed bit + 50 MHz, checked */
bool YogaSDHC::tryHighSpeed()
{
    uint8_t st[64];
    if (readSmall(6, 0x00fffff1u, st, 64)) return false;           /* check mode: is HS supported? */
    if (!(st[13] & 0x02)) { KLog("card does not offer high speed\n"); return false; }
    if (readSmall(6, 0x80fffff1u, st, 64)) return false;           /* switch */
    if ((st[16] & 0x0f) != 1) { KLog("high-speed switch refused (0x%02x)\n", st[16]); return false; }
    IODelay(100);
    w8(R_HOSTCTL, r8(R_HOSTCTL) | 0x04);
    setClock(50000000);
    IOSleep(2);
    if (cardState() == 4) return true;
    KLog("card does not answer at 50 MHz, back to 25 MHz\n");
    w8(R_HOSTCTL, r8(R_HOSTCTL) & ~0x04);
    return false;
}

IOReturn YogaSDHC::readPIO(UInt64 block, uint32_t count, IOMemoryDescriptor *buf, UInt64 offset, uint8_t *plain)
{
    uint32_t s, data[128];
    w16(R_BLKSIZE, 512);
    w16(R_BLKCNT, (uint16_t)count);
    uint16_t xm = XM_READ | (count > 1 ? (XM_MULTI | XM_BLKCNT | XM_ACMD12) : 0);
    uint32_t arg = mCCS ? (uint32_t)block : (uint32_t)(block * 512);
    IOReturn r = command(count > 1 ? 18 : 17, arg, RSP_R1 | CM_DATA, xm);
    if (r) return r;
    for (uint32_t b = 0; b < count; b++) {
        if (!waitFlag(IS_RDRDY, 1000, &s)) {
            KLog("read of block %llu: no data (status 0x%08x)\n", block + b, s);
            w32(R_INTSTS, 0xffffffffu);
            hostReset(0x02 | 0x04);
            return kIOReturnIOError;
        }
        w32(R_INTSTS, IS_RDRDY);
        for (int i = 0; i < 128; i++) data[i] = r32(R_BUF);
        if (plain) memcpy(plain + (size_t)b * 512, data, 512);
        else if (buf->writeBytes(offset + (UInt64)b * 512, data, 512) != 512) return kIOReturnUnderrun;
    }
    if (!waitFlag(IS_XFER, 1000, &s)) {
        KLog("read at block %llu: no transfer-complete (status 0x%08x)\n", block, s);
        w32(R_INTSTS, 0xffffffffu);
        hostReset(0x02 | 0x04);
        return kIOReturnIOError;
    }
    w32(R_INTSTS, 0xffffffffu);
    return kIOReturnSuccess;
}

/* SDMA read of up to DMA_CHUNK blocks into the bounce buffer (the controller writes memory itself) */
IOReturn YogaSDHC::readDMA(UInt64 block, uint32_t count)
{
    uint32_t s;
    if (!mDMAReady || count == 0 || count > DMA_CHUNK) return kIOReturnBadArgument;
    w8(R_HOSTCTL, (uint8_t)(r8(R_HOSTCTL) & ~0x18));            /* DMA select: SDMA */
    w16(R_BLKSIZE, (uint16_t)(0x7000 | 512));                   /* 512 KB SDMA boundary, 512-byte blocks */
    w16(R_BLKCNT, (uint16_t)count);
    w32(R_SDMA, mBounceIO);
    uint16_t xm = XM_DMA | XM_READ | (count > 1 ? (XM_MULTI | XM_BLKCNT | XM_ACMD12) : 0);
    uint32_t arg = mCCS ? (uint32_t)block : (uint32_t)(block * 512);
    IOReturn r = command(count > 1 ? 18 : 17, arg, RSP_R1 | CM_DATA, xm);
    if (r) return r;
    for (int guard = 0; ; guard++) {
        if (!waitFlag(IS_XFER | IS_DMA, 2000, &s)) {
            if (mLogged < 12) { mLogged++; KLog("DMA read at block %llu (%u blocks) failed, status 0x%08x, address now 0x%08x\n", block, count, s, r32(R_SDMA)); }
            w32(R_INTSTS, 0xffffffffu);
            hostReset(0x02 | 0x04);
            return kIOReturnIOError;
        }
        if (s & IS_XFER) break;
        w32(R_INTSTS, IS_DMA);                                   /* boundary reached (not expected): continue */
        w32(R_SDMA, r32(R_SDMA));
        if (guard > 8) { w32(R_INTSTS, 0xffffffffu); hostReset(0x02 | 0x04); return kIOReturnIOError; }
    }
    w32(R_INTSTS, 0xffffffffu);
    if (mDMA) mDMA->synchronize(kIODirectionIn);
    return kIOReturnSuccess;
}

/* SDMA write of up to DMA_CHUNK blocks from the bounce buffer; CMD24/25 (+ auto CMD12), then CMD13 to read the
 * card's error bits for this write (they are reported on the NEXT response) */
IOReturn YogaSDHC::writeDMA(UInt64 block, uint32_t count)
{
    uint32_t s;
    if (!mDMAReady || !mWritable || count == 0 || count > DMA_CHUNK) return kIOReturnNotWritable;
    if (mDMA) mDMA->synchronize(kIODirectionOut);
    w8(R_HOSTCTL, (uint8_t)(r8(R_HOSTCTL) & ~0x18));
    w16(R_BLKSIZE, (uint16_t)(0x7000 | 512));
    w16(R_BLKCNT, (uint16_t)count);
    w32(R_SDMA, mBounceIO);
    uint16_t xm = XM_DMA | (count > 1 ? (XM_MULTI | XM_BLKCNT | XM_ACMD12) : 0);
    uint32_t arg = mCCS ? (uint32_t)block : (uint32_t)(block * 512);
    IOReturn r = command(count > 1 ? 25 : 24, arg, RSP_R1 | CM_DATA, xm);
    if (r) return r;
    if (mResp[0] & 0xFDF80000u) KLog("write at block %llu: card reported 0x%08x before data\n", block, mResp[0]);
    for (int guard = 0; ; guard++) {
        if (!waitFlag(IS_XFER | IS_DMA, 10000, &s)) {
            if (mLogged < 12) { mLogged++; KLog("DMA write at block %llu (%u blocks) failed, status 0x%08x, address now 0x%08x\n", block, count, s, r32(R_SDMA)); }
            w32(R_INTSTS, 0xffffffffu);
            hostReset(0x02 | 0x04);
            command(12, 0, RSP_R1B);                               /* make sure the card leaves receive state */
            mWriteErrors++;
            return kIOReturnIOError;
        }
        if (s & IS_XFER) break;
        w32(R_INTSTS, IS_DMA);
        w32(R_SDMA, r32(R_SDMA));
        if (guard > 8) { w32(R_INTSTS, 0xffffffffu); hostReset(0x02 | 0x04); command(12, 0, RSP_R1B); mWriteErrors++; return kIOReturnIOError; }
    }
    w32(R_INTSTS, 0xffffffffu);
    /* wait until the card has finished programming, then check its error bits */
    for (int i = 0; i < 2000; i++) {
        if (command(13, mRCA << 16, RSP_R1)) { mWriteErrors++; return kIOReturnIOError; }
        if (mResp[0] & 0xFDF80000u) {
            KLog("write at block %llu (%u blocks): card error bits 0x%08x\n", block, count, mResp[0]);
            mWriteErrors++;
            return kIOReturnIOError;
        }
        uint32_t st = (mResp[0] >> 9) & 0xf;
        if (st == 4 && (mResp[0] & (1u << 8))) return kIOReturnSuccess;    /* tran + READY_FOR_DATA */
        IODelay(i < 50 ? 20 : 500);
    }
    KLog("write at block %llu: card still busy after the write\n", block);
    mWriteErrors++;
    return kIOReturnTimeout;
}

IOReturn YogaSDHC::readChunk(IOMemoryDescriptor *buf, UInt64 offset, UInt64 block, uint32_t count)
{
    if (buf->getDirection() == kIODirectionOut) {
        if (!mWritable) return kIOReturnNotWritable;
        if (buf->readBytes(offset, mBounceVA, (IOByteCount)count * 512) != (IOByteCount)count * 512) return kIOReturnUnderrun;
        return writeDMA(block, count);
    }
    if (!mUseDMA) return readPIO(block, count, buf, offset, nullptr);
    IOReturn r = readDMA(block, count);
    if (r) return r;
    if (buf->writeBytes(offset, mBounceVA, (IOByteCount)count * 512) != (IOByteCount)count * 512) return kIOReturnUnderrun;
    return kIOReturnSuccess;
}

void YogaSDHC::dmaSetup()
{
    if (!(mCaps & (1u << 22))) { KLog("controller has no SDMA: PIO only\n"); return; }
    mBounce = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                  kIODirectionInOut | kIOMemoryPhysicallyContiguous, DMA_BYTES, 0x00000000FFFC0000ULL);
    if (!mBounce) { KLog("no DMA buffer: PIO only\n"); return; }
    mBounceVA = (uint8_t *)mBounce->getBytesNoCopy();
    mDMA = IODMACommand::withSpecification(kIODMACommandOutputHost32, 32, DMA_BYTES, IODMACommand::kMapped, DMA_BYTES, 1);
    if (!mBounceVA || !mDMA || mDMA->setMemoryDescriptor(mBounce, true) != kIOReturnSuccess) { KLog("DMA set-up failed: PIO only\n"); dmaRelease(); return; }
    IODMACommand::Segment32 seg[2];
    UInt64 off = 0;
    UInt32 n = 2;
    if (mDMA->gen32IOVMSegments(&off, seg, &n) != kIOReturnSuccess || n != 1 || seg[0].fLength != DMA_BYTES ||
        ((seg[0].fIOVMAddr & 0x7FFFFu) + DMA_BYTES) > 0x80000u) {
        KLog("DMA buffer not usable (%u segments, address 0x%08x): PIO only\n", (unsigned)n, n ? (unsigned)seg[0].fIOVMAddr : 0u);
        dmaRelease();
        return;
    }
    mBounceIO = seg[0].fIOVMAddr;
    mPci->setBusMasterEnable(true);
    mDMAReady = true;
}

void YogaSDHC::dmaRelease()
{
    mDMAReady = mUseDMA = false;
    if (mDMA) { mDMA->clearMemoryDescriptor(true); OSSafeReleaseNULL(mDMA); }
    OSSafeReleaseNULL(mBounce);
    mBounceVA = nullptr;
}

/* compare DMA against PIO at a few places on the card before trusting DMA */
bool YogaSDHC::dmaSelfTest()
{
    if (!mDMAReady) return false;
    uint8_t *ref = (uint8_t *)IOMalloc(MAX_CHUNK * 512);
    if (!ref) return false;
    UInt64 where[3] = { 0, mBlocks / 2, mBlocks > 4096 ? mBlocks - 4096 : 0 };
    uint32_t cnt[3] = { MAX_CHUNK, 1, 37 };
    bool ok = true;
    for (int t = 0; t < 3 && ok; t++) {
        memset(mBounceVA, 0xA5, DMA_BYTES);
        if (readPIO(where[t], cnt[t], nullptr, 0, ref) || readDMA(where[t], cnt[t])) { KLog("DMA test %d: read failed\n", t); ok = false; break; }
        if (memcmp(ref, mBounceVA, (size_t)cnt[t] * 512)) { KLog("DMA test %d: data differs from PIO\n", t); ok = false; break; }
        for (uint32_t i = cnt[t] * 512; i < cnt[t] * 512 + 64; i++)
            if (mBounceVA[i] != 0xA5) { KLog("DMA test %d: wrote past the end\n", t); ok = false; break; }
    }
    IOFree(ref, MAX_CHUNK * 512);
    KLog("DMA self-test %s\n", ok ? "passed: using DMA" : "FAILED: using PIO (slow but safe)");
    return ok;
}

IOReturn YogaSDHC::gatedRead(OSObject *owner, void *a0, void *a1, void *a2, void *a3)
{
    YogaSDHC *self = (YogaSDHC *)owner;
    IOMemoryDescriptor *buf = (IOMemoryDescriptor *)a0;
    UInt64 block = *(UInt64 *)a1, nblks = *(UInt64 *)a2, *done = (UInt64 *)a3;
    *done = 0;
    if (!self->mCardOK) return kIOReturnNoMedia;
    if (block + nblks > self->mBlocks) return kIOReturnBadArgument;
    UInt64 off = 0;
    while (nblks) {
        uint32_t lim = self->mUseDMA ? DMA_CHUNK : MAX_CHUNK;
        uint32_t n = nblks > lim ? lim : (uint32_t)nblks;
        IOReturn r = self->readChunk(buf, off, block, n);
        if (r) {
            r = self->readChunk(buf, off, block, n);             /* one retry */
            if (r) { self->mFailCount++; return r; }
        }
        off += (UInt64)n * 512; block += n; nblks -= n; *done += (UInt64)n * 512;
    }
    return kIOReturnSuccess;
}

IOReturn YogaSDHC::readBlocks(IOMemoryDescriptor *buf, UInt64 block, UInt64 nblks, UInt64 *done)
{
    if (!mGate) return kIOReturnNotReady;
    return mGate->runAction(gatedRead, buf, &block, &nblks, done);
}

void YogaSDHC::cardAdd()
{
    YogaSDCard *card = OSTypeAlloc(YogaSDCard);
    if (!card || !card->init(this, mBlocks, mName) || !card->attach(this)) {
        KLog("could not create the disk object\n");
        OSSafeReleaseNULL(card);
        return;
    }
    card->registerService();
    mCard = card;
}

void YogaSDHC::cardRemove()
{
    mCardOK = false;
    if (mCard) {
        KLog("card removed\n");
        mCard->terminate();
        mCard->release();
        mCard = nullptr;
    }
    powerOff();
}

void YogaSDHC::poll()
{
    if (mStopping) return;
    uint32_t ps = r32(R_PRESENT);
    if (ps == 0xffffffffu) { mTimer->setTimeoutMS(1000); return; }
    bool present = (ps & PS_CARD) && (ps & PS_STABLE);
    if (present && !mCard && mFailCount < 3) {
        KLog("card inserted (write-protect switch: %s)\n", (ps & PS_WP) ? "off" : "on");
        if (cardInit() == kIOReturnSuccess) {
            mFailCount = 0;
            mUseDMA = dmaSelfTest();
            mWriteErrors = 0;
            mWritable = mUseDMA && (ps & PS_WP) && !mCsdWP && !mNoWrite;
            KLog("writes %s\n", mWritable ? "ON" :
                 !mUseDMA ? "off (DMA not in use)" : !(ps & PS_WP) ? "off (card's lock switch is on)" :
                 mCsdWP ? "off (card is write-protected inside)" : "off (boot argument -yogasdro)");
            setProperty("YogaSDHC-transfer", mUseDMA ? "DMA" : "PIO");
            setProperty("YogaSDHC-writes", mWritable ? "on" : "off");
            cardAdd();
        }
        else { mFailCount++; powerOff(); KLog("card set-up failed (%u)\n", mFailCount); }
    } else if (!present && (mCard || mFailCount)) {
        cardRemove();
        mFailCount = 0;
    }
    mTimer->setTimeoutMS(1000);
}

void YogaSDHC::timerFired(OSObject *owner, IOTimerEventSource *)
{
    ((YogaSDHC *)owner)->poll();
}

bool YogaSDHC::start(IOService *provider)
{
    if (!IOService::start(provider)) return false;
    int off = 0;
    if (PE_parse_boot_argn("-yogasdoff", &off, sizeof(off))) { KLog("off (boot argument)\n"); return false; }
    mPci = OSDynamicCast(IOPCIDevice, provider);
    if (!mPci) return false;
    mPci->retain();
    mPci->setMemoryEnable(true);
    /* D0 if the firmware left it in a low-power state */
    IOByteCount pm = 0;
    if (mPci->extendedFindPCICapability(kIOPCIPowerManagementCapability, &pm) && pm) {
        uint16_t pmcsr = mPci->configRead16((IOByteCount)(pm + 4));
        if (pmcsr & 3) { mPci->configWrite16((IOByteCount)(pm + 4), (UInt16)(pmcsr & ~3)); IOSleep(10); }
    }
    mMap = mPci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
    if (!mMap || mMap->getLength() < 0x200) { KLog("cannot map the controller\n"); goto fail; }
    mRegs = (volatile uint8_t *)mMap->getVirtualAddress();
    mVersion = r16(R_VERSION);
    mCaps = r32(R_CAPS);
    if (mCaps == 0xffffffffu) { KLog("controller not readable\n"); goto fail; }
    KLog("capabilities before set-up 0x%08x\n", mCaps);
    chipInit();
    IOSleep(1);
    mCaps = r32(R_CAPS);                       /* re-read: the PLL setting changes the base clock it reports */
    mBaseHz = ((mCaps >> 8) & 0xff) * 1000000u;
    if (!mBaseHz) mBaseHz = 200000000u;
    KLog("O2 Micro 1217:8621, SDHCI spec %u, caps 0x%08x, base clock %u MHz, vendor 0x%08x\n",
         (mVersion & 0xff) + 1, mCaps, mBaseHz / 1000000, r32(O2_VENDOR));
    hostInit();
    if (PE_parse_boot_argn("-yogasdro", &off, sizeof(off))) { mNoWrite = true; KLog("read-only (boot argument)\n"); }
    if (PE_parse_boot_argn("-yogasdpio", &off, sizeof(off))) KLog("DMA off (boot argument)\n");
    else dmaSetup();
    {
        char line[160];
        snprintf(line, sizeof(line), "SDHCI v%u, caps 0x%08x, base %u MHz, stage 2, DMA reads and writes", (mVersion & 0xff) + 1, mCaps, mBaseHz / 1000000);
        setProperty("YogaSDHC", line);
    }

    mWL = IOWorkLoop::workLoop();
    if (!mWL) goto fail;
    mGate = IOCommandGate::commandGate(this);
    mTimer = IOTimerEventSource::timerEventSource(this, timerFired);
    if (!mGate || !mTimer || mWL->addEventSource(mGate) || mWL->addEventSource(mTimer)) goto fail;
    registerService();
    mTimer->setTimeoutMS(500);
    return true;
fail:
    stop(provider);
    return false;
}

void YogaSDHC::stop(IOService *provider)
{
    mStopping = true;
    if (mTimer) { mTimer->cancelTimeout(); if (mWL) mWL->removeEventSource(mTimer); OSSafeReleaseNULL(mTimer); }
    if (mGate && mWL) mWL->removeEventSource(mGate);
    OSSafeReleaseNULL(mGate);
    if (mCard) { mCard->terminate(); OSSafeReleaseNULL(mCard); }
    if (mRegs) powerOff();
    dmaRelease();
    OSSafeReleaseNULL(mWL);
    OSSafeReleaseNULL(mMap);
    mRegs = nullptr;
    OSSafeReleaseNULL(mPci);
    IOService::stop(provider);
}

void YogaSDHC::free()
{
    OSSafeReleaseNULL(mTimer);
    OSSafeReleaseNULL(mGate);
    OSSafeReleaseNULL(mWL);
    OSSafeReleaseNULL(mMap);
    OSSafeReleaseNULL(mCard);
    dmaRelease();
    OSSafeReleaseNULL(mPci);
    IOService::free();
}

/* ------------------------------------------------------------------ disk */

bool YogaSDCard::init(YogaSDHC *host, UInt64 blocks, const char *name)
{
    if (!IOBlockStorageDevice::init(nullptr)) return false;
    mHost = host; mBlocks = blocks;
    strlcpy(mName, name, sizeof(mName));
    setProperty(kIOBlockStorageDeviceTypeKey, kIOBlockStorageDeviceTypeGeneric);
    OSDictionary *pc = OSDictionary::withCapacity(2);
    if (pc) {
        OSString *t = OSString::withCString("Secure Digital"), *l = OSString::withCString(kIOPropertyInternalKey);
        if (t) { pc->setObject(kIOPropertyPhysicalInterconnectTypeKey, t); t->release(); }
        if (l) { pc->setObject(kIOPropertyPhysicalInterconnectLocationKey, l); l->release(); }
        setProperty(kIOPropertyProtocolCharacteristicsKey, pc);
        pc->release();
    }
    return true;
}

bool YogaSDCard::attach(IOService *provider)
{
    return IOBlockStorageDevice::attach(provider);
}

IOReturn YogaSDCard::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                                      IOStorageAttributes *attributes, IOStorageCompletion *completion)
{
    (void)attributes;
    if (buffer->getDirection() != kIODirectionIn && !mHost->writable()) {
        IOStorage::complete(completion, kIOReturnNotWritable, 0);
        return kIOReturnSuccess;
    }
    UInt64 done = 0;
    IOReturn r = mHost->readBlocks(buffer, block, nblks, &done);
    IOStorage::complete(completion, r, done);
    return kIOReturnSuccess;
}
