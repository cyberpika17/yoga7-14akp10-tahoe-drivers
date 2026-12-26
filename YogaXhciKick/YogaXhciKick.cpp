/*
 * YogaXhciKick.cpp - makes macOS see USB transfer completions on the AMD xHCI controllers of the
 * Lenovo Yoga 7 14AKP10 (Ryzen AI 7 350, "Krackan Point") without waiting up to 2 seconds.
 *
 * The problem (measured on this laptop, 2026-12-17):
 *   Apple's AppleUSBXHCIPCI gets one MSI vector per controller and spreads its work over several
 *   xHCI interrupters. These AMD controllers raise the MSI only for interrupter 0. Events that land
 *   on interrupter 1 or 2 (ordinary transfers) are therefore noticed only when interrupter 0 fires
 *   for some other reason - in practice the MFINDEX wrap every 2.048 s. Every request to the
 *   Bluetooth controller took 2.048 s; the interrupt counters showed ~0.5 interrupts/s at idle
 *   (exactly the wrap rate). Others found the same on Strix/Phoenix laptops.
 *
 * What this driver does:
 *   For each AMD xHCI controller it maps the controller's registers (read only) and asks Apple's own
 *   interrupt event source of that controller to run (IOFilterInterruptEventSource::signalInterrupt),
 *   exactly what the missing MSI would have done: every millisecond while USB is busy, every 20 ms
 *   when idle. "Busy" = an interrupt pending bit (IMAN.IP) of interrupters 1..7 is set, or Apple's
 *   driver moved one of their event ring dequeue pointers (ERDP) within the last 2 s.
 *   1.0.0 relied on IMAN.IP alone; on this laptop it is never seen set, so 1.0.0 ran on its 50 ms
 *   safety net only (Bluetooth audio choppy). It never writes to the controller and never
 *   touches Apple's rings.
 *
 * Boot arguments:
 *   -yogaxhcioff     driver does nothing (also off in a start from the rescue stick: -probefake)
 *   yogaxhcimode=1   kick every period without looking at IMAN (like other "kick" drivers)
 *   yogaxhcimode=2   only on IMAN.IP (no 50 ms safety net)
 * 1.4.0: records PCI/PCIe error state of the controller and of its bridge, and the controller's USBSTS
 * HSE/HCE bits, whenever they change ("YogaXhciKick-errors"; read only), to find out what the
 * controller's "system error" resets are.
 * 1.3.0: also publishes "YogaXhciKick-msi": the MSI and MSI-X capability registers, how many interrupt
 * specifiers macOS gave the controller, and the first MSI-X table entries (read only, for diagnosis).
 * 1.2.0: the busy period (default 1000 us) and the mode can be changed at run time by an administrator
 * through the service's properties "YogaXhciKick-activeUS" and "YogaXhciKick-mode" (for tests).
 *
 * Results are published on the PCI device as "YogaXhciKick-stats".
 *
 * Written for this laptop, 2026-12-17. SPDX-License-Identifier: MIT
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/IOUserClient.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>

#define KLog(fmt, x...) IOLog("YogaXhciKick: " fmt, ##x)

#define kActiveUS      1000u      /* poll period while there is USB activity */
#define kIdleUS        5000u      /* poll period when nothing happened for kActiveHoldMS */
#define kActiveHoldMS  2000u
#define kSafetyMS      20u        /* when idle, kick at least this often (mode 0) */
#define kStatsMS       5000u
#define kMaxIntr       8u

/* Gives access to IOWorkLoop's protected list of event sources (layout from the public header). */
class YogaWorkLoopPeek : public IOWorkLoop {
public:
    static IOEventSource *firstSource(IOWorkLoop *wl) { return static_cast<YogaWorkLoopPeek *>(wl)->eventChain; }
};

/* Same for IOEventSource's protected getNext(). */
class YogaEventSourcePeek : public IOEventSource {
public:
    static IOEventSource *next(IOEventSource *es) { return static_cast<YogaEventSourcePeek *>(es)->getNext(); }
};

class YogaXhciKick : public IOService {
    OSDeclareDefaultStructors(YogaXhciKick)

public:
    bool init(OSDictionary *dict = NULL) override;
    IOService *probe(IOService *provider, SInt32 *score) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn setPowerState(unsigned long state, IOService *device) override;
    IOReturn setProperties(OSObject *properties) override;

private:
    static void timerFired(OSObject *owner, IOTimerEventSource *sender);
    static IOReturn findAction(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3);
    static IOReturn kickAction(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3);

    void tick();
    bool attachApple();
    void releaseApple();
    bool mapRegisters();
    bool readLayout();
    void msiReport();
    void errSnapshot(char *buf, size_t len, uint32_t usbsts);
    void errCheck(uint32_t usbsts, bool force);
    void errPublish();
    static uint64_t nowMS();
    void kick();
    void publish();

    IOPCIDevice          *mPci;
    IOWorkLoop           *mWorkLoop;
    IOTimerEventSource   *mTimer;
    IOMemoryMap          *mMap;
    volatile uint8_t     *mRegs;
    uint64_t              mRegLen;
    uint32_t              mRtOff;
    uint32_t              mNumIntr;      /* interrupters we watch: 1 .. mNumIntr-1 */

    IOService            *mApple;        /* AppleUSBXHCIPCI (retained) */
    IOWorkLoop           *mAppleWL;      /* its work loop (retained) */
    IOFilterInterruptEventSource *mSrc;  /* its interrupt event source (retained) */

    uint32_t              mMode;
    uint32_t              mActiveUS;     /* poll period while busy; settable at run time (1.2.0) */
    bool                  mLayoutOK;
    bool                  mGaveUp;
    bool                  mPmStarted;
    bool                  mPowered;
    bool                  mStopping;
    uint64_t              mNowMS;        /* driver-local clock in ms, advanced by the timer */
    uint64_t              mLastHitMS;
    uint64_t              mLastKickMS;
    uint64_t              mLastStatsMS;
    uint64_t              mLastFindMS;

    /* statistics */
    uint64_t              mTicks, mHits[kMaxIntr], mSafety, mKicks, mBad, mNoMem, mFinds;
    uint32_t              mIman0[kMaxIntr];
    IOPCIDevice          *mBridge;
    IOByteCount           mPcieOff, mAerOff, mBrPcieOff, mBrAerOff;
    uint8_t               mCapLen;
    uint64_t              mLastErrMS, mErrChanges, mHseSeen;
    uint32_t              mLastUsbsts;
    char                  mErrLast[220];
    char                  mErrHist[6][240];
    unsigned              mErrHistN;
    uint32_t              mErdp[kMaxIntr];   /* last seen event ring dequeue pointers (low dword) */
    uint64_t              mMoves;            /* times Apple's driver had consumed events since the last look */
};

OSDefineMetaClassAndStructors(YogaXhciKick, IOService)

#define super IOService

static IOPMPowerState gPowerStates[2] = {
    { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 1, kIOPMPowerOn, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 }
};

bool YogaXhciKick::init(OSDictionary *dict)
{
    if (!super::init(dict))
        return false;
    mPci = NULL; mWorkLoop = NULL; mTimer = NULL; mMap = NULL; mRegs = NULL; mRegLen = 0;
    mRtOff = 0; mNumIntr = 0; mApple = NULL; mAppleWL = NULL; mSrc = NULL;
    mMode = 0; mActiveUS = kActiveUS; mLayoutOK = false; mGaveUp = false; mPmStarted = false; mPowered = true; mStopping = false;
    mNowMS = 0; mLastHitMS = 0; mLastKickMS = 0; mLastStatsMS = 0; mLastFindMS = 0;
    mTicks = mSafety = mKicks = mBad = mNoMem = mFinds = 0;
    for (unsigned i = 0; i < kMaxIntr; i++) { mHits[i] = 0; mIman0[i] = 0; mErdp[i] = 0; }
    mMoves = 0;
    mBridge = NULL; mPcieOff = mAerOff = mBrPcieOff = mBrAerOff = 0; mCapLen = 0;
    mLastErrMS = mErrChanges = mHseSeen = 0; mLastUsbsts = 0; mErrLast[0] = 0; mErrHistN = 0;
    return true;
}

IOService *YogaXhciKick::probe(IOService *provider, SInt32 *score)
{
    if (!super::probe(provider, score))
        return NULL;
    UInt32 flag = 0;
    // "-probefake" is only in the rescue stick's boot arguments: a start from the stick stays as it always was.
    if (PE_parse_boot_argn("-yogaxhcioff", &flag, sizeof(flag)) || PE_parse_boot_argn("-probefake", &flag, sizeof(flag)))
        return NULL;
    IOPCIDevice *pci = OSDynamicCast(IOPCIDevice, provider);
    if (!pci)
        return NULL;
    if (pci->configRead16(kIOPCIConfigVendorID) != 0x1022)
        return NULL;
    return this;
}

bool YogaXhciKick::mapRegisters()
{
    mMap = mPci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
    if (!mMap) {
        KLog("%s: cannot map the registers\n", mPci->getName());
        return false;
    }
    mRegs = (volatile uint8_t *)mMap->getVirtualAddress();
    mRegLen = mMap->getLength();
    if (!mRegs || mRegLen < 0x1000) {
        KLog("%s: register window too small (%llu)\n", mPci->getName(), (unsigned long long)mRegLen);
        return false;
    }
    return true;
}

/* Read the controller's layout; possible only while it is powered. */
bool YogaXhciKick::readLayout()
{
    uint16_t cmd = mPci->configRead16(kIOPCIConfigCommand);
    if (cmd == 0xffff || (cmd & 0x2) == 0)
        return false;
    uint32_t hcs1 = *(volatile uint32_t *)(mRegs + 0x04);
    uint32_t rts  = *(volatile uint32_t *)(mRegs + 0x18);
    if (hcs1 == 0xffffffffu || rts == 0xffffffffu || hcs1 == 0)
        return false;
    mRtOff = rts & ~0x1fu;
    uint32_t maxIntr = (hcs1 >> 8) & 0x7ff;
    mNumIntr = maxIntr > kMaxIntr ? kMaxIntr : maxIntr;
    if (mRtOff == 0 || (uint64_t)mRtOff + 0x20 + 0x20 * kMaxIntr > mRegLen || mNumIntr < 2) {
        KLog("%s: unexpected layout: rtoff 0x%x, %u interrupters, window %llu\n",
             mPci->getName(), mRtOff, maxIntr, (unsigned long long)mRegLen);
        mGaveUp = true;
        return false;
    }
    for (unsigned i = 0; i < mNumIntr; i++)
        mIman0[i] = *(volatile uint32_t *)(mRegs + mRtOff + 0x20 + 0x20 * i);
    KLog("%s: %u interrupters (watching 1..%u), IMAN now %08x %08x %08x %08x\n", mPci->getName(),
         maxIntr, mNumIntr - 1, mIman0[0], mIman0[1], mNumIntr > 2 ? mIman0[2] : 0, mNumIntr > 3 ? mIman0[3] : 0);
    msiReport();
    return true;
}

/* Diagnosis only: what interrupt set-up did macOS give this controller? Reads config space and the MSI-X
   table (if it lies in BAR0, which is mapped already); writes nothing to the device. */
void YogaXhciKick::msiReport()
{
    char line[600];
    int n = 0;
    IOByteCount moff = 0, xoff = 0;
    mPci->extendedFindPCICapability(0x05, &moff);
    mPci->extendedFindPCICapability(0x11, &xoff);
    uint16_t mctl = moff ? mPci->configRead16(moff + 2) : 0;
    uint16_t xctl = xoff ? mPci->configRead16(xoff + 2) : 0;
    uint32_t xtbl = xoff ? mPci->configRead32(xoff + 4) : 0;
    unsigned specs = 0;
    OSArray *a = OSDynamicCast(OSArray, mPci->getProperty("IOInterruptSpecifiers"));
    if (a)
        specs = a->getCount();
    n += snprintf(line + n, sizeof(line) - n,
                  "specifiers %u; MSI cap 0x%x ctl 0x%04x (enable %u, vectors %u of %u); MSI-X cap 0x%x ctl 0x%04x (enable %u, mask %u, table size %u) table BIR %u offset 0x%x",
                  specs, (unsigned)moff, mctl, mctl & 1, 1u << ((mctl >> 4) & 7), 1u << ((mctl >> 1) & 7),
                  (unsigned)xoff, xctl, (xctl >> 15) & 1, (xctl >> 14) & 1, (xctl & 0x7ff) + 1, xtbl & 7, xtbl & ~7u);
    if (xoff && (xtbl & 7) == 0) {
        uint64_t toff = xtbl & ~7u;
        unsigned cnt = (xctl & 0x7ff) + 1;
        if (cnt > 8)
            cnt = 8;
        for (unsigned i = 0; i < cnt && toff + 16 * (i + 1) <= mRegLen && n < (int)sizeof(line) - 48; i++) {
            volatile uint32_t *e = (volatile uint32_t *)(mRegs + toff + 16 * i);
            n += snprintf(line + n, sizeof(line) - n, "; e%u %08x/%04x %s", i, e[0], e[2] & 0xffff, (e[3] & 1) ? "masked" : "open");
        }
    }
    KLog("%s: %s\n", mPci->getName(), line);
    mPci->setProperty("YogaXhciKick-msi", line);
}

/* Read-only snapshot of the error state: controller PCI status, PCIe device status, AER uncorrectable and
   correctable status; the same for the bridge above it (plus its secondary status and root error status);
   and the controller's USBSTS. Nothing is cleared. */
void YogaXhciKick::errSnapshot(char *buf, size_t len, uint32_t usbsts)
{
    uint16_t st = mPci->configRead16(kIOPCIConfigStatus);
    uint16_t ds = mPcieOff ? mPci->configRead16(mPcieOff + 0x0a) : 0;
    uint32_t un = mAerOff ? mPci->configRead32(mAerOff + 0x04) : 0;
    uint32_t co = mAerOff ? mPci->configRead32(mAerOff + 0x10) : 0;
    uint16_t bst = 0, bsec = 0, bds = 0;
    uint32_t bun = 0, bco = 0, brs = 0;
    if (mBridge) {
        bst = mBridge->configRead16(kIOPCIConfigStatus);
        bsec = mBridge->configRead16((IOByteCount)0x1e);
        bds = mBrPcieOff ? mBridge->configRead16(mBrPcieOff + 0x0a) : 0;
        bun = mBrAerOff ? mBridge->configRead32(mBrAerOff + 0x04) : 0;
        bco = mBrAerOff ? mBridge->configRead32(mBrAerOff + 0x10) : 0;
        brs = mBrAerOff ? mBridge->configRead32(mBrAerOff + 0x30) : 0;
    }
    snprintf(buf, len, "st %04x ds %04x unc %08x cor %08x | bridge st %04x sec %04x ds %04x unc %08x cor %08x root %08x | usbsts %08x",
             st, ds, un, co, bst, bsec, bds, bun, bco, brs, usbsts);
}

void YogaXhciKick::errCheck(uint32_t usbsts, bool force)
{
    char now[220];
    errSnapshot(now, sizeof(now), usbsts & 0x1004);   /* only the HSE/HCE bits, so normal USBSTS changes are not noise */
    (void)force;                                      /* "force" only makes the check happen now */
    if (strncmp(now, mErrLast, sizeof(now)) == 0)
        return;
    strlcpy(mErrLast, now, sizeof(mErrLast));
    mErrChanges++;
    if (mErrHistN == 6) {
        for (unsigned i = 1; i < 6; i++)
            strlcpy(mErrHist[i - 1], mErrHist[i], sizeof(mErrHist[0]));
        mErrHistN = 5;
    }
    snprintf(mErrHist[mErrHistN++], sizeof(mErrHist[0]), "[%llu ms] %s", (unsigned long long)mNowMS, now);
    KLog("%s: error state %s\n", mPci->getName(), now);
    errPublish();
}

void YogaXhciKick::errPublish()
{
    char line[1600];
    int n = snprintf(line, sizeof(line), "changes %llu, HSE/HCE seen %llu", (unsigned long long)mErrChanges, (unsigned long long)mHseSeen);
    for (unsigned i = 0; i < mErrHistN && n < (int)sizeof(line) - 2; i++)
        n += snprintf(line + n, sizeof(line) - n, "; %s", mErrHist[i]);
    mPci->setProperty("YogaXhciKick-errors", line);
}

bool YogaXhciKick::start(IOService *provider)
{
    if (!super::start(provider))
        return false;
    mPci = OSDynamicCast(IOPCIDevice, provider);
    if (!mPci)
        return false;
    mPci->retain();

    UInt32 mode = 0;
    if (PE_parse_boot_argn("yogaxhcimode", &mode, sizeof(mode)) && mode <= 2)
        mMode = mode;

    if (!mapRegisters()) {
        mPci->setProperty("YogaXhciKick-stats", "not started: registers not mapped");
        goto fail;
    }
    mCapLen = *(volatile uint8_t *)mRegs;
    mPci->extendedFindPCICapability(kIOPCICapabilityIDPCIExpress, &mPcieOff);
    mPci->extendedFindPCICapability((UInt32)kIOPCIExpressCapabilityIDErrorReporting, &mAerOff);
    {
        IORegistryEntry *p = mPci->getParentEntry(gIOServicePlane);
        IORegistryEntry *pp = p ? p->getParentEntry(gIOServicePlane) : NULL;
        mBridge = OSDynamicCast(IOPCIDevice, pp);
        if (mBridge) {
            mBridge->retain();
            mBridge->extendedFindPCICapability(kIOPCICapabilityIDPCIExpress, &mBrPcieOff);
            mBridge->extendedFindPCICapability((UInt32)kIOPCIExpressCapabilityIDErrorReporting, &mBrAerOff);
        }
    }

    mWorkLoop = IOWorkLoop::workLoop();
    if (!mWorkLoop)
        goto fail;
    mTimer = IOTimerEventSource::timerEventSource(this, timerFired);
    if (!mTimer || mWorkLoop->addEventSource(mTimer) != kIOReturnSuccess)
        goto fail;

    PMinit();
    mPmStarted = true;
    registerPowerDriver(this, gPowerStates, 2);
    provider->joinPMtree(this);
    changePowerStateTo(1);

    KLog("%s: started, mode %u\n", mPci->getName(), mMode);
    mTimer->setTimeoutMS(100);
    registerService();
    return true;

fail:
    stop(provider);
    return false;
}

void YogaXhciKick::stop(IOService *provider)
{
    mStopping = true;
    if (mTimer) {
        mTimer->cancelTimeout();
        if (mWorkLoop)
            mWorkLoop->removeEventSource(mTimer);
        OSSafeReleaseNULL(mTimer);
    }
    releaseApple();
    OSSafeReleaseNULL(mWorkLoop);
    OSSafeReleaseNULL(mMap);
    mRegs = NULL;
    if (mPmStarted) {
        PMstop();
        mPmStarted = false;
    }
    OSSafeReleaseNULL(mBridge);
    OSSafeReleaseNULL(mPci);
    super::stop(provider);
}

void YogaXhciKick::free()
{
    OSSafeReleaseNULL(mTimer);
    OSSafeReleaseNULL(mWorkLoop);
    OSSafeReleaseNULL(mMap);
    OSSafeReleaseNULL(mSrc);
    OSSafeReleaseNULL(mAppleWL);
    OSSafeReleaseNULL(mApple);
    OSSafeReleaseNULL(mBridge);
    OSSafeReleaseNULL(mPci);
    super::free();
}

IOReturn YogaXhciKick::setPowerState(unsigned long state, IOService *device)
{
    /* Runs on the power management thread; the timer only reads mPowered. */
    mPowered = (state != 0);
    if (mPowered && mTimer && !mStopping)
        mTimer->setTimeoutMS(10);
    return IOPMAckImplied;
}

/*
 * Run-time settings for tests (1.2.0), administrators only:
 *   "YogaXhciKick-activeUS" = 100..20000   poll/kick period while USB is busy
 *   "YogaXhciKick-mode"     = 0, 1 or 2    as the boot argument yogaxhcimode
 */
IOReturn YogaXhciKick::setProperties(OSObject *properties)
{
    if (IOUserClient::clientHasPrivilege(current_task(), kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
        return kIOReturnNotPrivileged;
    OSDictionary *d = OSDynamicCast(OSDictionary, properties);
    if (!d)
        return kIOReturnBadArgument;
    OSNumber *a = OSDynamicCast(OSNumber, d->getObject("YogaXhciKick-activeUS"));
    OSNumber *m = OSDynamicCast(OSNumber, d->getObject("YogaXhciKick-mode"));
    if (!a && !m)
        return kIOReturnUnsupported;
    if (a) {
        uint32_t v = a->unsigned32BitValue();
        if (v < 100 || v > 20000)
            return kIOReturnBadArgument;
        mActiveUS = v;
    }
    if (m) {
        uint32_t v = m->unsigned32BitValue();
        if (v > 2)
            return kIOReturnBadArgument;
        mMode = v;
    }
    KLog("%s: now mode %u, active period %u us\n", mPci ? mPci->getName() : "?", mMode, mActiveUS);
    return kIOReturnSuccess;
}

void YogaXhciKick::releaseApple()
{
    OSSafeReleaseNULL(mSrc);
    OSSafeReleaseNULL(mAppleWL);
    OSSafeReleaseNULL(mApple);
}

/* Runs inside Apple's work loop gate: walk its event sources safely. */
IOReturn YogaXhciKick::findAction(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3)
{
    YogaXhciKick *self = (YogaXhciKick *)owner;
    IOWorkLoop *wl = (IOWorkLoop *)arg0;
    IOFilterInterruptEventSource **out = (IOFilterInterruptEventSource **)arg1;
    for (IOEventSource *es = YogaWorkLoopPeek::firstSource(wl); es; es = YogaEventSourcePeek::next(es)) {
        IOFilterInterruptEventSource *f = OSDynamicCast(IOFilterInterruptEventSource, es);
        if (f && f->getProvider() == self->mPci) {
            f->retain();
            *out = f;
            return kIOReturnSuccess;
        }
    }
    return kIOReturnNotFound;
}

bool YogaXhciKick::attachApple()
{
    IOService *apple = NULL;
    OSIterator *it = mPci->getClientIterator();
    if (it) {
        OSObject *o;
        while ((o = it->getNextObject())) {
            IOService *s = OSDynamicCast(IOService, o);
            if (s && s != this && (s->metaCast("AppleUSBXHCIPCI") || s->metaCast("AppleUSBXHCI")) && !s->isInactive()) {
                apple = s;
                break;
            }
        }
        if (apple)
            apple->retain();
        it->release();
    }
    if (!apple)
        return false;
    IOWorkLoop *wl = apple->getWorkLoop();
    if (!wl) {
        apple->release();
        return false;
    }
    wl->retain();
    IOFilterInterruptEventSource *src = NULL;
    IOReturn r = wl->runAction(findAction, this, wl, &src);
    if (r != kIOReturnSuccess || !src) {
        wl->release();
        apple->release();
        return false;
    }
    mApple = apple;
    mAppleWL = wl;
    mSrc = src;
    mFinds++;
    KLog("%s: found Apple's interrupt source (index %d)\n", mPci->getName(), src->getIntIndex());
    return true;
}

/* Runs inside Apple's work loop gate, so the source cannot be removed while we signal it. */
IOReturn YogaXhciKick::kickAction(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3)
{
    YogaXhciKick *self = (YogaXhciKick *)owner;
    if (self->mSrc && self->mSrc->getWorkLoop() == self->mAppleWL && self->mSrc->isEnabled()) {
        self->mSrc->signalInterrupt();
        self->mKicks++;
    }
    return kIOReturnSuccess;
}

void YogaXhciKick::kick()
{
    mLastKickMS = mNowMS;
    mAppleWL->runAction(kickAction, this);
}

uint64_t YogaXhciKick::nowMS()
{
    uint64_t t = 0, ns = 0;
    clock_get_uptime(&t);
    absolutetime_to_nanoseconds(t, &ns);
    return ns / 1000000ull;
}

void YogaXhciKick::timerFired(OSObject *owner, IOTimerEventSource *sender)
{
    ((YogaXhciKick *)owner)->tick();
}

void YogaXhciKick::tick()
{
    if (mStopping || !mTimer)
        return;
    mNowMS = nowMS();
    bool active = (mNowMS - mLastHitMS) < kActiveHoldMS;
    uint32_t periodUS = (active || mMode == 1) ? mActiveUS : kIdleUS;
    mTicks++;

    if (!mPowered) {
        mTimer->setTimeoutMS(100);
        return;
    }

    if (mGaveUp) {
        publish();
        return;                              /* timer not re-armed: this controller is left alone */
    }
    if (!mLayoutOK) {
        mLayoutOK = readLayout();
        if (!mLayoutOK) {
            mBad++;
            if ((mNowMS - mLastStatsMS) >= kStatsMS) { mLastStatsMS = mNowMS; publish(); }
            mTimer->setTimeoutMS(500);
            return;
        }
    }

    if (mApple && mApple->isInactive())
        releaseApple();
    if (!mSrc && (mNowMS - mLastFindMS) >= 1000) {
        mLastFindMS = mNowMS;
        attachApple();
    }

    if (mSrc) {
        /* memory decoding and bus mastering on? (as in the command register) */
        uint16_t cmd = mPci->configRead16(kIOPCIConfigCommand);
        if (cmd == 0xffff || (cmd & 0x6) != 0x6) {
            mNoMem++;
        } else {
            /* Activity: an interrupt pending bit, or Apple's driver having moved an event ring's
               dequeue pointer since the last look (it only does that when it found events). */
            bool hit = false, moved = false, bad = false;
            for (unsigned i = 1; i < mNumIntr; i++) {
                volatile uint8_t *ir = mRegs + mRtOff + 0x20 + 0x20 * i;
                uint32_t v = *(volatile uint32_t *)ir;
                uint32_t d = *(volatile uint32_t *)(ir + 0x18);
                if (v == 0xffffffffu || d == 0xffffffffu) { bad = true; break; }
                if (v & 1) { mHits[i]++; hit = true; }
                d &= ~0xfu;
                if (d != mErdp[i]) { mErdp[i] = d; moved = true; }
            }
            if (moved)
                mMoves++;
            if (bad) {
                mBad++;                      /* controller not readable (powering down): leave it alone */
            } else if (hit || moved || (active && mMode != 2)) {
                if (hit || moved)
                    mLastHitMS = mNowMS;
                kick();
            } else if (mMode == 1 || (mMode == 0 && (mNowMS - mLastKickMS) >= kSafetyMS)) {
                mSafety++;
                kick();
            }
        }
    }

    /* Error watch (read only): USBSTS every tick, PCI/PCIe error registers every 100 ms or at once when
       USBSTS shows Host System Error / Host Controller Error. */
    {
        uint32_t usbsts = *(volatile uint32_t *)(mRegs + mCapLen + 4);
        bool err = usbsts != 0xffffffffu && (usbsts & 0x1004);
        if (err && !(mLastUsbsts & 0x1004))
            mHseSeen++;
        if (usbsts != 0xffffffffu)
            mLastUsbsts = usbsts;
        if (err || (mNowMS - mLastErrMS) >= 100) {
            mLastErrMS = mNowMS;
            errCheck(usbsts, err);
        }
    }

    if ((mNowMS - mLastStatsMS) >= kStatsMS) {
        mLastStatsMS = mNowMS;
        publish();
    }
    mTimer->setTimeoutUS(periodUS);
}

void YogaXhciKick::publish()
{
    char line[320];
    snprintf(line, sizeof(line),
             "v1.4 mode %u; active %u us; apple %s; ticks %llu; ring moves %llu; hits i1 %llu i2 %llu i3 %llu others %llu; safety %llu; kicks %llu; unreadable %llu; decode off %llu; finds %llu; clock %llu ms",
             mMode, mActiveUS, mSrc ? (mLayoutOK ? "found" : "found, layout unknown") : "not found", (unsigned long long)mTicks, (unsigned long long)mMoves,
             (unsigned long long)mHits[1], (unsigned long long)mHits[2], (unsigned long long)mHits[3],
             (unsigned long long)(mHits[4] + mHits[5] + mHits[6] + mHits[7]),
             (unsigned long long)mSafety, (unsigned long long)mKicks, (unsigned long long)mBad,
             (unsigned long long)mNoMem, (unsigned long long)mFinds, (unsigned long long)mNowMS);
    if (mPci)
        mPci->setProperty("YogaXhciKick-stats", line);
}
