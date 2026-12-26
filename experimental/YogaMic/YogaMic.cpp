/*
 * YogaMic - the built-in microphones of the Lenovo Yoga 7 2-in-1 14AKP10: PDM microphones on AMD's audio
 * coprocessor, PCI 1022:15e2 revision 0x71 (ACP 7.1), subsystem 17aa:38c4.
 *
 * The device appears as "Built-in Microphone": 2 channels, 48 kHz. The controller writes 32-bit samples into a
 * 32 KB ring; this driver polls its byte counter (no interrupts) and gives CoreAudio the time of each wrap.
 * The controller is powered up only while something records; at rest it is reset, as Linux leaves it.
 *
 * Before the device is offered, start() checks: the exact PCI device, that the registers answer, that the
 * firmware's pin configuration gives pins to PDM microphones, and that a trial recording of 100 ms moves the
 * counter at the right speed. If any of that fails the driver leaves and the Mac is as without it.
 *
 * ioreg -r -c YogaMicDevice shows what it found (properties YogaMic...). Off with the boot argument -yogamicoff.
 * The hardware sequence is in yogamic_core.h. Written 2026-12-26. SPDX-License-Identifier: MIT
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODMACommand.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/audio/IOAudioDevice.h>
#include <IOKit/audio/IOAudioEngine.h>
#include <IOKit/audio/IOAudioStream.h>
#include <IOKit/audio/IOAudioLevelControl.h>
#include <IOKit/audio/IOAudioDefines.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include "yogamic_core.h"

#define KLog(fmt, x...) IOLog("YogaMic: " fmt, ##x)

using namespace yogamic;

enum { kPollMs = 10, kInputOffset = 512, kDefaultGainDb = 20, kMaxRestarts = 3 };

static uint64_t nowNs()
{
    AbsoluteTime t;
    uint64_t ns;
    clock_get_uptime(&t);
    absolutetime_to_nanoseconds(t, &ns);
    return ns;
}

class YogaMicDevice : public IOAudioDevice {
    OSDeclareDefaultStructors(YogaMicDevice)
public:
    bool initHardware(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

    bool     captureOn(Clock *clock);
    void     captureOff(bool powered = true);
    uint64_t counter() { return byteCount(mIo); }
    int32_t *ring() const { return mRing; }

private:
    IOPCIDevice  *mPci = nullptr;
    IOMemoryMap  *mMap = nullptr;
    volatile uint8_t *mRegs = nullptr;
    IOBufferMemoryDescriptor *mBuf = nullptr;
    IODMACommand *mDMA = nullptr;
    int32_t      *mRing = nullptr;
    uint64_t      mPages[kPages] = {};
    Io            mIo = {};

    static uint32_t rd(void *c, uint32_t o) { return *(volatile uint32_t *)(((YogaMicDevice *)c)->mRegs + o); }
    static void wr(void *c, uint32_t o, uint32_t v) { *(volatile uint32_t *)(((YogaMicDevice *)c)->mRegs + o) = v; }
    static void delayUs(void *, uint32_t us) { if (us >= 1000) IOSleep(us / 1000); else IODelay(us); }

    bool setUp();
    bool ringSetUp();
    bool trial();
    void release();
};

class YogaMicEngine : public IOAudioEngine {
    OSDeclareDefaultStructors(YogaMicEngine)
public:
    bool initWithDevice(YogaMicDevice *dev);
    bool initHardware(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn performAudioEngineStart() override;
    IOReturn performAudioEngineStop() override;
    UInt32   getCurrentSampleFrame() override;
    IOReturn performFormatChange(IOAudioStream *stream, const IOAudioStreamFormat *format, const IOAudioSampleRate *rate) override;
    IOReturn convertInputSamples(const void *sampleBuf, void *destBuf, UInt32 firstSampleFrame, UInt32 numSampleFrames,
                                 const IOAudioStreamFormat *format, IOAudioStream *stream) override;

private:
    YogaMicDevice      *mDev = nullptr;                /* not retained: the device owns its engines */
    IOTimerEventSource *mTimer = nullptr;
    Clock               mClock;
    Converter           mConv;
    uint32_t            mGain = kGain[kDefaultGainDb];
    uint32_t            mRestarts = 0;
    bool                mRunning = false;
    bool                mGaveUp = false;

    void poll();
    void stamp(uint64_t ns, bool wrap);
    static void timerFired(OSObject *owner, IOTimerEventSource *) { ((YogaMicEngine *)owner)->poll(); }
    static IOReturn gainChanged(OSObject *target, IOAudioControl *control, SInt32 oldValue, SInt32 newValue);
};

OSDefineMetaClassAndStructors(YogaMicDevice, IOAudioDevice)
OSDefineMetaClassAndStructors(YogaMicEngine, IOAudioEngine)

/* ------------------------------------------------------------------ device */

bool YogaMicDevice::ringSetUp()
{
    /* contiguous, below 4 GB; the controller writes only here (it gets a table of these eight pages) */
    mBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        kIODirectionInOut | kIOMemoryPhysicallyContiguous, kRingBytes, 0xfffff000ull);
    if (!mBuf) return false;
    mRing = (int32_t *)mBuf->getBytesNoCopy();
    bzero(mRing, kRingBytes);
    mDMA = IODMACommand::withSpecification(kIODMACommandOutputHost64, 32, 0, IODMACommand::kMapped, 0, kPage);
    if (!mDMA || mDMA->setMemoryDescriptor(mBuf) != kIOReturnSuccess) return false;
    UInt64 off = 0;
    for (uint32_t i = 0; i < kPages; ) {
        IODMACommand::Segment64 seg;
        UInt32 n = 1;
        if (mDMA->gen64IOVMSegments(&off, &seg, &n) != kIOReturnSuccess || n != 1) return false;
        if (!seg.fLength || (seg.fIOVMAddr & (kPage - 1)) || (seg.fLength & (kPage - 1))) return false;
        for (UInt64 p = 0; p < seg.fLength && i < kPages; p += kPage) mPages[i++] = seg.fIOVMAddr + p;
    }
    return true;
}

bool YogaMicDevice::captureOn(Clock *clock)
{
    uint64_t base = 0;
    mPci->setMemoryEnable(true);
    int r = powerUp(mIo);
    if (r == kOk) {
        bzero(mRing, kRingBytes);
        mPci->setBusMasterEnable(true);
        r = startCapture(mIo, mPages, &base);
    }
    if (r != kOk) {
        KLog("cannot record: %s (power 0x%x)\n", resultName(r), rd(this, PGFSM_STATUS));
        captureOff(r != kPowerTimeout && r != kGone);
        return false;
    }
    clock->begin(base, nowNs());
    return true;
}

/* powered = false: the power never came up or the device is gone, so its other registers are left alone (as Linux does) */
void YogaMicDevice::captureOff(bool powered)
{
    int r = powered ? stopCapture(mIo) : kOk, q = powered ? powerDown(mIo) : kOk;
    mPci->setBusMasterEnable(false);                   /* whatever happened above, nothing is written to memory now */
    if (r || q) KLog("stopping: %s, %s\n", resultName(r), resultName(q));
}

/* 100 ms of recording: the counter has to move at 48000 frames a second (allowing for start-up and coarse steps) */
bool YogaMicDevice::trial()
{
    Clock clock;
    if (!captureOn(&clock)) return false;
    IOSleep(100);
    uint64_t bytes = counter() - clock.base, ms = (nowNs() - clock.lastNs) / 1000000;
    uint32_t err = rd(this, ERROR_STATUS), nonzero = 0;
    captureOff();
    for (uint32_t i = 0; i < kRingFrames * 2; i++) if (mRing[i]) nonzero++;
    uint64_t want = ms * kRate / 1000 * kFrameBytes;
    setProperty("YogaMicTrialBytes", bytes, 64);
    setProperty("YogaMicTrialExpected", want, 64);
    setProperty("YogaMicTrialNonZero", nonzero, 32);
    KLog("trial: %llu bytes in %llu ms (expected about %llu), %u of %u samples not zero, error 0x%x\n",
         bytes, ms, want, nonzero, kRingFrames * 2, err);
    return bytes >= want / 3 && bytes <= want + want / 4;
}

bool YogaMicDevice::setUp()
{
    if ((mPci->configRead32(kIOPCIConfigVendorID) != 0x15e21022u) || mPci->configRead8(kIOPCIConfigRevisionID) != 0x71) {
        KLog("not the audio coprocessor this driver was written for\n");
        return false;
    }
    mPci->setMemoryEnable(true);
    IOByteCount pm = 0;
    if (mPci->extendedFindPCICapability(kIOPCIPowerManagementCapability, &pm) && pm) {
        uint16_t pmcsr = mPci->configRead16((IOByteCount)(pm + 4));
        if (pmcsr & 3) { mPci->configWrite16((IOByteCount)(pm + 4), (UInt16)(pmcsr & ~3)); IOSleep(10); }
    }
    mMap = mPci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
    if (!mMap || mMap->getLength() < SCRATCH_REG_0 + kPages * 8) { KLog("cannot map the registers\n"); return false; }
    mRegs = (volatile uint8_t *)mMap->getVirtualAddress();
    mIo = { this, rd, wr, delayUs };

    int r = powerUp(mIo);
    uint32_t pins = r == kOk ? rd(this, PIN_CONFIG) : 0;
    if (r != kGone && r != kPowerTimeout) powerDown(mIo);
    if (r != kOk) { KLog("power-up: %s\n", resultName(r)); return false; }
    setProperty("YogaMicPinConfig", pins, 32);
    if (!pinsArePdm(pins)) { KLog("pin configuration %u has no PDM microphones\n", pins); return false; }
    KLog("ACP revision 0x71, pin configuration %u\n", pins);
    if (!ringSetUp()) { KLog("no memory for the ring\n"); return false; }
    return trial();
}

bool YogaMicDevice::initHardware(IOService *provider)
{
    int off = 0;
    if (PE_parse_boot_argn("-yogamicoff", &off, sizeof(off))) { KLog("off (boot argument)\n"); return false; }
    mPci = OSDynamicCast(IOPCIDevice, provider);
    if (!mPci || !IOAudioDevice::initHardware(provider)) { mPci = nullptr; return false; }
    mPci->retain();
    if (!setUp()) { release(); return false; }

    setDeviceName("Built-in Microphone");
    setDeviceShortName("Microphone");
    setManufacturerName("AMD");
    setDeviceModelName("YogaMic:15e2");
    setDeviceTransportType(kIOAudioDeviceTransportTypeBuiltIn);
    setDeviceCanBeDefault(kIOAudioDeviceCanBeDefaultInput);

    YogaMicEngine *e = OSTypeAlloc(YogaMicEngine);
    bool ok = e && e->initWithDevice(this) && activateAudioEngine(e) == kIOReturnSuccess;
    OSSafeReleaseNULL(e);
    if (!ok) { KLog("could not start the audio engine\n"); deactivateAllAudioEngines(); release(); return false; }
    KLog("ready\n");
    return true;
}

void YogaMicDevice::stop(IOService *provider)
{
    IOAudioDevice::stop(provider);                     /* stops the engine, and with it the DMA */
    release();
}

void YogaMicDevice::release()
{
    if (mPci) mPci->setBusMasterEnable(false);
    if (mDMA) mDMA->clearMemoryDescriptor();
    OSSafeReleaseNULL(mDMA);
    OSSafeReleaseNULL(mBuf);
    mRing = nullptr;
    OSSafeReleaseNULL(mMap);
    mRegs = nullptr;
    OSSafeReleaseNULL(mPci);
}

void YogaMicDevice::free()
{
    release();
    IOAudioDevice::free();
}

/* ------------------------------------------------------------------ engine */

bool YogaMicEngine::initWithDevice(YogaMicDevice *dev)
{
    if (!IOAudioEngine::init(nullptr)) return false;
    mDev = dev;
    return true;
}

bool YogaMicEngine::initHardware(IOService *provider)
{
    if (!IOAudioEngine::initHardware(provider)) return false;
    IOAudioSampleRate rate = { kRate, 0 };
    setDescription("Built-in Microphone");
    setSampleRate(&rate);
    setNumSampleFramesPerBuffer(kRingFrames);
    setInputSampleOffset(kInputOffset);                /* CoreAudio reads this far behind the counter */

    IOAudioStream *s = OSTypeAlloc(IOAudioStream);
    if (!s) return false;
    bool ok = s->initWithAudioEngine(this, kIOAudioStreamDirectionInput, 1, "Microphones");
    if (ok) {
        IOAudioStreamFormat f = { 2, kIOAudioStreamSampleFormatLinearPCM, kIOAudioStreamNumericRepresentationSignedInt, 32, 32,
                                  kIOAudioStreamAlignmentHighByte, kIOAudioStreamByteOrderLittleEndian, true, 0 };
        s->setSampleBuffer(mDev->ring(), kRingBytes);
        s->addAvailableFormat(&f, &rate, &rate);
        s->setFormat(&f, false);
        s->setTerminalType(INPUT_MICROPHONE);
        ok = addAudioStream(s) == kIOReturnSuccess;
    }
    s->release();
    if (!ok) return false;

    IOAudioLevelControl *g = IOAudioLevelControl::createVolumeControl(kDefaultGainDb, 0, kGainMaxDb, 0, kGainMaxDb << 16,
        kIOAudioControlChannelIDAll, kIOAudioControlChannelNameAll, 0, kIOAudioControlUsageInput);
    if (g) {
        g->setValueChangeHandler((IOAudioControl::IntValueChangeHandler)gainChanged, this);
        addDefaultAudioControl(g);
        g->release();
    }
    mTimer = IOTimerEventSource::timerEventSource(this, timerFired);
    return mTimer && getWorkLoop()->addEventSource(mTimer) == kIOReturnSuccess;
}

void YogaMicEngine::stop(IOService *provider)
{
    IOAudioEngine::stop(provider);
    if (mTimer) {
        mTimer->cancelTimeout();
        if (getWorkLoop()) getWorkLoop()->removeEventSource(mTimer);
        OSSafeReleaseNULL(mTimer);
    }
}

void YogaMicEngine::free()
{
    if (mTimer) {
        if (getWorkLoop()) getWorkLoop()->removeEventSource(mTimer);
        OSSafeReleaseNULL(mTimer);
    }
    IOAudioEngine::free();
}

IOReturn YogaMicEngine::gainChanged(OSObject *target, IOAudioControl *, SInt32, SInt32 v)
{
    YogaMicEngine *me = OSDynamicCast(YogaMicEngine, target);
    if (!me) return kIOReturnBadArgument;
    me->mGain = kGain[v < 0 ? 0 : v > kGainMaxDb ? (int)kGainMaxDb : (int)v];
    return kIOReturnSuccess;
}

void YogaMicEngine::stamp(uint64_t ns, bool wrap)
{
    AbsoluteTime t;
    nanoseconds_to_absolutetime(ns, &t);
    takeTimeStamp(wrap, &t);
}

IOReturn YogaMicEngine::performAudioEngineStart()
{
    if (!mTimer || !mDev->captureOn(&mClock)) return kIOReturnIOError;
    mConv.begin();
    mRestarts = 0;
    mGaveUp = false;
    mRunning = true;
    stamp(mClock.lastNs, false);
    mTimer->setTimeoutMS(kPollMs);
    return kIOReturnSuccess;
}

IOReturn YogaMicEngine::performAudioEngineStop()
{
    if (mTimer) mTimer->cancelTimeout();
    if (mRunning) {
        mRunning = false;
        mDev->captureOff();
    }
    /* what the last recording looked like, for diagnosis; also when poll() had to give up */
    mDev->setProperty("YogaMicPeakLeft", mConv.peak[0], 32);
    mDev->setProperty("YogaMicPeakRight", mConv.peak[1], 32);
    mDev->setProperty("YogaMicLoops", mClock.loops, 64);
    mDev->setProperty("YogaMicCounterStep", mClock.maxStep, 64);
    mDev->setProperty("YogaMicPeriodNs", (UInt64)mClock.periodNs, 64);
    mDev->setProperty("YogaMicRestarts", mRestarts, 32);
    mDev->setProperty("YogaMicGaveUp", mGaveUp ? 1 : 0, 32);
    return kIOReturnSuccess;                           /* always stopped: bus mastering is off */
}

void YogaMicEngine::poll()
{
    if (!mRunning) return;
    uint64_t stamps[8];
    uint64_t count = mDev->counter(), t = nowNs();
    unsigned n = mClock.update(count, t, stamps, 8);
    for (unsigned i = 0; i < n; i++) stamp(stamps[i], true);
    if (mClock.stalled(t)) {
        KLog("the recording stopped by itself\n");
        mDev->captureOff();
        if (mRestarts >= kMaxRestarts || !mDev->captureOn(&mClock)) { KLog("giving up on this recording\n"); mRunning = false; mGaveUp = true; return; }
        mRestarts++;
        stamp(mClock.lastNs, true);                    /* the ring starts over here */
    }
    mTimer->setTimeoutMS(kPollMs);
}

UInt32 YogaMicEngine::getCurrentSampleFrame()
{
    return mRunning ? (UInt32)(((mDev->counter() - mClock.base) % kRingBytes) / kFrameBytes) : 0;
}

IOReturn YogaMicEngine::performFormatChange(IOAudioStream *, const IOAudioStreamFormat *, const IOAudioSampleRate *rate)
{
    return !rate || rate->whole == kRate ? kIOReturnSuccess : kIOReturnUnsupported;
}

IOReturn YogaMicEngine::convertInputSamples(const void *sampleBuf, void *destBuf, UInt32 first, UInt32 frames,
                                            const IOAudioStreamFormat *, IOAudioStream *)
{
    if (first >= kRingFrames || frames > kRingFrames - first) return kIOReturnBadArgument;
    mConv.run((const int32_t *)sampleBuf, (float *)destBuf, first, frames, mGain);
    return kIOReturnSuccess;
}
