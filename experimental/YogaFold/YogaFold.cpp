// YogaFold.cpp - built-in keyboard and trackpad off while the laptop is folded (tablet, stand, tent).
// SPDX-License-Identifier: MIT
//
// The firmware knows the fold state: when it changes, the embedded controller raises _Q1B, which sends
// Notify(\_SB.WMIY, 0xD0), and \_SB.WMIY.WMAB returns the state (1 laptop, 2 tablet, 3 stand, 4 tent). That is the
// interface of Linux's lenovo-ymc driver. No sensor driver is involved, and this driver touches no hardware
// itself: it calls that one method, which only reads a byte.
//
// Off/on is done by the two input drivers, with the messages they have for it (VoodooPS2 2.3.7
// ApplePS2Keyboard::message, VoodooI2CHID VoodooI2CMultitouchHIDEventDriver::message). Only the trackpad's driver
// class is addressed, so the touchscreen (another class of the same kext), USB and Bluetooth devices keep working.
//
// Switched off with the boot argument -yogafoldoff. A restart always begins with the keyboard on.

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOMessage.h>
#include <IOKit/acpi/IOACPIPlatformDevice.h>
#include <pexpert/pexpert.h>

#include "yogafold_core.h"

#define YF_VERSION "1.0.0"
#define YFLOG(fmt, ...) IOLog("YogaFold: " fmt "\n", ##__VA_ARGS__)

enum {
    kModeEvent       = 0xD0,
    kMsgSetTouchpad  = iokit_vendor_specific_msg(100),      // bool *: true = on
    kMsgGetTouchpad  = iokit_vendor_specific_msg(101),
    kMsgSetKeyboard  = iokit_vendor_specific_msg(200),
    kMsgGetKeyboard  = iokit_vendor_specific_msg(201),
};

class YogaFold : public IOService {
    OSDeclareDefaultStructors(YogaFold)

public:
    virtual IOService *probe(IOService *provider, SInt32 *score) APPLE_KEXT_OVERRIDE;
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free() APPLE_KEXT_OVERRIDE;
    virtual IOReturn message(UInt32 type, IOService *provider, void *argument) APPLE_KEXT_OVERRIDE;

private:
    IOACPIPlatformDevice *fDevice;
    IOWorkLoop *fLoop;
    IOTimerEventSource *fTimer;
    IOCommandGate *fGate;
    yf::State fState;
    unsigned fShown;                // mode in the registry
    volatile SInt32 fEvents;        // reports from the firmware so far
    SInt32 fEventsSeen;             // of which the timer has taken note
    bool fRunning, fKeyboardOff, fTouchpadOff;

    static bool setInput(const char *driver, UInt32 get, UInt32 set, bool on);
    void tick(IOTimerEventSource *sender);
    IOReturn shutGated(void *, void *, void *, void *);
    void inputOff();
    void inputOn(const char *why);
    void releaseAll();
};

OSDefineMetaClassAndStructors(YogaFold, IOService)

IOService *YogaFold::probe(IOService *provider, SInt32 *score)
{
    UInt32 off = 0;
    if (PE_parse_boot_argn("-yogafoldoff", &off, sizeof(off)))
        return NULL;
    IOACPIPlatformDevice *dev = OSDynamicCast(IOACPIPlatformDevice, provider);
    if (!dev || !IOService::probe(provider, score))
        return NULL;
    OSObject *wdg = NULL;
    bool right = false;
    if (dev->validateObject("WMAB") == kIOReturnSuccess && dev->evaluateObject("_WDG", &wdg) == kIOReturnSuccess) {
        OSData *d = OSDynamicCast(OSData, wdg);
        right = d && yf::wdgIsYogaMode(static_cast<const unsigned char *>(d->getBytesNoCopy()), d->getLength());
    }
    OSSafeReleaseNULL(wdg);
    return right ? this : NULL;
}

bool YogaFold::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;
    yf::reset(fState);
    fShown = ~0u;
    fEvents = fEventsSeen = 0;
    fRunning = fKeyboardOff = fTouchpadOff = false;
    fDevice = OSDynamicCast(IOACPIPlatformDevice, provider);
    fLoop = IOWorkLoop::workLoop();         // an own thread: the firmware call may take its time
    fTimer = IOTimerEventSource::timerEventSource(this, OSMemberFunctionCast(IOTimerEventSource::Action, this, &YogaFold::tick));
    fGate = IOCommandGate::commandGate(this);
    if (!fDevice || !fLoop || !fTimer || !fGate || fLoop->addEventSource(fTimer) != kIOReturnSuccess ||
        fLoop->addEventSource(fGate) != kIOReturnSuccess) {
        YFLOG("could not start; keyboard and trackpad stay as they are");
        releaseAll();
        IOService::stop(provider);
        return false;
    }
    fRunning = true;
    setProperty("YogaFoldEvents", 0ULL, 32);
    setProperty("YogaFoldInputOff", kOSBooleanFalse);
    fTimer->setTimeoutMS(yf::kSettleMs);    // first look, so that a normal state is known before the first fold
    registerService();
    return true;
}

// Calls one input driver. Returns true if this changed its state.
bool YogaFold::setInput(const char *driver, UInt32 get, UInt32 set, bool on)
{
    OSDictionary *match = IOService::serviceMatching(driver);
    if (!match)
        return false;
    IOService *s = IOService::copyMatchingService(match);
    match->release();
    if (!s)
        return false;
    bool now = !on;
    s->message(get, NULL, &now);
    const bool change = (now != on);
    if (change) {
        now = on;
        s->message(set, NULL, &now);
        now = !on;
        s->message(get, NULL, &now);
    }
    s->release();
    return change && now == on;
}

void YogaFold::inputOff()
{
    // what is off already (the user's own doing) is not ours to switch on again later
    fKeyboardOff = setInput("ApplePS2Keyboard", kMsgGetKeyboard, kMsgSetKeyboard, false);
    fTouchpadOff = setInput("VoodooI2CPrecisionTouchpadHIDEventDriver", kMsgGetTouchpad, kMsgSetTouchpad, false);
    setProperty("YogaFoldInputOff", (fKeyboardOff || fTouchpadOff) ? kOSBooleanTrue : kOSBooleanFalse);
    YFLOG("%s: keyboard %s, trackpad %s", yf::name(fState.last), fKeyboardOff ? "off" : "left alone", fTouchpadOff ? "off" : "left alone");
}

void YogaFold::inputOn(const char *why)
{
    if (fKeyboardOff)
        setInput("ApplePS2Keyboard", kMsgGetKeyboard, kMsgSetKeyboard, true);
    if (fTouchpadOff)
        setInput("VoodooI2CPrecisionTouchpadHIDEventDriver", kMsgGetTouchpad, kMsgSetTouchpad, true);
    fKeyboardOff = fTouchpadOff = false;
    setProperty("YogaFoldInputOff", kOSBooleanFalse);
    YFLOG("%s: keyboard and trackpad on", why);
}

void YogaFold::tick(IOTimerEventSource *)
{
    if (!fRunning)
        return;
    const SInt32 events = fEvents;
    if (events != fEventsSeen) {
        fEventsSeen = events;
        yf::event(fState);
        setProperty("YogaFoldEvents", (UInt32)events, 32);
    }
    // WMAB(instance, method, input): the firmware ignores all three; the values are the ones Linux passes
    UInt32 mode = 0;
    OSNumber *zero = OSNumber::withNumber(0ULL, 32), *one = OSNumber::withNumber(1ULL, 32);
    OSObject *args[3] = { zero, one, zero };
    const bool ok = zero && one && fDevice->evaluateInteger("WMAB", &mode, args, 3) == kIOReturnSuccess;
    OSSafeReleaseNULL(zero);
    OSSafeReleaseNULL(one);

    const unsigned shown = ok ? mode : ~1u;
    if (shown != fShown) {
        fShown = shown;
        setProperty("YogaFoldMode", ok ? yf::name(mode) : "no answer");
        YFLOG("%s: firmware says %s (%u)", YF_VERSION, ok ? yf::name(mode) : "nothing", (unsigned)mode);
    }
    unsigned ms = 0;
    switch (yf::look(fState, ok, mode, ms)) {
    case yf::kInputOff: inputOff(); break;
    case yf::kInputOn:  inputOn(ok ? yf::name(mode) : "no answer from the firmware"); break;
    case yf::kNothing:  break;
    }
    if (ms)
        fTimer->setTimeoutMS(ms);
}

// Called on the firmware interpreter's thread. It must not wait for the timer's thread, which may itself be waiting
// for the interpreter: only leave a note and set the timer (both safe from any thread).
IOReturn YogaFold::message(UInt32 type, IOService *provider, void *argument)
{
    if (type != kIOACPIMessageDeviceNotification || provider != fDevice)
        return IOService::message(type, provider, argument);
    if (argument && *static_cast<UInt32 *>(argument) == kModeEvent && fRunning) {
        OSIncrementAtomic(&fEvents);
        fTimer->setTimeoutMS(yf::kSettleMs);
    }
    return kIOReturnSuccess;
}

IOReturn YogaFold::shutGated(void *, void *, void *, void *)
{
    fRunning = false;
    fTimer->cancelTimeout();
    if (fState.off) {
        fState.off = false;
        inputOn("driver stops");
    }
    return kIOReturnSuccess;
}

void YogaFold::stop(IOService *provider)
{
    if (fGate)
        fGate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &YogaFold::shutGated));
    IOService::stop(provider);
}

void YogaFold::releaseAll()
{
    if (fTimer) {
        fTimer->cancelTimeout();
        if (fLoop && fTimer->getWorkLoop())
            fLoop->removeEventSource(fTimer);
    }
    if (fGate && fLoop && fGate->getWorkLoop())
        fLoop->removeEventSource(fGate);
    OSSafeReleaseNULL(fTimer);
    OSSafeReleaseNULL(fGate);
    OSSafeReleaseNULL(fLoop);
}

void YogaFold::free()
{
    releaseAll();
    IOService::free();
}
