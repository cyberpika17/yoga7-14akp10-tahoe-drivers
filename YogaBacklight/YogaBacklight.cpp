// YogaBacklight.cpp - brightness control for the built-in OLED panel of the Lenovo Yoga 7 2-in-1 14AKP10
// (Samsung ATNA40CT03, Radeon 860M / DCN 3.5.1) under macOS, next to the PhxAMDFB display driver.
//
// What it is: one IODisplay subclass and one IODisplayParameterHandler.
//   YogaBacklightDisplay (IOBacklightDisplay) takes the built-in panel's IODisplayConnect instead of the
//   generic AppleDisplay - but only when the framebuffer is PhxAMDFB, the connection is the built-in one and
//   the panel says over the AUX channel that its brightness is set that way. In every other case probe()
//   declines and AppleDisplay attaches exactly as before.
//   YogaBacklightHandler publishes the brightness parameters macOS expects (brightness, linear-brightness,
//   usable-linear-brightness, the two -probe keys) and turns a new value into a luminance sent to the panel,
//   right in the call (four short AUX transactions, about a millisecond; no sleeping, no extra thread).
// It does not touch the graphics driver: it maps the GPU's register BAR for itself and uses only the DP_AUX0
// registers (yogabl_core.h). Kernel calls are limited to ones the graphics driver next to it already uses.
//
// SPDX-License-Identifier: MIT
// The parameter set follows StrixBacklightHandler of krackan-radeon-macos / StrixAMDFB ("MIT or GPL-2.0-only").

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/graphics/IOFramebuffer.h>
#include <IOKit/graphics/IODisplay.h>
#include <IOKit/graphics/IOGraphicsTypes.h>
#include <libkern/OSAtomic.h>
#include <pexpert/pexpert.h>

#include "yogabl_core.h"

#define YBL_VERSION "1.2.0"
#define YLOG(fmt, ...) IOLog("YogaBacklight: " fmt "\n", ##__VA_ARGS__)

struct YblRegWindow {
    volatile UInt32 *regs;
    UInt32 count;          // dwords mapped
};
typedef YblRegWindow RegWindow;

#ifdef YBL_HOST_TEST                 // the host test puts a simulated AUX engine behind the register window
UInt32 yblTestRead(volatile UInt32 *regs, UInt32 reg);
void yblTestWrite(volatile UInt32 *regs, UInt32 reg, UInt32 val);
#define YBL_REG_READ(w, reg) yblTestRead((w)->regs, (reg))
#define YBL_REG_WRITE(w, reg, val) yblTestWrite((w)->regs, (reg), (val))
#else
#define YBL_REG_READ(w, reg) ((w)->regs[(reg)])
#define YBL_REG_WRITE(w, reg, val) ((w)->regs[(reg)] = (val))
#endif

namespace {

UInt32 regRead(void *ctx, UInt32 reg)
{
    const RegWindow *w = static_cast<const RegWindow *>(ctx);
    return (w && w->regs && reg < w->count) ? YBL_REG_READ(w, reg) : 0;
}

void regWrite(void *ctx, UInt32 reg, UInt32 val)
{
    const RegWindow *w = static_cast<const RegWindow *>(ctx);
    if (w && w->regs && reg < w->count)
        YBL_REG_WRITE(w, reg, val);
}

void regDelay(void *, UInt32 us)
{
    if (us >= 1000)
        IOSleep((us + 999) / 1000);
    else
        IODelay(us);
}

UInt32 numberProperty(IOService *svc, const char *key, UInt32 fallback, UInt32 lo, UInt32 hi)
{
    UInt32 v = fallback;
    if (svc) {
        OSObject *o = svc->copyProperty(key);
        if (OSNumber *n = OSDynamicCast(OSNumber, o))
            v = n->unsigned32BitValue();
        OSSafeReleaseNULL(o);
    }
    return (v < lo || v > hi) ? fallback : v;
}

} // namespace

// =============================================================================================================
class YogaBacklightHandler : public IODisplayParameterHandler {
    OSDeclareDefaultStructors(YogaBacklightHandler)

public:
    bool initWithMap(IOMemoryMap *map, const ybl::Range &range, UInt32 startMillinits, bool panelHasLevel);
    void quiesce();
    virtual void free() APPLE_KEXT_OVERRIDE;

    virtual bool setDisplay(IODisplay *display) APPLE_KEXT_OVERRIDE;
    virtual bool doIntegerSet(OSDictionary *params, const OSSymbol *paramName, UInt32 value) APPLE_KEXT_OVERRIDE;
    virtual bool doDataSet(const OSSymbol *paramName, OSData *value) APPLE_KEXT_OVERRIDE;
    virtual bool doUpdate() APPLE_KEXT_OVERRIDE;

private:
    void apply(UInt32 millinits);
    void mirror(bool slider, bool linear);
    void request(UInt32 millinits);
    bool setPower(UInt32 state);

public:
    void step(int direction);

    IOMemoryMap *fMap;
    RegWindow fWin;
    IOLock *fHwLock;                 // one AUX transaction sequence at a time; also what quiesce() waits on
    IODisplay *fDisplay;             // not retained: the display owns this handler
    ybl::Range fRange;
    UInt32 fWantMn;                  // what the panel should have now
    UInt32 fUserMn;                  // the level macOS asked for last (slider, keys, its own adjustments)
    UInt32 fPowerState;              // the display power state macOS asked for last (dsyp: 0 off, 1 dimmed, 2 on)
    UInt32 fPowerLogs;
    UInt32 fAppliedMn;               // what the panel has (under fHwLock); 0 = nothing sent yet
    UInt32 fLevel, fLinear;          // the published values
    volatile SInt32 fStopping;
    bool fPrepared;
    UInt32 fSets, fFailures, fFailStreak, fUnverified;
};

OSDefineMetaClassAndStructors(YogaBacklightHandler, IODisplayParameterHandler)

bool YogaBacklightHandler::initWithMap(IOMemoryMap *map, const ybl::Range &range, UInt32 startMillinits, bool panelHasLevel)
{
    fMap = NULL; fWin.regs = NULL; fWin.count = 0; fHwLock = NULL; fDisplay = NULL;
    fWantMn = 0; fUserMn = 0; fAppliedMn = 0; fLevel = 0; fLinear = 0; fStopping = 0; fPrepared = false;
    fPowerState = kIODisplayPowerStateOn; fPowerLogs = 0;
    fSets = fFailures = fFailStreak = fUnverified = 0;
    fRange.minMn = fRange.maxMn = 0;
    if (!IODisplayParameterHandler::init())
        return false;
    if (!map || !range.valid() || map->getLength() < (IOByteCount)ybl::kRegSpan * 4 || !map->getVirtualAddress())
        return false;
    fRange = range;
    fHwLock = IOLockAlloc();
    if (!fHwLock)
        return false;
    map->retain();
    fMap = map;
    fWin.regs = reinterpret_cast<volatile UInt32 *>(map->getVirtualAddress());
    fWin.count = (UInt32)(map->getLength() / 4);

    const UInt32 mn = fRange.clamp(startMillinits);
    fWantMn = mn;
    fUserMn = mn;
    fAppliedMn = panelHasLevel ? mn : 0;
    fLevel = ybl::mnToLevel(fRange, mn);
    fLinear = ybl::mnToLinear(fRange, mn);
    setProperty("IOMatchCategory", "IODisplayParameters");
    setProperty("YogaBacklightMinMillinits", fRange.minMn, 32);
    setProperty("YogaBacklightMaxMillinits", fRange.maxMn, 32);
    return true;
}

// No hardware access after this returns: a set that is in the panel right now is waited for, later ones see
// fStopping. Called by the display before it goes away.
void YogaBacklightHandler::quiesce()
{
    OSCompareAndSwap(0, 1, &fStopping);
    if (fHwLock) {
        IOLockLock(fHwLock);
        IOLockUnlock(fHwLock);
    }
    fDisplay = NULL;
}

void YogaBacklightHandler::free()
{
    OSCompareAndSwap(0, 1, &fStopping);
    if (fHwLock) {
        IOLockLock(fHwLock);
        IOLockUnlock(fHwLock);
        IOLockFree(fHwLock);
        fHwLock = NULL;
    }
    fWin.regs = NULL; fWin.count = 0;
    OSSafeReleaseNULL(fMap);
    IODisplayParameterHandler::free();
}

// Sends a luminance to the panel, in the caller's context (the display's start, or a parameter change under
// the framebuffer lock). Normal cost: two AUX writes and two reads, busy-waited, about a millisecond. A panel
// that has stopped answering costs one bounded wait (20 ms) per request once two requests in a row failed.
void YogaBacklightHandler::apply(UInt32 millinits)
{
    if (fStopping || !fHwLock || !fWin.regs)
        return;
    millinits = fRange.clamp(millinits);
    bool tried = false;
    IOLockLock(fHwLock);
    fWantMn = millinits;
    if (!fStopping && millinits != fAppliedMn) {
        const ybl::Io io = { &fWin, regRead, regWrite, regDelay, fFailStreak >= 2 ? 1u : 0u };
        if (!fPrepared)
            fPrepared = (ybl::prepareControl(io) == ybl::kOk);
        const int r = ybl::applyMillinits(io, millinits, 50);
        tried = true;
        fSets++;
        if (r == ybl::kOk || r == ybl::kUnverified) {
            fAppliedMn = millinits;
            fFailStreak = 0;
            if (r == ybl::kUnverified && fUnverified++ == 0)
                YLOG("the panel acknowledged %u millinits but does not read it back", (unsigned)millinits);
        } else {
            fFailStreak++;
            if (fFailures++ < 5)
                YLOG("setting %u millinits failed (%d)", (unsigned)millinits, r);
        }
    }
    const UInt32 applied = fAppliedMn, sets = fSets, failures = fFailures;
    IOLockUnlock(fHwLock);
    if (tried && !fStopping) {
        setProperty("YogaBacklightMillinits", applied, 32);
        setProperty("YogaBacklightSets", sets, 32);
        setProperty("YogaBacklightFailures", failures, 32);
    }
}

// Write the current values into the display's parameter dictionary (the values macOS reads back).
void YogaBacklightHandler::mirror(bool slider, bool linear)
{
    IODisplay *display = fDisplay;
    if (!display)
        return;
    OSObject *prop = display->copyProperty(gIODisplayParametersKey);
    if (OSDictionary *params = OSDynamicCast(OSDictionary, prop)) {
        if (slider) {
            IODisplay::setParameter(params, gIODisplayBrightnessKey, (SInt32)fLevel);
            IODisplay::setParameter(params, gIODisplayBrightnessProbeKey, (SInt32)fLevel);
            IODisplay::setParameter(params, gIODisplayLinearBrightnessProbeKey, (SInt32)fLinear);
        }
        if (linear) {
            IODisplay::setParameter(params, gIODisplayLinearBrightnessKey, (SInt32)fLinear);
            IODisplay::setParameter(params, gIODisplayUsableLinearBrightnessKey, (SInt32)fLinear);
        }
    }
    OSSafeReleaseNULL(prop);
}

// Called by IODisplay::start() (through addParameterHandler) for the display this handler hangs under.
bool YogaBacklightHandler::setDisplay(IODisplay *display)
{
    if (!display || fStopping || !fHwLock)
        return false;
    fDisplay = display;

    OSObject *prop = display->copyProperty(gIODisplayParametersKey);
    OSDictionary *existing = OSDynamicCast(OSDictionary, prop);
    OSDictionary *params = existing ? OSDictionary::withDictionary(existing, 8) : OSDictionary::withCapacity(8);
    OSSafeReleaseNULL(prop);
    if (!params) {
        fDisplay = NULL;
        return false;
    }
    const SInt32 minLinear = (SInt32)ybl::mnToLinear(fRange, fRange.minMn);
    IODisplay::addParameter(params, gIODisplayBrightnessKey, 0, ybl::kMaxLevel);
    IODisplay::setParameter(params, gIODisplayBrightnessKey, (SInt32)fLevel);
    IODisplay::addParameter(params, gIODisplayLinearBrightnessKey, 0, ybl::kMaxLinear);
    IODisplay::setParameter(params, gIODisplayLinearBrightnessKey, (SInt32)fLinear);
    IODisplay::addParameter(params, gIODisplayUsableLinearBrightnessKey, minLinear, ybl::kMaxLinear);
    IODisplay::setParameter(params, gIODisplayUsableLinearBrightnessKey, (SInt32)fLinear);
    IODisplay::addParameter(params, gIODisplayBrightnessProbeKey, 0, ybl::kMaxLevel);
    IODisplay::setParameter(params, gIODisplayBrightnessProbeKey, (SInt32)fLevel);
    IODisplay::addParameter(params, gIODisplayLinearBrightnessProbeKey, 0, ybl::kMaxLinear);
    IODisplay::setParameter(params, gIODisplayLinearBrightnessProbeKey, (SInt32)fLinear);
    IODisplay::addParameter(params, gIODisplayParametersCommitKey, 0, 1);
    // "dsyp": with it, Apple's panel class tells the handler when the display is dimmed or off instead of
    // falling back to its old 0..255 brightness scheme
    IODisplay::addParameter(params, gIODisplayPowerStateKey, kIODisplayPowerStateOff, kIODisplayPowerStateOn);
    IODisplay::setParameter(params, gIODisplayPowerStateKey, (SInt32)fPowerState);
    // through IODisplay::setProperty(const OSSymbol *, OSObject *), which adds the owner entry
    display->setProperty(gIODisplayParametersKey, params);
    params->release();

    apply(fWantMn);                  // bring the panel to the published value
    YLOG("bound to %s, %u.%u nits (slider %u of %u, range %u-%u nits)", display->getMetaClass()->getClassName(),
         (unsigned)(fWantMn / 1000), (unsigned)((fWantMn % 1000) / 100), (unsigned)fLevel, (unsigned)ybl::kMaxLevel,
         (unsigned)(fRange.minMn / 1000), (unsigned)(fRange.maxMn / 1000));
    return true;
}

// A level asked for by macOS. It is remembered as the level to come back to, and sent to the panel.
void YogaBacklightHandler::request(UInt32 millinits)
{
    fUserMn = fRange.clamp(millinits);
    apply(fUserMn);
}

// One step of the brightness keys (a sixteenth of the slider), applied here in the driver. Only used when the
// key press cannot be handed to macOS as a key (no PS/2 keyboard driver): macOS then shows no indicator.
void YogaBacklightHandler::step(int direction)
{
    if (fStopping || !fHwLock)
        return;
    SInt32 level = (SInt32)fLevel + (direction > 0 ? 1 : -1) * (SInt32)(ybl::kMaxLevel / 16);
    if (level < 0) level = 0;
    if (level > (SInt32)ybl::kMaxLevel) level = (SInt32)ybl::kMaxLevel;
    const UInt32 mn = ybl::levelToMn(fRange, (UInt32)level);
    fLevel = (UInt32)level;
    fLinear = ybl::mnToLinear(fRange, mn);
    request(mn);
    mirror(true, true);
}

// Display power as Apple's panel class reports it: on = the level macOS asked for; dimmed (idle, shortly
// before the display sleeps) and off = a quarter of it. Deliberately never darker in this version: macOS
// blanks the picture itself when the display sleeps, and a wrong lid or power report must not be able to
// leave the screen black.
bool YogaBacklightHandler::setPower(UInt32 state)
{
    if (state > kIODisplayPowerStateOn)
        state = kIODisplayPowerStateOn;
    const UInt32 before = fPowerState;
    fPowerState = state;
    const UInt32 mn = state == kIODisplayPowerStateOn ? fUserMn : fUserMn / 4;
    apply(mn);
    if (IODisplay *display = fDisplay) {
        OSObject *prop = display->copyProperty(gIODisplayParametersKey);
        if (OSDictionary *params = OSDynamicCast(OSDictionary, prop))
            IODisplay::setParameter(params, gIODisplayPowerStateKey, (SInt32)state);
        OSSafeReleaseNULL(prop);
    }
    if (before != state && fPowerLogs < 12) {
        fPowerLogs++;
        const UInt32 now = fRange.clamp(mn);
        YLOG("display power %u -> %u, panel %u.%u nits", (unsigned)before, (unsigned)state, (unsigned)(now / 1000),
             (unsigned)((now % 1000) / 100));
    }
    return true;
}

// Called by IODisplay::setProperties() under the framebuffer lock.
bool YogaBacklightHandler::doIntegerSet(OSDictionary *, const OSSymbol *paramName, UInt32 value)
{
    if (!paramName || fStopping || !fHwLock)
        return false;

    if (paramName == gIODisplayBrightnessKey || paramName == gIODisplayBrightnessProbeKey) {
        if (value > ybl::kMaxLevel) value = ybl::kMaxLevel;
        const UInt32 mn = ybl::levelToMn(fRange, value);
        fLevel = value;
        fLinear = ybl::mnToLinear(fRange, mn);
        request(mn);
        mirror(true, true);
        return true;
    }
    if (paramName == gIODisplayLinearBrightnessKey || paramName == gIODisplayUsableLinearBrightnessKey) {
        // the actual luminance; not mirrored into the slider value (macOS may raise it above the slider for HDR)
        if (value > ybl::kMaxLinear) value = ybl::kMaxLinear;
        const UInt32 mn = ybl::linearToMn(fRange, value);
        fLinear = ybl::mnToLinear(fRange, mn);
        request(mn);
        mirror(false, true);
        return true;
    }
    if (paramName == gIODisplayLinearBrightnessProbeKey) {
        // a question ("which slider position is this luminance"), nothing is sent to the panel
        if (value > ybl::kMaxLinear) value = ybl::kMaxLinear;
        const UInt32 mn = ybl::linearToMn(fRange, value);
        if (IODisplay *display = fDisplay) {
            OSObject *prop = display->copyProperty(gIODisplayParametersKey);
            if (OSDictionary *params = OSDynamicCast(OSDictionary, prop)) {
                IODisplay::setParameter(params, gIODisplayLinearBrightnessProbeKey, (SInt32)ybl::mnToLinear(fRange, mn));
                IODisplay::setParameter(params, gIODisplayBrightnessProbeKey, (SInt32)ybl::mnToLevel(fRange, mn));
            }
            OSSafeReleaseNULL(prop);
        }
        return true;
    }
    if (paramName == gIODisplayPowerStateKey)
        return setPower(value);
    if (paramName == gIODisplayParametersCommitKey)
        return true;
    return false;
}

bool YogaBacklightHandler::doDataSet(const OSSymbol *, OSData *)
{
    return false;
}

bool YogaBacklightHandler::doUpdate()
{
    return true;
}

// =============================================================================================================
// Apple's class for a built-in panel. The window server may hand brightness values only to display objects of
// this class (its sandbox rule: iokit-registry-entry-class "AppleBacklightDisplay", which also covers
// subclasses), so the display object below has to be one. The class is part of IOGraphicsFamily but is declared
// in its source file only (IOGraphics-600, IOBacklightDisplay.cpp, APSL 2.0); the declaration is repeated here
// member for member, because a subclass has to know its size and which functions it overrides. Nothing here
// touches its members, and yblAppleShapeOk() compares the sizes with the running kernel before any use.
#ifndef YBL_HOST_TEST
class IOInterruptEventSource;
class IOTimerEventSource;

class AppleBacklightDisplay : public IOBacklightDisplay {
    OSDeclareDefaultStructors(AppleBacklightDisplay)

protected:
    UInt32 fCurrentPowerState;
    SInt32 fMinBrightness;
    SInt32 fMaxBrightness;
    IOInterruptEventSource *fDeferredEvents;
    IOTimerEventSource *fFadeTimer;
    AbsoluteTime fFadeDeadline;
    AbsoluteTime fFadeInterval;
    uint32_t fFadeState;
    uint32_t fFadeStateEnd;
    uint32_t fFadeStateFadeMin;
    uint32_t fFadeStateFadeMax;
    uint32_t fFadeStateFadeDelta;
    uint8_t fClamshellSlept;
    uint8_t fDisplayDims;
    uint8_t fProviderPower;
    uint8_t fFadeBacklight;
    uint8_t fFadeGamma;
    uint8_t fFadeDown;
    uint8_t fFadeAbort;

public:
    virtual IOService *probe(IOService *, SInt32 *) APPLE_KEXT_OVERRIDE;
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual IOReturn setPowerState(unsigned long, IOService *) APPLE_KEXT_OVERRIDE;
    virtual unsigned long maxCapabilityForDomainState(IOPMPowerFlags) APPLE_KEXT_OVERRIDE;
    virtual unsigned long initialPowerStateForDomainState(IOPMPowerFlags) APPLE_KEXT_OVERRIDE;
    virtual unsigned long powerStateForDomainState(IOPMPowerFlags) APPLE_KEXT_OVERRIDE;
    virtual void initPowerManagement(IOService *) APPLE_KEXT_OVERRIDE;
    virtual bool doIntegerSet(OSDictionary *params, const OSSymbol *paramName, UInt32 value) APPLE_KEXT_OVERRIDE;
    virtual bool doUpdate(void) APPLE_KEXT_OVERRIDE;
    virtual void makeDisplayUsable(void) APPLE_KEXT_OVERRIDE;
    virtual IOReturn framebufferEvent(IOFramebuffer *framebuffer, IOIndex event, void *info) APPLE_KEXT_OVERRIDE;
};

// The sizes the running kernel has registered for the three display classes against the sizes compiled in here.
static bool yblAppleShape(unsigned *real, unsigned *built)
{
    real[0] = IODisplay::metaClass->getClassSize();             built[0] = (unsigned)sizeof(IODisplay);
    real[1] = IOBacklightDisplay::metaClass->getClassSize();    built[1] = (unsigned)sizeof(IOBacklightDisplay);
    real[2] = AppleBacklightDisplay::metaClass->getClassSize(); built[2] = (unsigned)sizeof(AppleBacklightDisplay);
    return real[0] == built[0] && real[1] == built[1] && real[2] == built[2];
}
#else
bool yblAppleShape(unsigned *real, unsigned *built);            // the host test decides
#endif

static bool yblAppleShapeOk()
{
    unsigned real[3], built[3];
    return yblAppleShape(real, built);
}

class YogaBacklightDisplay : public AppleBacklightDisplay {
    OSDeclareDefaultStructors(YogaBacklightDisplay)

public:
    virtual bool init(OSDictionary *dictionary = NULL) APPLE_KEXT_OVERRIDE;
    virtual IOService *probe(IOService *provider, SInt32 *score) APPLE_KEXT_OVERRIDE;
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void stop(IOService *provider) APPLE_KEXT_OVERRIDE;
    virtual void free() APPLE_KEXT_OVERRIDE;

private:
    void dropHandler();
    void hookKeys(IOService *gpu);
    void unhookKeys();
    static IOReturn keyEvent(void *target, void *refCon, UInt32 messageType, IOService *provider, void *messageArgument, vm_size_t argSize);

    IOMemoryMap *fMap;
    YogaBacklightHandler *fHandler;
    ybl::Panel fPanel;
    IOService *fPanelNode;           // the screen's entry in the firmware (ACPI) tree; the brightness keys report there
    IONotifier *fKeyNotifier;
    UInt32 fKeyEvents;
};

OSDefineMetaClassAndStructors(YogaBacklightDisplay, AppleBacklightDisplay)

// =============================================================================================================
// The brightness keys. On this laptop Fn+F5 / Fn+F6 do not arrive as key presses: the firmware sends a
// notification to the screen's entry in its device tree (ACPI video extension: 0x86 = brighter, 0x87 = darker;
// seen on this machine as message 0xE0028010 at ...VGA@0/LCD@110). They are handed on to the PS/2 keyboard
// driver in the form it accepts for exactly this purpose (the same message with 0x0406 / 0x0405: "extended key
// code e0 06 / e0 05, press and release", its brightness up / down), so that macOS sees ordinary brightness
// keys and does the rest itself: indicator on screen, its own step size, the slider in step.
enum { kYblAcpiDeviceNotification = 0xE0028010u, kYblAcpiBrighter = 0x86, kYblAcpiDarker = 0x87 };

#ifndef YBL_HOST_TEST
static bool yblSame(const char *a, const char *b)
{
    if (!a || !b)
        return false;
    while (*a && *a == *b) { a++; b++; }
    return *a == *b;
}

// The panel's entry below the graphics chip's entry in the ACPI plane: named LCD, or with one of the two
// addresses the ACPI specification reserves for a built-in panel. Returned retained, or NULL.
static IOService *yblFindPanelNode(IOService *gpu)
{
    const IORegistryPlane *plane = IORegistryEntry::getPlane("IOACPIPlane");
    if (!gpu || !plane)
        return NULL;
    IORegistryEntry *node = NULL;
    OSObject *prop = gpu->copyProperty("acpi-path");
    if (OSString *path = OSDynamicCast(OSString, prop))
        node = IORegistryEntry::fromPath(path->getCStringNoCopy());
    OSSafeReleaseNULL(prop);
    if (!node)
        return NULL;
    IOService *found = NULL;
    if (OSIterator *it = node->getChildIterator(plane)) {
        while (OSObject *o = it->getNextObject()) {
            IOService *child = OSDynamicCast(IOService, o);
            if (!child)
                continue;
            const char *loc = child->getLocation(plane);
            if (yblSame(child->getName(plane), "LCD") || yblSame(loc, "110") || yblSame(loc, "400")) {
                child->retain();
                found = child;
                break;
            }
        }
        it->release();
    }
    node->release();
    return found;
}
#else
IOService *yblFindPanelNode(IOService *gpu);                    // the host test supplies the firmware tree
#endif

void YogaBacklightDisplay::hookKeys(IOService *gpu)
{
    if (fKeyNotifier)
        return;
    OSSafeReleaseNULL(fPanelNode);
    fPanelNode = yblFindPanelNode(gpu);
    if (fPanelNode)
        fKeyNotifier = fPanelNode->registerInterest(gIOGeneralInterest, &YogaBacklightDisplay::keyEvent, this, NULL);
    if (fKeyNotifier) {
        setProperty("YogaBrightnessKeys", fPanelNode->getName());
        YLOG("brightness keys: listening on the firmware's %s entry", fPanelNode->getName());
    } else {
        OSSafeReleaseNULL(fPanelNode);
        YLOG("brightness keys: the screen has no entry in the firmware tree to listen on (slider only)");
    }
}

// Returns when no key event is being handled any more.
void YogaBacklightDisplay::unhookKeys()
{
    if (IONotifier *n = fKeyNotifier) {
        fKeyNotifier = NULL;
        n->remove();
    }
    OSSafeReleaseNULL(fPanelNode);
}

IOReturn YogaBacklightDisplay::keyEvent(void *target, void *, UInt32 messageType, IOService *, void *messageArgument, vm_size_t)
{
    YogaBacklightDisplay *self = static_cast<YogaBacklightDisplay *>(target);
    if (!self || messageType != kYblAcpiDeviceNotification || !messageArgument)
        return kIOReturnSuccess;
    const UInt32 code = *static_cast<UInt32 *>(messageArgument);
    if (code != kYblAcpiBrighter && code != kYblAcpiDarker)
        return kIOReturnSuccess;
    const bool up = code == kYblAcpiBrighter;
    bool handed = false;
    if (OSDictionary *match = IOService::serviceMatching("ApplePS2Keyboard")) {
        if (IOService *keyboard = IOService::copyMatchingService(match)) {
            UInt32 key = up ? 0x0406 : 0x0405;
            keyboard->message(kYblAcpiDeviceNotification, self, &key);
            keyboard->release();
            handed = true;
        }
        match->release();
    }
    if (!handed && self->fHandler)
        self->fHandler->step(up ? 1 : -1);
    const UInt32 n = ++self->fKeyEvents;
    if (n <= 4)
        YLOG("brightness key %s -> %s", up ? "up" : "down", handed ? "handed to the keyboard driver" : "applied here (no PS/2 keyboard driver)");
    if (n <= 4 || !(n & 15))
        self->setProperty("YogaBrightnessKeyEvents", n, 32);
    return kIOReturnSuccess;
}

bool YogaBacklightDisplay::init(OSDictionary *dictionary)
{
    fMap = NULL;
    fHandler = NULL;
    bzero(&fPanel, sizeof(fPanel));
    fPanelNode = NULL;
    fKeyNotifier = NULL;
    fKeyEvents = 0;
    // If Apple's class is not the size this file was compiled for, this object must not be used at all
    // (macOS then gives the screen to its plain display class, as before). free() only sees the zeros above.
    if (!yblAppleShapeOk())
        return false;
    return AppleBacklightDisplay::init(dictionary);
}

IOService *YogaBacklightDisplay::probe(IOService *provider, SInt32 *score)
{
    UInt32 off = 0;
    if (PE_parse_boot_argn("-yogabloff", &off, sizeof(off)))
        return NULL;
    // IODisplay's probe on purpose: AppleBacklightDisplay::probe() asks the framebuffer for an Apple "sense"
    // code, which this framebuffer driver does not give; the checks below take its place
    if (!IOBacklightDisplay::probe(provider, score))
        return NULL;
    IODisplayConnect *connect = OSDynamicCast(IODisplayConnect, provider);
    IOFramebuffer *fb = connect ? connect->getFramebuffer() : NULL;
    if (!fb || !fb->metaCast("PhxAMDFB"))
        return NULL;                                   // firmware framebuffer, USB-stick start, other GPU
    uintptr_t flags = 0;
    if (connect->getAttributeForConnection(kConnectionFlags, &flags) != kIOReturnSuccess || !(flags & kIOConnectionBuiltIn))
        return NULL;
    IOPCIDevice *pci = OSDynamicCast(IOPCIDevice, fb->getProvider());
    if (!pci || pci->configRead16(kIOPCIConfigVendorID) != 0x1002)
        return NULL;

    OSSafeReleaseNULL(fMap);
    IOMemoryMap *map = pci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5);
    if (!map)
        return NULL;
    if (map->getLength() < (IOByteCount)ybl::kRegSpan * 4 || !map->getVirtualAddress()) {
        map->release();
        return NULL;
    }
    RegWindow win = { reinterpret_cast<volatile UInt32 *>(map->getVirtualAddress()), (UInt32)(map->getLength() / 4) };
    const ybl::Io io = { &win, regRead, regWrite, regDelay, 0 };
    const bool usable = ybl::probePanel(io, fPanel);
    YLOG("%s: panel %s, DPCD %x, eDP %x, sink caps %02x (%s), source id %s, level %u millinits%s -> %s", YBL_VERSION,
         fPanel.answered ? (fPanel.name[0] ? fPanel.name : "(no name)") : "silent", fPanel.dpcdRev, fPanel.edpRev, fPanel.sinkCaps,
         fPanel.oled ? "OLED" : "not OLED", fPanel.amdOui ? "ok" : "missing", (unsigned)fPanel.millinits,
         fPanel.controlOn ? ", under control" : "", usable ? "taking the display" : "leaving it to AppleDisplay");
    if (!usable) {
        map->release();
        return NULL;
    }
    fMap = map;
    return this;
}

bool YogaBacklightDisplay::start(IOService *provider)
{
    // The handler has to hang under this display before IODisplay::start() runs: that is where the display
    // collects its parameter handlers (once), by walking the registry below the framebuffer.
    if (fMap) {
        ybl::Range range;
        range.minMn = numberProperty(this, "YogaMinNits", 4, 1, 100) * 1000;
        range.maxMn = numberProperty(this, "YogaMaxNits", 400, 100, 1500) * 1000;
        const UInt32 startMn = numberProperty(this, "YogaStartNits", 250, 1, 1500) * 1000;
        const bool keep = fPanel.controlOn && range.valid() && fPanel.millinits >= range.minMn && fPanel.millinits <= range.maxMn;
        YogaBacklightHandler *h = OSTypeAlloc(YogaBacklightHandler);
        if (h && h->initWithMap(fMap, range, keep ? fPanel.millinits : startMn, keep)) {
            if (h->attach(this)) {
                if (h->start(this)) {
                    fHandler = h;
                    h = NULL;
                } else {
                    h->detach(this);
                }
            }
        }
        OSSafeReleaseNULL(h);
        if (!fHandler)
            YLOG("no brightness handler (the display works as before, without a slider)");
    }
    if (!AppleBacklightDisplay::start(provider)) {
        dropHandler();
        return false;
    }
    if (fHandler) {
        IODisplayConnect *connect = OSDynamicCast(IODisplayConnect, provider);
        IOFramebuffer *fb = connect ? connect->getFramebuffer() : NULL;
        hookKeys(fb ? fb->getProvider() : NULL);
    }
    return true;
}

void YogaBacklightDisplay::dropHandler()
{
    if (YogaBacklightHandler *h = fHandler) {
        fHandler = NULL;
        h->quiesce();
        if (h->getProvider() == this) {          // not already taken off by a termination of this display
            h->stop(this);
            h->detach(this);
        }
        h->release();
    }
}

void YogaBacklightDisplay::stop(IOService *provider)
{
    unhookKeys();
    if (fHandler)
        fHandler->quiesce();
    AppleBacklightDisplay::stop(provider);
    dropHandler();
}

void YogaBacklightDisplay::free()
{
    unhookKeys();
    dropHandler();
    OSSafeReleaseNULL(fMap);
    AppleBacklightDisplay::free();
}

// =============================================================================================================
// The loader. macOS starts a display driver from inside the window server's first open of the screen, and the
// window server's sandbox may not load kernel extensions ("deny system-kext-load", seen with 1.0.0: the driver
// was installed but never started). This object matches IOResources, which the kernel handles on its own
// threads as soon as the extension collection is known - long before the screen is opened - so the code is
// already in memory when the display driver above is wanted. It does nothing else, and it keeps the extension
// from being unloaded again while no display object exists.
class YogaBacklightLoader : public IOService {
    OSDeclareDefaultStructors(YogaBacklightLoader)

public:
    virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(YogaBacklightLoader, IOService)

bool YogaBacklightLoader::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;
    unsigned real[3], built[3];
    const bool ok = yblAppleShape(real, built);
    YLOG("%s: in memory ahead of the display; display classes %u/%u %u/%u %u/%u bytes (kernel/built) -> %s", YBL_VERSION,
         real[0], built[0], real[1], built[1], real[2], built[2], ok ? "ok" : "MISMATCH, the driver stays off");
    return true;
}
