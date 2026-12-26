// keysprobe.c - what do the brightness keys send?
// Listens, for about half a minute, on the three ways a laptop key can reach macOS, while it asks you to press
// the keys one after the other:
//   1. firmware (ACPI) notifications to a device (how most Lenovo laptops report the brightness keys),
//   2. ordinary key presses arriving in this Terminal window (F5/F6 as plain function keys),
//   3. any keyboard activity at all (the system's "time since the last input" counter),
// and it asks the PS/2 keyboard driver to write the raw key codes into the system log while it runs.
// User space. Changes nothing except that logging switch, which it turns off again.
// Build:  clang -O1 -o keysprobe keysprobe.c -framework IOKit -framework CoreFoundation
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>

#define MAXDEV 1024

struct dev {
    io_object_t note;
    char name[128];
    char path[512];
    int count;
};

static struct dev devs[MAXDEV];
static int ndev, nmsg;
static double t0;
static const char *phase = "before";
static struct termios saved_tio;
static int tio_saved, read_keys;

static double now(void) { return CFAbsoluteTimeGetCurrent(); }

static const char *clock_now(void)
{
    static char b[16];
    time_t t = time(NULL);
    struct tm tmv;
    localtime_r(&t, &tmv);
    strftime(b, sizeof b, "%H:%M:%S", &tmv);
    return b;
}

static void restore_tty(void)
{
    if (tio_saved) {
        tcsetattr(0, TCSANOW, &saved_tio);
        tio_saved = 0;
    }
}

static void on_signal(int sig)
{
    restore_tty();
    _exit(128 + sig);
}

// One firmware notification (or any other general-interest message) for one ACPI device.
static void on_message(void *refcon, io_service_t service, uint32_t type, void *argument)
{
    struct dev *d = (struct dev *)refcon;
    (void)service;
    d->count++;
    nmsg++;
    if (nmsg <= 400)
        printf("  %6.2f s [%s] ACPI %s: message 0x%08x, argument 0x%llx   (%s)\n", now() - t0, phase, d->name, (unsigned)type,
               (unsigned long long)(uintptr_t)argument, d->path);
    fflush(stdout);
}

static long long hid_idle_ms(io_service_t hid)
{
    long long ns = -1;
    if (!hid)
        return -1;
    CFTypeRef v = IORegistryEntryCreateCFProperty(hid, CFSTR("HIDIdleTime"), kCFAllocatorDefault, 0);
    if (v) {
        if (CFGetTypeID(v) == CFNumberGetTypeID())
            CFNumberGetValue((CFNumberRef)v, kCFNumberSInt64Type, &ns);
        CFRelease(v);
    }
    return ns < 0 ? -1 : ns / 1000000;
}

// Scan code logging of the PS/2 keyboard driver (VoodooPS2): on = 1, off = 0. Returns the IOKit result.
static int ps2_log(int on)
{
    io_service_t kb = IOServiceGetMatchingService(0, IOServiceMatching("ApplePS2Keyboard"));
    if (!kb)
        return -1;
    int v = on;
    CFNumberRef n = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &v);
    kern_return_t kr = IORegistryEntrySetCFProperty(kb, CFSTR("LogScanCodes"), n);
    CFRelease(n);
    IOObjectRelease(kb);
    return (int)kr;
}

// Runs the run loop for `seconds`, collecting what arrives; prints what was typed into the terminal.
static void listen_for(const char *name, const char *ask, double seconds, io_service_t hid)
{
    phase = name;
    long long min_idle = -1;
    int typed = 0, acpi_before = nmsg;
    unsigned char keys[64];
    printf("\n>>> %s   (%d seconds, from %s)\n", ask, (int)seconds, clock_now());
    fflush(stdout);
    double end = now() + seconds;
    while (now() < end) {
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.1, false);
        unsigned char b[32];
        ssize_t r = read_keys ? read(0, b, sizeof b) : 0;      // returns at once: VMIN 0, VTIME 0
        for (ssize_t i = 0; i < r; i++)
            if (typed < (int)sizeof keys)
                keys[typed++] = b[i];
        long long idle = hid_idle_ms(hid);
        if (idle >= 0 && (min_idle < 0 || idle < min_idle))
            min_idle = idle;
    }
    printf("    result [%s]: ACPI messages %d; shortest time since any input %lld ms%s; characters typed %d", name, nmsg - acpi_before,
           min_idle, (min_idle >= 0 && min_idle < 400) ? " (= some input arrived)" : "", typed);
    if (typed) {
        printf(" (hex:");
        for (int i = 0; i < typed; i++)
            printf(" %02x", keys[i]);
        printf(")");
    }
    printf("\n");
    fflush(stdout);
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    t0 = now();

    IONotificationPortRef port = IONotificationPortCreate(0);
    if (!port) {
        printf("no notification port\n");
        return 1;
    }
    CFRunLoopAddSource(CFRunLoopGetCurrent(), IONotificationPortGetRunLoopSource(port), kCFRunLoopDefaultMode);

    // every object in the firmware (ACPI) plane, also those no driver is attached to (the screen's LCD entry is
    // one of those)
    io_iterator_t it = 0;
    int failed = 0, skipped = 0;
    io_registry_entry_t root = IORegistryGetRootEntry(0);
    if (root && IORegistryEntryCreateIterator(root, "IOACPIPlane", kIORegistryIterateRecursively, &it) == KERN_SUCCESS && it) {
        io_service_t s;
        while ((s = IOIteratorNext(it))) {
            if (!IOObjectConformsTo(s, "IOService"))
                skipped++;
            else if (ndev < MAXDEV) {
                struct dev *d = &devs[ndev];
                io_name_t nm = "";
                io_string_t path = "";
                IORegistryEntryGetName(s, nm);
                if (IORegistryEntryGetPath(s, "IOACPIPlane", path) != KERN_SUCCESS)
                    IORegistryEntryGetPath(s, kIOServicePlane, path);
                snprintf(d->name, sizeof d->name, "%s", nm);
                snprintf(d->path, sizeof d->path, "%s", path);
                if (IOServiceAddInterestNotification(port, s, kIOGeneralInterest, on_message, d, &d->note) == KERN_SUCCESS)
                    ndev++;
                else
                    failed++;
            }
            IOObjectRelease(s);
        }
        IOObjectRelease(it);
    }
    printf("listening on %d ACPI entries (%d refused, %d not services)\n", ndev, failed, skipped);
    printf("devices of interest:");
    for (int i = 0; i < ndev; i++)
        if (strstr(devs[i].name, "LCD") || strstr(devs[i].name, "VGA") || strstr(devs[i].name, "EC") || strstr(devs[i].name, "VPC") ||
            strstr(devs[i].name, "HKDV") || strstr(devs[i].name, "WM") || strstr(devs[i].name, "PS2") || strstr(devs[i].name, "KB") ||
            strstr(devs[i].name, "LID") || strstr(devs[i].name, "PNLF"))
            printf(" %s", devs[i].name);
    printf("\n");

    io_service_t hid = IOServiceGetMatchingService(0, IOServiceMatching("IOHIDSystem"));
    int plog = ps2_log(1);
    printf("PS/2 scan code logging: %s (result 0x%x)\n", plog == 0 ? "on" : (plog == -1 ? "no PS/2 keyboard driver found" : "could not be switched on"),
           (unsigned)plog);

    // the terminal hands over each key at once and does not print it
    if (isatty(0) && tcgetattr(0, &saved_tio) == 0) {
        struct termios raw = saved_tio;
        raw.c_lflag &= ~(tcflag_t)(ICANON | ECHO);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        tio_saved = 1;
        atexit(restore_tty);
        signal(SIGINT, on_signal);
        signal(SIGTERM, on_signal);
        if (tcsetattr(0, TCSANOW, &raw) == 0)
            read_keys = 1;
    }

    listen_for("hands off", "Do not touch the keyboard or the trackpad", 4, hid);
    listen_for("F5", "Press F5 three times (nothing else)", 7, hid);
    listen_for("F6", "Press F6 three times (nothing else)", 7, hid);
    listen_for("Fn+F5", "Hold Fn and press F5 three times", 7, hid);
    listen_for("Fn+F6", "Hold Fn and press F6 three times", 7, hid);
    listen_for("letter a", "Press the letter a three times (to compare)", 5, hid);
    phase = "after";

    if (plog == 0)
        printf("PS/2 scan code logging off again (result 0x%x)\n", (unsigned)ps2_log(0));
    printf("\nACPI devices that sent anything:");
    int any = 0;
    for (int i = 0; i < ndev; i++)
        if (devs[i].count) {
            printf(" %s (%d)", devs[i].name, devs[i].count);
            any = 1;
        }
    printf("%s\n", any ? "" : " none");
    restore_tty();
    return 0;
}
