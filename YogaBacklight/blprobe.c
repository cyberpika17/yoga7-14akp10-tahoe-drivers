// blprobe.c - asks macOS whether the built-in screen's brightness can be changed, and changes it, through the
// same two doors macOS's own controls use: the DisplayServices framework, and the display's parameters in IOKit.
// User space, no special rights. Build:
//   clang -O1 -o blprobe blprobe.c -framework IOKit -framework CoreFoundation -framework CoreGraphics
// Use:  blprobe info | blprobe ds <0..1> | blprobe io <0..1> | blprobe get
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <dlfcn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CoreGraphics.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/graphics/IOGraphicsLib.h>

typedef int (*ds_get_t)(CGDirectDisplayID, float *);
typedef int (*ds_set_t)(CGDirectDisplayID, float);
typedef bool (*ds_can_t)(CGDirectDisplayID);

static void *ds_handle(void)
{
    static void *h;
    if (!h) h = dlopen("/System/Library/PrivateFrameworks/DisplayServices.framework/DisplayServices", RTLD_LAZY);
    return h;
}

static io_service_t find_display(char *cls, size_t n)
{
    static const char *names[] = { "YogaBacklightDisplay", "AppleBacklightDisplay", "IOBacklightDisplay", "AppleDisplay" };
    for (unsigned i = 0; i < sizeof names / sizeof names[0]; i++) {
        io_service_t s = IOServiceGetMatchingService(0, IOServiceMatching(names[i]));
        if (s) {
            io_name_t c = "";
            IOObjectGetClass(s, c);
            snprintf(cls, n, "%s", c);
            return s;
        }
    }
    snprintf(cls, n, "none");
    return 0;
}

static void int_param(io_service_t s, const char *key)
{
    CFStringRef k = CFStringCreateWithCString(NULL, key, kCFStringEncodingUTF8);
    SInt32 v = 0, lo = 0, hi = 0;
    IOReturn r = IODisplayGetIntegerRangeParameter(s, 0, k, &v, &lo, &hi);
    if (r == kIOReturnSuccess) printf("io %s: value %d range %d..%d\n", key, (int)v, (int)lo, (int)hi);
    else printf("io %s: not present (0x%x)\n", key, (unsigned)r);
    CFRelease(k);
}

int main(int argc, char **argv)
{
    const char *cmd = argc > 1 ? argv[1] : "info";
    const CGDirectDisplayID main_id = CGMainDisplayID();
    void *h = ds_handle();
    ds_get_t ds_get = h ? (ds_get_t)dlsym(h, "DisplayServicesGetBrightness") : NULL;
    ds_set_t ds_set = h ? (ds_set_t)dlsym(h, "DisplayServicesSetBrightness") : NULL;
    ds_can_t ds_can = h ? (ds_can_t)dlsym(h, "DisplayServicesCanChangeBrightness") : NULL;
    char cls[128];
    io_service_t disp = find_display(cls, sizeof cls);

    if (!strcmp(cmd, "info")) {
        printf("main display: 0x%x, built-in per CoreGraphics: %s\n", (unsigned)main_id, CGDisplayIsBuiltin(main_id) ? "yes" : "no");
        printf("DisplayServices: %s (get %s, set %s, can %s)\n", h ? "loaded" : "not loadable", ds_get ? "yes" : "no", ds_set ? "yes" : "no", ds_can ? "yes" : "no");
        if (ds_can) printf("ds can change brightness: %s\n", ds_can(main_id) ? "yes" : "no");
        if (ds_get) { float f = -1; int r = ds_get(main_id, &f); printf("ds brightness: %.4f (rc %d)\n", f, r); }
        printf("io display object: %s\n", cls);
        if (disp) {
            float f = -1;
            IOReturn r = IODisplayGetFloatParameter(disp, 0, CFSTR("brightness"), &f);
            printf("io brightness: %.4f (rc 0x%x)\n", f, (unsigned)r);
            int_param(disp, "brightness");
            int_param(disp, "linear-brightness");
            int_param(disp, "usable-linear-brightness");
            int_param(disp, "brightness-probe");
            int_param(disp, "linear-brightness-probe");
        }
        return 0;
    }
    if (!strcmp(cmd, "get")) {
        float f = -1;
        if (ds_get && ds_get(main_id, &f) == 0) { printf("%.4f\n", f); return 0; }
        if (disp && IODisplayGetFloatParameter(disp, 0, CFSTR("brightness"), &f) == kIOReturnSuccess) { printf("%.4f\n", f); return 0; }
        printf("-1\n");
        return 1;
    }
    if ((!strcmp(cmd, "ds") || !strcmp(cmd, "io")) && argc > 2) {
        float f = (float)atof(argv[2]);
        if (f < 0) f = 0;
        if (f > 1) f = 1;
        if (cmd[0] == 'd') {
            if (!ds_set) { printf("ds set: not available\n"); return 1; }
            int r = ds_set(main_id, f);
            printf("ds set %.3f: rc %d\n", f, r);
            return r ? 1 : 0;
        }
        if (!disp) { printf("io set: no display object\n"); return 1; }
        IOReturn r = IODisplaySetFloatParameter(disp, 0, CFSTR("brightness"), f);
        printf("io set %.3f: rc 0x%x\n", f, (unsigned)r);
        return r == kIOReturnSuccess ? 0 : 1;
    }
    fprintf(stderr, "blprobe info | get | ds <0..1> | io <0..1>\n");
    return 2;
}
