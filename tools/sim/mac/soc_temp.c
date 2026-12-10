// This Mac's temperature sensors (Apple Silicon), degC, from the IOHID temperature services (no root needed).
// Every second prints one line per sensor, "name<TAB>degC", then an empty line.
//   clang -O2 -framework IOKit -framework CoreFoundation soc_temp.c -o soc_temp
#include <IOKit/hidsystem/IOHIDEventSystemClient.h>
#include <CoreFoundation/CoreFoundation.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
typedef struct __IOHIDEvent *IOHIDEventRef;
typedef struct __IOHIDServiceClient *IOHIDServiceClientRef;
IOHIDEventSystemClientRef IOHIDEventSystemClientCreate(CFAllocatorRef);
int IOHIDEventSystemClientSetMatching(IOHIDEventSystemClientRef, CFDictionaryRef);
IOHIDEventRef IOHIDServiceClientCopyEvent(IOHIDServiceClientRef, int64_t, int32_t, int64_t);
CFTypeRef IOHIDServiceClientCopyProperty(IOHIDServiceClientRef, CFStringRef);
double IOHIDEventGetFloatValue(IOHIDEventRef, int32_t);
#define kIOHIDEventTypeTemperature 15
#define FIELD(t) ((t) << 16)
int main(void) {
    IOHIDEventSystemClientRef sys = IOHIDEventSystemClientCreate(kCFAllocatorDefault);
    int page = 0xff00, usage = 5;
    CFNumberRef p = CFNumberCreate(NULL, kCFNumberIntType, &page), u = CFNumberCreate(NULL, kCFNumberIntType, &usage);
    const void *k[] = { CFSTR("PrimaryUsagePage"), CFSTR("PrimaryUsage") }, *v[] = { p, u };
    CFDictionaryRef m = CFDictionaryCreate(NULL, k, v, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    IOHIDEventSystemClientSetMatching(sys, m);
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (;;) {
        CFArrayRef svcs = IOHIDEventSystemClientCopyServices(sys);
        for (CFIndex i = 0; svcs && i < CFArrayGetCount(svcs); i++) {
            IOHIDServiceClientRef s = (IOHIDServiceClientRef)CFArrayGetValueAtIndex(svcs, i);
            CFStringRef name = IOHIDServiceClientCopyProperty(s, CFSTR("Product"));
            char n[128] = "";
            if (name) { CFStringGetCString(name, n, sizeof n, kCFStringEncodingUTF8); CFRelease(name); }
            IOHIDEventRef e = IOHIDServiceClientCopyEvent(s, kIOHIDEventTypeTemperature, 0, 0);
            if (!e) continue;
            double t = IOHIDEventGetFloatValue(e, FIELD(kIOHIDEventTypeTemperature));
            CFRelease(e);
            if (n[0] && t > -40 && t < 150) printf("%s\t%.2f\n", n, t);
        }
        if (svcs) CFRelease(svcs);
        printf("\n");
        sleep(1);
    }
}
