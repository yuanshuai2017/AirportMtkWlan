// Compare MT7922 off-channel receive filters during a live AirDrop test.
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#include <stdio.h>
#include <string.h>

int main(int argc, const char *argv[]) {
    @autoreleasepool {
        if (argc != 2 || (strcmp(argv[1], "status") && strcmp(argv[1], "open") && strcmp(argv[1], "closed"))) {
            fprintf(stderr, "Usage: awdl-rx-filter status|open|closed\n");
            return 2;
        }
        io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AirportItlwm"));
        if (!service) {
            fprintf(stderr, "AirportItlwm was not found.\n");
            return 1;
        }
        const BOOL change = strcmp(argv[1], "status") != 0;
        if (change) {
            NSDictionary *tune = @{@"offchan_rx_open": @(!strcmp(argv[1], "open"))};
            kern_return_t result = IORegistryEntrySetCFProperty(service, CFSTR("MtkAwdlTune"), (__bridge CFDictionaryRef)tune);
            if (result != KERN_SUCCESS) {
                fprintf(stderr, "MtkAwdlTune returned 0x%08x. Changing the filter requires Step 6 and administrator privileges.\n", result);
                IOObjectRelease(service);
                return 1;
            }
        }
        NSString *stats = CFBridgingRelease(IORegistryEntryCreateCFProperty(service, CFSTR("MtkAwdlOffchanStats"), kCFAllocatorDefault, 0));
        IOObjectRelease(service);
        if (![stats isKindOfClass:[NSString class]]) {
            fprintf(stderr, "Off-channel statistics are unavailable.\n");
            return 1;
        }
        puts(stats.UTF8String);
        return 0;
    }
}
