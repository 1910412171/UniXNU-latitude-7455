// SPDX-License-Identifier: MIT
// Milestone M1 of the USB HID bring-up: describe a second device on the xHCI
// controller that carries the USB root disk. One port is reset, the device on
// it is addressed and its device and configuration descriptors are printed.
// Nothing is configured and no endpoint is polled, so the root disk slot, its
// rings and its DMA buffers are never touched: every failure prints one line.
#include "xhci.h"

#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>

namespace {
constexpr unsigned kDescriptorBytes = 4096;
constexpr unsigned kDevices = 2;

uint8_t *descriptors;                 // one arena buffer, allocated on first use
uint32_t attempted;                   // one bit per port number, never cleared
struct xhci_device devices[kDevices]; // addressed devices, kept for M2
unsigned devicesUsed;
bool scanned;

void printConfiguration(uint32_t port, const uint8_t *config, unsigned total)
{
    printf("Yoga HID: port=%u config=%u interfaces=%u attributes=%#x maxpower=%u\n",
           port, config[5], config[4], config[7], config[8]);
    unsigned interface = 0;
    for (unsigned at = 0; at + 2 <= total;) {
        const unsigned size = config[at], type = config[at + 1];
        if (size < 2 || size > total - at) break;
        if (type == 4 && size >= 9) {
            interface = config[at + 2];
            printf("Yoga HID: port=%u if=%u alt=%u class=%u subclass=%u protocol=%u endpoints=%u\n",
                   port, interface, config[at + 3], config[at + 5], config[at + 6],
                   config[at + 7], config[at + 4]);
        } else if (type == 5 && size >= 7) {
            const unsigned address = config[at + 2];
            printf("Yoga HID: port=%u if=%u ep=%#02x dir=%u type=%u maxpacket=%u interval=%u\n",
                   port, interface, address, address >> 7, config[at + 3] & 3u,
                   (config[at + 4] | (unsigned)config[at + 5] << 8) & 0x7ffu, config[at + 6]);
        }
        at += size;
    }
}

// 0 = the device was addressed and described, -1 = give up on this port.
int describe(struct xhci *x, struct xhci_device *d, uint32_t port, uint8_t *config)
{
    if (!xhci_reset_port(x, port)) {
        printf("Yoga HID: port=%u reset failed\n", port);
        return -1;
    }
    if (xhci_address_device(x, d, port)) {
        printf("Yoga HID: port=%u address device failed\n", port);
        return -1;
    }
    // The first eight bytes are what a low or full speed device answers before
    // its endpoint zero size is known.
    if (xhci_control(x, d, 0x80, 6, 0x0100, 0, config, 8, 1000) != 8) {
        printf("Yoga HID: port=%u device descriptor unavailable\n", port);
        return -1;
    }
    const unsigned ep0 = config[7];
    const int length = xhci_control(x, d, 0x80, 6, 0x0100, 0, config, 18, 1000);
    if (length < 18) {
        printf("Yoga HID: port=%u device descriptor short (%d)\n", port, length);
        return -1;
    }
    printf("Yoga HID: port=%u speed=%u vid=%04x pid=%04x class=%u\n",
           port, d->speed, config[8] | (unsigned)config[9] << 8,
           config[10] | (unsigned)config[11] << 8, config[4]);
    const unsigned deviceClass = config[4];
    printf("Yoga HID: port=%u usb=%x.%02x ep0=%u slot_packet=%u configurations=%u\n",
           port, config[3], config[2], ep0, d->packet0, config[17]);
    // A mismatch is not corrected here: M1 only reports what the device says.
    if (ep0 != d->packet0)
        printf("Yoga HID: port=%u ep0 mismatch descriptor=%u slot_context=%u\n",
               port, ep0, d->packet0);

    if (xhci_control(x, d, 0x80, 6, 0x0200, 0, config, 9, 1000) != 9) {
        printf("Yoga HID: port=%u configuration descriptor unavailable\n", port);
        return -1;
    }
    const unsigned total = config[2] | (unsigned)config[3] << 8;
    if (total < 9 || total > kDescriptorBytes) {
        printf("Yoga HID: port=%u configuration length %u rejected\n", port, total);
        return -1;
    }
    if (xhci_control(x, d, 0x80, 6, 0x0200, 0, config, total, 1000) != (int)total) {
        printf("Yoga HID: port=%u configuration descriptor short\n", port);
        return -1;
    }
    printConfiguration(port, config, total);
    if (deviceClass == 9) {
        // A hub has no interfaces: report how many downstream ports it hides.
        const int hub = xhci_control(x, d, 0xa0, 6, 0x2900, 0, config, 9, 1000);
        if (hub >= 7) printf("Yoga HID: port=%u hub ports=%u\n", port, config[2]);
    }
    return 0;
}
}

extern "C" int yoga_usb_hid_probe(struct xhci *x, uint32_t root_port)
{
    if (!x || !x->max_ports) return 0;
    if (!scanned) {
        scanned = true;
        printf("Yoga HID: scan ports=%u slots=%u root=%u\n", x->max_ports, x->max_slots, root_port);
    }
    if (devicesUsed == kDevices) return 0;
    if (!descriptors) descriptors = xhci_alloc(x, kDescriptorBytes, 64);
    if (!descriptors) {
        printf("Yoga HID: descriptor buffer unavailable\n");
        return -1;
    }
    // At most one device per call: the caller holds the storage bus and a long
    // probe must not become a long stall for the root disk.
    for (uint32_t port = 1; port <= x->max_ports && port < 32; ++port) {
        if (port == root_port || (attempted & (1u << port))) continue;
        if (!xhci_port_connected(x, port)) continue;
        attempted |= 1u << port;
        struct xhci_device *device = &devices[devicesUsed];
        if (describe(x, device, port, descriptors)) {
            xhci_release(x, device);
            return -1;
        }
        ++devicesUsed;
        return 1;
    }
    return 0;
}
