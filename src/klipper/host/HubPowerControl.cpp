/**
 * @file HubPowerControl.cpp
 * @brief See HubPowerControl.hpp — libusb-1.0 port of hub-ctrl.c.
 */

#include "tether/klipper/host/HubPowerControl.hpp"

#ifdef TETHER_HAVE_LIBUSB

#include <libusb-1.0/libusb.h>

namespace tether::klipper::host {
namespace {

// hub-ctrl.c constants
constexpr uint8_t kUsbClassHub = 0x09;
constexpr uint8_t kUsbReqGetDescriptor = 0x06;
constexpr uint8_t kUsbReqClearFeature = 0x01;
constexpr uint8_t kUsbReqSetFeature = 0x03;
constexpr uint8_t kUsbReqTypeClassOther = 0x23; // CLASS | RECIP_OTHER, OUT
constexpr uint8_t kUsbReqTypeClassDeviceIn = 0xA0; // IN | CLASS | DEVICE
constexpr uint16_t kUsbDtHub = 0x29;
constexpr uint8_t kUsbPortFeatPower = 0x08;
constexpr int kCtrlTimeoutMs = 1000;
constexpr int kHubIndex = 0;  // upstream -h 0
constexpr int kPort = 2;      // upstream -P 2

// wHubCharacteristics bits (hub-ctrl.c HUB_CHAR_*)
constexpr uint16_t kHubCharLpsm = 0x0003;
constexpr uint16_t kHubCharPortInd = 0x0080;

struct HubInfo {
    libusb_device_handle* handle = nullptr;
};

// Mirror of usb_find_hubs(): enumerate hub-class devices, keep the first
// kHubIndex hubs that support power switching (upstream skips hubs with
// no port indicators AND ganged/no power switching).
bool findHub(libusb_context* ctx, HubInfo& out)
{
    libusb_device** list = nullptr;
    ssize_t count = libusb_get_device_list(ctx, &list);
    if (count <= 0)
        return false;

    int hubIndex = 0;
    bool found = false;
    for (ssize_t i = 0; i < count && !found; ++i) {
        libusb_device_descriptor desc {};
        if (libusb_get_device_descriptor(list[i], &desc) != 0 ||
            desc.bDeviceClass != kUsbClassHub)
            continue;

        libusb_device_handle* handle = nullptr;
        if (libusb_open(list[i], &handle) != 0 || !handle)
            continue;

        uint8_t buf[1024] {};
        int len = libusb_control_transfer(
            handle, kUsbReqTypeClassDeviceIn, kUsbReqGetDescriptor,
            static_cast<uint16_t>(kUsbDtHub << 8), 0, buf,
            sizeof(buf), kCtrlTimeoutMs);
        // struct usb_hub_descriptor is 8 bytes; upstream requires len > 8.
        if (len <= 8) {
            libusb_close(handle);
            continue;
        }

        const uint16_t chars =
            static_cast<uint16_t>(buf[3] | (buf[4] << 8));
        if (!(chars & kHubCharPortInd) &&
            (chars & kHubCharLpsm) >= 2) {
            libusb_close(handle);
            continue;
        }

        if (hubIndex == kHubIndex) {
            out.handle = handle;
            found = true;
        } else {
            ++hubIndex;
            libusb_close(handle);
        }
    }
    libusb_free_device_list(list, 1);
    return found;
}

} // namespace

bool setUsbHubPortPower(bool enablePower)
{
    libusb_context* ctx = nullptr;
    if (libusb_init(&ctx) != 0)
        return false;

    HubInfo hub;
    bool ok = findHub(ctx, hub);
    if (ok) {
        const uint8_t request =
            enablePower ? kUsbReqSetFeature : kUsbReqClearFeature;
        int ret = libusb_control_transfer(
            hub.handle, kUsbReqTypeClassOther, request, kUsbPortFeatPower,
            static_cast<uint16_t>(kPort), nullptr, 0, kCtrlTimeoutMs);
        ok = ret >= 0;
        libusb_close(hub.handle);
    }
    libusb_exit(ctx);
    return ok;
}

} // namespace tether::klipper::host

#else // !TETHER_HAVE_LIBUSB

namespace tether::klipper::host {
bool setUsbHubPortPower(bool) { return false; }
} // namespace tether::klipper::host

#endif
