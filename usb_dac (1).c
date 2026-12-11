/*
 * usb_dac.c - USB UAC1 driver code (built straight into the kernel-mode EBOOT)
 * Exposes "Sony Media Engine + WM8973G" (16-bit / 44.1 kHz stereo UAC1)
 */

#include <pspkernel.h>
#include <pspsdk.h>
#include <pspusb.h>
#include <pspusbbus.h>
#include <string.h>
#include <stdint.h>
#include "usb_dac.h"


#define DRIVER_NAME          "PSPUAC1Driver"
#define USB_PID_PSP_DAC      0x1CB8
#define USB_VID_SONY         0x054C
#define UAC_MAX_PACKET_SIZE  180
#define UAC_NOMINAL_PKT_SIZE 176

static volatile int g_running          = 0;
static volatile int g_usb_attached     = 0;
static volatile int g_streaming_active = 0;
static volatile int g_tone_enabled     = 0;
static volatile int g_reg_err          = 0;
static SceUID g_usb_thid               = -1;

/* Simple 100-sample 440Hz lookup table (~44100 / 440 = 100.2 samples/cycle) */
static const int16_t g_sine_440[100] = {
        0,  1028,  2052,  3068,  4072,  5060,  6028,  6972,  7888,  8773,
     9622, 10434, 11204, 11930, 12609, 13238, 13815, 14337, 14802, 15209,
    15556, 15842, 16065, 16225, 16321, 16353, 16321, 16225, 16065, 15842,
    15556, 15209, 14802, 14337, 13815, 13238, 12609, 11930, 11204, 10434,
     9622,  8773,  7888,  6972,  6028,  5060,  4072,  3068,  2052,  1028,
        0, -1028, -2052, -3068, -4072, -5060, -6028, -6972, -7888, -8773,
    -9622,-10434,-11204,-11930,-12609,-13238,-13815,-14337,-14802,-15209,
   -15556,-15842,-16065,-16225,-16321,-16353,-16321,-16225,-16065,-15842,
   -15556,-15209,-14802,-14337,-13815,-13238,-12609,-11930,-11204,-10434,
    -9622, -8773, -7888, -6972, -6028, -5060, -4072, -3068, -2052, -1028
};
static unsigned int g_sine_idx = 0;

static struct DeviceDescriptor g_dev_desc __attribute__((aligned(16))) = {
    .bLength            = 18,
    .bDescriptorType    = 0x01,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = 0x00,
    .bDeviceSubClass    = 0x00,
    .bDeviceProtocol    = 0x00,
    .bMaxPacketSize     = 64,
    .idVendor           = USB_VID_SONY,
    .idProduct          = USB_PID_PSP_DAC,
    .bcdDevice          = 0x0100,
    .iManufacturer      = 1,
    .iProduct           = 2,
    .iSerialNumber      = 3,
    .bNumConfigurations = 1
};

static struct EndpointDescriptor g_ep_desc[1] __attribute__((aligned(16))) = {
    {
        .bLength          = 7,
        .bDescriptorType  = 0x05,
        .bEndpointAddress = 0x81,
        .bmAttributes     = 0x01,
        .wMaxPacketSize   = UAC_MAX_PACKET_SIZE,
        .bInterval        = 1
    }
};

static struct InterfaceDescriptor g_if_desc[2] __attribute__((aligned(16))) = {
    {
        .bLength            = 9,
        .bDescriptorType    = 0x04,
        .bInterfaceNumber   = 0,
        .bAlternateSetting  = 0,
        .bNumEndpoints      = 0,
        .bInterfaceClass    = 0x01,
        .bInterfaceSubClass = 0x01,
        .bInterfaceProtocol = 0,
        .iInterface         = 0
    },
    {
        .bLength            = 9,
        .bDescriptorType    = 0x04,
        .bInterfaceNumber   = 1,
        .bAlternateSetting  = 0,
        .bNumEndpoints      = 1,
        .bInterfaceClass    = 0x01,
        .bInterfaceSubClass = 0x02,
        .bInterfaceProtocol = 0,
        .iInterface         = 0
    }
};

static struct UsbInterfaces g_usb_infs __attribute__((aligned(16))) = {
    .infp = { &g_if_desc[0], &g_if_desc[1] },
    .num  = 2
};

static struct ConfigDescriptor g_conf_desc __attribute__((aligned(16))) = {
    .bLength             = 9,
    .bDescriptorType     = 0x02,
    .wTotalLength        = 9 + 9 + 9 + 7,
    .bNumInterfaces      = 2,
    .bConfigurationValue = 1,
    .iConfiguration      = 0,
    .bmAttributes        = 0x80,
    .bMaxPower           = 0x32
};

static struct UsbConfiguration g_usb_conf __attribute__((aligned(16))) = {
    .confp = &g_conf_desc,
    .infs  = &g_usb_infs,
    .infp  = g_if_desc,
    .endp  = g_ep_desc
};

static struct StringDescriptor g_str_product __attribute__((aligned(16))) = {
    .bLength = 56, .bDescriptorType = 0x03,
    .bString = {
        'S','o','n','y',' ','M','e','d','i','a',' ',
        'E','n','g','i','n','e',' ','+',' ',
        'W','M','8','9','7','3','G'
    }
};

static struct UsbEndpoint g_endpoints[2] = {
    { 0, 0, 0 },
    { 1, 0, 0 }
};

static int usb_recvctl(int arg1, int arg2, struct DeviceRequest *req)
{
    (void)arg1; (void)arg2;
    if (!req) return 0;
    if ((req->bmRequestType & 0x1F) == 0x01 && req->bRequest == 0x0B) {
        if (req->wIndex == 1) {
            g_streaming_active = (req->wValue == 1) ? 1 : 0;
        }
    }
    return 0;
}

static int usb_attach(int speed, void *arg2, void *arg3)
{
    (void)speed; (void)arg2; (void)arg3;
    g_usb_attached = 1;
    return 0;
}

static int usb_detach(int arg1, int arg2, int arg3)
{
    (void)arg1; (void)arg2; (void)arg3;
    g_usb_attached = 0;
    g_streaming_active = 0;
    return 0;
}

static int usb_start_func(int size, void *args)
{
    (void)size; (void)args;
    return 0;
}

static int usb_stop_func(int size, void *args)
{
    (void)size; (void)args;
    g_streaming_active = 0;
    return 0;
}

static struct UsbDriver g_uac1_driver = {
    .name       = DRIVER_NAME,
    .endpoints  = 2,
    .endp       = g_endpoints,
    .intp       = NULL,
    .devp_hi    = &g_dev_desc,
    .confp_hi   = &g_usb_conf,
    .devp       = &g_dev_desc,
    .confp      = &g_usb_conf,
    .str        = &g_str_product,
    .recvctl    = usb_recvctl,
    .func28     = NULL,
    .attach     = usb_attach,
    .detach     = usb_detach,
    .unk34      = 0,
    .start_func = usb_start_func,
    .stop_func  = usb_stop_func,
    .link       = NULL
};

static uint8_t g_tx_pkt[UAC_MAX_PACKET_SIZE] __attribute__((aligned(64)));
static struct UsbdDeviceReq g_tx_req __attribute__((aligned(64)));

static int usb_stream_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;
    while (g_running) {
        if (g_usb_attached && g_streaming_active) {
            int16_t *out = (int16_t *)g_tx_pkt;
            int frames = UAC_NOMINAL_PKT_SIZE / 4;
            for (int i = 0; i < frames; i++) {
                int16_t s = g_tone_enabled ? g_sine_440[g_sine_idx] : 0;
                g_sine_idx = (g_sine_idx + 1) % 100;
                out[i * 2]     = s;
                out[i * 2 + 1] = s;
            }
            sceKernelDcacheWritebackInvalidateRange(g_tx_pkt, UAC_MAX_PACKET_SIZE);
            memset(&g_tx_req, 0, sizeof(g_tx_req));
            g_tx_req.endp = &g_endpoints[1];
            g_tx_req.data = g_tx_pkt;
            g_tx_req.size = UAC_NOMINAL_PKT_SIZE;
            sceUsbbdReqSend(&g_tx_req);
            sceKernelDelayThread(1000);
        } else {
            sceKernelDelayThread(20000);
        }
    }
    return 0;
}

int uac1_start(void)
{
    u32 k1 = pspSdkSetK1(0);
    g_running = 1;

    /* Load/start the firmware USB driver. Done with the raw kernel calls
     * (not pspSdkLoadStartModule) because that helper needs libc's stpcpy,
     * which doesn't exist in a -nostdlib kernel PRX. If usb.prx is already
     * loaded this just returns an error, which is fine to ignore. */
    SceUID usb_mod = sceKernelLoadModule("flash0:/kd/usb.prx", 0, NULL);
    if (usb_mod >= 0) {
        int status = 0;
        sceKernelStartModule(usb_mod, 0, NULL, &status, NULL);
    }
    /* usb.prx was loaded AFTER this program started, so our sceUsb and sceUsbbd
     * imports are still unlinked (error 0x8002013A). Link them now. */
    pspSdkFixupImports(sceKernelGetModuleIdByAddress((const void *)uac1_start));
    int r = sceUsbStart(PSP_USBBUS_DRIVERNAME, 0, NULL);
    if (r >= 0) {
        g_reg_err = sceUsbbdRegister(&g_uac1_driver);
        r = g_reg_err;
    } else {
        g_reg_err = r;
    }

    if (g_reg_err >= 0) {
        sceUsbStart(DRIVER_NAME, 0, NULL);
        sceUsbActivate(USB_PID_PSP_DAC);
        g_usb_thid = sceKernelCreateThread("uac1_tx", usb_stream_thread, 0x18, 0x2000, 0, NULL);
        if (g_usb_thid >= 0) {
            sceKernelStartThread(g_usb_thid, 0, NULL);
        }
    }

    pspSdkSetK1(k1);
    return r;
}

int uac1_stop(void)
{
    u32 k1 = pspSdkSetK1(0);
    g_running = 0;
    g_streaming_active = 0;

    if (g_usb_thid >= 0) {
        sceKernelWaitThreadEnd(g_usb_thid, NULL);
        sceKernelDeleteThread(g_usb_thid);
        g_usb_thid = -1;
    }
    sceUsbDeactivate(USB_PID_PSP_DAC);
    sceUsbStop(DRIVER_NAME, 0, NULL);
    sceUsbStop(PSP_USBBUS_DRIVERNAME, 0, NULL);
    sceUsbbdUnregister(&g_uac1_driver);

    pspSdkSetK1(k1);
    return 0;
}

void uac1_get_status(int *attached, int *streaming, int *reg_err)
{
    u32 k1 = pspSdkSetK1(0);
    if (attached)  *attached  = g_usb_attached;
    if (streaming) *streaming = g_streaming_active;
    if (reg_err)   *reg_err   = g_reg_err;
    pspSdkSetK1(k1);
}

void uac1_set_tone(int enable)
{
    u32 k1 = pspSdkSetK1(0);
    g_tone_enabled = enable ? 1 : 0;
    pspSdkSetK1(k1);
}

