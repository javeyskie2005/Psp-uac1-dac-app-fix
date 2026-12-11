/*
 * usb_dac_kern.prx - kernel-side USB UAC1 driver for the PSP USB DAC app.
 * Started by the EBOOT, which passes a pointer to a dac_shared_t.
 * Every step writes its progress/return value into that struct so the EBOOT
 * can show exactly where things stop.
 */

#include <pspkernel.h>
#include <pspsdk.h>
#include <pspusb.h>
#include <pspusbbus.h>
#include <string.h>
#include <stdint.h>
#include "shared.h"

PSP_MODULE_INFO("usb_dac_kern", PSP_MODULE_KERNEL, 1, 0);
PSP_NO_CREATE_MAIN_THREAD();

#define DRIVER_NAME          "PSPUAC1Driver"
#define USB_PID_PSP_DAC      0x1CB8
#define USB_VID_SONY         0x054C
#define UAC_MAX_PACKET_SIZE  180
#define UAC_NOMINAL_PKT_SIZE 176

static dac_shared_t *sh = NULL;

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

/* Interface list the bus driver reads. NULL here crashed sceUsbbdRegister. */
static struct UsbInterface g_interp = { -1, 0, 2 };

/* An extra interface-descriptor block, same layout as UsbData.interdesc */
struct IfBlock {
    unsigned char desc[12];
    void *pendp;
    unsigned char pad[32];
} __attribute__((packed));

/* The PSP USB hardware needs the descriptors in the SDK's padded "UsbData"
 * layout, with pointers between the pieces. [0] = high-speed, [1] = full-speed. */
static struct UsbData g_usbdata[2] __attribute__((aligned(64)));
static struct IfBlock g_ifblock2[2] __attribute__((aligned(64)));

static void fill_usbdata(void)
{
    memset(g_usbdata, 0, sizeof(g_usbdata));
    memset(g_ifblock2, 0, sizeof(g_ifblock2));

    for (int i = 0; i < 2; i++) {
        struct UsbData *u = &g_usbdata[i];

        memcpy(u->devdesc, &g_dev_desc, sizeof(g_dev_desc));

        u->config.pconfdesc   = &u->confdesc;
        u->config.pinterfaces = &u->interfaces;
        u->config.pinterdesc  = &u->interdesc;
        u->config.pendp       = &u->endp[0];

        memcpy(u->confdesc.desc, &g_conf_desc, sizeof(g_conf_desc));
        u->confdesc.pinterfaces = &u->interfaces;

        /* interface 0: AudioControl (no endpoints) */
        memcpy(u->interdesc.desc, &g_if_desc[0], sizeof(g_if_desc[0]));
        u->interdesc.pendp = &u->endp[0];

        /* interface 1: AudioStreaming (1 iso IN endpoint) */
        memcpy(g_ifblock2[i].desc, &g_if_desc[1], sizeof(g_if_desc[1]));
        g_ifblock2[i].pendp = &u->endp[0];

        u->interfaces.pinterdesc[0] = &u->interdesc;
        u->interfaces.pinterdesc[1] = &g_ifblock2[i];
        u->interfaces.intcount      = 2;

        memcpy(u->endp[0].desc, &g_ep_desc[0], sizeof(g_ep_desc[0]));
    }
    sceKernelDcacheWritebackAll();
}

static int usb_recvctl(int arg1, int arg2, struct DeviceRequest *req)
{
    (void)arg1; (void)arg2;
    if (!req) return 0;
    if ((req->bmRequestType & 0x1F) == 0x01 && req->bRequest == 0x0B) {
        if (req->wIndex == 1) {
            sh->streaming = (req->wValue == 1) ? 1 : 0;
        }
    }
    return 0;
}

static int usb_attach(int speed, void *arg2, void *arg3)
{
    (void)speed; (void)arg2; (void)arg3;
    sh->attached = 1;
    return 0;
}

static int usb_detach(int arg1, int arg2, int arg3)
{
    (void)arg1; (void)arg2; (void)arg3;
    sh->attached = 0;
    sh->streaming = 0;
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
    sh->streaming = 0;
    return 0;
}

static struct UsbDriver g_uac1_driver = {
    .name       = DRIVER_NAME,
    .endpoints  = 2,
    .endp       = g_endpoints,
    .intp       = &g_interp,
    .devp_hi    = g_usbdata[0].devdesc,
    .confp_hi   = &g_usbdata[0].config,
    .devp       = g_usbdata[1].devdesc,
    .confp      = &g_usbdata[1].config,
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

/* Record "starting step n" (so a crash inside it is visible), run it, record result. */
#define BEGIN(n)      do { sh->step = (n); sceKernelDelayThread(250000); } while (0)
#define FINISH(n, v)  do { sh->ret[(n)] = (v); sceKernelDelayThread(250000); } while (0)

static int usb_ctl_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;
    int r;

    BEGIN(ST_BUS_START);
    r = sceUsbStart(PSP_USBBUS_DRIVERNAME, 0, NULL);
    FINISH(ST_BUS_START, r);

    if (r >= 0) {
        fill_usbdata();
        BEGIN(ST_REGISTER);
        r = sceUsbbdRegister(&g_uac1_driver);
        FINISH(ST_REGISTER, r);
    }

    if (r >= 0) {
        BEGIN(ST_DRV_START);
        r = sceUsbStart(DRIVER_NAME, 0, NULL);
        FINISH(ST_DRV_START, r);

        BEGIN(ST_ACTIVATE);
        r = sceUsbActivate(USB_PID_PSP_DAC);
        FINISH(ST_ACTIVATE, r);

        sh->step = ST_RUNNING;
        sh->ret[ST_RUNNING] = 0;

        while (!sh->quit) {
            if (sh->attached && sh->streaming) {
                int16_t *out = (int16_t *)g_tx_pkt;
                int frames = UAC_NOMINAL_PKT_SIZE / 4;
                for (int i = 0; i < frames; i++) {
                    int16_t s = sh->tone ? g_sine_440[g_sine_idx] : 0;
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

        sceUsbDeactivate(USB_PID_PSP_DAC);
        sceUsbStop(DRIVER_NAME, 0, NULL);
        sceUsbStop(PSP_USBBUS_DRIVERNAME, 0, NULL);
        sceUsbbdUnregister(&g_uac1_driver);
    }

    sh->done = 1;
    return 0;
}

int module_start(SceSize args, void *argp)
{
    if (args < sizeof(void *) || !argp) {
        return 1;
    }
    sh = *(dac_shared_t **)argp;

    sh->step = ST_THREAD;
    SceUID thid = sceKernelCreateThread("uac1_ctl", usb_ctl_thread, 0x18, 0x4000, 0, NULL);
    sh->ret[ST_THREAD] = thid;
    if (thid >= 0) {
        sceKernelStartThread(thid, 0, NULL);
    }
    return 0;
}

int module_stop(SceSize args, void *argp)
{
    (void)args; (void)argp;
    return 0;
}
