/*
 * usb_dac_kern.prx - kernel-side USB Audio Class 1 *speaker* (phone -> PSP).
 *
 * The EBOOT starts this module and passes a pointer to a dac_shared_t.
 * Descriptors follow the PSP/Vita "udcd" layout:
 *   config  -> config descriptor (24B: 9B + settings* + extra* + extraLen)
 *           -> settings[] (12B each: descriptors*, alt, numDescriptors) one per interface
 *           -> interface descriptors (24B each: 9B + endpoints* + extra* + extraLen)
 *           -> endpoint descriptors (16B each: 7B + extra* + extraLen)
 * "extra" carries the audio-class (class-specific) descriptors.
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

#define DRIVER_NAME     "PSPUAC1Driver"
#define USB_PID_PSP_DAC 0x1CB8
#define USB_VID_SONY    0x054C

#define RX_NREQ 4
#define RX_SZ   192

static dac_shared_t *sh = NULL;

/* ------------------------------------------------------------------ */
/* descriptors                                                         */
/* ------------------------------------------------------------------ */

static const uint8_t k_dev_desc[18] = {
    18, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 64,
    (USB_VID_SONY & 0xFF), (USB_VID_SONY >> 8),
    (USB_PID_PSP_DAC & 0xFF), (USB_PID_PSP_DAC >> 8),
    0x00, 0x01, 1, 2, 3, 1
};

/* AudioControl class-specific: header + input terminal (USB stream) + output terminal (headphones) */
static const uint8_t k_ac_extra[30] = {
    0x09, 0x24, 0x01, 0x00, 0x01, 0x1E, 0x00, 0x01, 0x01,
    0x0C, 0x24, 0x02, 0x01, 0x01, 0x01, 0x00, 0x02, 0x03, 0x00, 0x00, 0x00,
    0x09, 0x24, 0x03, 0x02, 0x02, 0x03, 0x00, 0x01, 0x00
};
/* AudioStreaming class-specific: general (PCM) + format type I (2ch, 16bit, 44100) */
static const uint8_t k_as_extra[18] = {
    0x07, 0x24, 0x01, 0x01, 0x01, 0x01, 0x00,
    0x0B, 0x24, 0x02, 0x01, 0x02, 0x02, 0x10, 0x01, 0x44, 0xAC, 0x00
};
/* class-specific isochronous endpoint */
static const uint8_t k_cs_ep[7] = { 0x07, 0x25, 0x01, 0x00, 0x00, 0x00, 0x00 };

typedef struct {
    uint8_t  devdesc[20];
    uint32_t cfg[4];            /* configDescriptors*, settings*, interfaceDescriptors*, endpointDescriptors* */
    uint8_t  confdesc[24];
    uint32_t settings[2][3];    /* {descriptors*, alternateSetting, numDescriptors} per interface */
    uint8_t  ifd_ac[24];
    uint8_t  ifd_as[2][24];
    uint8_t  endp[16];
    uint8_t  ac_extra[32];
    uint8_t  as_extra[20];
    uint8_t  cs_ep[8];
} uac_set_t;

static uac_set_t g_set[2] __attribute__((aligned(64)));   /* [0] hi-speed, [1] full-speed */

static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

/* Variants D/E: the v4 layout that the firmware is KNOWN to accept at start-up
 * (one "interfaces" entry whose 2nd/3rd words are {ifblock2*, 2}).  D keeps the
 * old IN endpoint 0x81, E uses the OUT endpoint 0x01 we really want. */
static void build_legacy(uac_set_t *s, int out_ep)
{
    memset(s, 0, sizeof(*s));
    memcpy(s->devdesc, k_dev_desc, sizeof(k_dev_desc));

    uint8_t cd[9] = { 9, 0x02, 34, 0, 2, 1, 0, 0x80, 0x32 };
    memcpy(s->confdesc, cd, 9);
    put32(&s->confdesc[12], (uint32_t)s->settings[0]);

    uint8_t ac[9] = { 9, 0x04, 0, 0, 0, 0x01, 0x01, 0x00, 0 };
    memcpy(s->ifd_ac, ac, 9);
    put32(&s->ifd_ac[12], (uint32_t)s->endp);

    uint8_t as[9] = { 9, 0x04, 1, 0, 1, 0x01, 0x02, 0x00, 0 };
    memcpy(s->ifd_as[1], as, 9);            /* ifd_as[0] stays zero, like the old pad bytes */
    put32(&s->ifd_as[1][12], (uint32_t)s->endp);

    uint8_t ep[8] = { 7, 0x05, (uint8_t)(out_ep ? 0x01 : 0x81), 0x01, RX_SZ - 12, 0x00, 1, 0 };
    memcpy(s->endp, ep, 8);

    s->settings[0][0] = (uint32_t)s->ifd_ac;
    s->settings[0][1] = (uint32_t)s->ifd_as[1];
    s->settings[0][2] = 2;

    s->cfg[0] = (uint32_t)s->confdesc;
    s->cfg[1] = (uint32_t)s->settings[0];
    s->cfg[2] = (uint32_t)s->ifd_ac;
    s->cfg[3] = (uint32_t)s->endp;
}

/* Variants A/B/C ("flat"): same shape as the layout the firmware accepts (D/E),
 * but the single "settings" entry now points at a CONTIGUOUS array holding every
 * interface descriptor in order: [AudioControl, AudioStreaming alt0, alt1].
 * The firmware serialises that array in order, so the host should see all of them.
 *   A = alt0 + alt1 + audio extras      B = same, no audio extras
 *   C = only one AudioStreaming setting (endpoint in alt 0) + audio extras */
static void build_flat(uac_set_t *s, int variant, int hs)
{
    /* F (5) = no extras, and NO endpoint at all;  G (6) = no extras, BULK endpoint */
    const int no_ep   = (variant == 5);
    const int bulk    = (variant == 6);
    const int extras  = (variant != 1 && variant != 5 && variant != 6);
    const int two_alt = (variant != 2);

    memset(s, 0, sizeof(*s));
    memcpy(s->devdesc, k_dev_desc, sizeof(k_dev_desc));
    memcpy(s->ac_extra, k_ac_extra, sizeof(k_ac_extra));
    memcpy(s->as_extra, k_as_extra, sizeof(k_as_extra));
    memcpy(s->cs_ep, k_cs_ep, sizeof(k_cs_ep));

    const int ndesc = two_alt ? 3 : 2;
    int total = 9 + ndesc * 9 + (no_ep ? 0 : 7);
    if (extras) total += 30 + 18 + 7;

    uint8_t cd[9] = { 9, 0x02, (uint8_t)(total & 0xFF), (uint8_t)(total >> 8), 2, 1, 0, 0x80, 0x32 };
    memcpy(s->confdesc, cd, 9);
    put32(&s->confdesc[12], (uint32_t)s->settings[0]);

    /* [0] AudioControl */
    uint8_t ac[9] = { 9, 0x04, 0, 0, 0, 0x01, 0x01, 0x00, 0 };
    memcpy(s->ifd_ac, ac, 9);
    put32(&s->ifd_ac[12], (uint32_t)s->endp);
    put32(&s->ifd_ac[16], extras ? (uint32_t)s->ac_extra : 0);
    put32(&s->ifd_ac[20], extras ? 30 : 0);

    int n = 0;
    if (two_alt) {
        /* [1] AudioStreaming alt 0 (no endpoint) */
        uint8_t a0[9] = { 9, 0x04, 1, 0, 0, 0x01, 0x02, 0x00, 0 };
        memcpy(s->ifd_as[0], a0, 9);
        put32(&s->ifd_as[0][12], (uint32_t)s->endp);
        n = 1;
    }
    /* [last] AudioStreaming with the isochronous OUT endpoint */
    uint8_t a1[9] = { 9, 0x04, 1, (uint8_t)(two_alt ? 1 : 0), (uint8_t)(no_ep ? 0 : 1), 0x01, 0x02, 0x00, 0 };
    memcpy(s->ifd_as[n], a1, 9);
    put32(&s->ifd_as[n][12], (uint32_t)s->endp);
    put32(&s->ifd_as[n][16], extras ? (uint32_t)s->as_extra : 0);
    put32(&s->ifd_as[n][20], extras ? 18 : 0);

    /* isochronous OUT endpoint 0x01 (host -> PSP) */
    uint16_t mps = bulk ? (hs ? 512 : 64) : (RX_SZ - 12);
    uint8_t ep[8] = { 7, 0x05, 0x01, (uint8_t)(bulk ? 0x02 : 0x01), (uint8_t)(mps & 0xFF), (uint8_t)(mps >> 8),
                      (uint8_t)(bulk ? 0 : 1), 0 };
    memcpy(s->endp, ep, 8);
    put32(&s->endp[8],  extras ? (uint32_t)s->cs_ep : 0);
    put32(&s->endp[12], extras ? 7 : 0);

    s->settings[0][0] = (uint32_t)s->ifd_ac;     /* start of the contiguous array */
    s->settings[0][1] = 0;
    s->settings[0][2] = (uint32_t)ndesc;

    s->cfg[0] = (uint32_t)s->confdesc;
    s->cfg[1] = (uint32_t)s->settings[0];
    s->cfg[2] = (uint32_t)s->ifd_ac;
    s->cfg[3] = (uint32_t)s->endp;
}

static void build_set(uac_set_t *s, int variant, int hs)
{
    if (variant == 3) { build_legacy(s, 0); return; }
    if (variant == 4) { build_legacy(s, 1); return; }
    build_flat(s, variant, hs);
}

static struct StringDescriptor g_str_product __attribute__((aligned(16))) = {
    .bLength = 56, .bDescriptorType = 0x03,
    .bString = {
        'S','o','n','y',' ','M','e','d','i','a',' ',
        'E','n','g','i','n','e',' ','+',' ',
        'W','M','8','9','7','3','G'
    }
};

static struct UsbEndpoint g_endpoints[2] = { { 0, 0, 0 }, { 1, 0, 0 } };
static struct UsbInterface g_interp = { -1, 0, 2 };

/* ------------------------------------------------------------------ */
/* receive path: host -> PSP isochronous OUT                           */
/* ------------------------------------------------------------------ */

static uint8_t g_rx_buf[RX_NREQ][RX_SZ] __attribute__((aligned(64)));
static struct UsbdDeviceReq g_rx_req[RX_NREQ] __attribute__((aligned(64)));
static volatile int g_rx_on = 0;
static volatile int g_pending_rx = -1;      /* -1 none, 0 stop, 1 start (set from recvctl) */

static int rx_queue(int i);

static void ring_write(const uint8_t *src, unsigned int n)
{
    unsigned int wr = sh->ring_wr, rd = sh->ring_rd;
    if (RING_SZ - (wr - rd) < n) return;              /* full: drop */
    for (unsigned int k = 0; k < n; k++) {
        sh->ring[(wr + k) & (RING_SZ - 1)] = src[k];
    }
    sh->ring_wr = wr + n;
}

static int rx_done(struct UsbdDeviceReq *r)
{
    int i = (int)(intptr_t)r->arg;
    sh->rx_calls++;
    sh->rx_ret = r->retcode;
    if (r->retcode == 0) {
        if (r->recvsize > 0) {
            sceKernelDcacheWritebackInvalidateRange(r->data, RX_SZ);
            ring_write((const uint8_t *)r->data, (unsigned int)r->recvsize);
            sh->rx_bytes += (unsigned int)r->recvsize;
        } else {
            sh->rx_zero++;
        }
        if (g_rx_on && i >= 0 && i < RX_NREQ) {
            rx_queue(i);
        }
    }
    return 0;
}

static int rx_queue(int i)
{
    struct UsbdDeviceReq *r = &g_rx_req[i];
    memset(r, 0, sizeof(*r));
    r->endp = &g_endpoints[1];
    r->data = g_rx_buf[i];
    r->size = RX_SZ;
    r->func = (void *)rx_done;
    r->arg  = (void *)(intptr_t)i;
    sceKernelDcacheWritebackInvalidateRange(g_rx_buf[i], RX_SZ);
    int e = sceUsbbdReqRecv(r);
    if (e < 0) sh->rx_qerr = e;
    return e;
}

static void rx_start(void)
{
    if (g_rx_on) return;
    g_rx_on = 1;
    sh->streaming = 1;
    for (int i = 0; i < RX_NREQ; i++) rx_queue(i);
}

static void rx_stop(void)
{
    if (!g_rx_on) return;
    g_rx_on = 0;
    sh->streaming = 0;
    sceUsbbdReqCancelAll(&g_endpoints[1]);
}

/* ------------------------------------------------------------------ */
/* USB driver callbacks                                                */
/* ------------------------------------------------------------------ */

static int usb_recvctl(int arg1, int arg2, struct DeviceRequest *req)
{
    (void)arg1; (void)arg2;
    if (!req) return 0;
    sh->ctl_type = req->bmRequestType;
    sh->ctl_req  = req->bRequest;
    sh->ctl_val  = req->wValue;
    sh->ctl_idx  = req->wIndex;
    sh->ctl_count++;
    /* standard SET_INTERFACE: wIndex = interface, wValue = alternate setting */
    if ((req->bmRequestType & 0x1F) == 0x01 && req->bRequest == 0x0B && req->wIndex == 1) {
        sh->alt = req->wValue;
        g_pending_rx = (req->wValue != 0) ? 1 : 0;
    }
    return 0;
}

static int usb_changesetting(int a1, int a2, int a3)
{
    sh->f28_a1 = a1; sh->f28_a2 = a2; sh->f28_a3 = a3;
    sh->f28_count++;
    return 0;
}

static int usb_attach(int speed, void *arg2, void *arg3)
{
    (void)arg2; (void)arg3;
    sh->speed = speed;
    sh->attached = 1;
    return 0;
}

static int usb_detach(int arg1, int arg2, int arg3)
{
    (void)arg1; (void)arg2; (void)arg3;
    sh->attached = 0;
    sh->alt = 0;
    g_pending_rx = 0;
    return 0;
}

static int usb_start_func(int size, void *args) { (void)size; (void)args; return 0; }
static int usb_stop_func(int size, void *args)  { (void)size; (void)args; g_pending_rx = 0; return 0; }

static struct UsbDriver g_uac1_driver = {
    .name       = DRIVER_NAME,
    .endpoints  = 2,
    .endp       = g_endpoints,
    .intp       = &g_interp,
    .str        = &g_str_product,
    .recvctl    = usb_recvctl,
    .func28     = usb_changesetting,
    .attach     = usb_attach,
    .detach     = usb_detach,
    .unk34      = 0,
    .start_func = usb_start_func,
    .stop_func  = usb_stop_func,
    .link       = NULL
};

/* ------------------------------------------------------------------ */
/* control thread                                                      */
/* ------------------------------------------------------------------ */

#define BEGIN(n)      do { sh->step = (n); sceKernelDelayThread(250000); } while (0)
#define FINISH(n, v)  do { sh->ret[(n)] = (v); sceKernelDelayThread(250000); } while (0)

static int g_bus_started = 0;
static int g_registered  = 0;

static void teardown(void)
{
    if (!g_registered) return;
    rx_stop();
    sceUsbDeactivate(USB_PID_PSP_DAC);
    sceKernelDelayThread(200000);
    sceUsbStop(DRIVER_NAME, 0, NULL);
    sceUsbbdUnregister(&g_uac1_driver);
    g_registered = 0;
    sh->applied = -1;
    sh->attached = 0;
    sh->alt = 0;
    sceKernelDelayThread(300000);
}

static void apply_variant(int v)
{
    int r = 0;
    teardown();

    for (int i = ST_REGISTER; i <= ST_RUNNING; i++) sh->ret[i] = ST_NOT_DONE;
    sh->ctl_count = 0; sh->f28_count = 0;
    sh->rx_calls = 0; sh->rx_bytes = 0; sh->rx_zero = 0; sh->rx_qerr = 0;
    sh->ring_wr = sh->ring_rd = 0;

    build_set(&g_set[0], v, 1);
    build_set(&g_set[1], v, 0);
    sceKernelDcacheWritebackAll();

    g_uac1_driver.devp_hi  = g_set[0].devdesc;
    g_uac1_driver.confp_hi = g_set[0].cfg;
    g_uac1_driver.devp     = g_set[1].devdesc;
    g_uac1_driver.confp    = g_set[1].cfg;

    if (!g_bus_started) {
        BEGIN(ST_BUS_START);
        r = sceUsbStart(PSP_USBBUS_DRIVERNAME, 0, NULL);
        FINISH(ST_BUS_START, r);
        if (r < 0) return;
        g_bus_started = 1;
    }

    BEGIN(ST_REGISTER);
    r = sceUsbbdRegister(&g_uac1_driver);
    FINISH(ST_REGISTER, r);
    if (r < 0) return;
    g_registered = 1;

    BEGIN(ST_DRV_START);
    r = sceUsbStart(DRIVER_NAME, 0, NULL);
    FINISH(ST_DRV_START, r);

    BEGIN(ST_ACTIVATE);
    r = sceUsbActivate(USB_PID_PSP_DAC);
    FINISH(ST_ACTIVATE, r);

    if (r >= 0) {
        sh->applied = v;
        sh->step = ST_RUNNING;
        sh->ret[ST_RUNNING] = 0;
    }
}

static int usb_ctl_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;

    sh->applied = -1;
    sh->ret[ST_BUS_START] = ST_NOT_DONE;

    while (!sh->quit) {
        if (sh->apply_req) {
            sh->apply_req = 0;
            apply_variant(sh->variant);
        }
        if (g_pending_rx >= 0) {
            int cmd = g_pending_rx;
            g_pending_rx = -1;
            if (cmd) rx_start(); else rx_stop();
        }
        if (sh->force_rx) {
            sh->force_rx = 0;
            rx_start();
        }
        sceKernelDelayThread(10000);
    }

    teardown();
    if (g_bus_started) sceUsbStop(PSP_USBBUS_DRIVERNAME, 0, NULL);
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
