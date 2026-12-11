#ifndef SHARED_H
#define SHARED_H

/* Memory shared between the EBOOT (UI) and usb_dac_kern.prx (USB driver).
 * The EBOOT hands the PRX a pointer to this struct when it starts it. */

enum {
    ST_BOOT = 0,
    ST_USBPRX_LOAD,    /*  1: load flash0:/kd/usb.prx            (EBOOT) */
    ST_USBPRX_START,   /*  2: start usb.prx                      (EBOOT) */
    ST_DACPRX_LOAD,    /*  3: load usb_dac_kern.prx              (EBOOT) */
    ST_DACPRX_START,   /*  4: start usb_dac_kern.prx             (EBOOT) */
    ST_THREAD,         /*  5: create USB control thread          (PRX)   */
    ST_BUS_START,      /*  6: sceUsbStart(USBBusDriver)          (PRX)   */
    ST_REGISTER,       /*  7: sceUsbbdRegister(our driver)       (PRX)   */
    ST_DRV_START,      /*  8: sceUsbStart(our driver)            (PRX)   */
    ST_ACTIVATE,       /*  9: sceUsbActivate                     (PRX)   */
    ST_RUNNING,        /* 10: streaming loop running             (PRX)   */
    ST_COUNT
};

#define ST_NOT_DONE 0x7EADBEEF

typedef struct {
    volatile int step;              /* last step that was STARTED */
    volatile int ret[ST_COUNT];     /* return value of each step (ST_NOT_DONE = not finished) */
    volatile int attached;
    volatile int streaming;
    volatile int tone;
    volatile int quit;
    volatile int done;
} dac_shared_t;

#endif
