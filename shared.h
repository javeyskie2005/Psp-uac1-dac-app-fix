#ifndef SHARED_H
#define SHARED_H

/* Memory shared between the EBOOT (UI + audio out) and usb_dac_kern.prx (USB).
 * The EBOOT hands the PRX a pointer to this struct when it starts it. */

enum {
    ST_BOOT = 0,
    ST_USBPRX_LOAD,    /*  1 */
    ST_USBPRX_START,   /*  2 */
    ST_DACPRX_LOAD,    /*  3 */
    ST_DACPRX_START,   /*  4 */
    ST_THREAD,         /*  5 */
    ST_BUS_START,      /*  6 */
    ST_REGISTER,       /*  7 */
    ST_DRV_START,      /*  8 */
    ST_ACTIVATE,       /*  9 */
    ST_RUNNING,        /* 10 */
    ST_COUNT
};

#define ST_NOT_DONE 0x7EADBEEF

#define NUM_VARIANTS 7
#define RING_SZ      32768          /* power of two */

typedef struct {
    volatile int step;
    volatile int ret[ST_COUNT];

    /* USB state */
    volatile int attached, speed, alt, streaming;
    volatile int quit, done;

    /* descriptor lab control (EBOOT -> PRX) */
    volatile int variant;           /* which descriptor layout to use      */
    volatile int apply_req;         /* 1 = (re)register with that variant  */
    volatile int applied;           /* variant currently registered (-1 = none) */
    volatile int force_rx;          /* 1 = start receiving right now       */

    /* diagnostics (PRX -> EBOOT) */
    volatile unsigned int ctl_count;
    volatile int ctl_type, ctl_req, ctl_val, ctl_idx;
    volatile unsigned int f28_count;
    volatile int f28_a1, f28_a2, f28_a3;
    volatile unsigned int rx_calls, rx_bytes, rx_zero;
    volatile int rx_ret, rx_qerr;

    /* audio from the phone: PRX writes, EBOOT plays */
    volatile unsigned int ring_wr, ring_rd;
    unsigned char ring[RING_SZ] __attribute__((aligned(64)));
} dac_shared_t;

#endif
