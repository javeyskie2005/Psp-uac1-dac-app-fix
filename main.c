/*
 * PSP USB DAC Mode - kernel-mode EBOOT (needs custom firmware).
 *
 *  - loads usb.prx + usb_dac_kern.prx (from the same folder as this EBOOT)
 *  - "descriptor lab": L/R trigger picks a USB descriptor layout, START applies it
 *  - plays audio received from the phone on the PSP speaker / headphone jack
 *  - [X] plays a local 440 Hz test tone (tests the PSP audio output by itself)
 */

#include <pspkernel.h>
#include <pspdebug.h>
#include <pspctrl.h>
#include <pspdisplay.h>
#include <pspaudio.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "shared.h"

PSP_MODULE_INFO("PSP_USB_DAC_App", PSP_MODULE_KERNEL, 1, 0);

static dac_shared_t sh;
static volatile int g_running = 1;
static volatile int g_local_tone = 0;
static volatile unsigned int g_underruns = 0;

static int exit_callback(int arg1, int arg2, void *common)
{
    (void)arg1; (void)arg2; (void)common;
    g_running = 0;
    return 0;
}

static int callback_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;
    int cbid = sceKernelCreateCallback("Exit Callback", exit_callback, NULL);
    sceKernelRegisterExitCallback(cbid);
    sceKernelSleepThreadCB();
    return 0;
}

static void setup_callbacks(void)
{
    int thid = sceKernelCreateThread("update_thread", callback_thread, 0x11, 0xFA0, 0, NULL);
    if (thid >= 0) sceKernelStartThread(thid, 0, NULL);
}

/* ---------------- audio output ---------------- */

#define AUDIO_FRAMES 1024
#define AUDIO_BYTES  (AUDIO_FRAMES * 4)

static int audio_thread(SceSize args, void *argp)
{
    (void)args; (void)argp;
    static short buf[AUDIO_FRAMES * 2] __attribute__((aligned(64)));
    float phase = 0.0f;
    int primed = 0;

    int ch = sceAudioChReserve(PSP_AUDIO_NEXT_CHANNEL, AUDIO_FRAMES, PSP_AUDIO_FORMAT_STEREO);
    if (ch < 0) return ch;

    while (g_running) {
        if (g_local_tone) {
            for (int i = 0; i < AUDIO_FRAMES; i++) {
                short s = (short)(sinf(phase) * 12000.0f);
                phase += 2.0f * 3.14159265f * 440.0f / 44100.0f;
                if (phase > 6.2831853f) phase -= 6.2831853f;
                buf[i * 2] = s; buf[i * 2 + 1] = s;
            }
        } else {
            unsigned int avail = sh.ring_wr - sh.ring_rd;
            if (!primed && avail >= RING_SZ / 2) primed = 1;
            if (primed && avail >= AUDIO_BYTES) {
                unsigned char *dst = (unsigned char *)buf;
                unsigned int rd = sh.ring_rd;
                for (int k = 0; k < AUDIO_BYTES; k++) dst[k] = sh.ring[(rd + k) & (RING_SZ - 1)];
                sh.ring_rd = rd + AUDIO_BYTES;
            } else {
                if (primed) { g_underruns++; primed = 0; }
                memset(buf, 0, sizeof(buf));
            }
        }
        sceAudioOutputBlocking(ch, PSP_AUDIO_VOLUME_MAX, buf);
    }
    sceAudioChRelease(ch);
    return 0;
}

/* ---------------- UI ---------------- */

static const char *step_names[ST_COUNT] = {
    "boot",
    "load usb.prx",
    "start usb.prx",
    "load usb_dac_kern.prx",
    "start usb_dac_kern.prx",
    "create USB thread",
    "sceUsbStart (bus)",
    "sceUsbbdRegister",
    "sceUsbStart (driver)",
    "sceUsbActivate",
    "USB running",
};

static const char *variant_names[NUM_VARIANTS] = {
    "A flat: AC+AS0+AS1, audio extras, OUT",
    "B flat: same, but NO audio extras    ",
    "C flat: AC + one AS alt, extras, OUT ",
    "D CONTROL: old v4 layout, IN ep 0x81 ",
    "E old v4 layout, but OUT ep 0x01     ",
    "F flat, NO endpoint at all (test)    ",
    "G flat, BULK endpoint, no extras     ",
};

static void draw(void)
{
    pspDebugScreenSetXY(0, 0);
    pspDebugScreenSetTextColor(0x00FFFFFF);
    pspDebugScreenPrintf(" PSP USB DAC LAB - phone -> PSP (UAC1 speaker)\n");
    for (int i = 1; i < ST_COUNT; i++) {
        int ret = sh.ret[i];
        if (ret != ST_NOT_DONE) {
            pspDebugScreenSetTextColor(ret >= 0 ? 0x0000FF00 : 0x000000FF);
            pspDebugScreenPrintf(" %2d %-23s %s 0x%08X   \n", i, step_names[i], ret >= 0 ? "OK  " : "FAIL", (unsigned int)ret);
        } else if (sh.step == i) {
            pspDebugScreenSetTextColor(0x0000FFFF);
            pspDebugScreenPrintf(" %2d %-23s ...running          \n", i, step_names[i]);
        } else {
            pspDebugScreenSetTextColor(0x00888888);
            pspDebugScreenPrintf(" %2d %-23s -                   \n", i, step_names[i]);
        }
    }

    pspDebugScreenSetTextColor(0x0000FFAA);
    pspDebugScreenPrintf("\n Selected: %s\n", variant_names[sh.variant]);
    if (sh.applied >= 0) pspDebugScreenPrintf(" Applied : %c (USB is live - replug cable & check phone)  \n", 'A' + sh.applied);
    else                 pspDebugScreenPrintf(" Applied : none yet - press START                       \n");

    pspDebugScreenSetTextColor(0x00FFFFFF);
    pspDebugScreenPrintf("\n Link: %-9s speed:%d alt:%d rx:%-3s            \n",
                         sh.attached ? "CONNECTED" : "waiting", sh.speed, sh.alt, sh.streaming ? "ON" : "off");
    pspDebugScreenPrintf(" ctl #%u type %02X req %02X val %04X idx %04X     \n",
                         sh.ctl_count, sh.ctl_type & 0xFF, sh.ctl_req & 0xFF, sh.ctl_val & 0xFFFF, sh.ctl_idx & 0xFFFF);
    pspDebugScreenPrintf(" f28 #%u a=%d b=%d c=%d                      \n", sh.f28_count, sh.f28_a1, sh.f28_a2, sh.f28_a3);
    pspDebugScreenPrintf(" rx calls %u bytes %u zero %u ret %d qerr %08X   \n",
                         sh.rx_calls, sh.rx_bytes, sh.rx_zero, sh.rx_ret, (unsigned int)sh.rx_qerr);
    pspDebugScreenPrintf(" ring %5u/%d  underruns %u  tone %s     \n",
                         sh.ring_wr - sh.ring_rd, RING_SZ, g_underruns, g_local_tone ? "ON " : "off");

    pspDebugScreenSetTextColor(0x00FFFF00);
    pspDebugScreenPrintf("\n [L/R] pick layout  [START] apply  [TRI] force rx\n");
    pspDebugScreenPrintf(" [X] local 440Hz test tone   [HOME] exit\n");
}

/* Build "<folder of this EBOOT>/<name>" */
static void sibling_path(char *out, int n, const char *self, const char *name)
{
    const char *slash = self ? strrchr(self, '/') : NULL;
    if (slash) {
        int len = (int)(slash - self) + 1;
        if (len > n - 1) len = n - 1;
        memcpy(out, self, len);
        out[len] = 0;
    } else {
        out[0] = 0;
    }
    strncat(out, name, n - 1 - strlen(out));
}

int main(int argc, char **argv)
{
    SceCtrlData pad;
    unsigned int prev = 0;
    char path[256];

    setup_callbacks();
    pspDebugScreenInit();
    pspDebugScreenSetBackColor(0x00000000);

    memset((void *)&sh, 0, sizeof(sh));
    for (int i = 0; i < ST_COUNT; i++) sh.ret[i] = ST_NOT_DONE;
    sh.applied = -1;
    sh.variant = 5;            /* start on F: the first test to run */
    draw();

    SceUID aud = sceKernelCreateThread("audio_out", audio_thread, 0x12, 0x8000, 0, NULL);
    if (aud >= 0) sceKernelStartThread(aud, 0, NULL);

    sh.step = ST_USBPRX_LOAD; draw();
    SceUID usb_mod = sceKernelLoadModule("flash0:/kd/usb.prx", 0, NULL);
    sh.ret[ST_USBPRX_LOAD] = usb_mod; draw();
    if (usb_mod >= 0) {
        int status = 0;
        sh.step = ST_USBPRX_START; draw();
        int r = sceKernelStartModule(usb_mod, 0, NULL, &status, NULL);
        sh.ret[ST_USBPRX_START] = r; draw();
    }

    sibling_path(path, sizeof(path), (argc > 0 && argv) ? argv[0] : NULL, "usb_dac_kern.prx");
    sh.step = ST_DACPRX_LOAD; draw();
    SceUID kmod = sceKernelLoadModule(path, 0, NULL);
    sh.ret[ST_DACPRX_LOAD] = kmod; draw();
    if (kmod >= 0) {
        int status = 0;
        dac_shared_t *arg = &sh;
        sh.step = ST_DACPRX_START; draw();
        int r = sceKernelStartModule(kmod, sizeof(arg), &arg, &status, NULL);
        sh.ret[ST_DACPRX_START] = r; draw();
    }

    while (g_running) {
        sceCtrlPeekBufferPositive(&pad, 1);
        unsigned int pressed = pad.Buttons & ~prev;
        prev = pad.Buttons;

        if (pressed & PSP_CTRL_RTRIGGER) sh.variant = (sh.variant + 1) % NUM_VARIANTS;
        if (pressed & PSP_CTRL_LTRIGGER) sh.variant = (sh.variant + NUM_VARIANTS - 1) % NUM_VARIANTS;
        if (pressed & PSP_CTRL_START)    sh.apply_req = 1;
        if (pressed & PSP_CTRL_TRIANGLE) sh.force_rx = 1;
        if (pressed & PSP_CTRL_CROSS)    g_local_tone = !g_local_tone;

        draw();
        sceDisplayWaitVblankStart();
    }

    sh.quit = 1;
    for (int i = 0; i < 100 && !sh.done && sh.step >= ST_THREAD; i++) sceKernelDelayThread(20000);
    sceKernelExitGame();
    return 0;
}
