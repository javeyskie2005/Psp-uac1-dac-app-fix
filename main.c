/*
 * PSP USB DAC Mode - kernel-mode EBOOT (needs custom firmware).
 * Loads usb.prx, then usb_dac_kern.prx (from the same folder as this EBOOT),
 * and shows live progress of every startup step, so if something fails the
 * screen shows exactly which step and which error code.
 */

#include <pspkernel.h>
#include <pspdebug.h>
#include <pspctrl.h>
#include <pspdisplay.h>
#include <stdio.h>
#include <string.h>
#include "shared.h"

PSP_MODULE_INFO("PSP_USB_DAC_App", PSP_MODULE_KERNEL, 1, 0);

static dac_shared_t sh;
static volatile int g_running = 1;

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
    if (thid >= 0) {
        sceKernelStartThread(thid, 0, NULL);
    }
}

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
    "streaming loop",
};

static void draw(int tone_on)
{
    pspDebugScreenSetXY(0, 0);
    pspDebugScreenSetTextColor(0x00FFFFFF);
    pspDebugScreenPrintf(" ============================================================\n");
    pspDebugScreenPrintf("   PSP USB DAC MODE  -  \"Sony Media Engine + WM8973G\" (UAC1)\n");
    pspDebugScreenPrintf(" ============================================================\n\n");

    for (int i = 1; i < ST_COUNT; i++) {
        int ret = sh.ret[i];
        const char *state;
        unsigned int color;
        if (ret != ST_NOT_DONE) {
            if (ret >= 0) { state = "OK   "; color = 0x0000FF00; }
            else          { state = "FAIL "; color = 0x000000FF; }
            pspDebugScreenSetTextColor(color);
            pspDebugScreenPrintf("  %2d %-24s %s 0x%08X      \n", i, step_names[i], state, (unsigned int)ret);
        } else if (sh.step == i) {
            pspDebugScreenSetTextColor(0x0000FFFF);
            pspDebugScreenPrintf("  %2d %-24s ...running            \n", i, step_names[i]);
        } else {
            pspDebugScreenSetTextColor(0x00888888);
            pspDebugScreenPrintf("  %2d %-24s -                     \n", i, step_names[i]);
        }
    }

    pspDebugScreenSetTextColor(0x00FFFFFF);
    pspDebugScreenPrintf("\n  USB Link  : %-32s\n", sh.attached ? "Connected to Host" : "Waiting for USB cable...");
    pspDebugScreenPrintf("  Audio     : %-32s\n", sh.streaming ? "Streaming 44.1kHz stereo" : "Standby (host not capturing)");
    pspDebugScreenPrintf("  Test tone : %-32s\n\n", tone_on ? "440 Hz sine [ON]" : "Silence [OFF]");
    pspDebugScreenSetTextColor(0x00FFFF00);
    pspDebugScreenPrintf("  [X] Toggle 440 Hz tone     [HOME] Exit to XMB\n");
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
    int tone_on = 0;
    char path[256];

    setup_callbacks();
    pspDebugScreenInit();
    pspDebugScreenSetBackColor(0x00000000);

    memset((void *)&sh, 0, sizeof(sh));
    for (int i = 0; i < ST_COUNT; i++) sh.ret[i] = ST_NOT_DONE;
    draw(0);

    /* 1+2: firmware USB driver (must be loaded BEFORE our PRX so the PRX's imports link) */
    sh.step = ST_USBPRX_LOAD; draw(0);
    SceUID usb_mod = sceKernelLoadModule("flash0:/kd/usb.prx", 0, NULL);
    sh.ret[ST_USBPRX_LOAD] = usb_mod; draw(0);

    if (usb_mod >= 0) {
        int status = 0;
        sh.step = ST_USBPRX_START; draw(0);
        int r = sceKernelStartModule(usb_mod, 0, NULL, &status, NULL);
        sh.ret[ST_USBPRX_START] = r; draw(0);
    }
    /* an error here usually just means usb.prx was already loaded - keep going */

    /* 3+4: our kernel PRX, sitting next to the EBOOT */
    sibling_path(path, sizeof(path), (argc > 0 && argv) ? argv[0] : NULL, "usb_dac_kern.prx");
    sh.step = ST_DACPRX_LOAD; draw(0);
    SceUID kmod = sceKernelLoadModule(path, 0, NULL);
    sh.ret[ST_DACPRX_LOAD] = kmod; draw(0);

    if (kmod >= 0) {
        int status = 0;
        dac_shared_t *arg = &sh;
        sh.step = ST_DACPRX_START; draw(0);
        int r = sceKernelStartModule(kmod, sizeof(arg), &arg, &status, NULL);
        sh.ret[ST_DACPRX_START] = r; draw(0);
    }

    pspDebugScreenSetXY(0, 22);
    pspDebugScreenSetTextColor(0x00888888);
    pspDebugScreenPrintf("  PRX path: %.58s\n", path);

    while (g_running) {
        sceCtrlPeekBufferPositive(&pad, 1);
        if ((pad.Buttons & PSP_CTRL_CROSS) && !(prev & PSP_CTRL_CROSS)) {
            tone_on = !tone_on;
            sh.tone = tone_on;
        }
        prev = pad.Buttons;

        draw(tone_on);
        sceDisplayWaitVblankStart();
    }

    sh.quit = 1;
    for (int i = 0; i < 100 && !sh.done && sh.step >= ST_BUS_START; i++) {
        sceKernelDelayThread(20000);
    }
    sceKernelExitGame();
    return 0;
}
