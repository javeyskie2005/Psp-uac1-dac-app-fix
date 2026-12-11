/*
 * PSP USB DAC Mode - User-Mode Homebrew App (EBOOT.PBP)
 * Displays the "Sony Media Engine + WM8973G" UAC1 status screen,
 * loads usb_dac_kern.prx, and lets you toggle a 440 Hz test tone with [X].
 */

#include <pspkernel.h>
#include <pspsdk.h>
#include <pspdebug.h>
#include <pspctrl.h>
#include <pspdisplay.h>
#include <pspusb.h>
#include <stdio.h>
#include "usb_dac.h"

/* Kernel-mode EBOOT (needs a custom firmware): the USB driver code is linked
 * straight in, so there is no separate PRX and no import-resolution problem. */
PSP_MODULE_INFO("PSP_USB_DAC_App", PSP_MODULE_KERNEL, 1, 0);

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

int main(void)
{
    SceCtrlData pad;
    unsigned int prev_buttons = 0;
    int tone_on = 0;
    int attached = 0, streaming = 0, reg_err = 0;

    setup_callbacks();
    pspDebugScreenInit();
    pspDebugScreenSetBackColor(0x00000000);

    int start_ret = uac1_start();

    while (g_running) {
        sceCtrlPeekBufferPositive(&pad, 1);

        if ((pad.Buttons & PSP_CTRL_CROSS) && !(prev_buttons & PSP_CTRL_CROSS)) {
            tone_on = !tone_on;
            uac1_set_tone(tone_on);
        }
        prev_buttons = pad.Buttons;

        uac1_get_status(&attached, &streaming, &reg_err);

        pspDebugScreenSetXY(0, 1);
        pspDebugScreenSetTextColor(0x00FFFFFF);
        pspDebugScreenPrintf(" ============================================================\n");
        pspDebugScreenPrintf("                PSP USB DAC MODE  [ %s ]\n",
                             (start_ret >= 0) ? "ACTIVE" : "ERROR ");
        pspDebugScreenPrintf("           \"Sony Media Engine + WM8973G\" (UAC1)\n");
        pspDebugScreenPrintf(" ============================================================\n\n");

        pspDebugScreenSetTextColor(0x0000FFAA);
        pspDebugScreenPrintf("    +-----------------+   USB (UAC1)   +-----------------+\n");
        pspDebugScreenPrintf("    |   PSP Audio     | =============> |  Phone / Host   |\n");
        pspDebugScreenPrintf("    | 44.1kHz 16-bit  |  1.41 Mbps PCM |  USB Audio In   |\n");
        pspDebugScreenPrintf("    +-----------------+                +-----------------+\n");
        pspDebugScreenPrintf("                                                |\n");
        pspDebugScreenPrintf("                                                v\n");
        pspDebugScreenPrintf("                                       +-----------------+\n");
        pspDebugScreenPrintf("                                       |    Earphones    |\n");
        pspDebugScreenPrintf("                                       +-----------------+\n\n");

        pspDebugScreenSetTextColor(0x00FFFFFF);
        pspDebugScreenPrintf("    Start Ret  : 0x%08X  |  USB Reg : 0x%08X\n", (unsigned int)start_ret, (unsigned int)reg_err);
        pspDebugScreenPrintf("    USB Link   : %-30s\n", attached ? "Connected to Host" : "Waiting for USB Cable...");
        pspDebugScreenPrintf("    Audio      : %-30s\n", streaming ? "Streaming 44.1kHz Stereo" : "Standby (Host Not Capturing)");
        pspDebugScreenPrintf("    Test Tone  : %-30s\n\n", tone_on ? "440 Hz Sine Wave [ON]" : "Silence [OFF]");

        pspDebugScreenSetTextColor(0x00FFFF00);
        pspDebugScreenPrintf("    [X] Toggle 440 Hz Test Tone    [HOME] Exit to XMB\n");
        pspDebugScreenSetTextColor(0x00FFFFFF);
        pspDebugScreenPrintf(" ============================================================\n");

        sceDisplayWaitVblankStart();
    }

    uac1_stop();
    sceKernelExitGame();
    return 0;
}
