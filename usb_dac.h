#ifndef USB_DAC_H
#define USB_DAC_H

int  uac1_start(void);
int  uac1_stop(void);
void uac1_get_status(int *attached, int *streaming, int *reg_err);
void uac1_set_tone(int enable);

#endif
