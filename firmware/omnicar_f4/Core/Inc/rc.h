#ifndef __RC_H
#define __RC_H

#include "main.h"

#define RC_CH_MIN    364
#define RC_CH_MID    1024
#define RC_CH_MAX    1684

#define SW_UP        1
#define SW_MID       3
#define SW_DOWN      2

#define RC_FRAME_LEN 18

typedef struct 
{
    uint16_t ch0;  // ÓÒÒ¡¸Ë×óÓÒ
    uint16_t ch1;  // ÓÒÒ¡¸ËÉÏÏÂ
    uint16_t ch2;  // ×óÒ¡¸Ë×óÓÒ
    uint16_t ch3;  // ×óÒ¡¸ËÉÏÏÂ
    uint8_t  s1;
    uint8_t  s2;
} RC_CH_t;

typedef struct 
{
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t press_l;
    uint8_t press_r;
} Mouse_t;

typedef struct
{
    uint16_t v;  // ¼üÅÌ°´¼ü
} Key_t;

typedef struct
{
    RC_CH_t    rc;
    Mouse_t    mouse;
    Key_t      key;
} RC_Ctl_t;

extern RC_Ctl_t rc_ctl;
extern uint8_t sbus_buf[2][18];  // DBUSË«»º³å

void RC_Init(void);
void RemoteDataProcess(uint8_t *buf);

#endif