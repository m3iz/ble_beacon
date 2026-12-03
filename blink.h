#ifndef __BLINK_H__
#define __BLINK_H__ 1
#include <Arduino.h> 

extern volatile bool inZone;
extern volatile bool led;
extern int mval;
extern volatile int radio_state;
void BLINK_init(void); 
void helloBlink(void);
void BLINK_green(void);  
void BLINK_yellow(void);  
void BLINK_red(void);  
#endif
