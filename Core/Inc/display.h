#ifndef DISPLAY_H
#define DISPLAY_H

#include "main.h"

/* ------------------------- LCD size (16 x 2) ----------------------------- */
#define LCD_COLS  16U     /* characters per row */
#define LCD_ROWS  2U      /* number of rows      */

/* ------------------------------ settings -------------------------------- */
#define DISPLAY_START_MS    3000U   /* start screen time                     */
#define DISPLAY_MSG_MS      1000U   /* "mph" / "ADC" message time (1 s)      */
#define DISPLAY_REFRESH_MS   300U   /* RUN screen refresh period             */

/* Shield buttons: raw ADC2 code on PA0 with the 10k/20k divider.
   Thresholds set from values measured on our shield: RIGHT ~0, UP < 942,
   DOWN ~1896, no button 4095. LEFT and SELECT are not used.             */
#define BTN_TH_RIGHT     290U      /* below this = RIGHT */
#define BTN_TH_UP       1350U      /* below this = UP    */
#define BTN_TH_DOWN     2250U      /* below this = DOWN  */

/* ------------------------------ types ----------------------------------- */
typedef enum { BTN_NONE = 0, BTN_UP, BTN_DOWN, BTN_RIGHT } Button;

typedef enum { MODE_COMPARATOR = 0, MODE_ADC } MeasureMode;

/* Order = the order DOWN steps through: m/s -> mph -> km/h -> m/s ... */
typedef enum { UNIT_MS = 0, UNIT_MPH, UNIT_KMH } SpeedUnit;

/* -------------------- LCD driver functions (HD44780) -------------------- */
void LCD_Init(void);                                  /* start-up sequence      */
void LCD_Clear(void);                                 /* blank the whole screen */
void LCD_SetCursor(uint8_t row, uint8_t col);         /* row 0-1, col 0-15      */
void LCD_Print(const char *text);                     /* text at the cursor     */
void LCD_PrintLine(uint8_t row, const char *text);    /* whole row, padded      */

/* ------------------------ user interface functions ----------------------- */
void        Display_Init(void);   /* once, after LCD_Init(): shows START screen */
void        Display_Task(void);   /* call EVERY loop: buttons + LCD             */

/* Give a new result. source = which method made it. */
void        Display_SetMeasurement(MeasureMode source, float speed_ms,
                                   float freq_hz, uint8_t valid);

MeasureMode Display_GetMode(void);   /* method chosen now  */
SpeedUnit   Display_GetUnit(void);   /* unit chosen now    */

float       Display_ConvertSpeed(float speed_ms, SpeedUnit unit);
const char *Display_UnitText(SpeedUnit unit);     /* "m/s", "mph", "km/h"       */
const char *Display_ModeText(MeasureMode mode);   /* "Comparator", "ADC (FFT)"  */

Button      Button_Read(void);    /* button held right now (no debounce)        */

#endif /* DISPLAY_H */
