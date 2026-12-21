#include "display.h"
#include <stdio.h>
#include <string.h>

/* ========================================================================
 *  PART 1 - LCD DRIVER (HD44780, 4-bit mode)
 *  Shield pins: RS=D8 (PA9), E=D9 (PC7), D4=D4 (PB5), D5=D5 (PB4),
 *               D6=D6 (PB10), D7=D7 (PA8). Set up in MX_GPIO_Init (main.c).
 * ======================================================================== */

#ifndef LCD_RS_Pin
#define LCD_RS_Pin        GPIO_PIN_9
#define LCD_RS_GPIO_Port  GPIOA
#endif
#ifndef LCD_E_Pin
#define LCD_E_Pin         GPIO_PIN_7
#define LCD_E_GPIO_Port   GPIOC
#endif
#ifndef LCD_D4_Pin
#define LCD_D4_Pin        GPIO_PIN_5
#define LCD_D4_GPIO_Port  GPIOB
#endif
#ifndef LCD_D5_Pin
#define LCD_D5_Pin        GPIO_PIN_4
#define LCD_D5_GPIO_Port  GPIOB
#endif
#ifndef LCD_D6_Pin
#define LCD_D6_Pin        GPIO_PIN_10
#define LCD_D6_GPIO_Port  GPIOB
#endif
#ifndef LCD_D7_Pin
#define LCD_D7_Pin        GPIO_PIN_8
#define LCD_D7_GPIO_Port  GPIOA
#endif

/* HD44780 commands used here */
#define CMD_CLEAR         0x01U   /* clear display, cursor home (slow: ~1.5 ms) */
#define CMD_ENTRY_MODE    0x06U   /* cursor moves right after each character     */
#define CMD_DISPLAY_ON    0x0CU   /* display on, cursor hidden, no blink         */
#define CMD_FUNCTION_SET  0x28U   /* 4-bit bus, 2 rows, 5x8 dot characters       */
#define CMD_SET_DDRAM     0x80U   /* "move cursor to address" (+ address)        */

/* ------------------------- microsecond delay ------------------------------ */
/* HAL_Delay() only does whole milliseconds. For microseconds we use the
   Cortex-M4 cycle counter (DWT->CYCCNT), which counts CPU clock cycles
   (80 per microsecond at 80 MHz).                                            */

static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* enable the trace unit  */
    DWT->CYCCNT = 0;                                  /* reset the counter      */
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;             /* start counting cycles  */
}

static void Delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) { }         /* wait */
}

/* ----------------------------- low level ---------------------------------- */

static void Pin(GPIO_TypeDef *port, uint16_t pin, uint8_t level)
{
    HAL_GPIO_WritePin(port, pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Pulse E: 0 -> 1 -> 0. The LCD reads D4..D7 on the falling edge. */
static void PulseEnable(void)
{
    Pin(LCD_E_GPIO_Port, LCD_E_Pin, 1);
    Delay_us(1);                       /* E must stay high > 0.45 us */
    Pin(LCD_E_GPIO_Port, LCD_E_Pin, 0);
    Delay_us(50);                      /* most commands need ~37 us  */
}

/* Put 4 bits on D4..D7 and pulse E */
static void Write4(uint8_t nibble)
{
    Pin(LCD_D4_GPIO_Port, LCD_D4_Pin, (nibble >> 0) & 1U);
    Pin(LCD_D5_GPIO_Port, LCD_D5_Pin, (nibble >> 1) & 1U);
    Pin(LCD_D6_GPIO_Port, LCD_D6_Pin, (nibble >> 2) & 1U);
    Pin(LCD_D7_GPIO_Port, LCD_D7_Pin, (nibble >> 3) & 1U);
    PulseEnable();
}

/* Send one full byte. is_char = 0 for a command, 1 for a character. */
static void Send(uint8_t value, uint8_t is_char)
{
    Pin(LCD_RS_GPIO_Port, LCD_RS_Pin, is_char);
    Write4(value >> 4);                /* top half first  */
    Write4(value & 0x0FU);             /* then bottom half */
}

static void Command(uint8_t cmd)
{
    Send(cmd, 0);
    if (cmd == CMD_CLEAR) { HAL_Delay(2); }   /* clear is slow */
}

/* ----------------------------- public API --------------------------------- */

void LCD_Init(void)
{
    DWT_Init();

    Pin(LCD_RS_GPIO_Port, LCD_RS_Pin, 0);
    Pin(LCD_E_GPIO_Port,  LCD_E_Pin,  0);

    HAL_Delay(50);                     /* LCD needs > 40 ms after power-up */

    /* "Wake-up" sequence from the HD44780 datasheet: puts the controller in a
       known state whatever it was doing, then switches it to 4-bit mode.   */
    Write4(0x3); HAL_Delay(5);
    Write4(0x3); Delay_us(150);
    Write4(0x3); Delay_us(150);
    Write4(0x2); Delay_us(150);        /* now in 4-bit mode */

    Command(CMD_FUNCTION_SET);         /* 4-bit, 2 rows, 5x8 font */
    Command(CMD_DISPLAY_ON);           /* display on, no cursor   */
    Command(CMD_ENTRY_MODE);           /* cursor moves right      */
    Command(CMD_CLEAR);                /* blank screen            */
}

void LCD_Clear(void)
{
    Command(CMD_CLEAR);
}

void LCD_SetCursor(uint8_t row, uint8_t col)
{
    /* Row 0 starts at address 0x00, row 1 at 0x40 */
    uint8_t address = (row ? 0x40U : 0x00U) + (col % LCD_COLS);
    Command(CMD_SET_DDRAM | address);
}

void LCD_Print(const char *text)
{
    while (*text)                      /* until the '\0' at the end */
    {
        Send((uint8_t)*text, 1);
        text++;
    }
}

void LCD_PrintLine(uint8_t row, const char *text)
{
    /* Write exactly 16 characters: the text, then spaces. This overwrites
       old characters without clearing the screen (no flicker).           */
    LCD_SetCursor(row, 0);
    for (uint8_t i = 0; i < LCD_COLS; i++)
    {
        if (*text) { Send((uint8_t)*text, 1); text++; }
        else       { Send(' ', 1); }
    }
}

/* ========================================================================
 *  PART 2 - USER INTERFACE (buttons + screens)
 * ======================================================================== */

extern ADC_HandleTypeDef hadc2;          /* ADC2 reads the shield buttons on PA0 */

/* ------------------------------ state ------------------------------------ */

typedef enum { STATE_START = 0, STATE_MSG, STATE_RUN } UiState;
typedef enum { MSG_UNIT = 0, MSG_MODE } MsgType;

static UiState     s_state    = STATE_START;
static MsgType     s_msg      = MSG_UNIT;
static uint32_t    s_t_state  = 0;           /* when the current screen began */

static MeasureMode s_mode     = MODE_COMPARATOR;   /* default method */
static SpeedUnit   s_unit     = UNIT_MS;           /* default unit   */

static float       s_speed_ms = 0.0f;        /* latest result of s_mode      */
static float       s_freq_hz  = 0.0f;
static uint8_t     s_valid    = 0;
static uint8_t     s_has_data = 0;           /* 0 = no result yet for s_mode */

static uint32_t    s_last_draw = 0;
static char        s_shown[2][LCD_COLS + 1]; /* what the LCD shows now       */

/* ------------------------------ buttons ---------------------------------- */

Button Button_Read(void)
{
    /* one voltage per button on PA0 (through the divider) */
    uint16_t raw = 4095;
    if (HAL_ADC_Start(&hadc2) == HAL_OK)
    {
        if (HAL_ADC_PollForConversion(&hadc2, 2) == HAL_OK)
        {
            raw = (uint16_t)HAL_ADC_GetValue(&hadc2);
        }
        HAL_ADC_Stop(&hadc2);
    }
    if (raw < BTN_TH_RIGHT) { return BTN_RIGHT; }
    if (raw < BTN_TH_UP)    { return BTN_UP;    }
    if (raw < BTN_TH_DOWN)  { return BTN_DOWN;  }
    return BTN_NONE;                       /* LEFT, SELECT and none ignored */
}

/* Returns a button ONCE per press. The reading must stay the same for
   30 ms (debounce). Holding a button does not repeat.                    */
static Button Button_GetPress(void)
{
    static Button   last     = BTN_NONE;
    static Button   stable   = BTN_NONE;
    static uint32_t t_change = 0;
    static uint32_t t_sample = 0;

    uint32_t t = HAL_GetTick();
    if ((t - t_sample) < 5U) { return BTN_NONE; }   /* read every 5 ms only */
    t_sample = t;

    Button now = Button_Read();

    if (now != last)                       /* changed: restart the 30 ms timer */
    {
        last = now;
        t_change = t;
        return BTN_NONE;
    }
    if ((t - t_change) >= 30U && now != stable)
    {
        Button previous = stable;
        stable = now;
        if (previous == BTN_NONE && now != BTN_NONE) { return now; }  /* new press */
    }
    return BTN_NONE;
}

/* ------------------------------ helpers ---------------------------------- */

float Display_ConvertSpeed(float speed_ms, SpeedUnit unit)
{
    switch (unit)
    {
        case UNIT_KMH: return speed_ms * 3.6f;
        case UNIT_MPH: return speed_ms * 2.23694f;
        default:       return speed_ms;
    }
}

const char *Display_UnitText(SpeedUnit unit)
{
    switch (unit)
    {
        case UNIT_KMH: return "km/h";
        case UNIT_MPH: return "mph";
        default:       return "m/s";
    }
}

const char *Display_ModeText(MeasureMode mode)
{
    return (mode == MODE_ADC) ? "ADC (FFT)" : "Comparator";
}

static const char *ModeShort(MeasureMode mode)
{
    return (mode == MODE_ADC) ? "ADC" : "CMP";
}

MeasureMode Display_GetMode(void) { return s_mode; }
SpeedUnit   Display_GetUnit(void) { return s_unit; }

/* Write a row only if it changed (no flicker, keeps the loop fast). */
static void ShowRow(uint8_t row, const char *text)
{
    if (strncmp(s_shown[row], text, LCD_COLS) != 0)
    {
        strncpy(s_shown[row], text, LCD_COLS);
        s_shown[row][LCD_COLS] = '\0';
        LCD_PrintLine(row, text);
    }
}

/* ------------------------------ screens ---------------------------------- */

static void Draw(void)
{
    char r0[LCD_COLS + 1];
    char r1[LCD_COLS + 1];

    switch (s_state)
    {
    case STATE_START:
        snprintf(r0, sizeof(r0), "UP:Mode DN:Unit");
        snprintf(r1, sizeof(r1), "%-11s%s", Display_ModeText(s_mode),
                 Display_UnitText(s_unit));
        break;

    case STATE_MSG:
        if (s_msg == MSG_UNIT)
        {
            snprintf(r0, sizeof(r0), "Speed unit:");
            snprintf(r1, sizeof(r1), "-> %s", Display_UnitText(s_unit));
        }
        else
        {
            snprintf(r0, sizeof(r0), "Method:");
            snprintf(r1, sizeof(r1), "-> %s", Display_ModeText(s_mode));
        }
        break;

    case STATE_RUN:
    default:
        if (!s_has_data)
        {
            snprintf(r0, sizeof(r0), "Measuring...");
            snprintf(r1, sizeof(r1), "%s %s", ModeShort(s_mode),
                     Display_UnitText(s_unit));
        }
        else if (!s_valid)
        {
            snprintf(r0, sizeof(r0), "v: no signal");
            snprintf(r1, sizeof(r1), "%s f=---Hz", ModeShort(s_mode));
        }
        else
        {
            float    v    = Display_ConvertSpeed(s_speed_ms, s_unit);
            uint32_t v100 = (uint32_t)(v * 100.0f + 0.5f);
            snprintf(r0, sizeof(r0), "v=%3lu.%02lu %s",
                     (unsigned long)(v100 / 100U), (unsigned long)(v100 % 100U),
                     Display_UnitText(s_unit));

            if (s_mode == MODE_ADC)      /* FFT gives 0.1 Hz resolution */
            {
                uint32_t f10 = (uint32_t)(s_freq_hz * 10.0f + 0.5f);
                snprintf(r1, sizeof(r1), "ADC f=%lu.%luHz",
                         (unsigned long)(f10 / 10U), (unsigned long)(f10 % 10U));
            }
            else                          /* comparator counts whole Hz */
            {
                uint32_t f1 = (uint32_t)(s_freq_hz + 0.5f);
                snprintf(r1, sizeof(r1), "CMP f=%luHz", (unsigned long)f1);
            }
        }
        break;
    }

    ShowRow(0, r0);
    ShowRow(1, r1);
    s_last_draw = HAL_GetTick();
}

/* ------------------------------ public ----------------------------------- */

void Display_Init(void)
{
    /* calibrate ADC2 once for accurate button voltages */
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

    s_mode     = MODE_COMPARATOR;
    s_unit     = UNIT_MS;
    s_has_data = 0;
    s_state    = STATE_START;
    s_t_state  = HAL_GetTick();

    s_shown[0][0] = '\0';                  /* force the first draw */
    s_shown[1][0] = '\0';
    LCD_Clear();
    Draw();
}

void Display_SetMeasurement(MeasureMode source, float speed_ms,
                            float freq_hz, uint8_t valid)
{
    if (source != s_mode) { return; }       /* not the method being shown */
    s_speed_ms = speed_ms;
    s_freq_hz  = freq_hz;
    s_valid    = valid;
    s_has_data = 1;
}

void Display_Task(void)
{
    uint32_t now     = HAL_GetTick();
    uint8_t  changed = 0;
    Button   b       = Button_GetPress();

    /* ---- buttons (work on every screen) ---- */
    if (b == BTN_DOWN)                       /* m/s -> mph -> km/h -> m/s */
    {
        s_unit = (SpeedUnit)((s_unit + 1U) % 3U);
        if (s_state != STATE_START) { s_state = STATE_MSG; s_msg = MSG_UNIT; }
        s_t_state = now;                     /* restart the 1 s (or start) timer */
        changed = 1;
    }
    else if (b == BTN_UP)                    /* Comparator <-> ADC */
    {
        s_mode = (s_mode == MODE_ADC) ? MODE_COMPARATOR : MODE_ADC;
        s_has_data = 0;                      /* wait for a result of the new method */
        if (s_state != STATE_START) { s_state = STATE_MSG; s_msg = MSG_MODE; }
        s_t_state = now;
        changed = 1;
    }

    /* ---- timers: START -> RUN, MESSAGE -> RUN ---- */
    if (s_state == STATE_START && (now - s_t_state) >= DISPLAY_START_MS)
    {
        s_state = STATE_RUN;
        changed = 1;
    }
    else if (s_state == STATE_MSG && (now - s_t_state) >= DISPLAY_MSG_MS)
    {
        s_state = STATE_RUN;
        changed = 1;
    }

    /* ---- draw: right away after a change, else refresh RUN screen ---- */
    if (changed ||
        (s_state == STATE_RUN && (now - s_last_draw) >= DISPLAY_REFRESH_MS))
    {
        Draw();
    }
}
