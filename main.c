#include "MK64F12.h"
#include <stdint.h>
#include <string.h>

#define BIT(n)  (1UL << (n))
#define LEN(a)  (sizeof(a) / sizeof((a)[0]))

/* FRDM-K64F Rev E + Multi-function Shield */
#define S1      BIT(3)       /* PTB3  */
#define S2      BIT(10)      /* PTB10 */
#define S3      BIT(11)      /* PTB11 */
#define KEYS    (S1 | S2 | S3)

#define L1      BIT(1)       /* PTD1 */
#define L2      BIT(3)       /* PTD3 */
#define L3      BIT(2)       /* PTD2 */
#define L4      BIT(0)       /* PTD0 */
#define ALL_LED (L1 | L2 | L3 | L4)

#define BUZZER  BIT(1)       /* PTA1  */
#define LATCH   BIT(23)      /* PTB23 */
#define CLOCK   BIT(3)       /* PTC3  */
#define DATA    BIT(12)      /* PTC12 */
#define SDA     BIT(16)      /* PTC16 / D0 */
#define SCL     BIT(17)      /* PTC17 / D1 */

static volatile uint32_t ms, keyIRQ;
static volatile uint8_t segments[4] = {0xF9, 0xA4, 0xB0, 0x99}; /* 1234 */
static char word[5] = "----";
static char code[6];
static uint8_t digit, started, length;
static uint8_t lcdAddr, lcdOK, lcdChanged = 1;
static uint32_t cyclesPerUs;

/* ?????????? LCD ?????????????????? 7-Segment */
typedef struct {
    const char *code;
    char letter;
    uint8_t segment;
} Morse;

static const Morse morse[] = {
    {"-----",'0',0xC0}, {".----",'1',0xF9}, {"..---",'2',0xA4},
    {"...--",'3',0xB0}, {"....-",'4',0x99}, {".....",'5',0x92},
    {"-....",'6',0x82}, {"--...",'7',0xF8}, {"---..",'8',0x80},
    {"----.",'9',0x90}, {".-",   'A',0x88}, {"-...", 'B',0x83},
    {"-.-.", 'C',0xC6}, {"-..",  'D',0xA1}, {".",    'E',0x86},
    {"..-.", 'F',0x8E}, {"--.",  'G',0xC2}, {"....", 'H',0x89},
    {"..",   'I',0xF9}, {".---", 'J',0xE1}, {".-..", 'L',0xC7},
    {"-.",   'N',0xAB}, {"---",  'O',0xA3}, {".--.", 'P',0x8C},
    {"--.-", 'Q',0x98}, {".-.",  'R',0xAF}, {"...",  'S',0x92},
    {"-",    'T',0x87}, {"..-",  'U',0xC1}, {"-.--", 'Y',0x91}
};

/* ??????????? ????? ms: ???, ?????, ???, ????? ... */
static const uint16_t sos[]  = {150,120,400,300,150,120,400,300,150,120,400};
static const uint16_t fire[] = {500,350,500,350,500};
static const uint16_t call[] = {180,120,180,750,180,120,180};
static const uint16_t gogo[] = {150,500,150,500,150,500,500};
static const uint16_t safe[] = {120,100,120,400,300};
static const uint16_t ny[] = {
    145,75,145,75,320,120, 145,75,145,75,320,120,
    145,75,145,75,145,75,145,75,440,440,
    145,75,145,75,145,75,145,75,145,75,145,75,245,85,
    75,35,145,75,145,75,145,75,145,75,265,175,420
};

/* ????????????????????? */
static const uint8_t sosLED[]  = {L1 | L2, L3 | L4};
static const uint8_t fireLED[] = {ALL_LED};
static const uint8_t callLED[] = {L2 | L3, L2 | L3, L1 | L4, L1 | L4};
static const uint8_t gogoLED[] = {L1, L1 | L2, L1 | L2 | L3, ALL_LED};
static const uint8_t safeLED[] = {L1, L4, ALL_LED};
static const uint8_t nyLED[]   = {L1, L2, L3, L4, L3, L2};

typedef struct {
    const char *word;
    const char *message;
    const uint16_t *sound;
    uint8_t soundCount;
    const uint8_t *lights;
    uint8_t lightCount;
} Command;

static const Command commands[] = {
    {"SOS",  "Emergency Alert!", sos,  LEN(sos),  sosLED,  LEN(sosLED)},
    {"FIRE", "Fire Alarm!",      fire, LEN(fire), fireLED, LEN(fireLED)},
    {"CALL", "Incoming Call...", call, LEN(call), callLED, LEN(callLED)},
    {"GOGO", "Race Start!",      gogo, LEN(gogo), gogoLED, LEN(gogoLED)},
    {"SAFE", "All Clear",        safe, LEN(safe), safeLED, LEN(safeLED)},
    {"NY",   "Happy New Year!",  ny,   LEN(ny),   nyLED,   LEN(nyLED)}
};

static const Command *playing;
static uint8_t step;
static uint32_t stepTime;

/* ---------- GPIO ??? 7-Segment ---------- */

static void gpioInit(void)
{
    uint32_t input = PORT_PCR_MUX(1) | PORT_PCR_PE_MASK |
                     PORT_PCR_PS_MASK | PORT_PCR_IRQC(10);

    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK | SIM_SCGC5_PORTB_MASK |
                  SIM_SCGC5_PORTC_MASK | SIM_SCGC5_PORTD_MASK;

    PORTB->PCR[3] = PORTB->PCR[10] = PORTB->PCR[11] = input;
    PTB->PDDR &= ~KEYS;

    PTA->PDDR &= ~BUZZER;
    PORTA->PCR[1] = 0;                        /* ???????????????? */

    PORTD->PCR[0] = PORTD->PCR[1] = PORT_PCR_MUX(1);
    PORTD->PCR[2] = PORTD->PCR[3] = PORT_PCR_MUX(1);
    PTD->PSOR = ALL_LED;
    PTD->PDDR |= ALL_LED;

    PORTB->PCR[23] = PORT_PCR_MUX(1);
    PORTC->PCR[3] = PORTC->PCR[12] = PORT_PCR_MUX(1);
    PTB->PCOR = LATCH;
    PTC->PCOR = CLOCK | DATA;
    PTB->PDDR |= LATCH;
    PTC->PDDR |= CLOCK | DATA;

    PORTB->ISFR = KEYS;
    NVIC_ClearPendingIRQ(PORTB_IRQn);
    NVIC_SetPriority(PORTB_IRQn, 2);
    NVIC_EnableIRQ(PORTB_IRQn);
}

static void shiftByte(uint8_t value)
{
    uint8_t mask;
    for (mask = 0x80; mask; mask >>= 1) {
        PTC->PCOR = CLOCK;
        if (value & mask) PTC->PSOR = DATA;
        else              PTC->PCOR = DATA;
        __NOP();
        __NOP();
        PTC->PSOR = CLOCK;
        __NOP();
        __NOP();
    }
    PTC->PCOR = CLOCK;
}

void SysTick_Handler(void)
{
    static uint8_t pos;
    ms++;
    if ((ms % 2) == 0) {
        PTB->PCOR = LATCH;
        shiftByte(segments[pos]);
        shiftByte((uint8_t)(0xF0 | BIT(pos)));
        PTB->PSOR = LATCH;
        pos = (pos + 1) % 4;
    }
}

/* ---------- ?????????? ---------- */

static void updateLED(void)
{
    static const uint8_t position[] = {L1, L2, L3, L4};
    uint32_t lights = 0;

    if (!playing) {
        if (started) lights = position[digit];
    } else if ((step % 2) == 0 || playing->sound == gogo) {
        lights = playing->lights[(step / 2) % playing->lightCount];
        if (playing->sound == ny && step + 1 == playing->soundCount)
            lights = ALL_LED;
    }

    PTD->PSOR = ALL_LED & ~lights;
    PTD->PCOR = lights;
}

static void soundOutput(void)
{
    if (playing && (step % 2) == 0) {
        PTA->PCOR = BUZZER;
        PTA->PDDR |= BUZZER;
        PORTA->PCR[1] = PORT_PCR_MUX(1);
    } else {
        PTA->PDDR &= ~BUZZER;
        PORTA->PCR[1] = 0;
    }
    updateLED();
}

static void updateSound(void)
{
    if (!playing || (uint32_t)(ms - stepTime) < playing->sound[step])
        return;

    stepTime = ms;
    if (++step == playing->soundCount) {
        playing = 0;
        lcdChanged = 1;
    }
    soundOutput();
}

/* ---------- ???????????? ---------- */

static void clearWord(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        word[i] = '-';
        segments[i] = 0xBF;
    }
    digit = 0;
}

static void nextDigit(void)
{
    uint32_t i;
    char confirmed[5] = {0};

    if (!started) {
        started = 1;
    } else {
        if (length) {
            memcpy(confirmed, word, digit + 1);
            for (i = 0; i < LEN(commands); i++) {
                if (strcmp(confirmed, commands[i].word) == 0) {
                    playing = &commands[i];
                    step = 0;
                    stepTime = ms;
                    soundOutput();
                    break;
                }
            }
        }
        if (digit == 3) clearWord();
        else digit++;
    }

    length = 0;
    code[0] = '\0';
    lcdChanged = 1;
    updateLED();
}

static void addSymbol(char symbol)
{
    uint32_t i;
    if (!started || length >= 5) return;

    code[length++] = symbol;
    code[length] = '\0';
    word[digit] = '-';
    segments[digit] = 0xBF;

    for (i = 0; i < LEN(morse); i++) {
        if (strcmp(code, morse[i].code) == 0) {
            word[digit] = morse[i].letter;
            segments[digit] = morse[i].segment;
            break;
        }
    }
    lcdChanged = 1;
}

void PORTB_IRQHandler(void)
{
    uint32_t flags = PORTB->ISFR & KEYS;
    PORTB->ISFR = flags;
    keyIRQ |= flags;
}

static void updateButtons(void)
{
    static const uint32_t pins[] = {S1, S2, S3};
    static uint32_t tracking, previous, accepted, changedAt[3];
    uint32_t saved = __get_PRIMASK();
    uint32_t events, pressed, pin, now;
    uint8_t i;

    __disable_irq();
    events = keyIRQ;
    keyIRQ = 0;
    __set_PRIMASK(saved);

    tracking |= events;
    if (!tracking) return;
    pressed = ~PTB->PDIR & KEYS;
    now = ms;

    for (i = 0; i < 3; i++) {
        pin = pins[i];
        if (!(tracking & pin)) continue;

        if ((events | (previous ^ pressed)) & pin) {
            changedAt[i] = now;
        } else if ((uint32_t)(now - changedAt[i]) >= 20) {
            if (!(pressed & pin)) {
                accepted &= ~pin;
                tracking &= ~pin;
            } else if (!(accepted & pin)) {
                accepted |= pin;
                if (pin == S1) nextDigit();
                else addSymbol(pin == S2 ? '.' : '-');
            }
        }
    }
    previous = pressed;
}

/* ---------- LCD ???? Software I2C ---------- */

static void delayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * cyclesPerUs;
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {}
}

static int clockHigh(void)
{
    uint8_t i;
    PTC->PSOR = SCL;
    for (i = 0; i < 100; i++) {
        if (PTC->PDIR & SCL) {
            delayUs(5);
            return 1;
        }
        delayUs(10);
    }
    return 0;
}

static int sendByte(uint8_t value)
{
    uint8_t mask;
    int ack;

    for (mask = 0x80; mask; mask >>= 1) {
        if (value & mask) PTC->PSOR = SDA;
        else              PTC->PCOR = SDA;
        delayUs(5);
        if (!clockHigh()) return 0;
        PTC->PCOR = SCL;
    }

    PTC->PSOR = SDA;
    delayUs(5);
    if (!clockHigh()) return 0;
    ack = !(PTC->PDIR & SDA);
    PTC->PCOR = SCL;
    return ack;
}

/* ??? -1 ????????????????????? address */
static int lcdTransfer(int value)
{
    int ok;
    PTC->PSOR = SDA;
    ok = clockHigh() && (PTC->PDIR & SDA);
    if (ok) {
        PTC->PCOR = SDA;
        delayUs(5);
        PTC->PCOR = SCL;
        ok = sendByte((uint8_t)(lcdAddr << 1));
        if (ok && value >= 0) ok = sendByte((uint8_t)value);
    }

    PTC->PCOR = SCL;
    PTC->PCOR = SDA;
    delayUs(5);
    (void)clockHigh();
    PTC->PSOR = SDA;
    delayUs(5);
    return ok;
}

static int lcdNibble(uint8_t nibble, uint8_t rs)
{
    uint8_t data = (uint8_t)((nibble << 4) | 0x08 | rs);
    return lcdTransfer(data) && lcdTransfer(data | 0x04) &&
           lcdTransfer(data);
}

static int lcdByte(uint8_t value, uint8_t rs)
{
    if (!lcdNibble(value >> 4, rs) || !lcdNibble(value & 15, rs))
        return 0;
    delayUs(50);
    return 1;
}

static int lcdInit(void)
{
    uint8_t i;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cyclesPerUs = (SystemCoreClock + 999999U) / 1000000U;

    PTC->PSOR = SDA | SCL;
    PORTC->PCR[16] = PORTC->PCR[17] = PORT_PCR_MUX(1) | PORT_PCR_ODE_MASK;
    PTC->PDDR |= SDA | SCL;
    delayUs(50000);

    for (lcdAddr = 0x20; lcdAddr <= 0x27; lcdAddr++)
        if (lcdTransfer(-1)) break;

    if (lcdAddr > 0x27 || !lcdTransfer(0x08)) return 0;
    for (i = 0; i < 3; i++) {
        if (!lcdNibble(3, 0)) return 0;
        delayUs(i == 0 ? 5000 : 200);
    }

    if (!lcdNibble(2, 0) || !lcdByte(0x28, 0) ||
        !lcdByte(0x08, 0) || !lcdByte(0x01, 0)) return 0;
    delayUs(2500);
    return lcdByte(0x06, 0) && lcdByte(0x0C, 0);
}

static int lcdLine(uint8_t row, const char *text)
{
    static char old[2][16];
    uint8_t col, cursorReady = 0;
    char c;

    for (col = 0; col < 16; col++) {
        c = *text ? *text++ : ' ';
        if (old[row][col] == c) {
            cursorReady = 0;
            continue;
        }
        if (!cursorReady && !lcdByte((uint8_t)((row ? 0xC0 : 0x80) + col), 0))
            return 0;
        if (!lcdByte((uint8_t)c, 1)) return 0;
        old[row][col] = c;
        cursorReady = 1;
    }
    return 1;
}

static void updateLCD(void)
{
    const char *top = "MORSE DECODER";
    const char *bottom = "Press S1: Start";
    char title[] = "Letter 1/4: -";
    char input[12] = "Code: ";

    if (!lcdOK || !lcdChanged) return;
    lcdChanged = 0;

    if (playing) {
        top = playing->word;
        bottom = playing->message;
    } else if (started) {
        title[7] = (char)('1' + digit);
        if (length) {
            memcpy(input + 6, code, length + 1);
            title[12] = word[digit];
            top = input;
            bottom = title;
        } else {
            title[10] = '\0';
            top = title;
            bottom = "S2: DOT S3: DASH";
        }
    }

    lcdOK = lcdLine(0, top) && lcdLine(1, bottom);
}

/* ---------- Main ---------- */

int main(void)
{
    gpioInit();
    PTD->PCOR = L1;
    SystemCoreClockUpdate();

    if (SysTick_Config(SystemCoreClock / 1000U)) {
        while (1) {}
    }

    while (ms < 800) {}          /* ???? 1234 ?????? 0.8 ?????? */
    clearWord();
    updateLED();
    lcdOK = lcdInit();

    while (1) {
        updateButtons();
        updateSound();
        updateLCD();
    }
}