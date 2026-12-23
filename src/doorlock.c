#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <util/delay.h>
#include <util/atomic.h>

#define FND_SEG_PORT        PORTC
#define FND_SEG_DDR         DDRC
#define FND_SEL_PORT        PORTG
#define FND_SEL_DDR         DDRG
#define FND_SEG_ACTIVE_LOW  0
#define FND_SEL_ACTIVE_LOW  0
#define FND_DIGIT_REVERSE   0

#define LED_PORT            PORTA
#define LED_DDR             DDRA
#define LED_ACTIVE_LOW      0

#define BUZ_PORT            PORTB
#define BUZ_DDR             DDRB
#define BUZ_BIT             PB4
#define BUZ_ON_TICKS        1

#define SW_PIN              PINE
#define SW_PORT             PORTE
#define SW_DDR              DDRE
#define SW_BIT              PE4
#define SW_ACTIVE_LOW       1

#define PW_LEN              4
#define MAX_INPUT           12
#define OPEN_MS             5000UL
#define INPUT_TIMEOUT       10000UL
#define MAX_FAIL            3
#define LOCK_BASE_S         30UL
#define MAX_LOCK_EXP        8

#define SERVO_LOCK          2900
#define SERVO_OPEN          1000

#define EE_PW               ((uint8_t *)0)
#define EE_MAGIC            ((uint8_t *)4)
#define EE_LOCKN            ((uint8_t *)5)
#define MAGIC               0xA5

typedef struct { uint16_t ms; uint8_t period; } note_t;

volatile uint8_t  fnd_buf[4];
volatile uint32_t ms_tick = 0;
volatile uint8_t  buz_on = 0;
volatile uint8_t  buz_period = 2;

enum { ST_INPUT, ST_OPEN, ST_LOCKOUT, ST_NEW1, ST_NEW2 } state = ST_INPUT;
char     password[PW_LEN];
char     input[MAX_INPUT];
char     newpw[PW_LEN];
uint8_t  len = 0;
uint8_t  fail_count = 0;
uint8_t  lock_count = 0;
uint32_t t_state = 0, t_last_key = 0, lock_ms = 0;

static const note_t PAT_KEY[]   = {{40, 3}, {0, 0}};
static const note_t PAT_OPEN[]  = {{120, 4}, {120, 3}, {280, 2}, {0, 0}};
static const note_t PAT_ERROR[] = {{500, 6}, {0, 0}};
static const note_t PAT_DONE[]  = {{100, 3}, {60, 0}, {300, 2}, {0, 0}};

static const note_t *pat = 0;
static uint8_t  pat_i;
static uint32_t pat_t;

static const char keymap[4][4] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'}
};

static uint8_t seg_of(char c)
{
    static const uint8_t digit[10] =
        {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
    if (c >= '0' && c <= '9') return digit[c - '0'];
    switch (c) {
    case '-': return 0x40;
    case 'o': return 0x5C;
    case 'P': return 0x73;
    case 'E': return 0x79;
    case 'n': return 0x54;
    default:  return 0x00;
    }
}

static inline void fnd_select(int8_t d)
{
    uint8_t v = (d < 0) ? 0 : (1 << d);
    if (FND_SEL_ACTIVE_LOW) v = (~v) & 0x0F;
    FND_SEL_PORT = (FND_SEL_PORT & 0xF0) | v;
}

/* 0.5ms마다: 부저 파형, 1ms 카운트, FND 다이내믹 구동 */
ISR(TIMER0_COMP_vect)
{
    static uint8_t half = 0, cnt = 0, digit = 0, bz = 0;

    if (buz_on) {
        if (++bz >= buz_period) bz = 0;
        if (bz < BUZ_ON_TICKS) BUZ_PORT |=  (1 << BUZ_BIT);
        else                   BUZ_PORT &= ~(1 << BUZ_BIT);
    } else {
        bz = 0;
        BUZ_PORT &= ~(1 << BUZ_BIT);
    }

    if (++half >= 2) { half = 0; ms_tick++; }

    if (++cnt >= 4) {
        cnt = 0;
        fnd_select(-1);
        uint8_t seg = fnd_buf[digit];
        FND_SEG_PORT = FND_SEG_ACTIVE_LOW ? (uint8_t)~seg : seg;
        fnd_select(FND_DIGIT_REVERSE ? 3 - digit : digit);
        digit = (digit + 1) & 0x03;
    }
}

static void timer0_init(void)
{
    TCCR0 = (1 << WGM01) | (1 << CS02);     /* CTC, 분주비 64 */
    OCR0  = 124;                            /* 250kHz / 125 = 0.5ms */
    TIMSK |= (1 << OCIE0);
}

static uint32_t millis(void)
{
    uint32_t t;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t = ms_tick; }
    return t;
}

static void show_text(const char *s)
{
    for (uint8_t i = 0; i < 4; i++) fnd_buf[i] = seg_of(s[i]);
}

static void show_dashes(uint8_t n)
{
    if (n > 4) n = 4;
    for (uint8_t i = 0; i < 4; i++) fnd_buf[i] = (i < n) ? seg_of('-') : 0;
}

static void show_number(uint16_t n)
{
    for (int8_t i = 3; i >= 0; i--) {
        fnd_buf[i] = (n || i == 3) ? seg_of('0' + n % 10) : 0;
        n /= 10;
    }
}

static void led_set(uint8_t on)
{
    uint8_t v = on ? 0xFF : 0x00;
    LED_PORT = LED_ACTIVE_LOW ? (uint8_t)~v : v;
}

static void buzzer_play(const note_t *p)
{
    pat = p;
    pat_i = 0;
    pat_t = millis();
    buz_period = p[0].period;
    buz_on = (p[0].period != 0);
}

static void buzzer_update(void)
{
    if (!pat) return;
    if (millis() - pat_t >= pat[pat_i].ms) {
        pat_t += pat[pat_i].ms;
        pat_i++;
        if (pat[pat_i].ms == 0) { pat = 0; buz_on = 0; return; }
        buz_period = pat[pat_i].period;
        buz_on = (buz_period != 0);
    }
}

static void keypad_init(void)
{
    uint8_t v = MCUCSR | (1 << JTD);        /* JTAG 해제: 4클럭 안에 두 번 */
    MCUCSR = v;
    MCUCSR = v;

    DDRD  &= 0x0F;  PORTD &= 0x0F;
    DDRF  &= 0x0F;  PORTF |= 0xF0;
}

static char keypad_scan(void)
{
    char key = 0;
    for (uint8_t r = 0; r < 4 && !key; r++) {
        DDRD = (DDRD & 0x0F) | (1 << (4 + r));
        _delay_us(10);
        uint8_t cols = (uint8_t)(~PINF >> 4) & 0x0F;
        for (uint8_t c = 0; c < 4; c++)
            if (cols & (1 << c)) { key = keymap[r][c]; break; }
    }
    DDRD &= 0x0F;
    return key;
}

static char get_key(void)
{
    static char last = 0, stable = 0;
    char now = keypad_scan(), result = 0;
    if (now == last && now != stable) { stable = now; result = now; }
    last = now;
    return result;
}

static uint8_t switch_pressed(void)
{
    static uint8_t last = 0, stable = 0;
    uint8_t raw = (SW_PIN & (1 << SW_BIT)) ? 1 : 0;
    uint8_t now = SW_ACTIVE_LOW ? !raw : raw, result = 0;
    if (now == last && now != stable) { stable = now; result = now; }
    last = now;
    return result;
}

static void servo_init(void)
{
    DDRE  |= (1 << PE3);
    TCCR3A = (1 << COM3A1) | (1 << WGM31);
    TCCR3B = (1 << WGM33) | (1 << WGM32) | (1 << CS31);   /* Fast PWM, 0.5us 단위 */
    ICR3   = 39999;                                       /* 20ms */
    OCR3A  = SERVO_LOCK;
}

static void load_settings(void)
{
    if (eeprom_read_byte(EE_MAGIC) != MAGIC) {
        for (uint8_t i = 0; i < PW_LEN; i++) password[i] = '0';
        eeprom_update_block(password, EE_PW, PW_LEN);
        eeprom_update_byte(EE_LOCKN, 0);
        eeprom_update_byte(EE_MAGIC, MAGIC);
    }
    eeprom_read_block(password, EE_PW, PW_LEN);
    lock_count = eeprom_read_byte(EE_LOCKN);
    if (lock_count > MAX_LOCK_EXP + 1) lock_count = 0;
}

/* 허수 입력: 입력 안에 비밀번호가 연속으로 있는지 검사 */
static uint8_t check_password(const char *in, uint8_t n)
{
    if (n < PW_LEN) return 0;
    for (uint8_t i = 0; i + PW_LEN <= n; i++) {
        uint8_t j = 0;
        while (j < PW_LEN && in[i + j] == password[j]) j++;
        if (j == PW_LEN) return 1;
    }
    return 0;
}

static void clear_input(void)
{
    len = 0;
    show_dashes(0);
}

static void door_open(void)
{
    OCR3A = SERVO_OPEN;
    led_set(1);
    show_text("oPEn");
    buzzer_play(PAT_OPEN);
    state = ST_OPEN;
    t_state = millis();
}

static void door_lock(void)
{
    OCR3A = SERVO_LOCK;
    led_set(0);
    clear_input();
    state = ST_INPUT;
}

int main(void)
{
    FND_SEG_DDR = 0xFF;
    FND_SEL_DDR |= 0x0F;
    fnd_select(-1);
    LED_DDR = 0xFF;
    led_set(0);
    BUZ_DDR |= (1 << BUZ_BIT);
    SW_DDR  &= ~(1 << SW_BIT);
    if (SW_ACTIVE_LOW) SW_PORT |= (1 << SW_BIT);

    keypad_init();
    servo_init();
    timer0_init();
    load_settings();
    sei();
    clear_input();

    uint32_t t_scan = 0;

    while (1) {
        uint32_t now = millis();
        buzzer_update();
        if (now - t_scan < 10) continue;
        t_scan = now;

        char    key = get_key();
        uint8_t sw  = switch_pressed();

        switch (state) {

        case ST_INPUT:
            if (sw) { door_open(); break; }
            if (len > 0 && now - t_last_key > INPUT_TIMEOUT) clear_input();
            if (!key) break;
            t_last_key = now;

            if (key >= '0' && key <= '9') {
                if (len < MAX_INPUT) {
                    input[len++] = key;
                    show_dashes(len);
                    buzzer_play(PAT_KEY);
                }
            } else if (key == '*') {
                clear_input();
                buzzer_play(PAT_KEY);
            } else if (key == '#') {
                if (check_password(input, len)) {
                    fail_count = 0;
                    if (lock_count) { lock_count = 0; eeprom_update_byte(EE_LOCKN, 0); }
                    door_open();
                } else {
                    clear_input();
                    if (++fail_count >= MAX_FAIL) {
                        uint8_t e = (lock_count < MAX_LOCK_EXP) ? lock_count : MAX_LOCK_EXP;
                        lock_ms = (LOCK_BASE_S << e) * 1000UL;
                        if (lock_count <= MAX_LOCK_EXP) lock_count++;
                        eeprom_update_byte(EE_LOCKN, lock_count);
                        fail_count = 0;
                        state = ST_LOCKOUT;
                        t_state = now;
                        buzzer_play(PAT_ERROR);
                    } else {
                        buzzer_play(PAT_ERROR);
                    }
                }
            }
            break;

        case ST_OPEN:
            if (key == 'A') {
                state = ST_NEW1;
                len = 0;
                show_text("P1  ");
                t_last_key = now;
                buzzer_play(PAT_KEY);
                break;
            }
            if (now - t_state >= OPEN_MS) door_lock();
            break;

        case ST_NEW1:
        case ST_NEW2:
            if (now - t_last_key > INPUT_TIMEOUT) { buzzer_play(PAT_ERROR); door_lock(); break; }
            if (!key) break;
            t_last_key = now;

            if (key >= '0' && key <= '9' && len < PW_LEN) {
                input[len++] = key;
                show_dashes(len);
                buzzer_play(PAT_KEY);
            } else if (key == '*') {
                len = 0;
                show_text(state == ST_NEW1 ? "P1  " : "P2  ");
            } else if (key == '#') {
                if (len != PW_LEN) { buzzer_play(PAT_ERROR); break; }
                if (state == ST_NEW1) {
                    for (uint8_t i = 0; i < PW_LEN; i++) newpw[i] = input[i];
                    state = ST_NEW2;
                    len = 0;
                    show_text("P2  ");
                    buzzer_play(PAT_KEY);
                } else {
                    uint8_t same = 1;
                    for (uint8_t i = 0; i < PW_LEN; i++)
                        if (input[i] != newpw[i]) same = 0;
                    if (same) {
                        for (uint8_t i = 0; i < PW_LEN; i++) password[i] = newpw[i];
                        eeprom_update_block(password, EE_PW, PW_LEN);
                        buzzer_play(PAT_DONE);
                    } else {
                        buzzer_play(PAT_ERROR);
                    }
                    door_lock();
                }
            }
            break;

        case ST_LOCKOUT: {
            if (sw) { door_open(); break; }
            uint32_t elapsed = now - t_state;
            if (elapsed >= lock_ms) {
                clear_input();
                buzzer_play(PAT_KEY);
                state = ST_INPUT;
                break;
            }
            show_number((uint16_t)((lock_ms - elapsed + 999) / 1000));
            break;
        }
        }
    }
}