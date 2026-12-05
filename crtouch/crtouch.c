/*
 * CR-Touch replacement firmware for STC8H1K17.
 * Implements the BLTouch servo protocol, so it works with any host firmware that
 * supports a BLTouch (Marlin, Klipper, RepRapFirmware, ...), not only Marlin.
 *
 * Two builds from this one file:
 *   default          OUT on P3.1 (pad "T")           - for boards whose original OUT pin is dead
 *   -DOUT_ORIGINAL   OUT on P1.0 (QFN pin 18)       - stock wiring, through the factory 0R
 *
 * Build:  sdcc -mmcs51 --model-small [-DOUT_ORIGINAL] crtouch.c ; packihx crtouch.ihx > crtouch.hex
 * Flash:  python -m stcgal -P stc8g -p COMx -t 24000 -b 115200 -o reset_pin_enabled=false crtouch.hex
 *         -t 24000 is required (all timing assumes a 24 MHz IRC).
 *         reset_pin_enabled=false keeps P5.4 a GPIO (it doubles as RST and drives the solenoid).
 *
 * Pin map (found on the real board):
 *   P3.3  PWM In   servo pulses from the host, INT1 + Timer1 gate measure the high time
 *   P3.7  OPTO     1 = pin up (stowed / pushed), 0 = pin down (extended)
 *   P5.4  SOL      solenoid MOSFET, 1 = energised = pin pushed out and held
 *   P1.1  BLUE LED, P1.2 RED LED, both active LOW (open-drain)
 *   OUT   P3.1 or P1.0, see above
 *   Inputs and unused pins are high-Z (as in the first working build).
 *
 * Protocol (pulse widths from the BLTouch specification, any host must send these):
 *    647 us  ( 10 deg)  DEPLOY    pin out, OUT LOW, BLUE.
 *                                 Touch -> solenoid off, OUT HIGH (held until the next command), RED.
 *   1162 us  ( 60 deg)  SW mode   pin left as is, OUT follows the pin (up -> HIGH), clears alarm.
 *   1473 us  ( 90 deg)  STOW      pin in, OUT LOW, BLUE+RED (purple).
 *   1782 us  (120 deg)  SELFTEST  10x deploy/stow.
 *   1885 us  (130 deg)  STORE     ignored (modes are not stored, power-on default is push-pull).
 *   1988 us  (140 deg)  5V mode   OUT push-pull (3.3 V high; this MCU cannot output 5 V).
 *   2091 us  (150 deg)  OD mode   OUT open-drain (host must provide a pull-up).
 *   2194 us  (160 deg)  RESET     clear alarm, stow, OUT LOW.
 *
 * A command runs once when it is first received (2 identical pulses in a row). Holding the
 * same pulse train does not repeat it. Repeating it after the signal has stopped for
 * >= 60 ms (Klipper sends a command for a short time, then switches the PWM off) does.
 *
 * ALARM: the pin did not move as commanded (deploy 600 ms / stow 1000 ms timeout).
 *        Solenoid off, OUT HIGH, LED blinks: BLUE = could not deploy, RED = could not stow.
 *        Cleared by RESET (160) or SW mode (60), as on a real BLTouch.
 * Power-on: 2 deploy/stow cycles as self-check; failure -> ALARM.
 */
#include <8051.h>

__sfr __at(0x8E) AUXR;
__sfr __at(0x91) P1M1;
__sfr __at(0x92) P1M0;
__sfr __at(0xB1) P3M1;
__sfr __at(0xB2) P3M0;
__sfr __at(0xC8) P5;
__sfr __at(0xC9) P5M1;
__sfr __at(0xCA) P5M0;
__sbit __at(0xCC) SOL;          /* P5.4 */

#define OPTO     P3_7
#define LED_BLUE P1_1
#define LED_RED  P1_2

#ifdef OUT_ORIGINAL
  #define OUT       P1_0
  #define OUT_MASK  0x01
  #define OUT_M1    P1M1
  #define OUT_M0    P1M0
#else
  #define OUT       P3_1
  #define OUT_MASK  0x02
  #define OUT_M1    P3M1
  #define OUT_M0    P3M0
#endif

#define FOSC 24000000UL

/* servo commands (degrees, BLTouch naming) */
#define CMD_NONE      0
#define CMD_DEPLOY    10
#define CMD_SW        60
#define CMD_STOW      90
#define CMD_SELFTEST  120
#define CMD_STORE     130
#define CMD_5V        140
#define CMD_OD        150
#define CMD_RESET     160

#define ST_STOWED     0
#define ST_DEPLOYED   1
#define ST_TRIGGERED  2
#define ST_ALARM      3

#define DEPLOY_TIMEOUT_MS  600
#define STOW_TIMEOUT_MS    1000
#define SIGNAL_GAP_MS      60    /* no pulses this long = host switched PWM off */
#define DEBOUNCE_SAMPLES   5     /* x 100 us = OPTO must be stable 0.5 ms */

#define FAIL_DEPLOY 1   /* alarm blinks BLUE */
#define FAIL_STOW   2   /* alarm blinks RED  */

static unsigned char fail_reason;
static unsigned char state;
static unsigned char sw_mode;

volatile unsigned int  tick_ms;
volatile unsigned int  pulse_ticks;     /* Timer1 ticks, 0.5 us each (12T @ 24 MHz) */
volatile unsigned int  pulse_ms;        /* tick_ms of the last pulse */
volatile unsigned char pulse_new;
volatile unsigned char opto_up;         /* debounced OPTO */

static unsigned char deb_cnt;
static unsigned char sub_tick;

/* ---------- interrupts ---------- */

/* every 100 us: debounce OPTO, count milliseconds */
void timer0_isr(void) __interrupt(1)
{
    unsigned char raw = OPTO;
    if (raw == opto_up) {
        deb_cnt = 0;
    } else if (++deb_cnt >= DEBOUNCE_SAMPLES) {
        opto_up = raw;
        deb_cnt = 0;
    }
    if (++sub_tick >= 10) {
        sub_tick = 0;
        tick_ms++;
    }
}

/* falling edge of PWM In: Timer1 (gated by INT1) holds the high time */
void int1_isr(void) __interrupt(2)
{
    unsigned char h, l;
    TR1 = 0;
    h = TH1; l = TL1;
    TH1 = 0; TL1 = 0;
    if (TF1) { TF1 = 0; }               /* overflow: line was high too long, ignore */
    else {
        pulse_ticks = ((unsigned int)h << 8) | l;
        pulse_ms = tick_ms;             /* same priority as Timer0: no nesting, safe */
        pulse_new = 1;
    }
    TR1 = 1;
}

/* ---------- helpers ---------- */

static unsigned int now_ms(void)
{
    unsigned int t;
    EA = 0; t = tick_ms; EA = 1;
    return t;
}

static void wait_ms(unsigned int ms)
{
    unsigned int t0 = now_ms();
    while ((unsigned int)(now_ms() - t0) < ms) ;
}

static void leds(unsigned char red, unsigned char blue)
{
    LED_RED  = red  ? 0 : 1;
    LED_BLUE = blue ? 0 : 1;
}

static unsigned char pin_up(void)   { return opto_up; }
static unsigned char pin_down(void) { return !opto_up; }

static void out_push_pull(void)
{
    OUT_M1 &= (unsigned char)~OUT_MASK;
    OUT_M0 |= OUT_MASK;
}

static void out_open_drain(void)
{
    OUT_M1 |= OUT_MASK;
    OUT_M0 |= OUT_MASK;
}

/* width in 0.5 us ticks -> command; limits are the midpoints between BLTouch spec widths */
static unsigned char classify(unsigned int t)
{
    unsigned int us = t >> 1;
    if (us < 400 || us > 2600) return CMD_NONE;
    if (us <  905) return CMD_DEPLOY;     /*  647 us */
    if (us < 1317) return CMD_SW;         /* 1162 us */
    if (us < 1627) return CMD_STOW;       /* 1473 us */
    if (us < 1833) return CMD_SELFTEST;   /* 1782 us */
    if (us < 1936) return CMD_STORE;      /* 1885 us */
    if (us < 2039) return CMD_5V;         /* 1988 us */
    if (us < 2142) return CMD_OD;         /* 2091 us */
    return CMD_RESET;                     /* 2194 us */
}

static void enter_alarm(unsigned char why)
{
    fail_reason = why;
    SOL = 0;
    OUT = 1;
    state = ST_ALARM;
}

static void enter_stowed(void)
{
    OUT = 0;
    state = ST_STOWED;
    leds(1, 1);
}

/* returns 1 on success */
static unsigned char do_deploy(void)
{
    unsigned int t0;
    SOL = 1;
    t0 = now_ms();
    while (!pin_down()) {
        if ((unsigned int)(now_ms() - t0) > DEPLOY_TIMEOUT_MS) { enter_alarm(FAIL_DEPLOY); return 0; }
    }
    wait_ms(30);                          /* let the pin settle before arming */
    OUT = 0;
    state = ST_DEPLOYED;
    leds(0, 1);
    return 1;
}

static unsigned char do_stow(void)
{
    unsigned int t0;
    SOL = 0;
    t0 = now_ms();
    while (!pin_up()) {
        if ((unsigned int)(now_ms() - t0) > STOW_TIMEOUT_MS) { enter_alarm(FAIL_STOW); return 0; }
    }
    enter_stowed();
    return 1;
}

static void do_selftest(unsigned char cycles)
{
    while (cycles--) {
        if (!do_deploy()) return;
        wait_ms(150);
        if (!do_stow()) return;
        wait_ms(150);
    }
}

static void do_command(unsigned char c)
{
    switch (c) {
    case CMD_DEPLOY:
        sw_mode = 0;
        if (state != ST_ALARM) do_deploy();
        break;
    case CMD_STOW:
        sw_mode = 0;
        if (state != ST_ALARM) do_stow();
        break;
    case CMD_SW:
        sw_mode = 1;
        if (state == ST_ALARM) { SOL = 0; wait_ms(200); enter_stowed(); }
        break;
    case CMD_RESET:
        sw_mode = 0;
        SOL = 0;
        wait_ms(200);
        enter_stowed();
        break;
    case CMD_SELFTEST:
        sw_mode = 0;
        if (state == ST_ALARM) break;
        do_selftest(10);
        break;
    case CMD_5V:
        out_push_pull();
        break;
    case CMD_OD:
        out_open_drain();
        break;
    default:                               /* STORE: nothing to store */
        break;
    }
}

/* ---------- main ---------- */

void main(void)
{
    unsigned char cur_cmd = CMD_NONE, last = CMD_NONE, same = 0, c;
    unsigned int blink_t = 0, t, pm;
    unsigned char blink_on = 0;

    SOL = 0;
    P1 = 0xFF;
    P3 = 0xFF;
    OUT = 0;

    /* P5.4 push-pull (solenoid), P5.5 high-Z (has an external pull-down) */
    P5M1 = (unsigned char)((P5M1 & ~0x30) | 0x20);
    P5M0 = (unsigned char)((P5M0 & ~0x30) | 0x10);
    SOL = 0;

    /* P1.1/P1.2 open-drain (LEDs), rest high-Z.
       Do NOT make the unused P1 pins quasi-bidirectional: on the real board that
       turned the BLUE LED off completely (tested 2026-12-05). */
    P1M1 = 0xFF; P1M0 = 0x06;
    /* P3 high-Z: PWM In is driven by the host, OPTO is driven by the board */
    P3M1 = 0xFF; P3M0 = 0x00;
    /* OUT push-pull (power-on default) */
    OUT = 0;
    out_push_pull();

    opto_up = OPTO;

    /* Timer0: 100 us interrupt, 1T, 16-bit auto-reload */
    AUXR |= 0x80;
    TMOD = (TMOD & 0xF0);
    TL0 = (unsigned char)(65536UL - FOSC / 10000UL);
    TH0 = (unsigned char)((65536UL - FOSC / 10000UL) >> 8);
    TF0 = 0;
    TR0 = 1; ET0 = 1;

    /* Timer1: 12T (0.5 us), mode 1 (16-bit, no reload), GATE = INT1 high */
    AUXR &= (unsigned char)~0x40;
    TMOD = (TMOD & 0x0F) | 0x90;
    TH1 = 0; TL1 = 0;
    TF1 = 0;
    TR1 = 1;

    /* INT1 on falling edge; drop any edge latched while the pins were reconfigured */
    IT1 = 1;
    IE1 = 0;
    EX1 = 1;
    EA = 1;

    /* power-on self-check */
    leds(1, 1);
    state = ST_STOWED;
    wait_ms(100);
    do_selftest(2);

    while (1) {
        /* 1. new servo pulse */
        if (pulse_new) {
            EA = 0; t = pulse_ticks; pulse_new = 0; EA = 1;
            c = classify(t);
            if (c != CMD_NONE && c == last) {
                if (same < 255) same++;
            } else {
                last = c; same = 1;
            }
            if (c != CMD_NONE && same == 2 && c != cur_cmd) {
                cur_cmd = c;
                do_command(c);
            }
        }

        /* 2. host stopped sending: the next command is new even if it repeats the last one */
        EA = 0; pm = pulse_ms; EA = 1;
        if (cur_cmd != CMD_NONE && (unsigned int)(now_ms() - pm) > SIGNAL_GAP_MS) {
            cur_cmd = CMD_NONE;
            last = CMD_NONE;
            same = 0;
        }

        /* 3. touch detection */
        if (state == ST_DEPLOYED && pin_up()) {
            SOL = 0;                       /* release, spring retracts the pin */
            OUT = 1;                       /* triggered until the next command */
            state = ST_TRIGGERED;
            leds(1, 0);
        }

        /* 4. SW mode: output follows the pin */
        if (sw_mode && state != ST_ALARM) {
            OUT = pin_up() ? 1 : 0;
        }

        /* 5. alarm: blink the LED of the failed move, keep OUT high */
        if (state == ST_ALARM) {
            OUT = 1;
            if ((unsigned int)(now_ms() - blink_t) > 250) {
                blink_t = now_ms();
                blink_on = !blink_on;
                if (fail_reason == FAIL_DEPLOY) leds(0, blink_on);
                else                            leds(blink_on, 0);
            }
        }
    }
}
