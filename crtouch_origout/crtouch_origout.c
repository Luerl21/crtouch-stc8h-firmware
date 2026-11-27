/*
 * CR-Touch replacement firmware for STC8H1K17 (BLTouch-compatible protocol).
 *
 * Build:  sdcc -mmcs51 --model-small crtouch_origout.c ; packihx crtouch_origout.ihx > crtouch_origout.hex
 * Flash:  python -m stcgal -P stc8g -p COMx -t 24000 -b 115200 crtouch_origout.hex
 *
 * Pin map (found on the real board):
 *   P3.3  PWM In   (servo pulses from the printer, INT1 + Timer1 gate measure the width)
 *   P3.7  OPTO     1 = pin up (stowed / pushed), 0 = pin down (extended)
 *   P5.4  SOL      solenoid MOSFET, 1 = energised = pin pushed out and held
 *   P1.0  OUT      ORIGINAL output pin (QFN 18) through the stock 0R, push-pull 3.3 V
 *                  (variant for a new chip; the pad-T version is ..\crtouch\crtouch.c)
 *   P1.1  BLUE LED, P1.2 RED LED, both active LOW
 *
 * Behaviour (what Marlin's bltouch.cpp expects):
 *   S10  DEPLOY   pin out, OUT LOW, BLUE. Touch -> solenoid off, OUT HIGH (stays HIGH
 *                 until the next command), RED.
 *   S90  STOW     pin in, OUT LOW, BLUE+RED (purple).
 *   S60  SW mode  pin position untouched, OUT = live pin state (up -> HIGH), clears alarm.
 *                 So M119 shows the truth and does not retract the pin.
 *   S120 SELFTEST 10x deploy/stow.
 *   S160 RESET    clear alarm, stow, OUT LOW.
 *   S130/140/150  mode store / 5V / OD: ignored (output is always 3.3 V push-pull).
 *   ALARM         pin did not move as commanded: solenoid off, OUT HIGH, RED blinking.
 *                 Cleared by S160 (or S60).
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
#define OUT      P1_0            /* ORIGINAL OUT pin (QFN pin 18), via the stock 0R */
#define LED_BLUE P1_1
#define LED_RED  P1_2

#define FOSC 24000000UL

/* servo commands (degrees, as Marlin sends them) */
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

#define FAIL_DEPLOY 1   /* alarm blinks BLUE */
#define FAIL_STOW   2   /* alarm blinks RED  */
static unsigned char fail_reason;

volatile unsigned int  tick_ms;
volatile unsigned int  pulse_ticks;     /* Timer1 ticks, 0.5 us each (12T @ 24 MHz) */
volatile unsigned char pulse_new;

static unsigned char state;
static unsigned char sw_mode;

/* ---------- interrupts ---------- */

void timer0_isr(void) __interrupt(1)
{
    tick_ms++;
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

/* OPTO: 1 = pin up (stowed or pushed), 0 = pin down (extended). Tiny debounce. */
static unsigned char pin_up(void)
{
    return (OPTO == 1) && (OPTO == 1) && (OPTO == 1);
}

static unsigned char pin_down(void)
{
    return (OPTO == 0) && (OPTO == 0) && (OPTO == 0);
}

/* width in 0.5 us ticks -> command. Marlin STM32 servo: 544 us + angle * 1856/180 us */
static unsigned char classify(unsigned int t)
{
    unsigned int us = t >> 1;
    if (us < 400 || us > 2600) return CMD_NONE;
    if (us <  905) return CMD_DEPLOY;     /* ~647 us  */
    if (us < 1317) return CMD_SW;         /* ~1163 us */
    if (us < 1626) return CMD_STOW;       /* ~1472 us */
    if (us < 1832) return CMD_SELFTEST;   /* ~1781 us */
    if (us < 1935) return CMD_STORE;      /* ~1884 us */
    if (us < 2039) return CMD_5V;         /* ~1987 us */
    if (us < 2142) return CMD_OD;         /* ~2091 us */
    return CMD_RESET;                     /* ~2194 us */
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
    default:                               /* 130/140/150: nothing to do */
        break;
    }
}

/* ---------- main ---------- */

void main(void)
{
    unsigned char cur_cmd = CMD_NONE, last = CMD_NONE, same = 0, c;
    unsigned int blink_t = 0;

    SOL = 0;
    P1 = 0xFF;
    P3 = 0xFF;
    OUT = 0;

    /* P5.4 push-pull, P5.5 high-Z */
    P5M1 = (unsigned char)((P5M1 & ~0x30) | 0x20);
    P5M0 = (unsigned char)((P5M0 & ~0x30) | 0x10);
    SOL = 0;

    /* P1.0 push-pull (OUT), P1.1/P1.2 open-drain (LEDs), rest high-Z */
    P1M1 = 0xFE; P1M0 = 0x07;

    /* all of P3 high-Z (P3.3 PWM In, P3.7 OPTO inputs, pads R/T unused) */
    P3M1 = 0xFF; P3M0 = 0x00;
    OUT = 0;

    /* Timer0: 1 ms interrupt, 1T, 16-bit auto-reload */
    AUXR |= 0x80;
    TMOD = (TMOD & 0xF0);
    TL0 = (unsigned char)(65536UL - FOSC / 1000UL);
    TH0 = (unsigned char)((65536UL - FOSC / 1000UL) >> 8);
    TR0 = 1; ET0 = 1;

    /* Timer1: 12T (0.5 us), mode 1 (16-bit, no reload), GATE = INT1 high */
    AUXR &= (unsigned char)~0x40;
    TMOD = (TMOD & 0x0F) | 0x90;
    TH1 = 0; TL1 = 0;
    TR1 = 1;

    /* INT1 on falling edge */
    IT1 = 1; EX1 = 1;
    EA = 1;

    /* power-on self-check */
    leds(1, 1);
    state = ST_STOWED;
    wait_ms(100);
    do_selftest(2);

    while (1) {
        /* 1. new servo pulse */
        if (pulse_new) {
            unsigned int t;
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

        /* 2. touch detection */
        if (state == ST_DEPLOYED && pin_up()) {
            SOL = 0;                       /* release, spring retracts the pin */
            OUT = 1;                       /* triggered until the next command */
            state = ST_TRIGGERED;
            leds(1, 0);
        }

        /* 3. SW mode: output follows the pin */
        if (sw_mode && state != ST_ALARM) {
            OUT = pin_up() ? 1 : 0;
        }

        /* 4. alarm: blink red, keep OUT high */
        if (state == ST_ALARM) {
            OUT = 1;
            if ((unsigned int)(now_ms() - blink_t) > 250) {
                blink_t = now_ms();
                if (fail_reason == FAIL_DEPLOY) { LED_RED = 1;  LED_BLUE = !LED_BLUE; }
                else                            { LED_BLUE = 1; LED_RED  = !LED_RED;  }
            }
        }
    }
}
