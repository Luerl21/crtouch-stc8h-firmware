/*
 * CR-Touch (STC8H1K17) - LED pin finder.
 *
 * 15 candidate pins get an index 0..14. All are OPEN-DRAIN (can only pull to GND),
 * so nothing can be shorted. LEDs are wired anode->510R->3.3V, cathode->MCU pin,
 * so a pin pulled LOW lights its LED.
 *
 * Cycle (~26 s, repeats):
 *   ALL  4 s  : every candidate LOW  -> both LEDs should light (purple)
 *   off  2 s
 *   A    3 s  : candidates with index bit0 set LOW
 *   off  1.5 s
 *   B    3 s  : index bit1
 *   off  1.5 s
 *   C    3 s  : index bit2
 *   off  1.5 s
 *   D    3 s  : index bit3
 *   off  4 s
 * For each LED colour, the pattern of A/B/C/D (lit / not lit) gives its pin index.
 *
 * index: 0 P1.0  1 P1.1  2 P1.2  3 P1.3  4 P1.4  5 P1.5  6 P1.6  7 P1.7
 *        8 P3.2  9 P3.4 10 P3.5 11 P3.6 12 P3.7 13 P5.4 14 P5.5
 * Not touched: P3.0 (RxD), P3.1 (TxD, prints phase names), P3.3 (PWM In from printer).
 * P5.4 LOW = solenoid MOSFET off, safe.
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

#define FOSC 24000000UL
#define P3_CAND 0xF4   /* P3.2, P3.4..P3.7 */
#define P5_CAND 0x30   /* P5.4, P5.5 */

static void delay_ms(unsigned int ms)
{
    while (ms--) { TF0 = 0; while (!TF0) ; }
}

static void uart_putc(char c) { TI = 0; SBUF = c; while (!TI) ; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }

/* masks = pins to pull LOW */
static void drive(unsigned char m1, unsigned char m3, unsigned char m5)
{
    P1 = (unsigned char)~m1;
    P3 = (unsigned char)(0xFF & ~m3);
    P5 = (unsigned char)((P5 | P5_CAND) & ~m5);
}

static void phase(const char *name, unsigned char m1, unsigned char m3, unsigned char m5,
                  unsigned int on_ms, unsigned int off_ms)
{
    uart_puts(name);
    uart_puts("\r\n");
    drive(m1, m3, m5);
    delay_ms(on_ms);
    drive(0, 0, 0);
    delay_ms(off_ms);
}

void main(void)
{
    P1 = 0xFF; P3 = 0xFF; P5 |= P5_CAND;

    P1M1 = 0xFF; P1M0 = 0xFF;                    /* P1 all open-drain */
    P3M1 = (unsigned char)(P3_CAND | 0x01 | 0x08); /* cand OD, P3.0/P3.3 high-Z */
    P3M0 = (unsigned char)(P3_CAND | 0x02);        /* P3.1 push-pull (TxD) */
    P5M1 |= P5_CAND; P5M0 |= P5_CAND;            /* P5.4/P5.5 open-drain */

    AUXR |= 0x80;                                /* Timer0 1T, 1 ms tick */
    TMOD = (TMOD & 0xF0);
    TL0 = (unsigned char)(65536UL - FOSC / 1000UL);
    TH0 = (unsigned char)((65536UL - FOSC / 1000UL) >> 8);
    TR0 = 1;

    SCON = 0x50;                                 /* UART1 115200 via Timer1 1T */
    AUXR |= 0x40;
    AUXR &= (unsigned char)~0x01;
    TMOD = (TMOD & 0x0F);
    TL1 = (unsigned char)(65536UL - FOSC / 4UL / 115200UL);
    TH1 = (unsigned char)((65536UL - FOSC / 4UL / 115200UL) >> 8);
    TR1 = 1;

    uart_puts("\r\nCR-Touch pin scan\r\n");

    while (1) {
        phase("ALL", 0xFF, P3_CAND, P5_CAND, 4000, 2000);
        phase("A",   0xAA, 0x50,    0x10,    3000, 1500);
        phase("B",   0xCC, 0x60,    0x20,    3000, 1500);
        phase("C",   0xF0, 0x80,    0x30,    3000, 1500);
        phase("D",   0x00, P3_CAND, 0x30,    3000, 4000);
    }
}
