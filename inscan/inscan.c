/*
 * CR-Touch (STC8H1K17) - input scanner. Drives NOTHING except UART TxD and the two LEDs.
 *
 * Known: BLUE LED = P1.1, RED LED = P1.2 (active LOW, found with pinscan).
 * All other pins: quasi-bidirectional (weak internal pull-up), latch = 1, i.e. inputs.
 *   - a pin with the 10k pull-down (solenoid MOSFET gate) reads 0
 *   - the optocoupler pin changes when the probe pin is moved by hand
 *   - PWM In shows activity only if the printer sends servo pulses
 *
 * Output (115200 8N1 on TxD pad "T"): "P1=xx P3=xx P5=xx" every 250 ms and on every change.
 * BLUE LED blinks as a heartbeat.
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
#define LED_BLUE P1_1
#define LED_RED  P1_2

static void uart_putc(char c) { TI = 0; SBUF = c; while (!TI) ; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_hex(unsigned char v)
{
    const char *h = "0123456789ABCDEF";
    uart_putc(h[v >> 4]);
    uart_putc(h[v & 15]);
}

static void report(unsigned char a, unsigned char b, unsigned char c, char tag)
{
    uart_putc(tag);
    uart_puts(" P1="); uart_hex(a);
    uart_puts(" P3="); uart_hex(b);
    uart_puts(" P5="); uart_hex(c);
    uart_puts("\r\n");
}

void main(void)
{
    unsigned char p1, p3, p5, l1 = 0, l3 = 0, l5 = 0;
    unsigned int t = 0;

    P1 = 0xFF; P3 = 0xFF; P5 |= 0x30;
    P1M1 = 0x00; P1M0 = 0x00;            /* P1 quasi-bidirectional */
    P3M1 = 0x00; P3M0 = 0x02;            /* P3 quasi, P3.1 push-pull TxD */
    P5M1 &= (unsigned char)~0x30;        /* P5.4/P5.5 quasi */
    P5M0 &= (unsigned char)~0x30;

    AUXR |= 0x80;                        /* Timer0 1T, 1 ms tick */
    TMOD = (TMOD & 0xF0);
    TL0 = (unsigned char)(65536UL - FOSC / 1000UL);
    TH0 = (unsigned char)((65536UL - FOSC / 1000UL) >> 8);
    TR0 = 1;

    SCON = 0x50;                         /* UART1 115200 via Timer1 1T */
    AUXR |= 0x40;
    AUXR &= (unsigned char)~0x01;
    TMOD = (TMOD & 0x0F);
    TL1 = (unsigned char)(65536UL - FOSC / 4UL / 115200UL);
    TH1 = (unsigned char)((65536UL - FOSC / 4UL / 115200UL) >> 8);
    TR1 = 1;

    uart_puts("\r\nCR-Touch input scan\r\n");

    while (1) {
        TF0 = 0; while (!TF0) ;          /* 1 ms */
        t++;
        p1 = P1 | 0x06;                  /* mask LED pins */
        p3 = P3;
        p5 = P5 & 0x30;
        if (p1 != l1 || p3 != l3 || p5 != l5) {
            report(p1, p3, p5, '*');
            l1 = p1; l3 = p3; l5 = p5;
        }
        if (t >= 250) {
            t = 0;
            report(p1, p3, p5, ' ');
            LED_BLUE = !LED_BLUE;
        }
    }
}
