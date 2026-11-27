/*
 * CR-Touch (STC8H1K17) - solenoid pin test, P5.4 only.
 *
 * Loop:
 *   RED LED on, solenoid OFF   3 s
 *   BLUE LED on, P5.4 HIGH     1 s   <- if P5.4 drives the solenoid, the pin kicks out now
 *
 * LEDs: BLUE = P1.1, RED = P1.2 (active LOW). P5.5 is left as a high-Z input (not driven).
 * UART TxD (pad T) prints "OFF" / "P5.4 ON".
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
__sbit __at(0xCC) P5_4;

#define FOSC 24000000UL
#define LED_BLUE P1_1
#define LED_RED  P1_2
#define SOL      P5_4

static void delay_ms(unsigned int ms) { while (ms--) { TF0 = 0; while (!TF0) ; } }
static void uart_putc(char c) { TI = 0; SBUF = c; while (!TI) ; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }

void main(void)
{
    SOL = 0;
    P1 = 0xFF; P3 = 0xFF;

    /* P5.4 push-pull (01), P5.5 high-Z (10) */
    P5M1 = (unsigned char)((P5M1 & ~0x30) | 0x20);
    P5M0 = (unsigned char)((P5M0 & ~0x30) | 0x10);
    SOL = 0;

    /* P1.1/P1.2 open-drain, rest of P1 high-Z */
    P1M1 = 0xFF; P1M0 = 0x06;
    /* P3: P3.1 push-pull (TxD), rest high-Z */
    P3M1 = 0xFD; P3M0 = 0x02;

    AUXR |= 0x80;
    TMOD = (TMOD & 0xF0);
    TL0 = (unsigned char)(65536UL - FOSC / 1000UL);
    TH0 = (unsigned char)((65536UL - FOSC / 1000UL) >> 8);
    TR0 = 1;

    SCON = 0x50;
    AUXR |= 0x40;
    AUXR &= (unsigned char)~0x01;
    TMOD = (TMOD & 0x0F);
    TL1 = (unsigned char)(65536UL - FOSC / 4UL / 115200UL);
    TH1 = (unsigned char)((65536UL - FOSC / 4UL / 115200UL) >> 8);
    TR1 = 1;

    uart_puts("\r\nCR-Touch solenoid test P5.4\r\n");

    while (1) {
        SOL = 0; LED_BLUE = 1; LED_RED = 0;
        uart_puts("OFF\r\n");
        delay_ms(3000);

        LED_RED = 1; LED_BLUE = 0; SOL = 1;
        uart_puts("P5.4 ON\r\n");
        delay_ms(1000);
    }
}
