/*
 * CR-Touch (STC8H1K17) - LED blink test
 *
 * Compiler: SDCC   sdcc -mmcs51 --model-small blink.c   -> blink.ihx -> packihx -> blink.hex
 * Clock:    internal IRC 24 MHz (set in STC-ISP / stcgal: -t 24000)
 *
 * Pin assumptions (from the community schematic, QFN20):
 *   QFN19 = P1.3 -> RED  LED cathode (anode via 510R to 3.3V) -> LOW = ON
 *   QFN20 = P1.4 -> BLUE LED cathode (anode via 510R to 3.3V) -> LOW = ON
 *   QFN4  = P5.4 -> gate of R0 (solenoid driver). Left HIGH-Z: 10k pull-down keeps solenoid OFF.
 *   QFN9  = P3.1 -> TxD pad "T": prints "RED"/"BLUE" at 115200 8N1 so we know the chip runs
 *                   even if the LED pins guessed above are wrong.
 *
 * Safety: LED pins are OPEN-DRAIN (can only pull low), every other pin is HIGH-Z input,
 * so a wrong pin guess cannot short anything.
 */
#include <8051.h>

/* STC8H extra SFRs */
__sfr __at(0x8E) AUXR;
__sfr __at(0x91) P1M1;
__sfr __at(0x92) P1M0;
__sfr __at(0xB1) P3M1;
__sfr __at(0xB2) P3M0;
__sfr __at(0xC9) P5M1;
__sfr __at(0xCA) P5M0;

#define LED_RED   P1_3
#define LED_BLUE  P1_4

#define FOSC 24000000UL

static void delay_ms(unsigned int ms)
{
    while (ms--) {
        TF0 = 0;
        while (!TF0) ;          /* Timer0 overflows every 1 ms */
    }
}

static void uart_putc(char c)
{
    TI = 0;
    SBUF = c;
    while (!TI) ;
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

void main(void)
{
    /* release all outputs first */
    P1 = 0xFF;
    P3 = 0xFF;

    /* P5.4/P5.5 high-Z: solenoid MOSFET gate held low by its 10k pull-down */
    P5M1 |= 0x30;
    P5M0 &= (unsigned char)~0x30;

    /* P1: bits 3,4 open-drain (11), the rest high-Z input (10) */
    P1M1 = 0xFF;
    P1M0 = 0x18;

    /* P3: P3.1 (TxD) push-pull (01), the rest high-Z (10) */
    P3M1 = 0xFD;
    P3M0 = 0x02;

    /* Timer0: 1T, mode 0 (16-bit auto-reload), 1 ms period */
    AUXR |= 0x80;                       /* T0x12 = 1T */
    TMOD = (TMOD & 0xF0) | 0x00;
    TL0 = (unsigned char)(65536UL - FOSC / 1000UL);
    TH0 = (unsigned char)((65536UL - FOSC / 1000UL) >> 8);
    TR0 = 1;

    /* UART1 115200 8N1 on P3.0/P3.1, Timer1 as baud generator, 1T, auto-reload */
    SCON = 0x50;
    AUXR |= 0x40;                       /* T1x12 = 1T */
    AUXR &= (unsigned char)~0x01;       /* S1ST2 = 0 -> Timer1 */
    TMOD = (TMOD & 0x0F) | 0x00;        /* Timer1 mode 0: 16-bit auto-reload */
    TL1 = (unsigned char)(65536UL - FOSC / 4UL / 115200UL);
    TH1 = (unsigned char)((65536UL - FOSC / 4UL / 115200UL) >> 8);
    TR1 = 1;

    uart_puts("\r\nCR-Touch STC8H blink test\r\n");

    while (1) {
        LED_RED = 0;  LED_BLUE = 1;
        uart_puts("RED\r\n");
        delay_ms(500);

        LED_RED = 1;  LED_BLUE = 0;
        uart_puts("BLUE\r\n");
        delay_ms(500);
    }
}
