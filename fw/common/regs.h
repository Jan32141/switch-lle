/* Minimal Tegra X1 register helpers shared by the demo firmware. */
#pragma once
#include <stdint.h>
#include <stddef.h>

#define REG32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define REG16(a) (*(volatile uint16_t *)(uintptr_t)(a))
#define REG8(a)  (*(volatile uint8_t *)(uintptr_t)(a))

#define UART_A        0x70006000u
#define TIMERUS       0x60005010u
#define CAR           0x60006000u
#define FLOW          0x60007000u
#define SB            0x6000C200u
#define APB_MISC      0x70000000u
#define FUSE          0x7000F800u
#define I2C5          0x7000D000u
#define SE            0x70012000u
#define SDMMC4        0x700B0600u
#define PMC           0x7000E400u
#define XUSB_DEV      0x700D0000u
#define XUSB_PADCTL   0x7009F000u

void uart_init(void);
void uart_putc(char c);
void uart_puts(const char *s);
int printf(const char *fmt, ...);
void *memcpy(void *d, const void *s, size_t n);
void *memset(void *d, int c, size_t n);
int memcmp(const void *a, const void *b, size_t n);
size_t strlen(const char *s);
uint32_t get_tmr_us(void);
void usleep(uint32_t us);
