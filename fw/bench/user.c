/*
 * Benchmark workload (EL0), run on all four cores. Each phase stands for
 * something Horizon and its programs do a lot; core 0 reports the end of
 * each phase through an SVC so the host can time it.
 */
#include <stdint.h>

#define SHARED 0x80400000ul

static inline uint64_t svc1(uint64_t x)
{
    register uint64_t x0 __asm__("x0") = x;
    __asm__ volatile("svc #1" : "+r"(x0)::"memory");
    return x0;
}

static inline void phase(uint64_t n)
{
    register uint64_t x0 __asm__("x0") = n;
    __asm__ volatile("svc #2" : "+r"(x0)::"memory");
}

static inline __attribute__((noreturn)) void exit_(uint64_t r)
{
    register uint64_t x0 __asm__("x0") = r;
    __asm__ volatile("svc #0" ::"r"(x0) : "memory");
    __builtin_unreachable();
}

/* 1: integer arithmetic and branches. */
static uint64_t alu(uint64_t seed, uint64_t n)
{
    uint64_t x = seed | 1, h = 0;
    for (uint64_t i = 0; i < n; i++) {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        h = (h * 0x100000001b3ul) ^ (x >> 3);
        if (x & 0x10)
            h += i;
        else
            h = (h << 5) | (h >> 59);
    }
    return h;
}

/* 2: 128-bit copies, as Horizon's memcpy does. */
static void copy_q(uint8_t *d, const uint8_t *s, uint64_t n)
{
    for (uint64_t i = 0; i < n; i += 64) {
        __asm__ volatile("ldp q0, q1, [%1]\n"
                         "ldp q2, q3, [%1, #32]\n"
                         "stp q0, q1, [%0]\n"
                         "stp q2, q3, [%0, #32]\n" ::"r"(d + i),
                         "r"(s + i)
                         : "v0", "v1", "v2", "v3", "memory");
    }
}

/* 3: byte / word loads and stores (parsers, string handling). */
static uint64_t bytes(uint8_t *buf, uint64_t n, uint64_t rounds)
{
    uint64_t h = 0;
    for (uint64_t r = 0; r < rounds; r++) {
        for (uint64_t i = 0; i < n; i++) {
            uint8_t b = buf[i];
            h = h * 31 + b;
            buf[i] = (uint8_t)(b + (uint8_t)h);
        }
        uint32_t *w = (uint32_t *)buf;
        for (uint64_t i = 0; i < n / 4; i++)
            h ^= w[i] + i;
    }
    return h;
}

/* 4: calls through function pointers and returns. */
typedef uint64_t (*fn_t)(uint64_t);
static uint64_t f0(uint64_t x) { return x * 3 + 1; }
static uint64_t f1(uint64_t x) { return x ^ (x >> 3); }
static uint64_t f2(uint64_t x) { return x + 0x9e3779b97f4a7c15ul; }
static uint64_t f3(uint64_t x) { return (x << 7) | (x >> 57); }
static uint64_t fib(uint64_t n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }

static uint64_t calls(uint64_t n)
{
    static const fn_t fns[4] = {f0, f1, f2, f3};
    uint64_t x = 1;
    for (uint64_t i = 0; i < n; i++)
        x = fns[(x >> 11) & 3](x);
    return x + fib(22);
}

/* 5: page-crossing accesses over 2 MiB (TLB pressure). */
static uint64_t pages(uint8_t *buf, uint64_t rounds)
{
    uint64_t h = 0;
    for (uint64_t r = 0; r < rounds; r++)
        for (uint64_t off = (r * 64) & 0xfff; off < 0x200000; off += 4096 + 64) {
            h += buf[off];
            buf[off] = (uint8_t)h;
        }
    return h;
}

/* 6: exclusive-monitor atomics on a counter all cores share. */
static void atomics(uint64_t n)
{
    volatile uint64_t *ctr = (volatile uint64_t *)SHARED;
    for (uint64_t i = 0; i < n; i++)
        __atomic_fetch_add(ctr, 1, __ATOMIC_ACQ_REL);
}

/* 7: floating point. */
static double fp(uint64_t n)
{
    double a = 1.0, b = 0.5, c = 0.0;
    for (uint64_t i = 0; i < n; i++) {
        c += a * b;
        a = a * 1.0000001 + 0.25;
        b = b / 1.0000003;
        if (a > 1e6)
            a = 1.0;
    }
    return c;
}

#ifndef PHASES
#define PHASES 0xff /* bit n-1: run phase n */
#endif
#define ON(n) (PHASES & (1 << ((n) - 1)))

#ifndef SCALE
#define SCALE 8
#endif

void user_main(uint64_t core)
{
    uint8_t *slice = (uint8_t *)(0x80500000ul + core * 0x300000);
    uint64_t r = 0;
    if (ON(1))
        r ^= alu(core + 1, 4000000 * SCALE);
    phase(1);
    if (ON(2))
        for (int i = 0; i < 40 * SCALE; i++) {
            copy_q(slice + 0x40000, slice, 0x40000);
            copy_q(slice, slice + 0x40000, 0x40000);
        }
    phase(2);
    if (ON(3))
        r ^= bytes(slice, 0x10000, 20 * SCALE);
    phase(3);
    if (ON(4))
        r ^= calls(1000000 * SCALE);
    phase(4);
    if (ON(5))
        r ^= pages(slice, 400 * SCALE);
    phase(5);
    if (ON(6))
        for (uint64_t i = 0; i < 200000 * SCALE; i++)
            r = svc1(r);
    phase(6);
    if (ON(7))
        atomics(200000 * SCALE);
    phase(7);
    if (ON(8))
        r ^= (uint64_t)fp(1000000 * SCALE);
    phase(8);
    exit_(r);
}
