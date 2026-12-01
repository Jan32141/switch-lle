/* Program entry: x0 = argc, x1 = argv (set up by exec). */
    .section .text.start, "ax"
    .global _start
_start:
    bl main
    bl exit
    b .
