/*
 * USB Recovery Mode (RCM) for switch-lle's own BootROM. Clean-room from
 * public documentation (switchbrew RCM / XUSB device pages, Linux
 * drivers/usb/gadget/udc/tegra-xudc.c for register names); it contains
 * nothing of the real NVIDIA ROM.
 *
 * When cold boot cannot proceed (no valid BCT / bootloader) the real T210
 * BootROM enters RCM: it brings up the XUSB device controller on the
 * USB-C port, enumerates as a USB device, then receives a message
 * (`rcm_msg`) over a bulk OUT endpoint. The message starts with a 680
 * byte header; the first word of the header is the length of the whole
 * message (header + payload). The payload is copied to IRAM and executed
 * in ARM state with the stack set just below it.
 *
 * This file implements the handler as a sequence of small steps so each
 * one can be brought up and tested on its own. The current state of each
 * step is documented at its top. Nothing in this file implements or
 * depends on the Fusée Gelée buffer overflow; length fields are checked
 * before they are used, as a clean-room author would write them.
 */
#include "../common/regs.h"

/* Public T210 RCM device identifiers (switchbrew). */
#define RCM_VENDOR_ID   0x0955u
#define RCM_PRODUCT_ID  0x7321u

/* The RCM message: 680-byte header + payload. */
#define RCM_HEADER_SIZE 0x2a8u
/* Where the BootROM places the received payload. switch-lle's RCM
 * payload address (see src/soc/map.rs: RCM_PAYLOAD_ADDR). */
#define RCM_PAYLOAD_ADDR 0x40010000u
/* The highest payload end the IRAM A..D range can hold. */
#define RCM_IRAM_END     0x40040000u

/*
 * Step 1 (this commit): announce that RCM is entered and log the state
 * the handler would need to reach, so an emulator or user can see what
 * the ROM is waiting for. The USB device controller is not yet brought
 * up here; that follows in a later commit. The function does not
 * return.
 */
void rcm_enter(const char *why) __attribute__((noreturn));
void rcm_enter(const char *why)
{
    printf("[rom] cold boot: %s\n", why);
    printf("[rom] entering RCM: waiting for a USB host to send a %u byte header\n", (unsigned)RCM_HEADER_SIZE);
    printf("[rom] RCM device would be %04x:%04x; payload goes to %08x\n", RCM_VENDOR_ID, RCM_PRODUCT_ID, RCM_PAYLOAD_ADDR);
    /* Bring up XUSB device / enumerate / receive is implemented in
     * follow-up commits. For now this halts here so the behaviour is
     * visible and nothing else is silently skipped. */
    for (;;)
        ;
}
