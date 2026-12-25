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
 * one can be brought up and tested on its own. The current state is
 * documented at each step. Nothing here implements or depends on the
 * Fusee Gelee buffer overflow; length fields are checked before they are
 * used, as a clean-room author would write them.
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
#define RCM_IRAM_END     0x40040000u

/* XUSB device controller registers (Linux tegra-xudc names). */
#define XUDC_DB        0x004u  /* Doorbell */
#define XUDC_ERSTSZ    0x008u  /* Event ring segment table size */
#define XUDC_ERST0BALO 0x010u  /* ERST base low */
#define XUDC_ERST0BAHI 0x014u  /* ERST base high */
#define XUDC_EREPLO    0x028u  /* Event ring enqueue pointer low (ECS in bit 0) */
#define XUDC_EREPHI    0x02cu
#define XUDC_CTRL      0x030u  /* Controller control */
#define XUDC_ST        0x034u  /* Controller status */
#define XUDC_PORTSC    0x03cu  /* Port status / control */
#define XUDC_ECPLO     0x040u  /* Endpoint context array base low */
#define XUDC_ECPHI     0x044u
#define XUDC_EP_RELOAD 0x058u  /* Reload endpoint context */

#define XUDC_CTRL_IE      (1u << 4)   /* Interrupt enable */
#define XUDC_CTRL_ENABLE  (1u << 31)  /* Pull-up on (the PC sees a device) */
#define XUDC_ST_IP        (1u << 4)   /* Interrupt pending */
#define XUDC_PORTSC_CCS   (1u << 0)   /* Current connect status */
#define XUDC_PORTSC_CSC   (1u << 17)  /* Connect status change */
#define XUDC_PORTSC_PS_HS (3u << 10)  /* Port speed: high speed */

/*
 * The data structures the controller walks.
 *
 * * Endpoint Context Array: an EP context is 0x40 bytes; EP0 is index 0
 *   (the controller skips the first slot used as the device context).
 *   Only the EP0 context is set up here; bulk endpoints come later.
 *
 * * Event Ring: a ring of 16-byte TRBs the controller writes events to;
 *   the first entry of a segment table (ERST) points at it. ECS (the
 *   consumer cycle state) is bit 0 of EREPLO.
 *
 * * Transfer Ring: per-endpoint, a ring of 16-byte TRBs the guest queues
 *   requests on. EP0's base goes into word 2 of its context (deq[31:4],
 *   DCS at bit 0).
 *
 * All three live in IRAM below the RCM payload region so none of this
 * memory collides with where payload bytes will go.
 */
#define RCM_SCRATCH_BASE 0x40008000u
#define EP_CTX_ARRAY     (RCM_SCRATCH_BASE + 0x0000u)  /* 0x80 bytes: dev + EP0 contexts */
#define ERST_ARRAY       (RCM_SCRATCH_BASE + 0x0100u)  /* one 16-byte entry */
#define EVENT_RING       (RCM_SCRATCH_BASE + 0x0200u)  /* 16 TRBs = 0x100 bytes */
#define EP0_TRANSFER_RING (RCM_SCRATCH_BASE + 0x0400u) /* 16 TRBs */

#define EVENT_RING_LEN 16u

/*
 * Bring up the XUSB device controller: lay out the context, event ring
 * and EP0 transfer ring; program the registers; enable the pull-up so
 * the host sees a device. The caller then polls PORTSC for CSC and
 * processes events.
 */
static void xudc_bringup(void)
{
    /* Clear the scratch region so unused fields in the structures are
     * zero (DCS/ECS bits are set explicitly below). */
    memset((void *)(uintptr_t)RCM_SCRATCH_BASE, 0, 0x600);

    /* EP0 context at index 1 of the array (slot 0 is the device context
     * the controller owns). Word 2 holds the transfer-ring dequeue
     * pointer with DCS = 1 in bit 0. */
    uint8_t *ep0 = (uint8_t *)(uintptr_t)(EP_CTX_ARRAY + 0x40);
    uint32_t deq = EP0_TRANSFER_RING | 1u;
    memcpy(ep0 + 8, &deq, 4);

    /* ERST: one segment entry (16 bytes): base (64-bit), size (32), rsvd. */
    uint8_t *erst = (uint8_t *)(uintptr_t)ERST_ARRAY;
    uint32_t er_base = EVENT_RING;
    memcpy(erst + 0, &er_base, 4);
    uint32_t er_size = EVENT_RING_LEN;
    memcpy(erst + 8, &er_size, 4);

    /* Program the controller's pointers. */
    REG32(XUSB_DEV + XUDC_ECPLO) = EP_CTX_ARRAY;
    REG32(XUSB_DEV + XUDC_ECPHI) = 0;
    REG32(XUSB_DEV + XUDC_ERST0BALO) = ERST_ARRAY;
    REG32(XUSB_DEV + XUDC_ERST0BAHI) = 0;
    REG32(XUSB_DEV + XUDC_ERSTSZ) = 1;  /* one segment */
    /* Event-ring enqueue pointer with the consumer cycle state (ECS=1).
     * EREPLO holds the low bits with ECS in bit 0. */
    REG32(XUSB_DEV + XUDC_EREPLO) = EVENT_RING | 1u;
    REG32(XUSB_DEV + XUDC_EREPHI) = 0;

    /* Enable the pull-up (what makes the PC see a device) and interrupts.
     * Horizon leaves RUN clear, and so does this. */
    REG32(XUSB_DEV + XUDC_CTRL) = XUDC_CTRL_ENABLE | XUDC_CTRL_IE;
}

/*
 * Wait for the host to see the pull-up and come out of USB reset. On the
 * emulator the port connects at high speed once CTRL_ENABLE is seen and
 * PORTSC_CSC latches; a real T210 would also need USB2 pads, UTMIP and
 * the UPHY lanes brought up, which the emulator does not require.
 */
static int xudc_wait_connected(uint32_t timeout_us)
{
    uint32_t start = get_tmr_us();
    for (;;) {
        uint32_t ps = REG32(XUSB_DEV + XUDC_PORTSC);
        if ((ps & XUDC_PORTSC_CCS) && (ps & XUDC_PORTSC_CSC)
            && (ps & (0xf << 10)) == XUDC_PORTSC_PS_HS) {
            /* Acknowledge CSC (write 1 to clear). */
            REG32(XUSB_DEV + XUDC_PORTSC) = XUDC_PORTSC_CSC;
            return 1;
        }
        if (get_tmr_us() - start > timeout_us)
            return 0;
    }
}

/*
 * Step 2 (this commit): bring up the XUSB device controller so a USB
 * host attached to the port sees a USB device (RCM 0955:7321). Standard
 * requests on EP0 (device/config/string descriptors, SET_CONFIGURATION)
 * and the bulk-OUT receive are implemented in later commits; this
 * function returns to the caller once the port is connected, so the
 * step can be seen in a run.
 */
void rcm_enter(const char *why) __attribute__((noreturn));
void rcm_enter(const char *why)
{
    printf("[rom] cold boot: %s\n", why);
    printf("[rom] entering RCM: waiting for a USB host to send a %u byte header\n", (unsigned)RCM_HEADER_SIZE);
    printf("[rom] RCM device would be %04x:%04x; payload goes to %08x\n", RCM_VENDOR_ID, RCM_PRODUCT_ID, RCM_PAYLOAD_ADDR);

    xudc_bringup();
    printf("[rom] RCM: XUSB device enabled (pull-up on), awaiting host\n");
    if (xudc_wait_connected(2000000)) {
        printf("[rom] RCM: host attached, port at high speed\n");
    } else {
        printf("[rom] RCM: no host within 2s, keeping the pull-up on\n");
    }

    /* EP0 standard-request handling and bulk-OUT receive follow in
     * later commits. Halt visibly for now. */
    for (;;)
        ;
}
