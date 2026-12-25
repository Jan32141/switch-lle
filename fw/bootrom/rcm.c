/*
 * USB Recovery Mode (RCM) for switch-lle's own BootROM. Clean-room from
 * public documentation (switchbrew RCM / XUSB device pages, Linux
 * drivers/usb/gadget/udc/tegra-xudc.c for register names, USB 2.0
 * specification for standard requests); contains nothing of the real
 * NVIDIA ROM.
 *
 * When cold boot cannot proceed (no valid BCT / bootloader) the real T210
 * BootROM enters RCM: it brings up the XUSB device controller on the
 * USB-C port, enumerates as a USB device, then receives a message
 * (`rcm_msg`) over a bulk OUT endpoint. The message starts with a 680
 * byte header; the first word of the header is the length of the whole
 * message (header + payload). The payload is copied to IRAM and executed
 * in ARM state with the stack set just below it.
 *
 * Length fields are checked before use, as a clean-room author would
 * write them -- Fusee Gelee is not reproduced.
 */
#include "../common/regs.h"

/* Public T210 RCM device identifiers (switchbrew). */
#define RCM_VENDOR_ID   0x0955u
#define RCM_PRODUCT_ID  0x7321u

/* The RCM message: 680-byte header + payload. */
#define RCM_HEADER_SIZE 0x2a8u
#define RCM_PAYLOAD_ADDR 0x40010000u
#define RCM_IRAM_END     0x40040000u

/* XUSB device controller registers (Linux tegra-xudc names). */
#define XUDC_DB        0x004u
#define XUDC_ERSTSZ    0x008u
#define XUDC_ERST0BALO 0x010u
#define XUDC_ERST0BAHI 0x014u
#define XUDC_EREPLO    0x028u
#define XUDC_EREPHI    0x02cu
#define XUDC_CTRL      0x030u
#define XUDC_ST        0x034u
#define XUDC_PORTSC    0x03cu
#define XUDC_ECPLO     0x040u
#define XUDC_ECPHI     0x044u
#define XUDC_EP_RELOAD 0x058u

#define XUDC_CTRL_IE      (1u << 4)
#define XUDC_CTRL_ENABLE  (1u << 31)
#define XUDC_ST_IP        (1u << 4)
#define XUDC_PORTSC_CCS   (1u << 0)
#define XUDC_PORTSC_CSC   (1u << 17)
#define XUDC_PORTSC_PS_HS (3u << 10)

/* TRB types (from the controller's trace, see src/soc/xudc.rs). */
#define TRB_NORMAL              1u
#define TRB_DATA_STAGE          3u
#define TRB_STATUS_STAGE        4u
#define TRB_TRANSFER_EVENT      32u
#define TRB_SETUP_PACKET_EVENT  63u

/* Scratch layout in IRAM, below the payload region. */
#define RCM_SCRATCH_BASE  0x40008000u
#define EP_CTX_ARRAY      (RCM_SCRATCH_BASE + 0x0000u)  /* 0x80 bytes */
#define ERST_ARRAY        (RCM_SCRATCH_BASE + 0x0100u)  /* one entry */
#define EVENT_RING        (RCM_SCRATCH_BASE + 0x0200u)  /* 16 TRBs */
#define EP0_TRANSFER_RING (RCM_SCRATCH_BASE + 0x0400u)  /* 16 TRBs */
#define EP0_DATA_BUF      (RCM_SCRATCH_BASE + 0x0600u)  /* 256 bytes */

#define EVENT_RING_LEN  16u
#define EP0_RING_LEN    16u

/* USB standard request / descriptor numbers. */
#define USB_REQ_GET_DESCRIPTOR    6u
#define USB_REQ_SET_ADDRESS       5u
#define USB_REQ_SET_CONFIGURATION 9u
#define USB_DESC_DEVICE 1u
#define USB_DESC_CONFIG 2u
#define USB_DESC_STRING 3u

/* Descriptors returned on EP0. Single configuration with one interface
 * (vendor class ff/ff/ff) and two bulk endpoints (OUT 1, IN 1), high
 * speed (max packet 512). */
static const uint8_t DEV_DESC[18] = {
    18, USB_DESC_DEVICE, 0x00, 0x02, 0, 0, 0, 64,
    (uint8_t)(RCM_VENDOR_ID & 0xff), (uint8_t)(RCM_VENDOR_ID >> 8),
    (uint8_t)(RCM_PRODUCT_ID & 0xff), (uint8_t)(RCM_PRODUCT_ID >> 8),
    0x00, 0x01, 1, 2, 0, 1,
};
#define CFG_TOTAL 32
static const uint8_t CFG_DESC[CFG_TOTAL] = {
    /* Config */  9, USB_DESC_CONFIG, CFG_TOTAL, 0, 1, 1, 0, 0x80, 250,
    /* Iface  */  9, 4, 0, 0, 2, 0xff, 0xff, 0xff, 0,
    /* EP OUT */  7, 5, 0x01, 2, 0x00, 0x02, 0,
    /* EP IN  */  7, 5, 0x81, 2, 0x00, 0x02, 0,
};
static const uint8_t STR0[4] = { 4, USB_DESC_STRING, 0x09, 0x04 }; /* English (US) */
/* "switch-lle RCM" as a UTF-16LE string descriptor. */
static const uint8_t STR_MFG[] = {
    2 + 14 * 2, USB_DESC_STRING,
    's', 0, 'w', 0, 'i', 0, 't', 0, 'c', 0, 'h', 0, '-', 0,
    'l', 0, 'l', 0, 'e', 0, ' ', 0, 'R', 0, 'C', 0, 'M', 0,
};

/* Event ring consumer state: index + cycle bit (what we expect next). */
static uint32_t er_idx;
static uint32_t er_cycle;
/* EP0 transfer-ring producer state: index + cycle (DCS) we write with. */
static uint32_t ep0_idx;
static uint32_t ep0_cycle;
/* Whether the host has set a configuration (enumeration complete).
 * `volatile` because the mutation happens from a callback the compiler
 * does not see as reachable from the wait loop. */
static volatile int configured;

/* ---------------------------------------------------------- utilities */

static void w32(uint8_t *p, uint32_t v)
{
    memcpy(p, &v, 4);
}

static uint32_t r32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

/* --------------------------------------------- XUSB device bring-up */

static void xudc_bringup(void)
{
    memset((void *)(uintptr_t)RCM_SCRATCH_BASE, 0, 0x700);

    /* EP0 context at index 0 of the array; word 2 holds the transfer-ring
     * dequeue pointer with DCS = 1 (see src/soc/xudc.rs: ep_ctx_addr
     * treats ECPLO as EP0's own context, not a device-context header). */
    uint8_t *ep0 = (uint8_t *)(uintptr_t)EP_CTX_ARRAY;
    w32(ep0 + 8, EP0_TRANSFER_RING | 1u);

    /* ERST: one segment entry (base64, size32, rsvd). */
    uint8_t *erst = (uint8_t *)(uintptr_t)ERST_ARRAY;
    w32(erst + 0, EVENT_RING);
    w32(erst + 8, EVENT_RING_LEN);

    REG32(XUSB_DEV + XUDC_ECPLO) = EP_CTX_ARRAY;
    REG32(XUSB_DEV + XUDC_ECPHI) = 0;
    REG32(XUSB_DEV + XUDC_ERST0BALO) = ERST_ARRAY;
    REG32(XUSB_DEV + XUDC_ERST0BAHI) = 0;
    REG32(XUSB_DEV + XUDC_ERSTSZ) = 1;
    REG32(XUSB_DEV + XUDC_EREPLO) = EVENT_RING | 1u;  /* ECS=1 */
    REG32(XUSB_DEV + XUDC_EREPHI) = 0;

    er_idx = 0;
    er_cycle = 1;
    ep0_idx = 0;
    ep0_cycle = 1;
    configured = 0;

    /* Enable the pull-up (what makes the PC see a device) + interrupts.
     * Horizon leaves RUN clear, and so does this. */
    REG32(XUSB_DEV + XUDC_CTRL) = XUDC_CTRL_ENABLE | XUDC_CTRL_IE;
}

static int xudc_wait_connected(uint32_t timeout_us)
{
    uint32_t start = get_tmr_us();
    for (;;) {
        uint32_t ps = REG32(XUSB_DEV + XUDC_PORTSC);
        if ((ps & XUDC_PORTSC_CCS) && (ps & XUDC_PORTSC_CSC)
            && (ps & (0xf << 10)) == XUDC_PORTSC_PS_HS) {
            REG32(XUSB_DEV + XUDC_PORTSC) = XUDC_PORTSC_CSC;
            return 1;
        }
        if (get_tmr_us() - start > timeout_us)
            return 0;
    }
}

/* -------------------------------------------- EP0 control transfers */

/*
 * Read the next event from the event ring if its cycle bit matches ours.
 * On success fills `trb` (16 bytes) and advances the consumer pointer
 * (cycle flips at wrap). Returns 1 if an event was consumed.
 */
static int pop_event(uint8_t trb[16])
{
    uint8_t *ring = (uint8_t *)(uintptr_t)(EVENT_RING + er_idx * 16);
    uint32_t ctrl = r32(ring + 12);
    if ((ctrl & 1u) != er_cycle)
        return 0;
    memcpy(trb, ring, 16);
    er_idx++;
    if (er_idx == EVENT_RING_LEN) {
        er_idx = 0;
        er_cycle ^= 1u;
    }
    /* Keep the controller informed of our dequeue position so it does not
     * overrun the ring. EREPLO carries the ECS bit in bit 0. */
    REG32(XUSB_DEV + XUDC_EREPLO) = (EVENT_RING + er_idx * 16) | er_cycle;
    return 1;
}

/* Append a TRB to EP0's transfer ring. `param` is the 64-bit field. */
static void ep0_push_trb(uint64_t param, uint32_t len, uint32_t ty, int ioc, int dir_in)
{
    uint8_t *slot = (uint8_t *)(uintptr_t)(EP0_TRANSFER_RING + ep0_idx * 16);
    w32(slot + 0, (uint32_t)param);
    w32(slot + 4, (uint32_t)(param >> 32));
    w32(slot + 8, len);
    uint32_t ctrl = ep0_cycle | (ty << 10);
    if (ioc)
        ctrl |= 1u << 5;
    if (dir_in)
        ctrl |= 1u << 16;
    w32(slot + 12, ctrl);
    ep0_idx++;
    if (ep0_idx == EP0_RING_LEN) {
        ep0_idx = 0;
        ep0_cycle ^= 1u;
    }
}

/* Answer an IN control transfer: queue a DATA_STAGE TRB with `data` of
 * `len` bytes (min of `wLength`), then a STATUS_STAGE OUT TRB, and ring
 * EP0's doorbell (device context index 1). */
static void ep0_send_in(const void *data, uint32_t len, uint32_t wLength)
{
    if (len > wLength)
        len = wLength;
    memcpy((void *)(uintptr_t)EP0_DATA_BUF, data, len);
    ep0_push_trb(EP0_DATA_BUF, len, TRB_DATA_STAGE, /*ioc=*/1, /*dir_in=*/1);
    ep0_push_trb(0, 0, TRB_STATUS_STAGE, /*ioc=*/1, /*dir_in=*/0);
    REG32(XUSB_DEV + XUDC_DB) = 1u << 16;  /* EP0 */
}

/* Answer a no-data control transfer: just a STATUS_STAGE IN. */
static void ep0_send_status(void)
{
    ep0_push_trb(0, 0, TRB_STATUS_STAGE, /*ioc=*/1, /*dir_in=*/1);
    REG32(XUSB_DEV + XUDC_DB) = 1u << 16;
}

/*
 * Handle one SETUP packet (8 bytes). Returns 1 if it was understood (data
 * and status queued), 0 if not (the controller will stall). The requests
 * covered are the ones a host issues during enumeration: GET_DESCRIPTOR
 * (device/config/string), SET_ADDRESS, SET_CONFIGURATION. The controller
 * handles SET_ADDRESS by itself but still posts the setup event, so it is
 * answered with a plain status stage here.
 */
static int handle_setup(const uint8_t s[8])
{
    uint8_t bmRequestType = s[0];
    uint8_t bRequest = s[1];
    uint16_t wValue = s[2] | (uint16_t)s[3] << 8;
    /* uint16_t wIndex = s[4] | (uint16_t)s[5] << 8;  -- unused here */
    uint16_t wLength = s[6] | (uint16_t)s[7] << 8;

    /* Device-to-host (IN) standard requests. */
    if ((bmRequestType & 0x80) && bRequest == USB_REQ_GET_DESCRIPTOR) {
        uint8_t desc_type = (uint8_t)(wValue >> 8);
        uint8_t desc_index = (uint8_t)wValue;
        switch (desc_type) {
        case USB_DESC_DEVICE:
            ep0_send_in(DEV_DESC, sizeof DEV_DESC, wLength);
            return 1;
        case USB_DESC_CONFIG:
            ep0_send_in(CFG_DESC, CFG_TOTAL, wLength);
            return 1;
        case USB_DESC_STRING:
            if (desc_index == 0) {
                ep0_send_in(STR0, sizeof STR0, wLength);
                return 1;
            }
            if (desc_index == 1 || desc_index == 2) {
                ep0_send_in(STR_MFG, sizeof STR_MFG, wLength);
                return 1;
            }
            return 0;
        }
        return 0;
    }

    /* Host-to-device (OUT) standard requests. */
    if ((bmRequestType & 0x80) == 0) {
        if (bRequest == USB_REQ_SET_ADDRESS) {
            /* The controller intercepts SET_ADDRESS, but still posts the
             * event; answer with a status-stage IN. */
            ep0_send_status();
            return 1;
        }
        if (bRequest == USB_REQ_SET_CONFIGURATION) {
            configured = 1;
            ep0_send_status();
            return 1;
        }
    }
    return 0;
}

/* Service the event ring: consume setup-packet events and queue
 * responses. Transfer events are acknowledged implicitly by advancing
 * the dequeue. Returns when `configured` goes true or `timeout_us`
 * elapses; 1 on success, 0 on timeout. */
static int ep0_enumerate(uint32_t timeout_us)
{
    uint32_t start = get_tmr_us();
    uint8_t trb[16];
    while (!configured) {
        while (pop_event(trb)) {
            uint32_t w3 = r32(trb + 12);
            uint32_t ty = (w3 >> 10) & 0x3f;
            if (ty == TRB_SETUP_PACKET_EVENT) {
                uint8_t setup[8];
                memcpy(setup, trb, 8);
                if (!handle_setup(setup)) {
                    printf("[rom] RCM: unhandled setup %02x %02x %02x%02x %02x%02x %02x%02x\n",
                           setup[0], setup[1], setup[2], setup[3], setup[4], setup[5], setup[6], setup[7]);
                    /* No stall endpoint register is modelled; the host
                     * will time out on the response, re-enumerate and
                     * try again. */
                }
            }
            /* Transfer events are not acted on here. */
        }
        if (get_tmr_us() - start > timeout_us)
            return 0;
    }
    return 1;
}

/* --------------------------------------------------------------- entry */

/*
 * Step 3 (this commit): answer the EP0 standard requests the host sends
 * during enumeration. Once SET_CONFIGURATION arrives, print the state
 * and halt visibly here; bulk-OUT receive of the RCM message follows
 * in the next commit.
 */
void rcm_enter(const char *why) __attribute__((noreturn));
void rcm_enter(const char *why)
{
    printf("[rom] cold boot: %s\n", why);
    printf("[rom] entering RCM: waiting for a USB host to send a %u byte header\n", (unsigned)RCM_HEADER_SIZE);
    printf("[rom] RCM device would be %04x:%04x; payload goes to %08x\n", RCM_VENDOR_ID, RCM_PRODUCT_ID, RCM_PAYLOAD_ADDR);

    xudc_bringup();
    printf("[rom] RCM: XUSB device enabled (pull-up on), awaiting host\n");
    if (!xudc_wait_connected(2000000)) {
        printf("[rom] RCM: no host within 2s, keeping the pull-up on\n");
        for (;;)
            ;
    }
    printf("[rom] RCM: host attached, port at high speed\n");

    if (ep0_enumerate(5000000))
        printf("[rom] RCM: enumeration complete, awaiting header on bulk OUT\n");
    else
        printf("[rom] RCM: enumeration did not complete within 5s\n");

    /* Bulk-OUT receive of the 680-byte header + payload follows in the
     * next commit. Halt visibly for now. */
    for (;;)
        ;
}
