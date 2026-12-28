/*
 * Early non-visual execution proof for the Vince boot shim.
 *
 * LK powers down the MIPI DSI panel before jumping to the kernel, so
 * framebuffer probes are invisible. This writes one fixed 512-byte marker
 * block to unused userdata slack via SDCC1 (eMMC) SDMA single-block write,
 * while MMU and D-cache are still off (physical == virtual).
 *
 * Target LBA = userdata start (10880016) + 16 GiB HFSX (33554432) + 2048
 *            = 44436496
 */
#include <stdint.h>

#define SDCC1_BASE 0x07824900UL
#define MARKER_LBA 44436496ULL

#define SDHCI_DMA_ADDRESS      0x00
#define SDHCI_BLOCK_SIZE       0x04
#define SDHCI_BLOCK_COUNT      0x06
#define SDHCI_ARGUMENT         0x08
#define SDHCI_TRANSFER_MODE    0x0C
#define SDHCI_COMMAND          0x0E
#define SDHCI_PRESENT_STATE    0x24
#define SDHCI_HOST_CONTROL     0x28
#define SDHCI_POWER_CONTROL    0x29
#define SDHCI_CLOCK_CONTROL    0x2C
#define SDHCI_SOFTWARE_RESET   0x2F
#define SDHCI_INT_STATUS       0x30
#define SDHCI_HOST_CTRL_VER    0x3C
#define SDHCI_CAPABILITIES     0x40

#define SDHCI_INT_RESPONSE     0x00000001U
#define SDHCI_INT_DATA_END     0x00000002U
#define SDHCI_INT_ERROR        0x00008000U

#define SDHCI_CMD_RESP_SHORT       0x02U
#define SDHCI_CMD_RESP_SHORT_BUSY  0x03U
#define SDHCI_CMD_CRC              0x08U
#define SDHCI_CMD_INDEX            0x10U
#define SDHCI_CMD_DATA             0x20U
#define SDHCI_MAKE_CMD(c, f)       (((uint16_t)((c) & 0xff) << 8) | (uint16_t)((f) & 0xff))

#define SDHCI_CTRL_DMA_MASK        0x18U
#define SDHCI_CTRL_SDMA            0x00U

struct diag_marker {
	char magic[16];
	uint32_t el;
	uint32_t hc_ver;
	uint32_t present_before;
	uint32_t host_ctrl_before;
	uint32_t clock_ctrl;
	uint32_t power_ctrl;
	uint32_t cap_lo;
	uint32_t cap_hi;
	uint32_t status;
	uint32_t step;
	uint64_t dtb;
};

static inline uint32_t rd32(uintptr_t a) { return *(volatile uint32_t *)a; }
static inline void wr32(uintptr_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline uint16_t rd16(uintptr_t a) { return *(volatile uint16_t *)a; }
static inline void wr16(uintptr_t a, uint16_t v) { *(volatile uint16_t *)a = v; }
static inline uint8_t rd8(uintptr_t a) { return *(volatile uint8_t *)a; }
static inline void wr8(uintptr_t a, uint8_t v) { *(volatile uint8_t *)a = v; }

static uint32_t wait_irq(uintptr_t base, uint32_t want, uint32_t *last)
{
	for (uint32_t i = 0; i < 20000000U; i++) {
		uint32_t s = rd32(base + SDHCI_INT_STATUS);
		*last = s;
		if (s & want)
			return s;
		if (s & SDHCI_INT_ERROR)
			return s;
		__asm__ volatile("wfe");
	}
	return 0;
}

void diag_mmc_write(uint64_t dtb)
{
	static volatile uint8_t block[512] __attribute__((aligned(16)));
	struct diag_marker *m = (struct diag_marker *)block;
	uintptr_t base = SDCC1_BASE;
	uint32_t el, status = 0, step = 0;

	__asm__ volatile("mrs %0, CurrentEL" : "=r"(el));
	el = (el >> 2) & 3;

	for (unsigned i = 0; i < sizeof(block); i++)
		block[i] = 0;
	const char sig[] = "VINCESHIM-DIAG1";
	for (unsigned i = 0; i < 15; i++)
		m->magic[i] = sig[i];
	m->el = el;
	m->hc_ver = rd16(base + SDHCI_HOST_CTRL_VER);
	m->present_before = rd32(base + SDHCI_PRESENT_STATE);
	m->host_ctrl_before = rd8(base + SDHCI_HOST_CONTROL);
	m->clock_ctrl = rd16(base + SDHCI_CLOCK_CONTROL);
	m->power_ctrl = rd8(base + SDHCI_POWER_CONTROL);
	m->cap_lo = rd32(base + SDHCI_CAPABILITIES);
	m->cap_hi = rd32(base + SDHCI_CAPABILITIES + 4);
	m->dtb = dtb;

	/* W1C clear any stale interrupts, select SDMA */
	wr32(base + SDHCI_INT_STATUS, 0xffffffffU);
	wr8(base + SDHCI_HOST_CONTROL, (uint8_t)((rd8(base + SDHCI_HOST_CONTROL) & ~SDHCI_CTRL_DMA_MASK) | SDHCI_CTRL_SDMA));
	wr16(base + SDHCI_BLOCK_SIZE, 512);
	wr16(base + SDHCI_BLOCK_COUNT, 0);
	wr32(base + SDHCI_DMA_ADDRESS, (uint32_t)(uintptr_t)block);
	step |= 1;
	m->step = step;

	/* CMD16 SET_BLOCKLEN = 512 */
	wr32(base + SDHCI_ARGUMENT, 512);
	wr16(base + SDHCI_TRANSFER_MODE, 0);
	wr16(base + SDHCI_COMMAND, SDHCI_MAKE_CMD(16, SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX));
	status = wait_irq(base, SDHCI_INT_RESPONSE, &m->status);
	wr32(base + SDHCI_INT_STATUS, status);
	if (!(status & SDHCI_INT_RESPONSE)) { m->step = step | 0x100; return; }
	step |= 2;
	m->step = step;

	/* CMD24 WRITE_BLOCK to MARKER_LBA, SDMA, single block, R1b */
	wr32(base + SDHCI_ARGUMENT, (uint32_t)MARKER_LBA);
	wr16(base + SDHCI_TRANSFER_MODE, 0x0001); /* DMA Enable, write, single */
	wr16(base + SDHCI_COMMAND, SDHCI_MAKE_CMD(24, SDHCI_CMD_RESP_SHORT_BUSY | SDHCI_CMD_DATA | SDHCI_CMD_CRC | SDHCI_CMD_INDEX));
	status = wait_irq(base, SDHCI_INT_RESPONSE | SDHCI_INT_DATA_END, &m->status);
	wr32(base + SDHCI_INT_STATUS, status);
	if (!(status & SDHCI_INT_DATA_END)) { m->step = step | 0x200; return; }
	step |= 4;

	/* Wait for card to deassert busy (DAT0 high) */
	for (uint32_t i = 0; i < 5000000U; i++) {
		if (rd32(base + SDHCI_PRESENT_STATE) & 0x00100000U)
			break;
	}
	step |= 8;
	m->step = step;
	for (uint32_t i = 0; i < 100000U; i++)
		__asm__ volatile("nop");
}
