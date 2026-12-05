// Ferrum ASCII command injection over LPUART3 (Teensy MicroMod pins 16/17,
// exposed on the ATP carrier as UART_RX2/UART_TX2, M.2 pads 21/22).
// Moved off LPUART6 (pins 0/1) after suspected pad damage on D0/D1.

#include "kmbox.h"
#include "humanize.h"
#include "imxrt.h"
#include "usb_device.h"
#include "proto.h"
#include "actions.h"
#include "gpt_profile.h"
#include "synth_cadence.h"
#include "kb_layout.h"
#include "uart_buffers.h"
#include "time_utils.h"
#include "TF_Config.h"

#include <string.h>

extern uint32_t millis(void);

#define UART_CLOCK 24000000

// Pin 17 = GPIO_AD_B1_06 ALT2 = LPUART3_TX  (MicroMod UART_TX2, M.2 pad 22)
// Pin 16 = GPIO_AD_B1_07 ALT2 = LPUART3_RX  (MicroMod UART_RX2, M.2 pad 21)
#define UART_BAUD          CMD_BAUD

#define KM_UART_BAUD       LPUART3_BAUD
#define KM_UART_CTRL       LPUART3_CTRL
#define KM_UART_STAT       LPUART3_STAT
#define KM_UART_DATA       LPUART3_DATA
#define KM_UART_FIFO       LPUART3_FIFO
#define KM_UART_WATER      LPUART3_WATER

#define KM_RX_SADDR        DMA_TCD3_SADDR
#define KM_RX_SOFF         DMA_TCD3_SOFF
#define KM_RX_ATTR         DMA_TCD3_ATTR
#define KM_RX_NBYTES       DMA_TCD3_NBYTES_MLNO
#define KM_RX_SLAST        DMA_TCD3_SLAST
#define KM_RX_DADDR        DMA_TCD3_DADDR
#define KM_RX_DOFF         DMA_TCD3_DOFF
#define KM_RX_CITER        DMA_TCD3_CITER_ELINKNO
#define KM_RX_BITER        DMA_TCD3_BITER_ELINKNO
#define KM_RX_DLASTSGA     DMA_TCD3_DLASTSGA
#define KM_RX_CSR          DMA_TCD3_CSR
#define KM_RX_DMAMUX       DMAMUX_CHCFG3
#define KM_RX_DMAMUX_SRC   DMAMUX_SOURCE_LPUART3_RX
#define KM_RX_CH           3

#define KM_TX_SADDR        DMA_TCD4_SADDR
#define KM_TX_SOFF         DMA_TCD4_SOFF
#define KM_TX_ATTR         DMA_TCD4_ATTR
#define KM_TX_NBYTES       DMA_TCD4_NBYTES_MLNO
#define KM_TX_SLAST        DMA_TCD4_SLAST
#define KM_TX_DADDR        DMA_TCD4_DADDR
#define KM_TX_DOFF         DMA_TCD4_DOFF
#define KM_TX_CITER        DMA_TCD4_CITER_ELINKNO
#define KM_TX_BITER        DMA_TCD4_BITER_ELINKNO
#define KM_TX_DLASTSGA     DMA_TCD4_DLASTSGA
#define KM_TX_CSR          DMA_TCD4_CSR
#define KM_TX_DMAMUX       DMAMUX_CHCFG4
#define KM_TX_DMAMUX_SRC   DMAMUX_SOURCE_LPUART3_TX
#define KM_TX_CH           4

// D31 = LINK:  GPIO_EMC_37 = GPIO3[23] — toggles when UART data arriving
// D30 = STATE: GPIO_EMC_36 = GPIO3[22] — toggles on valid frame dispatch
// D24 = STATUS: GPIO_AD_B0_12 = GPIO1[12] — solid = UART OK, flickers on error
#define LINK_LED_BIT   (1u << 23)
#define STATE_LED_BIT  (1u << 22)
#define STATUS_LED_BIT (1u << 12)

static uint32_t link_last_rx_time;
// Separate from link_last_rx_time (which is cleared by the LED-timeout path
// in kmbox_poll_fast). Tracks any RX activity for the auto-baud-reset gate.
static uint32_t last_rx_activity_time;
#define BAUD_IDLE_RESET_MS 5000

// DMA RX major-loop ISR — fires every UART_RX_MAJOR_COUNT bytes. Just clears
// the channel-done flag; SEVONPEND propagates the NVIC-pending into a SEV
// so the main loop's WFE wakes promptly on a burst of UART data instead
// of waiting for the next PIT tick.
static void km_rx_dma_isr(void)
{
	DMA_CINT = KM_RX_CH;
	// Posted-write flush: without this the W1C may not have landed by
	// exception return and the ISR re-enters once (wasted cycles in the
	// latency-critical window between PIT ticks).
	__asm volatile("dsb" ::: "memory");
}

// LPUART IDLE-line ISR — fires after one idle character at the end of each
// CH343B USB-frame burst. Pairs with the DMA major-loop ISR to wake the
// main loop's WFE between bursts (DMA only fires every UART_RX_MAJOR_COUNT
// bytes, so without this the last partial burst would wait for the next
// PIT tick). Body just W1C's the IDLE flag; SEVONPEND handles the wake.
static void km_uart_idle_isr(void)
{
	KM_UART_STAT = LPUART_STAT_IDLE;
	__asm volatile("dsb" ::: "memory"); // flush W1C before exception return
}

// Ring sized to match CH343B's 1 KB USB IN buffer so a full burst lands in
// one transfer. At 2 Mbaud (~200 KB/s) this is ~5 ms of headroom vs the
// previous 256-byte ring's 1.3 ms.
#define DMA_RX_RING_SIZE UART_RX_RING_SIZE
static uint8_t dma_rx_ring[DMA_RX_RING_SIZE]
	__attribute__((section(".dmabuffers"), aligned(DMA_RX_RING_SIZE)));
static uint16_t rx_tail;
static uart_rx_tracker_t rx_tracker;
static uint32_t rx_loss_seen;
static bool rx_sample_valid;
static uint8_t rx_batch[256];

#ifdef PROTOCOL_FERRUM
// A full mouse_proxy.fetch reply (240 frames) plus an echoed modify line run
// to ~13 KB, and replies are all-or-nothing appends.
#define TX_RING_SIZE 16384
#else
#define TX_RING_SIZE 512
#endif
// Current 1-byte payload length bounds each TinyFrame to one <=264-byte callback.
_Static_assert(TX_RING_SIZE > TF_SENDBUF_LEN, "TX ring must admit a complete TinyFrame callback");
static uint8_t tx_ring[TX_RING_SIZE];
static uint16_t tx_head;
static uint16_t tx_tail_pos;

#define DMA_TX_BUF_SIZE 64
static uint8_t dma_tx_buf[DMA_TX_BUF_SIZE]
	__attribute__((section(".dmabuffers"), aligned(4)));

typedef struct {
	int16_t  mouse_dx;
	int16_t  mouse_dy;
	uint8_t  mouse_buttons;
	int8_t   mouse_wheel;
	bool     mouse_dirty;

	uint8_t  kb_modifier;
	uint8_t  kb_keys[6];
	bool     kb_dirty;

	#define MAX_KB_RELEASES 6
	struct { uint8_t key; uint32_t at; } kb_releases[6];
	uint8_t kb_release_count;
} kmbox_inject_t;

static kmbox_inject_t inject;
static uint32_t frames_ok;
static uint32_t frames_err;
static uint32_t rx_bytes_total;

static uint32_t current_baud = CMD_BAUD;

static uint32_t uart_overrun_count;
static uint32_t uart_framing_count;
static uint32_t uart_noise_count;
static uint32_t rx_drv_overrun_count;

static uint32_t tx_bytes_total;
static uint32_t tx_stuck_count;
static uint32_t tx_overflow_count;
static uint32_t pending_baud_rate;
#define TX_STUCK_THRESHOLD 5000       // ~5k polls ≈ 50ms at 100kHz poll rate

static uint8_t  cached_mouse_ep;
static uint16_t cached_mouse_maxpkt;
static uint8_t  cached_kb_ep;
static struct {
	uint16_t x_bit;
	uint16_t y_bit;
	uint16_t wheel_bit;     // 0xFFFF = none
	uint8_t  x_size;
	uint8_t  y_size;
	uint8_t  wheel_size;
	uint8_t  report_id;
	uint8_t  y_report_id;
	uint8_t  wheel_report_id;
	uint8_t  data_off;
	bool     valid;
	int16_t  x_max;
	int16_t  y_max;
	int16_t  w_max;
	bool     fast_path;
	uint8_t  x_byte;
	uint8_t  y_byte;
	uint8_t  w_byte;        // 0xFF = none
	bool     x_is16;
	bool     y_is16;
	bool     w_is16;
} mouse_layout;
static uint8_t cached_mouse_report_len; // actual report length from first real report
static bool     kb_seen;                 // keyboard has sent a report since enumeration
static uint16_t dev_vid, dev_pid;        // attached device's idVendor / idProduct

static kb_layout_t kb_layout;

static bool merged_this_cycle;

static void apply_mouse_result(int16_t dx, int16_t dy, uint8_t buttons,
                               int8_t wheel);
static void baud_change_apply(uint32_t baud);

static void uart_tx_frame(const uint8_t *data, uint16_t len)
{
	if (!uart_tx_append(tx_ring, TX_RING_SIZE, &tx_head, tx_tail_pos, data, len))
		tx_overflow_count += len;
}

static void tx_flush(void)
{
	if (!(KM_TX_CSR & DMA_TCD_CSR_DONE) &&
	    KM_TX_CITER != KM_TX_BITER) {
		// DMA still in progress — check for stuck transfer
		if (++tx_stuck_count >= TX_STUCK_THRESHOLD) {
			// Force-recover: disable channel, clear error, mark DONE
			DMA_CERQ = KM_TX_CH;
			if (DMA_ERR & (1u << KM_TX_CH))
				DMA_CERR = KM_TX_CH;
			KM_TX_CSR = DMA_TCD_CSR_DONE;
			// Flush UART TX FIFO to unblock TDRE
			KM_UART_FIFO |= LPUART_FIFO_TXFLUSH;
			tx_stuck_count = 0;
			// fall through to re-arm
		} else {
			return;
		}
	}
	tx_stuck_count = 0;
	DMA_CDNE = KM_TX_CH;
	uint8_t count = 0;
	while (tx_tail_pos != tx_head && count < DMA_TX_BUF_SIZE) {
		dma_tx_buf[count++] = tx_ring[tx_tail_pos];
		tx_tail_pos = (tx_tail_pos + 1) & (TX_RING_SIZE - 1);
	}
	if (count == 0) return;
	tx_bytes_total += count;
	KM_TX_SADDR = (volatile const void *)dma_tx_buf;
	KM_TX_CITER = count;
	KM_TX_BITER = count;
	KM_TX_CSR = DMA_TCD_CSR_DREQ;
	DMA_SERQ = KM_TX_CH;
}
// Compute LPUART BAUD register OSR/SBR/BOTHEDGE bits for the requested rate.
// Follows NXP fsl_lpuart.c: searches all oversampling divisors 4..32, uses
// round-to-nearest SBR, and rejects (returns 0) if no combo lands within 3%
// of the requested baud (the same tolerance the NXP driver enforces). The
// returned value is the bare OSR|SBR(|BOTHEDGE) bits — caller adds RDMAE/TDMAE.
static uint32_t compute_baud_reg(uint32_t baud)
{
	if (baud == 0) return 0;
	uint32_t best_osr_div = 0;
	uint32_t best_sbr = 0;
	uint32_t best_diff = 0xFFFFFFFFu;
	for (uint32_t osr_div = 4; osr_div <= 32; osr_div++) {
		// Round-to-nearest: (2*num/den + 1) / 2
		uint32_t sbr = (UART_CLOCK * 2u / (baud * osr_div) + 1u) / 2u;
		if (sbr == 0) sbr = 1;
		if (sbr > 0x1FFFu) sbr = 0x1FFFu; // SBR is 13 bits
		uint32_t calc = UART_CLOCK / (osr_div * sbr);
		uint32_t diff = (calc > baud) ? (calc - baud) : (baud - calc);
		// '<=' to match fsl_lpuart.c: on ties, prefer the higher OSR (more
		// samples per bit → better noise immunity, no BOTHEDGE needed).
		if (diff <= best_diff) {
			best_diff = diff;
			best_osr_div = osr_div;
			best_sbr = sbr;
		}
	}
	// 3% tolerance — matches NXP's kStatus_LPUART_BaudrateNotSupport gate.
	if (best_diff > (baud / 100u) * 3u) return 0;
	// BAUD[OSR] field stores divisor-1 (RM §49.4.4.4: value 0x3 → 4× OSR).
	uint32_t reg = LPUART_BAUD_OSR(best_osr_div - 1u) | LPUART_BAUD_SBR(best_sbr);
	// BOTHEDGE required when oversampling ratio is 4..7 (RM §49.4.4.4).
	if (best_osr_div >= 4 && best_osr_div <= 7) reg |= LPUART_BAUD_BOTHEDGE;
	return reg;
}

void kmbox_init(void)
{
	// Hardening: pin the LPUART root clock to the 24 MHz crystal oscillator
	// (UART_CLK_SEL=1) with no post-divider (UART_CLK_PODF=0) so compute_baud_reg's
	// UART_CLOCK=24e6 assumption is guaranteed rather than inherited from the
	// bootloader/core. RM §14 (CCM): CCM_CSCDR1[UART_CLK_SEL], [UART_CLK_PODF].
	CCM_CSCDR1 = (CCM_CSCDR1 & ~CCM_CSCDR1_UART_CLK_PODF(0x3F)) | CCM_CSCDR1_UART_CLK_SEL;
	CCM_CCGR0 |= CCM_CCGR0_LPUART3(CCM_CCGR_ON);
	// TX = pin 17 = GPIO_AD_B1_06 ALT2 = LPUART3_TX
	IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_06 = 2;
	IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_06 =
		IOMUXC_PAD_DSE(6) | IOMUXC_PAD_SPEED(2);
	IOMUXC_LPUART3_TX_SELECT_INPUT = 0; // DAISY=0 → GPIO_AD_B1_06_ALT2
	// RX = pin 16 = GPIO_AD_B1_07 ALT2 = LPUART3_RX (keep keeper/pull-up)
	IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B1_07 = 2;
	IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B1_07 =
		IOMUXC_PAD_DSE(6) | IOMUXC_PAD_SPEED(2) |
		IOMUXC_PAD_PKE | IOMUXC_PAD_PUE | IOMUXC_PAD_PUS(3);
	IOMUXC_LPUART3_RX_SELECT_INPUT = 0; // DAISY=0 → GPIO_AD_B1_07_ALT2

	IOMUXC_SW_MUX_CTL_PAD_GPIO_EMC_37 = 5; // D31 LINK — ALT5 = GPIO3[23]
	IOMUXC_SW_PAD_CTL_PAD_GPIO_EMC_37 = IOMUXC_PAD_DSE(6);
	IOMUXC_SW_MUX_CTL_PAD_GPIO_EMC_36 = 5; // D30 STATE — ALT5 = GPIO3[22]
	IOMUXC_SW_PAD_CTL_PAD_GPIO_EMC_36 = IOMUXC_PAD_DSE(6);
	GPIO3_GDIR |= LINK_LED_BIT | STATE_LED_BIT;
	GPIO3_DR_CLEAR = LINK_LED_BIT | STATE_LED_BIT;

	// D24 STATUS LED — solid when UART OK, flickers on error
	IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_B0_12 = 5; // D24 — ALT5 = GPIO1[12]
	IOMUXC_SW_PAD_CTL_PAD_GPIO_AD_B0_12 = IOMUXC_PAD_DSE(6);
	GPIO1_GDIR |= STATUS_LED_BIT;
	GPIO1_DR_SET = STATUS_LED_BIT; // ON = UART configured OK

	uint32_t baud_reg = compute_baud_reg(UART_BAUD);
	if (baud_reg == 0) {
		// Fallback: 115200 with OSR=16 (field=15), SBR=13 → 115384 (-0.16%).
		baud_reg = LPUART_BAUD_OSR(15) | LPUART_BAUD_SBR(13);
	}
	KM_UART_BAUD = baud_reg;
	KM_UART_CTRL = 0;
	KM_UART_FIFO = LPUART_FIFO_RXFE | LPUART_FIFO_TXFE;
	KM_UART_FIFO |= LPUART_FIFO_TXFLUSH | LPUART_FIFO_RXFLUSH;
	// RXWATER=0: DMA fires on first received byte (lowest command latency).
	// TXWATER=2: DMA refills when FIFO has 2 free slots (avoids underrun at
	// high baud; FIFO depth is 4).
	KM_UART_WATER = LPUART_WATER_RXWATER(0) | LPUART_WATER_TXWATER(2);

	KM_UART_CTRL = LPUART_CTRL_TE | LPUART_CTRL_RE;
	// Clear any pending IDLE (set by hardware when RE went on), then enable
	// the IDLE interrupt for end-of-burst wake. ISR is just W1C — SEVONPEND
	// propagates the NVIC pending into a SEV that wakes the WFE in main.
	KM_UART_STAT = LPUART_STAT_IDLE;
	KM_UART_CTRL |= LPUART_CTRL_ILIE;
	attachInterruptVector(IRQ_LPUART3, km_uart_idle_isr);
	NVIC_SET_PRIORITY(IRQ_LPUART3, 160); // same band as DMA RX
	NVIC_ENABLE_IRQ(IRQ_LPUART3);
	CCM_CCGR5 |= CCM_CCGR5_DMA(CCM_CCGR_ON);
	KM_RX_DMAMUX = 0; // disable before reconfiguring
	KM_RX_SADDR = (volatile const void *)&KM_UART_DATA;
	KM_RX_SOFF = 0;
	KM_RX_ATTR = DMA_TCD_ATTR_SSIZE(DMA_TCD_ATTR_SIZE_8BIT) |
	             DMA_TCD_ATTR_DSIZE(DMA_TCD_ATTR_SIZE_8BIT) | DMA_TCD_ATTR_DMOD(10);
	KM_RX_NBYTES = 1;
	KM_RX_SLAST = 0;
	KM_RX_DADDR = (volatile void *)dma_rx_ring;
	KM_RX_DOFF = 1;
	KM_RX_CITER = UART_RX_MAJOR_COUNT;
	KM_RX_BITER = UART_RX_MAJOR_COUNT;
	KM_RX_DLASTSGA = 0; // destination modulo wraps independently of the count
	KM_RX_CSR = DMA_TCD_CSR_INTMAJOR;
	KM_RX_DMAMUX = KM_RX_DMAMUX_SRC | DMAMUX_CHCFG_ENBL;
	attachInterruptVector(IRQ_DMA_CH3, km_rx_dma_isr);
	NVIC_SET_PRIORITY(IRQ_DMA_CH3, 160); // below USB (144) and PIT (64)
	NVIC_ENABLE_IRQ(IRQ_DMA_CH3);
	DMA_SERQ = KM_RX_CH;
	KM_UART_BAUD |= LPUART_BAUD_RDMAE;
	rx_tail = 0;
	uart_rx_tracker_init(&rx_tracker, millis());
	rx_loss_seen = 0;
	KM_TX_DMAMUX = 0;
	KM_TX_SADDR = (volatile const void *)dma_tx_buf;
	KM_TX_SOFF = 1;
	KM_TX_ATTR = DMA_TCD_ATTR_SSIZE(DMA_TCD_ATTR_SIZE_8BIT) |
	             DMA_TCD_ATTR_DSIZE(DMA_TCD_ATTR_SIZE_8BIT);
	KM_TX_NBYTES = 1;
	KM_TX_SLAST = 0;
	KM_TX_DADDR = (volatile void *)&KM_UART_DATA;
	KM_TX_DOFF = 0;
	KM_TX_DLASTSGA = 0;
	KM_TX_CSR = DMA_TCD_CSR_DONE;
	KM_TX_DMAMUX = KM_TX_DMAMUX_SRC | DMAMUX_CHCFG_ENBL;
	KM_UART_BAUD |= LPUART_BAUD_TDMAE;

	tx_head = 0;
	tx_tail_pos = 0;
	// proto_reset() not called here — proto_init() below zeroes the same
	// fields (plus callback state).  Reset remains in error paths only.
	memset(&inject, 0, sizeof(inject));
	frames_ok = 0;
	frames_err = 0;
	tx_bytes_total = 0;
	tx_stuck_count = 0;
	tx_overflow_count = 0;
	uart_overrun_count = 0;
	uart_framing_count = 0;
	uart_noise_count = 0;
	rx_drv_overrun_count = 0;

	cached_mouse_ep = 0;
	cached_mouse_maxpkt = 0;
	cached_kb_ep = 0;
	memset(&mouse_layout, 0, sizeof(mouse_layout));
	mouse_layout.wheel_bit = 0xFFFF;
	cached_mouse_report_len = 0;
	memset(&kb_layout, 0, sizeof(kb_layout));

	link_last_rx_time = 0;
	last_rx_activity_time = 0;

	// Order matters: hurra_init() zeroes its TX pointer (ferrum_init() does
	// not), so the transport MUST be installed *after* proto_init() or the
	// Hurra build never transmits (TF_WriteImpl no-ops on a NULL s_tx).
	proto_init();
	proto_set_tx(uart_tx_frame);
}

static void parse_mouse_layout(const uint8_t *rd, uint16_t rdlen)
{
	memset(&mouse_layout, 0, sizeof(mouse_layout));
	mouse_layout.wheel_bit = 0xFFFF;

	uint16_t usage_page = 0;
	uint8_t  usages[16];
	uint8_t  num_usages = 0;
	uint16_t usage_min = 0, usage_max = 0;
	uint8_t  report_size = 0;
	uint8_t  report_count = 0;
	uint8_t  current_rid = 0;
	uint16_t bit_pos = 0;

	uint16_t i = 0;
	while (i < rdlen) {
		uint8_t b = rd[i];
		if (b == 0xFE) { // long item — skip
			if (i + 2 < rdlen) i += 3 + rd[i + 1];
			else break;
			continue;
		}

		uint8_t sz = b & 0x03;
		if (sz == 3) sz = 4;
		if (i + 1 + sz > rdlen) break;

		// Read unsigned data
		uint32_t val = 0;
		if (sz >= 1) val = rd[i + 1];
		if (sz >= 2) val |= (uint32_t)rd[i + 2] << 8;
		if (sz >= 4) val |= (uint32_t)rd[i + 3] << 16 | (uint32_t)rd[i + 4] << 24;

		switch (b & 0xFC) {
		case 0x04: usage_page = (uint16_t)val; break;   // Usage Page
		case 0x74: report_size = (uint8_t)val; break;    // Report Size
		case 0x94: report_count = (uint8_t)val; break;   // Report Count
		case 0x84:                                        // Report ID
			current_rid = (uint8_t)val;
			bit_pos = 0;
			break;

		case 0x08: // Usage
			if (num_usages < 16) usages[num_usages++] = (uint8_t)val;
			break;
		case 0x18: usage_min = (uint16_t)val; break;     // Usage Minimum
		case 0x28: usage_max = (uint16_t)val; break;     // Usage Maximum

		case 0x80: { // Input
			if (num_usages == 0 && usage_max >= usage_min) {
				for (uint16_t u = usage_min; u <= usage_max && num_usages < 16; u++)
					usages[num_usages++] = (uint8_t)u;
			}

			for (uint8_t f = 0; f < report_count; f++) {
				uint8_t u = (f < num_usages) ? usages[f] :
				            (num_usages > 0 ? usages[num_usages - 1] : 0);

				if (usage_page == 0x01) { // Generic Desktop
					if (u == 0x30) { // X
						mouse_layout.x_bit = bit_pos;
						mouse_layout.x_size = report_size;
						mouse_layout.report_id = current_rid;
					} else if (u == 0x31) { // Y
						mouse_layout.y_bit = bit_pos;
						mouse_layout.y_size = report_size;
						mouse_layout.y_report_id = current_rid;
					} else if (u == 0x38) { // Wheel
						mouse_layout.wheel_bit = bit_pos;
						mouse_layout.wheel_size = report_size;
						mouse_layout.wheel_report_id = current_rid;
					}
				}
				bit_pos += report_size;
			}
			// Clear local state after Main item
			num_usages = 0;
			usage_min = 0;
			usage_max = 0;
			break;
		}
		case 0xA0: // Collection
			num_usages = 0;
			usage_min = 0;
			usage_max = 0;
			break;
		case 0xC0: // End Collection
			num_usages = 0;
			break;
		}

		i += 1 + sz;
	}

	mouse_layout.data_off = mouse_layout.report_id ? 1 : 0;
	mouse_layout.valid = (mouse_layout.x_size > 0 && mouse_layout.y_size > 0);
	mouse_layout.x_max = mouse_layout.x_size > 0 ? (int16_t)((1 << (mouse_layout.x_size - 1)) - 1) : 0;
	mouse_layout.y_max = mouse_layout.y_size > 0 ? (int16_t)((1 << (mouse_layout.y_size - 1)) - 1) : 0;
	mouse_layout.w_max = mouse_layout.wheel_size > 0 ? (int16_t)((1 << (mouse_layout.wheel_size - 1)) - 1) : 0;

	mouse_layout.fast_path = false;
	mouse_layout.w_byte = 0xFF;

	if (mouse_layout.valid &&
	    (mouse_layout.x_bit & 7) == 0 &&
	    (mouse_layout.y_bit & 7) == 0 &&
	    (mouse_layout.x_size == 8 || mouse_layout.x_size == 16) &&
	    (mouse_layout.y_size == 8 || mouse_layout.y_size == 16) &&
	    mouse_layout.report_id == mouse_layout.y_report_id) {

		mouse_layout.x_byte = (uint8_t)(mouse_layout.x_bit / 8) + mouse_layout.data_off;
		mouse_layout.y_byte = (uint8_t)(mouse_layout.y_bit / 8) + mouse_layout.data_off;
		mouse_layout.x_is16 = (mouse_layout.x_size == 16);
		mouse_layout.y_is16 = (mouse_layout.y_size == 16);

		if (mouse_layout.wheel_bit != 0xFFFF &&
		    (mouse_layout.wheel_bit & 7) == 0 &&
		    (mouse_layout.wheel_size == 8 || mouse_layout.wheel_size == 16) &&
		    mouse_layout.wheel_report_id == mouse_layout.report_id) {
			mouse_layout.w_byte = (uint8_t)(mouse_layout.wheel_bit / 8) + mouse_layout.data_off;
			mouse_layout.w_is16 = (mouse_layout.wheel_size == 16);
		}
		mouse_layout.fast_path = true;
	}
}

static int32_t read_report_field(const uint8_t *buf, uint8_t buf_len,
                                 uint16_t bit_off,
                                 uint8_t bit_size, uint8_t data_off)
{
	uint16_t abs_bit = bit_off + (uint16_t)data_off * 8;
	uint16_t byte_idx = abs_bit >> 3;
	uint8_t  bit_idx = abs_bit & 7;

	if (__builtin_expect(bit_idx == 0, 1)) {
		if (bit_size == 16) {
			if (byte_idx + 2 > buf_len) return 0;
			return (int16_t)(buf[byte_idx] | ((uint16_t)buf[byte_idx + 1] << 8));
		}
		if (bit_size == 8) {
			if (byte_idx + 1 > buf_len) return 0;
			return (int8_t)buf[byte_idx];
		}
	}

	uint32_t raw = 0;
	uint8_t bytes_needed = (bit_idx + bit_size + 7) >> 3;
	if (byte_idx + bytes_needed > buf_len) return 0;
	for (uint8_t b = 0; b < bytes_needed; b++)
		raw |= (uint32_t)buf[byte_idx + b] << (b * 8);
	raw = (raw >> bit_idx) & ((1u << bit_size) - 1);
	if (raw & (1u << (bit_size - 1)))
		raw |= ~((1u << bit_size) - 1); // sign extend
	return (int32_t)raw;
}

static void write_report_field(uint8_t *buf, uint16_t buf_len, uint16_t bit_off,
                               uint8_t bit_size, uint8_t data_off, int32_t value)
{
	uint16_t abs_bit = bit_off + (uint16_t)data_off * 8;
	uint16_t byte_idx = abs_bit >> 3;
	uint8_t  bit_idx = abs_bit & 7;

	if (__builtin_expect(bit_idx == 0, 1)) {
		if (bit_size == 16) {
			if (byte_idx + 2 > buf_len) return;
			buf[byte_idx]     = (uint8_t)(value & 0xFF);
			buf[byte_idx + 1] = (uint8_t)((value >> 8) & 0xFF);
			return;
		}
		if (bit_size == 8) {
			if (byte_idx + 1 > buf_len) return;
			buf[byte_idx] = (uint8_t)(int8_t)value;
			return;
		}
	}

	uint32_t mask = ((1u << bit_size) - 1) << bit_idx;
	uint32_t val  = ((uint32_t)value & ((1u << bit_size) - 1)) << bit_idx;
	uint8_t bytes_needed = (bit_idx + bit_size + 7) >> 3;
	if (byte_idx + bytes_needed > buf_len) return;
	for (uint8_t b = 0; b < bytes_needed; b++) {
		uint8_t m = (mask >> (b * 8)) & 0xFF;
		uint8_t v = (val  >> (b * 8)) & 0xFF;
		buf[byte_idx + b] = (buf[byte_idx + b] & ~m) | v;
	}
}

void kmbox_cache_endpoints(const captured_descriptors_t *desc)
{
	cached_mouse_ep = 0;
	cached_kb_ep = 0;
	kb_seen = false;
	dev_vid = (uint16_t)(desc->device_desc[8] | (desc->device_desc[9] << 8));
	dev_pid = (uint16_t)(desc->device_desc[10] | (desc->device_desc[11] << 8));
	memset(&mouse_layout, 0, sizeof(mouse_layout));
	mouse_layout.wheel_bit = 0xFFFF;
	cached_mouse_report_len = 0;
	for (uint8_t i = 0; i < desc->num_ifaces; i++) {
		if (desc->ifaces[i].interrupt_in_ep == 0) continue;
		uint8_t ep = desc->ifaces[i].interrupt_in_ep & 0x0F;
		if (desc->ifaces[i].iface_protocol == 2 && !cached_mouse_ep) {
			cached_mouse_ep = ep;
			cached_mouse_maxpkt = desc->ifaces[i].interrupt_in_maxpkt;
			parse_mouse_layout(desc->ifaces[i].hid_report_desc,
			                   desc->ifaces[i].hid_report_desc_len);
		} else if (desc->ifaces[i].iface_protocol == 1 && !cached_kb_ep) {
			cached_kb_ep = ep;
			kb_layout_parse(&kb_layout,
			                desc->ifaces[i].hid_report_desc,
			                desc->ifaces[i].hid_report_desc_len,
			                desc->ifaces[i].interrupt_in_maxpkt);
		}
	}

}

// No wrap inference from IRQs: CITER covers sixteen complete ring laps.
// Reject incoherent register samples; long poll pauses fail closed even if a
// coalesced interrupt or count reload would otherwise conceal received bytes.
static uint32_t rx_available(void)
{
	for (unsigned retry = 0; retry < 3; retry++) {
		uint32_t before_us = gpt_profile_us(), before_ms = millis();
		uint16_t count = KM_RX_CITER;
		uint16_t head = ((uintptr_t)KM_RX_DADDR - (uintptr_t)dma_rx_ring) & (DMA_RX_RING_SIZE - 1u);
		bool empty = (KM_UART_WATER >> 24) == 0;
		uint32_t after_us = gpt_profile_us(), after_ms = millis();
		if (KM_RX_CITER != count) continue;
		uint32_t delta = (rx_tracker.remaining - count) & UART_RX_COUNT_MASK;
		if (((rx_tracker.produced + delta) & (DMA_RX_RING_SIZE - 1u)) != head) continue;
		__asm volatile("dmb" ::: "memory");
		uint32_t n = uart_rx_sample(&rx_tracker, count, head, after_us, after_ms, empty);
		rx_tracker.sampled_us = before_us;
		rx_tracker.sampled_ms = before_ms;
		rx_tail = rx_tracker.consumed & (DMA_RX_RING_SIZE - 1u);
		rx_sample_valid = true;
		return n;
	}
	rx_sample_valid = false;
	return 0;
}

static void rx_recover(void)
{
	if (rx_loss_seen == rx_tracker.losses) return;
	rx_drv_overrun_count += rx_tracker.losses - rx_loss_seen;
	rx_loss_seen = rx_tracker.losses;
	proto_reset();
	act_release_injected();
	inject.kb_release_count = 0;
	humanize_cancel();
	inject.mouse_wheel = 0;
	inject.mouse_dx = inject.mouse_dy = 0;
	GPIO1_DR_TOGGLE = STATUS_LED_BIT;
}

bool kmbox_rx_pending(void)
{
	uint32_t available = rx_available();
	rx_recover();
	return available != 0 ||
	       (KM_UART_STAT & (LPUART_STAT_OR | LPUART_STAT_FE | LPUART_STAT_NF)) != 0;
}

static void release_keys_due(uint32_t now)
{
	for (unsigned r = 0; r < inject.kb_release_count; ) {
		if (time_reached(now, inject.kb_releases[r].at)) {
			uint8_t key = inject.kb_releases[r].key;
			act_kb_up(key); // clear authoritative state, including modifier keys
			inject.kb_releases[r] = inject.kb_releases[--inject.kb_release_count];
		} else {
			r++;
		}
	}
}

static void apply_pending_baud(void)
{
	// DMA idle only means bytes reached the UART FIFO. Preserve the final ACK
	// until both FIFO and shifter are empty before disabling TE/RE.
	if (pending_baud_rate && tx_head == tx_tail_pos &&
	    !(DMA_ERQ & (1u << KM_TX_CH)) && (KM_UART_STAT & LPUART_STAT_TC)) {
		baud_change_apply(pending_baud_rate);
		pending_baud_rate = 0;
	}
}

void kmbox_poll_fast(void)
{
	(void)rx_available(); // keep the bounded DMA counter observable while idle
	rx_recover();
	merged_this_cycle = false;

	// Call tx_flush when there's data to drain (ring non-empty), when
	// the previous DMA just finished (DONE bit set), or when a DMA is
	// in-flight — that last case keeps tx_stuck_count incrementing so
	// stuck-recovery still fires while the software ring is empty.
	if (tx_head != tx_tail_pos ||
	    (KM_TX_CSR & DMA_TCD_CSR_DONE) ||
	    KM_TX_CITER != KM_TX_BITER)
		tx_flush();

	// Auto-reset baud to the boot default (CMD_BAUD) after extended RX idle so a
	// host that closes and reopens the VCOM (without power-cycling) recovers at
	// the known default rate after any km.baud() bump. Targets CMD_BAUD, not a
	// hardcoded 115200, so a 4 Mbaud Hurra default isn't downgraded mid-session.
	if (__builtin_expect(current_baud != CMD_BAUD && pending_baud_rate == 0 &&
	                     last_rx_activity_time != 0 &&
	                     (millis() - last_rx_activity_time) > BAUD_IDLE_RESET_MS, 0)) {
		pending_baud_rate = CMD_BAUD;
	}

	// Deferred baud change: apply only when TX is fully idle. We can't use
	// CSR_DONE here — tx_flush clears it unconditionally via DMA_CDNE, so
	// after the first poll it stays 0 until another TX *completes*. Instead
	// check DMA_ERQ (auto-cleared on transfer completion with DREQ) plus
	// software ring empty.
	apply_pending_baud();

	// Drive catch_xy deadline check even when no UART RX is arriving.
	proto_tick();

	// Step any in-flight motion program (automove/bezier). Emits the increment
	// toward the trajectory's position at this instant through the injection
	// path, so it composes with real-mouse passthrough and humanization.
	act_motion_tick();

	// Step scheduled mouse clicks (single or multi). Keeps g_buttons and the
	// injected button bitmap consistent.
	act_click_tick();


	if (__builtin_expect(inject.kb_release_count, 0)) release_keys_due(millis());

	// LINK-LED timeout lives in _fast (not _heavy) — _heavy stops being
	// called once the ring drains, so the LED would stick on otherwise.
	if (__builtin_expect(link_last_rx_time != 0, 0) &&
	    (millis() - link_last_rx_time) > 50) {
		GPIO3_DR_CLEAR = LINK_LED_BIT;
		link_last_rx_time = 0;
	}
}

// Called only when kmbox_rx_pending() reported bytes available. Reads
// UART STAT, drains the DMA ring, feeds the ferrum parser, updates LINK LED.
void kmbox_poll_heavy(void)
{
	uint32_t stat = KM_UART_STAT;
	if (__builtin_expect(stat & (LPUART_STAT_OR | LPUART_STAT_FE | LPUART_STAT_NF), 0)) {
		if (stat & LPUART_STAT_OR) uart_overrun_count++;
		if (stat & LPUART_STAT_FE) uart_framing_count++;
		if (stat & LPUART_STAT_NF) uart_noise_count++;
		KM_UART_STAT = stat & (LPUART_STAT_OR | LPUART_STAT_FE | LPUART_STAT_NF);
		if (stat & (LPUART_STAT_OR | LPUART_STAT_FE | LPUART_STAT_NF)) {
			rx_tracker.losses++;
			rx_tracker.recovering = true;
			rx_tracker.progress_us = gpt_profile_us();
			rx_recover();
		}
		GPIO1_DR_TOGGLE = STATUS_LED_BIT;
	}

	uint32_t count = rx_available();
	rx_recover();
	if (count > sizeof(rx_batch)) count = sizeof(rx_batch);
	if (!count) return;
	uint32_t consumed = rx_tracker.consumed;
	uint32_t losses = rx_tracker.losses;
	uint16_t pos = consumed & (DMA_RX_RING_SIZE - 1u);
	uint32_t first = DMA_RX_RING_SIZE - pos;
	if (first > count) first = count;
	memcpy(rx_batch, dma_rx_ring + pos, first);
	if (count > first) memcpy(rx_batch + first, dma_rx_ring, count - first);
	__asm volatile("dmb" ::: "memory");
	(void)rx_available();
	if (!rx_sample_valid || rx_tracker.losses != losses || rx_tracker.recovering ||
	    rx_tracker.consumed != consumed) {
		rx_recover();
		return; // never parse bytes crossed by a DMA overwrite
	}
	rx_tracker.consumed += count;
	rx_tail = rx_tracker.consumed & (DMA_RX_RING_SIZE - 1u);
	GPIO3_DR_TOGGLE = LINK_LED_BIT;
	link_last_rx_time = millis();
	last_rx_activity_time = link_last_rx_time;
	proto_feed(rx_batch, (uint16_t)count);
	rx_bytes_total += count;
	frames_ok++;
	GPIO3_DR_TOGGLE = STATE_LED_BIT;
	tx_flush();
}

__attribute__((cold, noinline))
static void kmbox_merge_report_slow(uint8_t *report, uint8_t len,
                                    uint8_t rid, uint8_t doff);
__attribute__((cold, noinline))
static void kmbox_merge_keyboard(uint8_t *report, uint8_t len);
__attribute__((cold, noinline))
static void kmbox_phys_mouse(uint8_t *report, uint8_t len);
__attribute__((cold, noinline))
static void kmbox_phys_keyboard(uint8_t *report, uint8_t len);

// Output cadence tracking (GPT2 microseconds). last_merge_us = when a real
// mouse report last rode through (injection rides those). last_synth_us = last
// standalone synth frame. The cadence rule (see synth_cadence.h) keeps exactly
// one mouse report per *measured device poll interval*: injection rides merge
// reports while the mouse is active, and the synth path only fills in when the
// mouse has gone silent, at the same rate the merge path was running — not a
// fixed 1 kHz. The two paths never both emit in the same window.
static uint32_t last_merge_us;
static uint32_t last_synth_us;

/* Pull this frame's injected delta from the pending accumulators and run it
 * through the humanization filter. The filter delivers in-frame and owns
 * conservation (sub-pixel residual + >127 cap-carry), so we just consume. */
static void kmbox_take_injection(int16_t *out_dx, int16_t *out_dy)
{
	int16_t dx = inject.mouse_dx;
	int16_t dy = inject.mouse_dy;
	inject.mouse_dx = 0;
	inject.mouse_dy = 0;
	humanize_filter(&dx, &dy);
	*out_dx = dx;
	*out_dy = dy;
}

static inline int32_t clamp_field(int32_t v, int32_t max)
{
	return v > max ? max : v < -max ? -max : v;
}

// ── Ferrum Mouse Proxy plumbing (proto_proxy_* are constant no-ops for Hurra) ──
__attribute__((cold, noinline))
static void kmbox_proxy_record(const uint8_t *report, uint8_t len)
{
	uint8_t doff = mouse_layout.data_off;
	uint8_t rid = doff ? report[0] : 0;
	int32_t x = 0, y = 0, w = 0;
	bool xy_here = rid == mouse_layout.report_id;
	if (xy_here) {
		x = read_report_field(report, len, mouse_layout.x_bit, mouse_layout.x_size, doff);
		if (rid == mouse_layout.y_report_id)
			y = read_report_field(report, len, mouse_layout.y_bit, mouse_layout.y_size, doff);
	}
	if (mouse_layout.wheel_bit != 0xFFFF && rid == mouse_layout.wheel_report_id)
		w = read_report_field(report, len, mouse_layout.wheel_bit, mouse_layout.wheel_size, doff);
	proto_proxy_record(x, y, w, xy_here ? report[doff] : 0, xy_here);
}

// Combined due slots not yet delivered (field overflow, or endpoint busy).
static int32_t proxy_x, proxy_y, proxy_w;
static uint8_t proxy_btn, proxy_last_btn;
static bool    proxy_pending;
static bool    proxy_btn_sent = true;  // proxy_btn already delivered: next take replaces it

// Output side: at the mouse's own cadence, send every slot that became due,
// combined into one report; skip a report identical to the last one sent.
__attribute__((cold, noinline))
static void kmbox_proxy_output(void)
{
	uint32_t now_us = gpt_profile_us();
	if (!synth_due(now_us, last_synth_us, humanize_measured_interval_us())) return;
	if (!cached_mouse_ep || !mouse_layout.valid) return;
	int32_t x, y, w;
	uint8_t b;
	if (proto_proxy_take(&x, &y, &w, &b)) {
		proxy_x += x; proxy_y += y; proxy_w += w;
		// A button pressed in any combined slot is pressed in the report;
		// slots combined across a refused send keep accumulating.
		proxy_btn = proxy_btn_sent ? b : (uint8_t)(proxy_btn | b);
		proxy_btn_sent = false;
		proxy_pending = true;
	}
	if (!proxy_pending) return;
	last_synth_us = now_us;

	int32_t sx = clamp_field(proxy_x, mouse_layout.x_max);
	int32_t sy = clamp_field(proxy_y, mouse_layout.y_max);
	int32_t sw = 0;
	bool wheel_same = mouse_layout.wheel_bit != 0xFFFF &&
	                  mouse_layout.wheel_report_id == mouse_layout.report_id;
	if (wheel_same) sw = clamp_field(proxy_w, mouse_layout.w_max);
	else proxy_w = 0;   // wheel on another report ID: not carried by the proxy
	if (sx == 0 && sy == 0 && sw == 0 && proxy_btn == proxy_last_btn) {
		proxy_pending = false;           // nothing new: a real mouse sends nothing
		proxy_btn_sent = true;
		return;
	}
	uint8_t synth[16];
	memset(synth, 0, sizeof(synth));
	uint8_t doff = mouse_layout.data_off;
	if (doff) synth[0] = mouse_layout.report_id;
	synth[doff] = proxy_btn;
	write_report_field(synth, sizeof(synth), mouse_layout.x_bit, mouse_layout.x_size, doff, sx);
	write_report_field(synth, sizeof(synth), mouse_layout.y_bit, mouse_layout.y_size, doff, sy);
	if (wheel_same)
		write_report_field(synth, sizeof(synth), mouse_layout.wheel_bit, mouse_layout.wheel_size, doff, sw);
	uint8_t rlen = cached_mouse_report_len ? cached_mouse_report_len : (uint8_t)cached_mouse_maxpkt;
	if (rlen > sizeof(synth)) rlen = sizeof(synth);
	if (!usb_device_send_report(cached_mouse_ep, synth, rlen))
		return;                           // Output PC not reading: keep combining
	kmbox_mouse_sent(synth, rlen);
	proxy_last_btn = proxy_btn;
	proxy_btn_sent = true;
	proxy_x -= sx; proxy_y -= sy; proxy_w -= sw;
	proxy_pending = proxy_x || proxy_y || proxy_w;
}

uint32_t mouse_proxy_clock_us(void) { return gpt_profile_us(); }

__attribute__((section(".fastrun")))
bool kmbox_merge_report(uint8_t iface_protocol, uint8_t * restrict report, uint8_t len)
{
	if (iface_protocol == 2) {
		last_merge_us = gpt_profile_us();   // a real mouse report is riding through now
		if (__builtin_expect(cached_mouse_report_len == 0, 0))
			cached_mouse_report_len = len;

		// Ferrum Mouse Proxy: the report is binned into the slot buffer and
		// sent one window later from kmbox_send_pending(). Hurra: constant false.
		if (__builtin_expect(proto_proxy_active() && mouse_layout.valid, 0)) {
			kmbox_proxy_record(report, len);
			return false;
		}

		// Feature B/C: emit physical-only telemetry (pre-merge, pre-mask) and
		// suppress masked physical inputs — before any injection is merged in.
		// Both off (the common case) → the predicate is false and we skip it.
		if (__builtin_expect((g_phys_mask || proto_phys_enabled()) &&
		                     mouse_layout.valid, 0))
			kmbox_phys_mouse(report, len);

		if (mouse_layout.valid && inject.mouse_dirty) {
			uint8_t doff = mouse_layout.data_off;
			uint8_t rid = doff ? report[0] : 0;

			if (__builtin_expect(mouse_layout.fast_path && rid == mouse_layout.report_id, 1)) {
				report[doff] |= inject.mouse_buttons;
				proto_notify_buttons(report[doff]);

				int16_t inj_dx, inj_dy;
				kmbox_take_injection(&inj_dx, &inj_dy);

				// Each axis adds humanized injection onto the mouse's own delta
				// and clamps to the report field as a hard safety bound only.
				// The filter's per-frame cap (127) means the field clamp rarely
				// fires; conservation is now owned by humanize_filter's internal
				// owed accumulator.
				int32_t done_w = 0;
				int32_t done_dx = 0, done_dy = 0;
				if (mouse_layout.x_is16) {
					int32_t rx = (int16_t)(report[mouse_layout.x_byte] |
					             ((uint16_t)report[mouse_layout.x_byte + 1] << 8));
					int32_t mx = rx + inj_dx;
					if (mx >  mouse_layout.x_max) mx =  mouse_layout.x_max;
					if (mx < -mouse_layout.x_max) mx = -mouse_layout.x_max;
					report[mouse_layout.x_byte]     = (uint8_t)(mx & 0xFF);
					report[mouse_layout.x_byte + 1] = (uint8_t)(mx >> 8);
					done_dx = mx - rx;
				} else {
					int32_t rx = (int8_t)report[mouse_layout.x_byte];
					int32_t mx = rx + inj_dx;
					if (mx >  mouse_layout.x_max) mx =  mouse_layout.x_max;
					if (mx < -mouse_layout.x_max) mx = -mouse_layout.x_max;
					report[mouse_layout.x_byte] = (uint8_t)(int8_t)mx;
					done_dx = mx - rx;
				}

				if (mouse_layout.y_is16) {
					int32_t ry = (int16_t)(report[mouse_layout.y_byte] |
					             ((uint16_t)report[mouse_layout.y_byte + 1] << 8));
					int32_t my = ry + inj_dy;
					if (my >  mouse_layout.y_max) my =  mouse_layout.y_max;
					if (my < -mouse_layout.y_max) my = -mouse_layout.y_max;
					report[mouse_layout.y_byte]     = (uint8_t)(my & 0xFF);
					report[mouse_layout.y_byte + 1] = (uint8_t)(my >> 8);
					done_dy = my - ry;
				} else {
					int32_t ry = (int8_t)report[mouse_layout.y_byte];
					int32_t my = ry + inj_dy;
					if (my >  mouse_layout.y_max) my =  mouse_layout.y_max;
					if (my < -mouse_layout.y_max) my = -mouse_layout.y_max;
					report[mouse_layout.y_byte] = (uint8_t)(int8_t)my;
					done_dy = my - ry;
				}

				if (mouse_layout.w_byte != 0xFF && inject.mouse_wheel != 0) {
					if (mouse_layout.w_is16) {
						int32_t rw = (int16_t)(report[mouse_layout.w_byte] |
						             ((uint16_t)report[mouse_layout.w_byte + 1] << 8));
						int32_t want = rw + inject.mouse_wheel;
						int32_t mw = want;
						if (mw >  mouse_layout.w_max) mw =  mouse_layout.w_max;
						if (mw < -mouse_layout.w_max) mw = -mouse_layout.w_max;
						report[mouse_layout.w_byte]     = (uint8_t)(mw & 0xFF);
						report[mouse_layout.w_byte + 1] = (uint8_t)(mw >> 8);
						inject.mouse_wheel = (int8_t)(want - mw);
						done_w = mw - rw;
					} else {
						int32_t rw = (int8_t)report[mouse_layout.w_byte];
						int32_t want = rw + inject.mouse_wheel;
						int32_t mw = want;
						if (mw >  mouse_layout.w_max) mw =  mouse_layout.w_max;
						if (mw < -mouse_layout.w_max) mw = -mouse_layout.w_max;
						report[mouse_layout.w_byte] = (uint8_t)(int8_t)mw;
						inject.mouse_wheel = (int8_t)(want - mw);
						done_w = mw - rw;
					}
				}

				// For a wheel on a separate report ID (no field here) the scroll
				// is flushed later by kmbox_send_wheel_report, so report the full
				// pending value now to preserve its telemetry cadence.
				int8_t w_tlm = (mouse_layout.w_byte != 0xFF)
				             ? (int8_t)done_w : inject.mouse_wheel;
				proto_notify_axes((int16_t)done_dx, (int16_t)done_dy, w_tlm);
				// If the field clamp rejected part of the injected delta (e.g.
				// 8-bit field while the real mouse is also moving), return the
				// unfit injected portion so the filter redelivers it next frame.
				// Real-mouse motion keeps priority; nothing injected is dropped.
				humanize_return((int16_t)(inj_dx - done_dx),
				                (int16_t)(inj_dy - done_dy));
				inject.mouse_dirty = (inject.mouse_buttons != 0 ||
				                      inject.mouse_wheel != 0 ||
				                      humanize_pending());
			} else {
				kmbox_merge_report_slow(report, len, rid, doff);
			}
		}
		merged_this_cycle = true;
	} else if (iface_protocol == 1) {
		kb_seen = true;
		// Feature B/C (keyboard): telemetry + masking run even with nothing
		// injected (the user may be typing on a masked key). Gated so an idle
		// keyboard with no monitoring/mask pays only this branch test.
		if (__builtin_expect((proto_phys_enabled() || act_phys_kb_mask_active()) &&
		                     len >= 8, 0))
			kmbox_phys_keyboard(report, len);
		if (__builtin_expect(inject.kb_dirty, 0)) {
			kmbox_merge_keyboard(report, len);
			merged_this_cycle = true;
		}
	}
	return true;
}

__attribute__((cold, noinline))
static void kmbox_merge_report_slow(uint8_t *report, uint8_t len,
                                    uint8_t rid, uint8_t doff)
{
	// Pull humanized injection once for this frame; conservation is owned by
	// the filter's internal owed accumulator.  Only the axes whose report ID
	// actually arrived are applied — if X and Y live on different report IDs
	// the caller re-enters with the other ID and the filter will emit again.
	int16_t inj_dx, inj_dy;
	kmbox_take_injection(&inj_dx, &inj_dy);
	int32_t done_dx = 0, done_dy = 0, done_w = 0;

	if (rid == mouse_layout.report_id) {
		report[doff] |= inject.mouse_buttons;
		proto_notify_buttons(report[doff]);

		int32_t rx = read_report_field(report, len, mouse_layout.x_bit,
		                               mouse_layout.x_size, doff);
		int32_t mx = rx + inj_dx;
		if (mx > mouse_layout.x_max) mx = mouse_layout.x_max;
		if (mx < -mouse_layout.x_max) mx = -mouse_layout.x_max;
		write_report_field(report, len, mouse_layout.x_bit,
		                   mouse_layout.x_size, doff, mx);
		done_dx = mx - rx;

		if (rid == mouse_layout.y_report_id) {
			int32_t ry = read_report_field(report, len, mouse_layout.y_bit,
			                               mouse_layout.y_size, doff);
			int32_t my = ry + inj_dy;
			if (my > mouse_layout.y_max) my = mouse_layout.y_max;
			if (my < -mouse_layout.y_max) my = -mouse_layout.y_max;
			write_report_field(report, len, mouse_layout.y_bit,
			                   mouse_layout.y_size, doff, my);
			done_dy = my - ry;
		}
	}

	if (mouse_layout.wheel_bit != 0xFFFF && inject.mouse_wheel != 0 &&
	    rid == mouse_layout.wheel_report_id) {
		int32_t rw = read_report_field(report, len, mouse_layout.wheel_bit,
		                               mouse_layout.wheel_size, doff);
		int32_t ww = rw + inject.mouse_wheel;
		int32_t mw = ww;
		if (mw > mouse_layout.w_max) mw = mouse_layout.w_max;
		if (mw < -mouse_layout.w_max) mw = -mouse_layout.w_max;
		write_report_field(report, len, mouse_layout.wheel_bit,
		                   mouse_layout.wheel_size, doff, mw);
		inject.mouse_wheel = (int8_t)(ww - mw);
		done_w = mw - rw;
	}

	proto_notify_axes((int16_t)done_dx, (int16_t)done_dy, (int8_t)done_w);
	// Return any injected motion not applied this frame — either field-clamped,
	// or (on split X/Y report-ID layouts) belonging to an axis whose report ID
	// didn't arrive this call. The filter redelivers it; nothing is dropped.
	humanize_return((int16_t)(inj_dx - done_dx), (int16_t)(inj_dy - done_dy));
	inject.mouse_dirty = (inject.mouse_buttons != 0 ||
	                      inject.mouse_wheel != 0 ||
	                      humanize_pending());
}

__attribute__((cold, noinline))
static void kmbox_merge_keyboard(uint8_t *report, uint8_t len)
{
	uint8_t report_len = kb_layout.valid ? kb_layout.report_len : 8;
	uint8_t mod_off    = kb_layout.valid ? kb_layout.modifier_off : 0;
	uint8_t keys_off   = kb_layout.valid ? kb_layout.keys_off : 2;
	uint8_t keys_end   = keys_off + 6;

	if (len < report_len) return;
	if (kb_layout.valid && kb_layout.report_id && report[0] != kb_layout.report_id)
		return;

	report[mod_off] |= inject.kb_modifier;
	for (int i = 0; i < 6; i++) {
		if (inject.kb_keys[i] == 0) continue;
		bool found = false;
		for (int j = keys_off; j < keys_end; j++) {
			if (report[j] == inject.kb_keys[i]) {
				found = true;
				break;
			}
		}
		if (!found) {
			for (int j = keys_off; j < keys_end; j++) {
				if (report[j] == 0) {
					report[j] = inject.kb_keys[i];
					break;
				}
			}
		}
	}
	proto_notify_keys(&report[keys_off]);
}

// Feature B/C (mouse): runs before injection is merged. Reads the physical
// report fields, pushes them as TLM_PHYS_* telemetry (the user's TRUE input,
// observed before masking), then zeroes any masked physical contribution so it
// never reaches the downstream PC. Injected input is applied afterward by the
// normal merge, so an injected click on a masked button still passes.
// Only the fields whose report ID matches this report are touched.
__attribute__((cold, noinline))
static void kmbox_phys_mouse(uint8_t *report, uint8_t len)
{
	uint8_t doff = mouse_layout.data_off;
	uint8_t rid  = doff ? report[0] : 0;

	bool xy_here    = (rid == mouse_layout.report_id);
	bool wheel_here = (mouse_layout.wheel_bit != 0xFFFF &&
	                   rid == mouse_layout.wheel_report_id);

	uint8_t phys_btn = xy_here ? report[doff] : 0;
	int32_t phys_x = 0, phys_y = 0, phys_w = 0;
	if (xy_here) {
		phys_x = read_report_field(report, len, mouse_layout.x_bit,
		                           mouse_layout.x_size, doff);
		phys_y = read_report_field(report, len, mouse_layout.y_bit,
		                           mouse_layout.y_size, doff);
	}
	if (wheel_here)
		phys_w = read_report_field(report, len, mouse_layout.wheel_bit,
		                           mouse_layout.wheel_size, doff);

	// Telemetry: the true physical input, BEFORE masking (spec §5.3).
	if (proto_phys_enabled()) {
		if (xy_here)
			proto_notify_phys_buttons(phys_btn);
		if (xy_here || wheel_here)
			proto_notify_phys_axes((int16_t)phys_x, (int16_t)phys_y,
			                       (int8_t)phys_w);
	}

	// Protocol filter (Ferrum callbacks, catch_xy history, locks, scales,
	// forced releases). Hurra: inline no-op returning false.
	{
		uint8_t fb = phys_btn;
		int32_t fx = phys_x, fy = phys_y, fw = phys_w;
		if (proto_phys_mouse(&fb, &fx, &fy, &fw, xy_here, wheel_here)) {
			if (xy_here) {
				report[doff] = fb;
				if (fx != phys_x)
					write_report_field(report, len, mouse_layout.x_bit, mouse_layout.x_size,
					                   doff, clamp_field(fx, mouse_layout.x_max));
				if (fy != phys_y)
					write_report_field(report, len, mouse_layout.y_bit, mouse_layout.y_size,
					                   doff, clamp_field(fy, mouse_layout.y_max));
			}
			if (wheel_here && fw != phys_w)
				write_report_field(report, len, mouse_layout.wheel_bit, mouse_layout.wheel_size,
				                   doff, clamp_field(fw, mouse_layout.w_max));
		}
	}

	// Masking: zero the masked physical contributions in the outgoing report.
	if (g_phys_mask) {
		if (xy_here) {
			uint8_t bmask = (uint8_t)(g_phys_mask & 0x1F); // ml,mr,mm,ms1,ms2
			if (bmask) report[doff] &= (uint8_t)~bmask;
			if (g_phys_mask & (1u << PHYS_MASK_MX))
				write_report_field(report, len, mouse_layout.x_bit,
				                   mouse_layout.x_size, doff, 0);
			if (g_phys_mask & (1u << PHYS_MASK_MY))
				write_report_field(report, len, mouse_layout.y_bit,
				                   mouse_layout.y_size, doff, 0);
		}
		if (wheel_here && (g_phys_mask & (1u << PHYS_MASK_WHEEL)))
			write_report_field(report, len, mouse_layout.wheel_bit,
			                   mouse_layout.wheel_size, doff, 0);
	}
}

// Feature B/C (keyboard): standard 8-byte boot report (modifier, reserved,
// 6 keycodes). Pushes the physical modifier+keys as TLM_PHYS_KB (pre-mask),
// then removes any masked keycodes from the outgoing report. Modifiers are not
// individually maskable in the KMBox API, so only keycodes are filtered.
__attribute__((cold, noinline))
static void kmbox_phys_keyboard(uint8_t *report, uint8_t len)
{
	uint8_t report_len = kb_layout.valid ? kb_layout.report_len : 8;
	uint8_t mod_off    = kb_layout.valid ? kb_layout.modifier_off : 0;
	uint8_t keys_off   = kb_layout.valid ? kb_layout.keys_off : 2;
	uint8_t keys_end   = keys_off + 6;

	if (len < report_len) return;
	if (kb_layout.valid && kb_layout.report_id && report[0] != kb_layout.report_id)
		return;

	if (proto_phys_enabled())
		proto_notify_phys_keys(report[mod_off], &report[keys_off]);
	proto_phys_keyboard(&report[mod_off], &report[keys_off]);

	if (act_phys_kb_mask_active()) {
		for (int j = keys_off; j < keys_end; j++) {
			if (report[j] && act_phys_key_masked(report[j]))
				report[j] = 0;
		}
	}
}

__attribute__((cold, noinline))
static void kmbox_send_wheel_report(void);
__attribute__((cold, noinline))
static void kmbox_send_keyboard_report(void);

__attribute__((section(".fastrun")))
void kmbox_send_pending(void)
{
	if (__builtin_expect(proto_proxy_active(), 0)) {
		kmbox_proxy_output();
		return;
	}
	// Flush unconsumed wheel on a separate report ID even when merged
	if (__builtin_expect(merged_this_cycle && inject.mouse_wheel != 0 &&
	    cached_mouse_ep && mouse_layout.valid &&
	    mouse_layout.wheel_bit != 0xFFFF &&
	    mouse_layout.wheel_report_id != mouse_layout.report_id, 0)) {
		kmbox_send_wheel_report();
	}

	if (merged_this_cycle) return;
	// Only synthesize a standalone mouse report when the physical mouse has
	// gone silent — otherwise injection rides the next real report (merge),
	// so the two paths never both emit in the same poll window (a double-emit
	// would overwrite at the endpoint, since the host reads <=1 report per
	// bInterval). Silence and cadence both derive from the *measured* device
	// poll interval (synth_cadence.h), so on an 8 kHz mouse the synth path
	// fills in at 8 kHz too, matching the rate the merge path was running.
	uint32_t now_us = gpt_profile_us();
	uint32_t measured_us = humanize_measured_interval_us();
	bool mouse_silent = synth_mouse_silent(now_us, last_merge_us, measured_us);
	bool due = synth_due(now_us, last_synth_us, measured_us);
	if (inject.mouse_dirty && mouse_silent && due &&
	    cached_mouse_ep && mouse_layout.valid) {
		last_synth_us = now_us;
		uint8_t synth[16];
		memset(synth, 0, sizeof(synth));
		uint8_t doff = mouse_layout.data_off;
		if (doff) synth[0] = mouse_layout.report_id;
		synth[doff] = proto_synth_buttons(inject.mouse_buttons);
		int16_t inj_dx, inj_dy;
		kmbox_take_injection(&inj_dx, &inj_dy);
		int32_t dx = inj_dx;
		int32_t dy = inj_dy;
		if (dx > mouse_layout.x_max) dx = mouse_layout.x_max;
		if (dx < -mouse_layout.x_max) dx = -mouse_layout.x_max;
		if (dy > mouse_layout.y_max) dy = mouse_layout.y_max;
		if (dy < -mouse_layout.y_max) dy = -mouse_layout.y_max;

		write_report_field(synth, sizeof(synth), mouse_layout.x_bit,
		                   mouse_layout.x_size, doff, dx);
		write_report_field(synth, sizeof(synth), mouse_layout.y_bit,
		                   mouse_layout.y_size, doff, dy);

		if (mouse_layout.wheel_bit != 0xFFFF && inject.mouse_wheel != 0 &&
		    mouse_layout.wheel_report_id == mouse_layout.report_id) {
			int32_t want = inject.mouse_wheel;
			int32_t w = want;
			if (w > mouse_layout.w_max) w = mouse_layout.w_max;
			if (w < -mouse_layout.w_max) w = -mouse_layout.w_max;
			write_report_field(synth, sizeof(synth), mouse_layout.wheel_bit,
			                   mouse_layout.wheel_size, doff, w);
			inject.mouse_wheel = (int8_t)(want - w);
		}
		uint8_t rlen = cached_mouse_report_len;
		if (rlen == 0) rlen = (cached_mouse_maxpkt < sizeof(synth)) ? (uint8_t)cached_mouse_maxpkt : sizeof(synth);
		if (rlen > sizeof(synth)) rlen = sizeof(synth);
		if (usb_device_send_report(cached_mouse_ep, synth, rlen))
			kmbox_mouse_sent(synth, rlen);
		proto_notify_sw_motion((int16_t)dx, (int16_t)dy);
		// Return any injected motion the report field could not carry so the
		// humanizer redelivers it when headroom opens.
		humanize_return((int16_t)(inj_dx - dx), (int16_t)(inj_dy - dy));
		inject.mouse_dirty = (inject.mouse_buttons != 0 ||
		                      inject.mouse_wheel != 0 ||
		                      humanize_pending());
	}
	if (__builtin_expect(inject.kb_dirty && cached_kb_ep, 0)) {
		kmbox_send_keyboard_report();
	}
}

__attribute__((cold, noinline))
static void kmbox_send_wheel_report(void)
{
	uint8_t synth[16];
	memset(synth, 0, sizeof(synth));
	uint8_t doff = mouse_layout.data_off;
	if (doff) synth[0] = mouse_layout.wheel_report_id;
	int32_t want = inject.mouse_wheel;
	int32_t w = want;
	if (w > mouse_layout.w_max) w = mouse_layout.w_max;
	if (w < -mouse_layout.w_max) w = -mouse_layout.w_max;
	write_report_field(synth, sizeof(synth), mouse_layout.wheel_bit,
	                   mouse_layout.wheel_size, doff, w);
	uint8_t rlen = cached_mouse_report_len;
	if (rlen == 0) rlen = (cached_mouse_maxpkt < sizeof(synth)) ? (uint8_t)cached_mouse_maxpkt : sizeof(synth);
	if (rlen > sizeof(synth)) rlen = sizeof(synth);
	if (usb_device_send_report(cached_mouse_ep, synth, rlen))
		kmbox_mouse_sent(synth, rlen);
	inject.mouse_wheel = (int8_t)(want - w);
	inject.mouse_dirty = (inject.mouse_buttons != 0 ||
	                      inject.mouse_wheel != 0 ||
	                      humanize_pending());
}

__attribute__((cold, noinline))
static void kmbox_send_keyboard_report(void)
{
	uint8_t synth[16];
	memset(synth, 0, sizeof(synth));

	uint8_t len = kb_layout.valid ? kb_layout.report_len : 8;
	if (len > sizeof(synth)) len = sizeof(synth);

	if (kb_layout.valid && kb_layout.report_id)
		synth[0] = kb_layout.report_id;

	uint8_t mod_off  = kb_layout.valid ? kb_layout.modifier_off : 0;
	uint8_t keys_off = kb_layout.valid ? kb_layout.keys_off : 2;

	synth[mod_off] = inject.kb_modifier;
	memcpy(&synth[keys_off], inject.kb_keys, 6);
	proto_synth_keyboard(&synth[mod_off], &synth[keys_off]);
	usb_device_send_report(cached_kb_ep, synth, len);

	static const uint8_t zeros[6] = {0};
	inject.kb_dirty = (inject.kb_modifier != 0 ||
	                    memcmp(inject.kb_keys, zeros, 6) != 0);
}

static void baud_change_apply(uint32_t baud)
{
	uint32_t baud_reg = compute_baud_reg(baud);
	if (baud_reg == 0) {
		// Rate unachievable within 3% — keep the current configuration so
		// the host can recover by issuing km.baud() with a supported rate.
		return;
	}

	KM_UART_CTRL &= ~(LPUART_CTRL_TE | LPUART_CTRL_RE);
	KM_UART_BAUD = baud_reg | LPUART_BAUD_RDMAE | LPUART_BAUD_TDMAE;
	// Clear pending IDLE before re-enabling RE so we don't take a spurious
	// IDLE-line IRQ from the disable/enable transition.
	KM_UART_STAT = LPUART_STAT_IDLE;
	KM_UART_CTRL |= LPUART_CTRL_TE | LPUART_CTRL_RE;

	current_baud = baud;
}

void kmbox_set_baud(uint32_t baud)
{
	if (baud < 9600 || baud > 6000000) return;
	pending_baud_rate = baud;
}

uint32_t kmbox_current_baud(void) { return current_baud; }

uint32_t kmbox_frame_count(void) { return frames_ok; }
uint32_t kmbox_error_count(void) { return frames_err; }
uint32_t kmbox_rx_byte_count(void) { return rx_bytes_total; }
uint32_t kmbox_tx_byte_count(void) { return tx_bytes_total; }
uint32_t kmbox_uart_overrun(void) { return uart_overrun_count; }
uint32_t kmbox_uart_framing(void) { return uart_framing_count; }
uint32_t kmbox_uart_noise(void) { return uart_noise_count; }
uint32_t kmbox_tx_overflow(void) { return tx_overflow_count; }
uint32_t kmbox_rx_drv_overrun(void) { return rx_drv_overrun_count; }
uint32_t kmbox_rx_discarded(void) { return rx_tracker.discarded; }
uint32_t kmbox_rx_ambiguous(void) { return rx_tracker.ambiguous; }

bool kmbox_mouse_attached(void)    { return cached_mouse_ep != 0; }
bool kmbox_keyboard_attached(void) { return cached_kb_ep != 0; }
bool kmbox_mouse_seen(void)        { return cached_mouse_report_len != 0; }
bool kmbox_keyboard_seen(void)     { return kb_seen; }

bool kmbox_device_ids(uint16_t *vid, uint16_t *pid)
{
	if (!cached_mouse_ep && !cached_kb_ep) return false;
	*vid = dev_vid;
	*pid = dev_pid;
	return true;
}

// A mouse report was queued to the Output PC: report it to the protocol's
// output monitor (Ferrum ferrum.output). One branch when that is off.
void kmbox_mouse_sent(const uint8_t *report, uint8_t len)
{
	if (__builtin_expect(!proto_output_enabled() || !mouse_layout.valid, 1)) return;
	uint8_t doff = mouse_layout.data_off;
	uint8_t rid = doff ? report[0] : 0;
	int32_t x = 0, y = 0, w = 0;
	uint8_t b = 0;
	if (rid == mouse_layout.report_id) {
		b = report[doff];
		x = read_report_field(report, len, mouse_layout.x_bit, mouse_layout.x_size, doff);
		if (rid == mouse_layout.y_report_id)
			y = read_report_field(report, len, mouse_layout.y_bit, mouse_layout.y_size, doff);
	}
	if (mouse_layout.wheel_bit != 0xFFFF && rid == mouse_layout.wheel_report_id)
		w = read_report_field(report, len, mouse_layout.wheel_bit, mouse_layout.wheel_size, doff);
	proto_notify_output(usb_device_frame_number(), x, y, w, b);
}

uint16_t kmbox_tx_room(void)
{
	// Bytes free in the TX ring. Telemetry emitters skip a frame when the ring
	// would overflow; input listeners never skip.
	uint16_t used = (uint16_t)((tx_head - tx_tail_pos) & (TX_RING_SIZE - 1));
	return (uint16_t)(TX_RING_SIZE - 1 - used);
}

__attribute__((section(".fastrun")))
static void apply_mouse_result(int16_t dx, int16_t dy, uint8_t buttons,
                               int8_t wheel)
{
	inject.mouse_buttons = buttons;
	inject.mouse_wheel += wheel;
	inject.mouse_dx += dx;
	inject.mouse_dy += dy;
	inject.mouse_dirty = true;
}

void kmbox_inject_mouse(int16_t dx, int16_t dy, uint8_t buttons,
                        int8_t wheel)
{
	apply_mouse_result(dx, dy, buttons, wheel);
}

void kmbox_inject_keyboard(uint8_t modifier, const uint8_t keys[6])
{
	inject.kb_modifier = modifier;
	memcpy(inject.kb_keys, keys, 6);
	inject.kb_dirty = true;
}


void kmbox_schedule_kb_release(uint8_t key, uint32_t delay_ms)
{
	uint32_t at = millis() + delay_ms;
	// Replace existing entry for same key
	for (int i = 0; i < inject.kb_release_count; i++) {
		if (inject.kb_releases[i].key == key) {
			inject.kb_releases[i].at = at;
			return;
		}
	}
	// Add new entry
	if (inject.kb_release_count < MAX_KB_RELEASES) {
		inject.kb_releases[inject.kb_release_count].key = key;
		inject.kb_releases[inject.kb_release_count].at = at;
		inject.kb_release_count++;
	} else {
		// A press that cannot be scheduled must not become an indefinite hold.
		act_kb_up(key);
	}
}
