/*
 * Runs the real AVR firmware (nanoCC1101) in simavr and drives the receive pin
 * (D2 = PD2 = INT0) with an edge list read from stdin ("H <us>" / "L <us>").
 * A minimal CC1101 answers on SPI so that cc1101 init and regCheck pass.
 * Everything the firmware writes to UART0 goes to stdout.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <simavr/sim_avr.h>
#include <simavr/sim_elf.h>
#include <simavr/sim_irq.h>
#include <simavr/sim_time.h>
#include <simavr/sim_cycle_timers.h>
#include <simavr/avr_ioport.h>
#include <simavr/avr_spi.h>
#include <simavr/avr_uart.h>

#define F_CPU_HZ 16000000UL
#define BOOT_US  1500000UL  /* let setup() finish before the signal starts */
#define TAIL_US   500000UL  /* silence after the signal */

static avr_t *avr;
static struct { int level; uint32_t us; } *edges;
static size_t n_edges, pos;
static int done;

/* ---- CC1101 stand-in ---- */
static uint8_t reg[64], marcstate = 0x01;
static int have_header, is_read, is_burst;
static uint8_t addr;
static avr_irq_t *spi_in;

static void on_cs(avr_irq_t *irq, uint32_t value, void *p) { if (!value) have_header = 0; }

static int is_strobe_or_status(uint8_t a) { return a >= 0x30 && a <= 0x3D; }

static void strobe(uint8_t cmd)
{
	if (cmd == 0x34) marcstate = 0x0D;                      /* SRX */
	else if (cmd == 0x35) marcstate = 0x13;                 /* STX */
	else if (cmd == 0x36 || cmd == 0x30) marcstate = 0x01;  /* SIDLE, SRES */
}

static uint8_t status_register(uint8_t a)
{
	switch (a) {
	case 0x31: return 0x14;      /* VERSION */
	case 0x34: return 0x20;      /* RSSI */
	case 0x35: return marcstate; /* MARCSTATE */
	default:   return 0x00;
	}
}

static void spi_header(uint8_t in)
{
	is_read = in & 0x80; is_burst = in & 0x40; addr = in & 0x3F;
	have_header = 1;
	if (is_strobe_or_status(addr) && !is_burst) {  /* command strobe */
		strobe(addr);
		have_header = 0;
	}
}

static uint8_t spi_data(uint8_t in)
{
	uint8_t out = 0x0F;
	if (is_strobe_or_status(addr)) out = status_register(addr);
	else if (is_read) out = reg[addr];
	else if (addr < 0x30) reg[addr] = in;
	if (!is_burst) have_header = 0;
	else if (addr < 0x2F) addr++;
	return out;
}

static void on_spi(avr_irq_t *irq, uint32_t value, void *p)
{
	uint8_t out = 0x0F;
	if (have_header) out = spi_data(value);
	else spi_header(value);
	avr_raise_irq(spi_in, out);
}

static void on_uart(avr_irq_t *irq, uint32_t value, void *p) { putchar(value & 0xFF); }

static avr_cycle_count_t next_edge(avr_t *a, avr_cycle_count_t when, void *p)
{
	avr_irq_t *pin = p;
	if (pos == n_edges) { avr_raise_irq(pin, 0); done = 1; return 0; }
	avr_raise_irq(pin, edges[pos].level);
	return when + avr_usec_to_cycles(a, edges[pos++].us);
}

int main(int argc, char **argv)
{
	if (argc != 2) { fprintf(stderr, "usage: %s firmware.elf < edges\n", argv[0]); return 2; }

	char level; unsigned us; size_t cap = 0;
	while (scanf(" %c %u", &level, &us) == 2) {
		int l = level == 'H';
		if (n_edges && edges[n_edges - 1].level == l) { edges[n_edges - 1].us += us; continue; }
		if (n_edges == cap) edges = realloc(edges, (cap = cap * 2 + 256) * sizeof(*edges));
		edges[n_edges].level = l; edges[n_edges++].us = us;
	}

	static elf_firmware_t fw;
	if (elf_read_firmware(argv[1], &fw)) return 2;
	avr = avr_make_mcu_by_name("atmega328p");
	if (!avr) return 2;
	avr_init(avr);
	fw.frequency = F_CPU_HZ;
	avr_load_firmware(avr, &fw);
	avr->log = LOG_NONE;

	uint32_t flags = 0;
	avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &flags);
	flags &= ~AVR_UART_FLAG_STDIO;
	avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &flags);
	avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), on_uart, NULL);

	spi_in = avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_INPUT);
	avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_OUTPUT), on_spi, NULL);
	avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 2), on_cs, NULL);
	avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 4), 0); /* MISO low = chip ready */

	avr_irq_t *rx = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 2);
	avr_raise_irq(rx, 0);
	avr_cycle_timer_register_usec(avr, BOOT_US, next_edge, rx);

	avr_cycle_count_t end = 0;
	for (;;) {
		int state = avr_run(avr);
		if (state == cpu_Done || state == cpu_Crashed) { fprintf(stderr, "firmware stopped\n"); return 1; }
		if (done) {
			if (!end) end = avr->cycle + avr_usec_to_cycles(avr, TAIL_US);
			else if (avr->cycle >= end) return 0;
		}
	}
}
