/*
 * The touch screen of the Redmi K40 Pro (haydn): a FocalTech chip on the SPI bus of the SoC's
 * serial engine 11, as a source of touches for /dev/redwood-touch (sys/redwood_input.h). Only
 * with boot-arg haydn_touch=1 (or touchscreen=1 on a kernel built for haydn): every address
 * below belongs to this phone.
 *
 * There is no clock, pin, regulator or SPI framework in this kernel, so the driver does all of
 * it itself, in the order the vendor's Linux driver (drivers/input/touchscreen/focaltech_touch)
 * does:
 *   power    the chip's I/O supply is LDO2 of the PM8350C, switched through RPMh (one request
 *            written into the "always on" processor's command slots); the analog supply is a
 *            fixed regulator behind GPIO132, switched high
 *   pins     reset on GPIO22, interrupt on GPIO23 (low = a report waits), chip select GPIO51,
 *            and GPIO48/49/50 for the three SPI signals
 *   SPI      the four pins driven by hand: this kernel has no clock controller driver for the
 *            SM8350's serial engines, and the bit-banged bus below is fast enough for a chip
 *            that reports 120 times a second
 *   chip     read the chip ID at 0xA3/0x9F to know something answers; the touch report is at
 *            register 0x01, read with FTS 5.x SPI framing (cmd 0xA0 for read, 0x00 for write,
 *            two-byte CRC-16/Kermit)
 *
 * Which of GPIO48/49/50 is clock, data out and data in is not written down in the device tree
 * (it lists the three pins in one group, all with function "qup11"), so the driver tries them
 * in the order the vendor trees use and, if the chip does not answer, tries the other five
 * arrangements -- a read only passes its CRC when all three are right.
 *
 * No interrupt is used: a thread looks at the interrupt line 125 times a second (boot-arg
 * touch_poll_us=N: every N microseconds instead of 8000).
 *
 * Register layouts: Linux drivers/spi/spi-geni-qcom.c, drivers/soc/qcom/{qcom-geni-se,rpmh-rsc,
 * cmd-db}.c, drivers/pinctrl/qcom/pinctrl-lahaina.c (haydn is a lahaina: the pins start at 0xf100000,
 * inside the 16 MB window the device tree maps at 0xf000000),
 * drivers/input/touchscreen/focaltech_touch/focaltech_{core,spi}.c, and the phone's device tree
 * (dts/haydn.dts: qupv3_se11_spi, the focaltech node, pm8350c_l2 and touch_avdd_vreg).
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/redwood_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void redwood_tl(const char *format, ...) __printflike(1, 2);

static vm_offset_t tlmm, rsc, cmd_db;

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

/*
 * A wait on the time base itself rather than delay_for_interval(): that one blocks the thread on
 * a timer event, and on this bring-up the first such wait in a thread started from bsd_init never
 * comes back (the thread is simply not resumed). Spinning costs one core for a few milliseconds,
 * which is what this driver has to spare.
 */
static void
sleep_us(uint32_t us)
{
	uint64_t ticks = 0, deadline;

	clock_interval_to_absolutetime_interval(us, NSEC_PER_USEC, &ticks);
	deadline = mach_absolute_time() + ticks;
	while (mach_absolute_time() < deadline) {
	}
}

static void
sleep_ms(uint32_t ms)
{
	sleep_us(ms * 1000);
}

/*
 * The kernel's own message buffer keeps only the last few kilobytes of a run, and launchd fills
 * them within a second of starting; the loader's log keeps what is written to it, so every line
 * this driver says goes to both.
 */
extern void loader_log_line(const char *line);

static void
say(const char *format, ...) __printflike(1, 2);

static void
say(const char *format, ...)
{
	char line[224];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	printf("%s", line);
	/* loader_log_line(line): dropped on purpose. The loader and this thread share that buffer and
	 * its lock; with both sides taking it, a run can wedge before it ever gets back to the loader.
	 * Everything said here still lands in the kernel's own log, which the loader copies out. */
}

/*
 * Pins. Linux' arch/arm64/boot/dts/qcom/sm8350.dtsi has the pin controller at
 *   pinctrl@f100000: reg = <0 0x0f100000 0 0x300000>
 * with drivers/pinctrl/qcom/pinctrl-sm8350.c: REG_SIZE 0x1000, ctl_reg = REG_SIZE * id,
 * io_reg +4, intr_cfg +8, intr_status +0xc, 204 gpio. The phone's own device tree instead maps
 * pinctrl@f000000 with reg = <0xf000000 0x1000000> -- the same registers seen through a window
 * that starts 1 MB lower, which is why the first attempts (at 0xf000000 + 0x1000 * pin) read
 * zeros and hung the bus when written: those addresses are a hole. The base is 0xf100000.
 */
#define TLMM_PHYS               0x0f100000UL
#define TLMM_SIZE               0x100000UL      /* 1 MB covers all 204 pins (the last at 0xf1cb000) */
#define GPIO_CFG(n)             (tlmm + 0x1000UL * (n))         /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(n)              (tlmm + 0x1000UL * (n) + 4)     /* bit 0 in, bit 1 out */
#define PULL_NONE               0
#define PULL_UP                 3

#define PIN_A                   48      /* one of: clock, data out, data in */
#define PIN_B                   49
#define PIN_C                   50
#define PIN_CS                  51
#define PIN_RESET               22      /* low = in reset */
#define PIN_INT                 23      /* low = the chip has a report */
#define PIN_AVDD                132     /* high = the analog supply on (touch_avdd_vreg) */

static unsigned pin_clk = PIN_C, pin_out = PIN_A, pin_in = PIN_B;

static void
gpio_configure(unsigned pin, unsigned function, unsigned pull, unsigned ma, bool output)
{
	wr(GPIO_CFG(pin), pull | function << 2 | (ma / 2 - 1) << 6 | (output ? 1u << 9 : 0));
}

static void
gpio_set(unsigned pin, bool high)
{
	wr(GPIO_IO(pin), high ? 2 : 0);
}

static bool
gpio_get(unsigned pin)
{
	return rd(GPIO_IO(pin)) & 1;
}

static void
gpio_output(unsigned pin, bool high, unsigned pull, unsigned ma)
{
	gpio_set(pin, high);            /* the level first, so that the pin never drives the wrong one */
	gpio_configure(pin, 0, pull, ma, true);
}

/* ---- the I/O supply (RPMh) ----------------------------------------------------------------------- */

#define CMD_DB_PHYS             0x80860000UL
#define CMD_DB_SIZE             0x20000UL
#define RSC_PHYS                0x18220000UL    /* the application processor's "DRV 2" of apps_rsc */
#define RSC_SIZE                0x10000UL
#define TCS(reg)                (rsc + 0xd00 + (reg))           /* command slot set 0, an "active" one */
/* The version 2.7 register map (drivers/soc/qcom/rpmh-rsc.c, the one "qcom,rpmh-rsc" gets -- which
 * is what SM8350's apps_rsc is). Note the command stride is 0x14, not 0x10. */
#define TCS_IRQ_ENABLE          0x00
#define TCS_IRQ_STATUS          0x04
#define TCS_IRQ_CLEAR           0x08
#define TCS_WAIT_FOR_COMPLETION 0x10
#define TCS_CONTROL             0x14
#define TCS_CONTROL_ENABLE      (1u << 16)
#define TCS_CONTROL_TRIGGER     (1u << 24)
#define TCS_STATUS              0x18            /* bit 0 set = this slot is free */
#define TCS_STATUS_FREE         (1u << 0)
#define TCS_CMD_ENABLE          0x1c
#define TCS_CMD_MSGID(n)        (0x30 + 0x14 * (n))
#define TCS_CMD_ADDR(n)         (0x34 + 0x14 * (n))
#define TCS_CMD_DATA(n)         (0x38 + 0x14 * (n))
#define TCS_CMD_STATUS(n)       (0x3c + 0x14 * (n))
#define CMD_STATUS_COMPL        (1u << 16)
#define MSGID_WRITE_4_BYTES     0x10008
#define MSGID_RESPONSE          0x100

#define VRM_VOLTAGE             0               /* a regulator's registers, from its address: millivolts */
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};
struct cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

/* The RPMh address of a resource by its name in the command database the boot loader left; 0 = none. */
static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;
	char id[8] = { 0 };

	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		say("haydn-touch: no command database (magic %02x %02x %02x %02x)\n", db->magic[0], db->magic[1],
		    db->magic[2], db->magic[3]);
		return 0;
	}
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->header_offset >= CMD_DB_SIZE - 0x1000 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) {
				return entry[i].address;
			}
		}
	}
	return 0;
}

static bool
rpmh_wait(uint32_t reg, uint32_t mask, uint32_t value, const char *what)
{
	for (int i = 0; i < 2000; i++) {
		if ((rd(TCS(reg)) & mask) == value) {
			return true;
		}
		sleep_us(100);
	}
	say("haydn-touch: RPMh: timeout waiting for %s (register %#x = %#x)\n", what, reg, rd(TCS(reg)));
	return false;
}

/* A request is done when the slot raises its interrupt, or -- cheaper to trust when no interrupt
 * controller is set up yet -- every command in it reports CMD_STATUS_COMPL. */
static bool
rpmh_wait_done(unsigned count)
{
	for (int i = 0; i < 4000; i++) {
		bool all = true;

		if (rd(TCS(TCS_IRQ_STATUS)) & 1) {
			return true;
		}
		for (unsigned c = 0; c < count; c++) {
			if (!(rd(TCS(TCS_CMD_STATUS(c))) & CMD_STATUS_COMPL)) {
				all = false;
				break;
			}
		}
		if (all) {
			return true;
		}
		sleep_us(100);
	}
	say("haydn-touch: RPMh: the request did not complete (irq status %#x, cmd status %#x %#x %#x, "
	    "slot status %#x, control %#x)\n", rd(TCS(TCS_IRQ_STATUS)), rd(TCS(TCS_CMD_STATUS(0))),
	    rd(TCS(TCS_CMD_STATUS(1))), rd(TCS(TCS_CMD_STATUS(2))), rd(TCS(TCS_STATUS)), rd(TCS(TCS_CONTROL)));
	return false;
}

/* Send up to three register writes to RPMh and wait until they are done. */
static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	uint32_t irq_enable = rd(TCS(TCS_IRQ_ENABLE));
	bool done;

	/* Bit 0 of the slot status means "free". On a cold boot it can read 0, so wait a little and then
	 * carry on anyway: a vote that is never sent is a rail that never comes up. */
	for (int i = 0; !(rd(TCS(TCS_STATUS)) & TCS_STATUS_FREE); i++) {
		if (i > 200) {
			say("haydn-touch: RPMh: the slot still reads %#x after 20 ms, carrying on\n",
			    rd(TCS(TCS_STATUS)));
			break;
		}
		sleep_us(100);
	}
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_TRIGGER);
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_ENABLE);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	for (unsigned i = 0; i < count; i++) {
		wr(TCS(TCS_CMD_MSGID(i)), MSGID_WRITE_4_BYTES | MSGID_RESPONSE);
		wr(TCS(TCS_CMD_ADDR(i)), address[i]);
		wr(TCS(TCS_CMD_DATA(i)), data[i]);
	}
	wr(TCS(TCS_WAIT_FOR_COMPLETION), (1u << count) - 1);
	wr(TCS(TCS_CMD_ENABLE), (1u << count) - 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable | 1);        /* the status bit follows the enable; the interrupt itself stays masked */
	wr(TCS(TCS_CONTROL), TCS_CONTROL_ENABLE);
	wr(TCS(TCS_CONTROL), TCS_CONTROL_ENABLE | TCS_CONTROL_TRIGGER);

	done = rpmh_wait_done(count);
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_TRIGGER);
	wr(TCS(TCS_CONTROL), rd(TCS(TCS_CONTROL)) & ~TCS_CONTROL_ENABLE);
	wr(TCS(TCS_CMD_ENABLE), 0);
	wr(TCS(TCS_WAIT_FOR_COMPLETION), 0);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable);
	return done;
}

/* The chip's I/O supply: 1.8 V from LDO2 of the PM8350C ("ldoc2", the tree's pm8350c_l2). */
static bool
io_supply_on(void)
{
	uint32_t base = rpmh_address("ldoc2");
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { 1800, 1, VRM_MODE_LDO_HPM };

	/* addresses of regulators ("VRM") have 4 in bits 19:16; anything else is not what we are looking for */
	if (base == 0 || (base >> 16 & 0xf) != 4) {
		say("haydn-touch: RPMh: no regulator \"ldoc2\" (address %#x)\n", base);
		return false;
	}
	say("haydn-touch: RPMh: ldoc2 at %#x; slot status %#x, control %#x, irq enable %#x status %#x\n", base,
	    rd(TCS(TCS_STATUS)), rd(TCS(TCS_CONTROL)), rd(TCS(TCS_IRQ_ENABLE)), rd(TCS(TCS_IRQ_STATUS)));
	if (!rpmh_write(address, data, 3)) {
		return false;
	}
	say("haydn-touch: I/O supply on (1.8 V)\n");
	return true;
}

/* ---- SPI by hand ---------------------------------------------------------------------------------- */

static void
pins_direction(void)
{
	gpio_output(PIN_CS, true, PULL_NONE, 6);
	gpio_output(pin_clk, false, PULL_NONE, 6);
	gpio_output(pin_out, false, PULL_NONE, 6);
	gpio_configure(pin_in, 0, PULL_NONE, 2, false);
}

/*
 * One transfer with the chip selected throughout: `length` bytes out (zeros without tx) and as many
 * in. Mode 0: data is put out before the rising edge and read after it.
 */
static bool
spi_transfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	gpio_set(PIN_CS, false);
	for (uint32_t i = 0; i < length; i++) {
		uint8_t out = tx ? tx[i] : 0, in = 0;

		for (int bit = 7; bit >= 0; bit--) {
			gpio_set(pin_out, out >> bit & 1);
			gpio_set(pin_clk, true);
			in = (uint8_t)(in << 1 | gpio_get(pin_in));
			gpio_set(pin_clk, false);
		}
		if (rx) {
			rx[i] = in;
		}
	}
	gpio_set(PIN_CS, true);
	return true;
}

/* ---- the FocalTech chip --------------------------------------------------------------------------- */

/*
 * FTS 5.x SPI framing (vendor focaltech_spi.c):
 *   TX[0] = register address
 *   TX[1] = 0xA0 for a read (READ_CMD | DATA_CRC_EN), 0x00 for a write
 *   TX[2..3] = data length, most significant byte first
 *   TX[4..6] = three dummy bytes
 *   TX[7..] = the data, on a write; the chip drives the same bytes on a read
 *   then two bytes of CRC-16/Kermit over the data, little-endian (reads only)
 */
#define FTS_READ_CTRL           0xa0
#define FTS_WRITE_CTRL          0x00
#define FTS_REG_CHIP_ID_H       0xa3
#define FTS_REG_CHIP_ID_L       0x9f
#define FTS_REG_TOUCH           0x01            /* the touch report lives here */
#define FTS_MAX_TOUCHES         10
#define FTS_REPORT_LEN_6        (2 + 6 * FTS_MAX_TOUCHES)
#define FTS_REPORT_LEN_5        (2 + 5 * FTS_MAX_TOUCHES)
#define FTS_MAX_TRANSFER        (7 + FTS_REPORT_LEN_6 + 2)

static uint8_t spi_tx[FTS_MAX_TRANSFER], spi_rx[FTS_MAX_TRANSFER];

/* CRC-16/Kermit (polynomial 0x8408 reflected, initial 0xffff) -- same as vendor rckit_crc16(). */
static uint16_t
fts_crc(const uint8_t *data, uint32_t length)
{
	uint16_t crc = 0xffff;

	for (uint32_t i = 0; i < length; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
		}
	}
	return crc;
}

static uint32_t diag_left;              /* boot-arg touch_dbg=1: print this many raw transactions */

static bool
fts_read(uint8_t address, uint8_t *data, uint32_t length)
{
	const uint32_t data_offset = 7;
	uint32_t transfer_length = data_offset + length + 2;

	if (length == 0 || transfer_length > sizeof(spi_tx)) {
		return false;
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		memset(spi_tx, 0, transfer_length);
		memset(spi_rx, 0, transfer_length);
		spi_tx[0] = address;
		spi_tx[1] = FTS_READ_CTRL;
		spi_tx[2] = (uint8_t)(length >> 8);
		spi_tx[3] = (uint8_t)length;
		spi_transfer(spi_tx, spi_rx, transfer_length);
		if (diag_left) {
			diag_left--;
			say("haydn-touch: read %#x of %u: %02x %02x %02x %02x [%02x %02x %02x %02x %02x %02x]"
			    " crc %02x %02x\n", address, length, spi_rx[0], spi_rx[1], spi_rx[2], spi_rx[3],
			    spi_rx[4], spi_rx[5], spi_rx[6], spi_rx[7], spi_rx[8], spi_rx[9],
			    spi_rx[data_offset + length], spi_rx[data_offset + length + 1]);
		}
		/* the chip's status byte rides on rx[3]: bit 7 busy, bit 5 CRC error */
		if (!(spi_rx[3] & 0xa0)) {
			uint16_t expected = fts_crc(spi_rx + data_offset, length);
			uint16_t received = (uint16_t)(spi_rx[data_offset + length] |
			    spi_rx[data_offset + length + 1] << 8);

			if (expected == received) {
				memcpy(data, spi_rx + data_offset, length);
				sleep_us(150);          /* the vendor's minimum chip-select high time */
				return true;
			}
		}
		sleep_us(150);
	}
	return false;
}

static bool
fts_write(uint8_t address, const uint8_t *data, uint32_t length)
{
	uint32_t transfer_length = length ? 7 + length : 4;

	if (transfer_length > sizeof(spi_tx)) {
		return false;
	}
	memset(spi_tx, 0, transfer_length);
	spi_tx[0] = address;
	spi_tx[1] = FTS_WRITE_CTRL;
	spi_tx[2] = (uint8_t)(length >> 8);
	spi_tx[3] = (uint8_t)length;
	if (data && length) {
		memcpy(spi_tx + 7, data, length);
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		memset(spi_rx, 0, transfer_length);
		spi_transfer(spi_tx, spi_rx, transfer_length);
		if (!(spi_rx[3] & 0xa0)) {
			sleep_us(150);
			return true;
		}
		sleep_us(150);
	}
	return false;
}

/* ---- which pins are which ------------------------------------------------------------------------- */

/*
 * A permutation is "right" when a read of a register known to be there passes its CRC: with the
 * clock on a data line, or the chip's output driven by us, the bytes that come back are not the
 * chip's and the sum does not match. The vendor trees put them 48, 49, 50 = in, out, clock.
 */
static const uint8_t pin_orders[][3] = {
	{ PIN_A, PIN_B, PIN_C },        /* in, out, clock */
	{ PIN_B, PIN_A, PIN_C },
	{ PIN_A, PIN_C, PIN_B },
	{ PIN_C, PIN_A, PIN_B },
	{ PIN_B, PIN_C, PIN_A },
	{ PIN_C, PIN_B, PIN_A },
};

static bool
touch_reset(void)
{
	gpio_set(PIN_RESET, false);
	sleep_ms(2);
	gpio_set(PIN_RESET, true);
	sleep_ms(200);                  /* the vendor's FTS_RESET_WAIT_TIME; a cold chip needs all of it */
	return true;
}

static bool
chip_answers(uint8_t *high, uint8_t *low)
{
	uint8_t h = 0, l = 0;

	if (!fts_read(FTS_REG_CHIP_ID_H, &h, 1) || !fts_read(FTS_REG_CHIP_ID_L, &l, 1)) {
		return false;
	}
	*high = h;
	*low = l;
	return !(h == 0x00 && l == 0x00) && !(h == 0xff && l == 0xff);
}

static bool
find_pins(void)
{
	uint8_t high = 0, low = 0;

	for (unsigned order = 0; order < sizeof(pin_orders) / sizeof(pin_orders[0]); order++) {
		pin_in = pin_orders[order][0];
		pin_out = pin_orders[order][1];
		pin_clk = pin_orders[order][2];
		pins_direction();
		touch_reset();
		if (chip_answers(&high, &low)) {
			say("haydn-touch: the chip answers with the clock on gpio%u, data out on gpio%u, data in on gpio%u\n",
			    pin_clk, pin_out, pin_in);
			return true;
		}
		say("haydn-touch: no answer with clock gpio%u, out gpio%u, in gpio%u\n", pin_clk, pin_out, pin_in);
	}
	return false;
}

/* ---- touch reports -------------------------------------------------------------------------------- */

/*
 * FT368x report (vendor focaltech_core.c, the "high resolution" layout, six bytes a finger):
 *   report[0] = gesture (0 outside gesture mode)
 *   report[1] = (chip type << 4) | finger count
 *   report[2 + 6*i + 0] = event (bits 7..6: 0 down, 1 up, 2 contact) and x bits 14..11
 *   report[2 + 6*i + 1] = x bits 10..3
 *   report[2 + 6*i + 2] = finger id (bits 7..4) and y bits 14..11
 *   report[2 + 6*i + 3] = y bits 10..3
 *   report[2 + 6*i + 4] = x bits 2..0 (bits 7..5), y bits 2..0 (bits 4..2)
 *   report[2 + 6*i + 5] = touch area
 * The older five-byte layout (FT3518 and before) is the same without the packed low bits:
 *   byte 0 = event, id, x bits 11..8; byte 1 = x bits 7..0; byte 2 = y bits 11..8;
 *   byte 3 = y bits 7..0; byte 4 = area.
 */
#define FTS_EVENT_DOWN          0
#define FTS_EVENT_UP            1
#define FTS_EVENT_CONTACT       2

static uint32_t layout = 6;                     /* boot-arg touch_layout=5: the older report */
static uint32_t max_x = 8640, max_y = 19200;    /* the device tree's display-coords (8 * 1080 x 8 * 2400) */
static uint32_t flip;                           /* boot-arg touch_flip: 1 mirror left-right, 2 top-bottom */

static struct {
	bool down, seen;
	uint32_t x, y;
} contact[FTS_MAX_TOUCHES];

static uint32_t empty_reports;                  /* consecutive frames that list no finger at all */

static struct {
	uint32_t polls, reports, touches, bad, last_x, last_y;
	uint32_t presses, lifts;                /* what the queue saw, to tell a stuck contact at a glance */
} seen;

static void
post_touch(uint32_t id, uint32_t event, uint32_t x, uint32_t y)
{
	uint32_t nx, ny;

	if (id >= FTS_MAX_TOUCHES) {
		return;
	}
	if (event == FTS_EVENT_UP) {
		contact[id].seen = true;
		if (contact[id].down) {
			contact[id].down = false;
			seen.lifts++;
			say("haydn-touch: finger %u up (the report says so) at %u, %u\n", id, contact[id].x, contact[id].y);
			redwood_touch_post(REDWOOD_TOUCH_UP, id, contact[id].x, contact[id].y);
		}
		return;
	}
	if (x >= max_x) {
		x = max_x - 1;
	}
	if (y >= max_y) {
		y = max_y - 1;
	}
	if (flip & 1) {
		x = max_x - 1 - x;
	}
	if (flip & 2) {
		y = max_y - 1 - y;
	}
	nx = (uint32_t)(((uint64_t)x * 65535) / (max_x - 1));
	ny = (uint32_t)(((uint64_t)y * 65535) / (max_y - 1));
	seen.touches++;
	seen.last_x = x;
	seen.last_y = y;
	contact[id].seen = true;
	if (!contact[id].down) {
		contact[id].down = true;
		seen.presses++;
		say("haydn-touch: finger %u down at %u, %u\n", id, nx, ny);
		redwood_touch_post(REDWOOD_TOUCH_DOWN, id, nx, ny);
	} else if (contact[id].x != nx || contact[id].y != ny) {
		redwood_touch_post(REDWOOD_TOUCH_MOVE, id, nx, ny);
	}
	contact[id].x = nx;
	contact[id].y = ny;
}

static void
report_parse(const uint8_t *report)
{
	uint32_t count = report[1] & 0x0f;

	if (count > FTS_MAX_TOUCHES) {
		count = FTS_MAX_TOUCHES;
	}
	for (uint32_t i = 0; i < FTS_MAX_TOUCHES; i++) {
		contact[i].seen = false;
	}
	for (uint32_t i = 0; i < count; i++) {
		const uint8_t *touch = report + 2 + (layout == 5 ? 5 : 6) * i;
		uint32_t id, event, x, y;

		if (layout == 5) {
			event = (touch[0] >> 6) & 3;
			id = (touch[0] >> 4) & 0x0f;
			x = ((uint32_t)(touch[0] & 0x0f) << 8) | touch[1];
			y = ((uint32_t)(touch[2] & 0x0f) << 8) | touch[3];
		} else {
			event = (touch[0] >> 6) & 3;
			id = (touch[2] >> 4) & 0x0f;
			x = ((uint32_t)(touch[0] & 0x0f) << 11) | ((uint32_t)touch[1] << 3) |
			    ((uint32_t)touch[4] >> 5);
			y = ((uint32_t)(touch[2] & 0x0f) << 11) | ((uint32_t)touch[3] << 3) |
			    (((uint32_t)touch[4] & 0x1c) >> 2);
		}
		post_touch(id, event, x, y);
	}
	/* a finger that is no longer in the report has lifted */
	for (uint32_t id = 0; id < FTS_MAX_TOUCHES; id++) {
		if (contact[id].down && !contact[id].seen) {
			contact[id].down = false;
			seen.lifts++;
			say("haydn-touch: finger %u up (gone from the report) at %u, %u\n", id, contact[id].x, contact[id].y);
			redwood_touch_post(REDWOOD_TOUCH_UP, id, contact[id].x, contact[id].y);
		}
	}
}

static bool
any_contact_down(void)
{
	for (uint32_t id = 0; id < FTS_MAX_TOUCHES; id++) {
		if (contact[id].down) {
			return true;
		}
	}
	return false;
}

static void
chip_poll(void)
{
	static uint8_t report[FTS_REPORT_LEN_6];
	uint32_t length = layout == 5 ? FTS_REPORT_LEN_5 : FTS_REPORT_LEN_6;

	seen.polls++;
	if (!fts_read(FTS_REG_TOUCH, report, length)) {
		if (seen.bad++ < 8) {
			say("haydn-touch: the touch report did not read back\n");
		}
		return;
	}
	seen.reports++;
	if (diag_left) {
		diag_left--;
		say("haydn-touch: report %08x %08x %08x %08x (count %u)\n",
		    *(const uint32_t *)(report + 0), *(const uint32_t *)(report + 4),
		    *(const uint32_t *)(report + 8), *(const uint32_t *)(report + 12),
		    report[1] & 0x0f);
	}
	/*
	 * The frame that ends a touch has a finger count of zero: the chip stops listing the finger
	 * rather than sending it with the up event, and this frame used to be thrown away before
	 * report_parse -- so the sweep that lifts a contact no longer in the report never ran. A tap
	 * then reached the queue as a press with no end, which is a long press upstairs. Parse the
	 * empty frame as well, but only after two in a row, so that a single stray zero read in the
	 * middle of a drag cannot lift a finger that is still on the glass.
	 */
	if (report[1] & 0x0f) {
		empty_reports = 0;
		report_parse(report);
	} else if (any_contact_down() && ++empty_reports >= 2) {
		empty_reports = 0;
		report_parse(report);
	}
}

/* ---- all of it together --------------------------------------------------------------------------- */

/*
 * Walk the whole pin window before trusting it. A wrong base or stride shows up here as a window
 * full of zeros (or as a reset, if the address is a hole) instead of as a silent "no answer" from
 * the chip later on. 204 is what the driver in Linux declares for this part.
 */
static void
scan_pins(void)
{
	unsigned configured = 0, first = 0xffff, last = 0, spare = 0xffff;
	uint32_t cfg_pull = 0, from = 0, to = 203;

	PE_parse_boot_argn("touch_nowrite", &cfg_pull, sizeof(cfg_pull));
	PE_parse_boot_argn("touch_from", &from, sizeof(from));
	PE_parse_boot_argn("touch_to", &to, sizeof(to));
	if (to > 203) {
		to = 203;
	}
	if (from > to) {
		from = 0;
	}

	for (unsigned pin = from; pin <= to; pin++) {
		uint32_t cfg = rd(GPIO_CFG(pin));
		if (cfg != 0) {
			configured++;
			if (first == 0xffff) {
				first = pin;
			}
			last = pin;
		} else {
			spare = pin;
		}
		if (pin == 0 || pin == 64 || pin == 128 || pin == 192) {
			say("haydn-touch: scan: gpio%u %#x\n", pin, cfg);
		}
	}
	say("haydn-touch: scan: %u of %u..%u pins configured (%u..%u), top unused pin %u\n",
	    configured, from, to, first, last, spare);
	say("haydn-touch: scan: reset %u=%#x int %u=%#x cs %u=%#x avdd %u=%#x\n",
	    PIN_RESET, rd(GPIO_CFG(PIN_RESET)), PIN_INT, rd(GPIO_CFG(PIN_INT)),
	    PIN_CS, rd(GPIO_CFG(PIN_CS)), PIN_AVDD, rd(GPIO_CFG(PIN_AVDD)));
	if (cfg_pull) {
		say("haydn-touch: scan: touch_nowrite is set, no write test\n");
		return;
	}

	/* Write and read back through an unused pin: only a real register keeps the value, and an
	 * unused pin cannot be disturbed by it. This is what tells the two apart when the chip is silent. */
	if (spare != 0xffff) {
		uint32_t saved = rd(GPIO_CFG(spare));
		wr(GPIO_CFG(spare), 0x40);
		uint32_t back = rd(GPIO_CFG(spare));
		wr(GPIO_CFG(spare), saved);
		say("haydn-touch: scan: gpio%u wrote 0x40, read %#x -- %s\n", spare, back,
		    back == 0x40 ? "the window is real" : "the window does not hold what is written");
	}
}

/*
 * The SM8350's pin controller is not one flat block: the device tree maps 16 MB at 0xf000000,
 * but the display's own pins are addressed through a second window at 0xf100000
 * (qcom,dsi-panel-gpio-address in the panel nodes). Look at a few pins through both windows so
 * that the numbering this driver uses is the numbering the chip is actually on.
 */
static void
probe_tiles(void)
{
	static const unsigned long bases[] = { 0x0f100000UL, 0x0f000000UL };
	uint32_t only = 0;

	/* touch_tile=1 looks at 0xf000000, 2 at 0xf100000; neither walks the other window, so a hole
	 * in one does not cost the answer about the other. */
	PE_parse_boot_argn("touch_tile", &only, sizeof(only));
	for (unsigned t = 0; t < sizeof(bases) / sizeof(bases[0]); t++) {
		vm_offset_t base;
		unsigned set = 0, first = 0xffff, last = 0;

		if (only != 0 && only != t + 1) {
			continue;
		}
		base = bases[t] == TLMM_PHYS ? tlmm : ml_io_map(bases[t], TLMM_SIZE);

		if (base == 0) {
			say("haydn-touch: tile %#lx: not mapped\n", bases[t]);
			continue;
		}
		for (unsigned pin = 0; pin < 64; pin++) {
			if (rd(base + 0x1000UL * pin) != 0) {
				if (first == 0xffff) {
					first = pin;
				}
				last = pin;
				set++;
			}
		}
		say("haydn-touch: tile %#lx: %u of 64 pins set (%u..%u); 22 %#x/%#x, 23 %#x/%#x, 51 %#x\n",
		    bases[t], set, first, last, rd(base + 0x1000UL * 22), rd(base + 0x1000UL * 22 + 4),
		    rd(base + 0x1000UL * 23), rd(base + 0x1000UL * 23 + 4), rd(base + 0x1000UL * 51));
	}
}

/*
 * Read a handful of registers at an address the boot args name, so that the layout of a window
 * can be asked about without a new kernel each time:
 *   touch_base=0xf100000 touch_off=0x0 touch_count=4
 */
static void
probe_registers(void)
{
	uint64_t base = 0, off = 0;
	uint32_t count = 1;

	PE_parse_boot_argn("touch_base", &base, sizeof(base));
	PE_parse_boot_argn("touch_off", &off, sizeof(off));
	PE_parse_boot_argn("touch_count", &count, sizeof(count));
	if (base == 0) {
		base = 0x0f100000UL;
	}
	if (count > 64) {
		count = 64;
	}
	vm_offset_t va = ml_io_map((vm_offset_t)base, TLMM_SIZE);

	say("haydn-touch: probe %#llx at %#lx, %u registers\n", base, va, count);
	for (uint32_t i = 0; i < count; i++) {
		uint64_t at = off + 0x1000ULL * i;

		say("haydn-touch: probe %#llx = %#x (%#x)\n", base + at, rd(va + at), rd(va + at + 4));
	}
}

/*
 * Write one 32-bit register the boot args name, then read it back: touch_wr_addr=0x0f016000
 * touch_wr_val=0x0. Writing back what was already there tells a write problem apart from a
 * wrong-address problem.
 */
static void
probe_write(void)
{
	uint64_t addr = 0, value = 0;
	uint32_t page, readback = 1;

	PE_parse_boot_argn("touch_wr_addr", &addr, sizeof(addr));
	PE_parse_boot_argn("touch_wr_val", &value, sizeof(value));
	PE_parse_boot_argn("touch_wr_readback", &readback, sizeof(readback));
	if (addr == 0) {
		addr = 0x0f016000UL;
	}
	page = (uint32_t)(addr & 0xfff);
	/* Use the window mapped at start-up when the address is in it: a fresh 4 KB mapping is one
	 * more thing that could be the reason a store goes wrong, and this takes it out. */
	vm_offset_t va = addr - (addr & 0xfff) >= TLMM_PHYS && addr < TLMM_PHYS + TLMM_SIZE
	    ? tlmm + (vm_offset_t)(addr - TLMM_PHYS) - page
	    : ml_io_map((vm_offset_t)(addr & ~0xfffULL), 0x1000);

	say("haydn-touch: write %#llx <- %#x (was %#x)\n", addr, value, rd(va + page));
	wr(va + page, (uint32_t)value);
	say("haydn-touch: the store to %#llx went out%s\n", addr, readback ? "" : ", no read back");
	if (readback) {
		say("haydn-touch: it reads back %#x\n", rd(va + page));
	}
}

static void
show_state(const char *when)
{
	say("haydn-touch: %s: reset %#x/%u, int %#x/%u, avdd %#x/%u; cs %#x clk %#x out %#x in %#x\n", when,
	    rd(GPIO_CFG(PIN_RESET)), rd(GPIO_IO(PIN_RESET)), rd(GPIO_CFG(PIN_INT)), rd(GPIO_IO(PIN_INT)),
	    rd(GPIO_CFG(PIN_AVDD)), rd(GPIO_IO(PIN_AVDD)), rd(GPIO_CFG(PIN_CS)), rd(GPIO_CFG(pin_clk)),
	    rd(GPIO_CFG(pin_out)), rd(GPIO_CFG(pin_in)));
}

/* Power the chip up from nothing, in the vendor driver's order. */
static void
power_on(void)
{
	uint32_t noio = 0, noavdd = 0;

	/* touch_noio=1 leaves the RPMh vote out: the 1.8 V rail may already be up (it is shared with
	 * the camera and the panel on this phone), and the vote needs a TCS that answers.
	 * touch_noavdd=1 leaves gpio132 alone: on this phone that is "disp_avdd_vreg", the display's
	 * analog rail, so it may be up already and switching it here is not this driver's business. */
	PE_parse_boot_argn("touch_noio", &noio, sizeof(noio));
	PE_parse_boot_argn("touch_noavdd", &noavdd, sizeof(noavdd));
	/* A cold boot leaves both rails down. Discharge the analog one first, so that the chip sees a real
	 * power-on and not a rail that never fell -- unless it is not ours to switch: gpio132 is the
	 * panel's analog rail too, and pulling it down under a running display takes the screen with it. */
	if (!noavdd) {
		gpio_output(PIN_AVDD, false, PULL_NONE, 2);
	}
	gpio_output(PIN_RESET, false, PULL_UP, 8);
	gpio_configure(PIN_INT, 0, PULL_UP, 8, false);
	sleep_ms(30);
	if (noio) {
		say("haydn-touch: touch_noio is set, the 1.8 V rail is taken as already on\n");
	} else if (!io_supply_on()) {
		say("haydn-touch: the 1.8 V vote did not complete; the chip may stay silent\n");
	}
	sleep_ms(10);
	if (noavdd) {
		say("haydn-touch: touch_noavdd is set, gpio%u (disp_avdd) is left as found (%#x/%u)\n",
		    PIN_AVDD, rd(GPIO_CFG(PIN_AVDD)), rd(GPIO_IO(PIN_AVDD)));
	} else {
		gpio_output(PIN_AVDD, true, PULL_NONE, 2);
	}
	sleep_ms(20);
}

static void
haydn_touch_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t poll_us = 8000, latency = 0, stage = 0;
	uint8_t high = 0, low = 0;
	unsigned idle_looks;
	uint8_t zero = 0;

	say("haydn-touch: the thread is up\n");

	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	PE_parse_boot_argn("touch_lat", &latency, sizeof(latency));
	PE_parse_boot_argn("touch_layout", &layout, sizeof(layout));
	PE_parse_boot_argn("touch_max_x", &max_x, sizeof(max_x));
	PE_parse_boot_argn("touch_max_y", &max_y, sizeof(max_y));
	if (poll_us < 250 || poll_us > 100000) {
		poll_us = 8000;
	}
	if (layout != 5) {
		layout = 6;
	}
	if (max_x < 100 || max_y < 100) {
		max_x = 8640;
		max_y = 19200;
	}
	idle_looks = 80000 / poll_us;   /* a report read every 80 ms even with the line high, in case it is missed */

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);      /* memory, not registers: no alignment rules */

	/*
	 * touch_stage=N stops after step N, because a wrong register here does not panic the kernel,
	 * it hangs the bus and the phone resets -- with no log left behind. Each stage that finishes
	 * proves the steps up to it are safe:
	 *   1  map TLMM and read the pins    2  also configure them (no chip access)
	 *   3  also power the chip up        4  also look for the chip
	 */
	PE_parse_boot_argn("touch_stage", &stage, sizeof(stage));
	say("haydn-touch: TLMM at %#lx, the pins at %#lx, rsc %#lx, cmd_db %#lx\n", tlmm, GPIO_CFG(0), rsc, cmd_db);
	if (stage == 10) {
		say("haydn-touch: stage 10 finished -- the three mappings are safe\n");
		thread_terminate(current_thread());
		return;
	}
	say("haydn-touch: gpio0 %#x, gpio22 %#x/%#x, gpio23 %#x/%#x\n", rd(GPIO_CFG(0)), rd(GPIO_CFG(PIN_RESET)),
	    rd(GPIO_IO(PIN_RESET)), rd(GPIO_CFG(PIN_INT)), rd(GPIO_IO(PIN_INT)));
	if (stage == 11) {
		say("haydn-touch: stage 11 finished -- the first reads are safe\n");
		thread_terminate(current_thread());
		return;
	}
	if (stage == 13) {
		probe_tiles();
		say("haydn-touch: stage 13 finished -- both windows looked at\n");
		thread_terminate(current_thread());
		return;
	}
	if (stage == 14) {
		say("haydn-touch: pins: reset %u %#x/%#x, int %u %#x/%#x, cs %u %#x, spi %u/%u/%u %#x/%#x/%#x, avdd %u %#x/%#x\n",
		    PIN_RESET, rd(GPIO_CFG(PIN_RESET)), rd(GPIO_IO(PIN_RESET)),
		    PIN_INT, rd(GPIO_CFG(PIN_INT)), rd(GPIO_IO(PIN_INT)),
		    PIN_CS, rd(GPIO_CFG(PIN_CS)),
		    PIN_A, PIN_B, PIN_C, rd(GPIO_CFG(PIN_A)), rd(GPIO_CFG(PIN_B)), rd(GPIO_CFG(PIN_C)),
		    PIN_AVDD, rd(GPIO_CFG(PIN_AVDD)), rd(GPIO_IO(PIN_AVDD)));
		say("haydn-touch: stage 14 finished -- the pins this driver needs are readable\n");
		thread_terminate(current_thread());
		return;
	}
	if (stage == 15) {
		probe_registers();
		say("haydn-touch: stage 15 finished -- the registers asked for were readable\n");
		thread_terminate(current_thread());
		return;
	}
	if (stage == 16) {
		probe_write();
		say("haydn-touch: stage 16 finished -- the write went through\n");
		thread_terminate(current_thread());
		return;
	}
	{
		uint32_t noscan = 0;

		PE_parse_boot_argn("touch_noscan", &noscan, sizeof(noscan));
		if (noscan) {
			say("haydn-touch: touch_noscan is set, the window is not walked\n");
		} else {
			scan_pins();
		}
	}
	if (stage == 12) {
		say("haydn-touch: stage 12 finished -- the whole pin window is safe\n");
		thread_terminate(current_thread());
		return;
	}
	show_state("as found");
	if (stage) {
		if (stage >= 2) {
			pins_direction();
			show_state("pins set");
		}
		if (stage >= 3) {
			power_on();
			sleep_ms(10);
			show_state("power on");
		}
		if (stage >= 4) {
			(void)find_pins();
		}
		say("haydn-touch: stage %u finished\n", stage);
		thread_terminate(current_thread());
		return;
	}
	power_on();
	sleep_ms(10);

	if (!find_pins()) {
		show_state("no answer");
		say("haydn-touch: no FocalTech touch screen\n");
		thread_terminate(current_thread());
		return;
	}
	if (chip_answers(&high, &low)) {
		say("haydn-touch: chip ID %02x %02x, interrupt line %s, report layout %u, coordinates up to %u x %u\n",
		    high, low, gpio_get(PIN_INT) ? "high" : "low", layout, max_x, max_y);
	} else {
		say("haydn-touch: the chip stopped answering after the pins were found\n");
	}
	/* the vendor clears the report once at start, so that the first read is not a stale one */
	(void)fts_write(FTS_REG_TOUCH, &zero, 1);
	say("haydn-touch: touch screen ready; the interrupt line is looked at every %u us\n", poll_us);

	for (unsigned tick = 1;; tick++) {
		uint64_t looked = mach_absolute_time();

		/* the interrupt line is low while a report waits; look anyway every 80 ms in case it is missed */
		if (!gpio_get(PIN_INT) || (tick % idle_looks) == 0) {
			chip_poll();
			if (latency) {
				redwood_tl("tl: c before %llu seen %llu read %llu\n", 0ULL, looked, mach_absolute_time());
			}
		}
		if (tick % (15 * (1000000 / poll_us)) == 0) {
			say("haydn-touch: so far %u reports in %u looks (%u bad), %u finger positions, %u presses, "
			    "%u lifts, the last at %u, %u; interrupt line %s\n", seen.reports, seen.polls, seen.bad,
			    seen.touches, seen.presses, seen.lifts, seen.last_x, seen.last_y,
			    gpio_get(PIN_INT) ? "high" : "low");
		}
		sleep_us(poll_us);
	}
}

/*
 * boot-arg haydn_touch=1 starts it; on a kernel built for haydn touchscreen=1 does too, and then
 * says so, which keeps bsd/dev/redwood_goodix.c (whose addresses are another board's) away from
 * this phone's pins.
 */
bool
redwood_haydn_touch_init(void)
{
	uint32_t enabled = 0;
	bool ours = PE_parse_boot_argn("haydn_touch", &enabled, sizeof(enabled)) && enabled;
	thread_t thread;

	printf("redwood-touch: haydn_touch %u, this kernel %s\n", enabled, ours ? "drives the touch screen" : "does not");

#ifdef ARM64_BOARD_CONFIG_HAYDN
	if (!ours) {
		ours = PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) && enabled;
	}
#else
	if (!ours) {
		return false;
	}
#endif
	if (!ours) {
		return false;
	}
	PE_parse_boot_argn("touch_dbg", &diag_left, sizeof(diag_left));
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	if (kernel_thread_start(haydn_touch_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
		printf("redwood-touch: the touch thread is running\n");
		return true;
	}
	printf("redwood-touch: cannot start the touch thread\n");
	return false;
}