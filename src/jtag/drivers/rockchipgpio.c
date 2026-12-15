// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   Copyright (C) 2026 by ka ru, ka_ru2003@msn.com                        *
 *                                                                         *
 *   Bitbang driver for the GPIO controllers of Rockchip RV1103/RV1106     *
 *   (as found on Luckfox Pico boards). Based on am335xgpio.c              *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <jtag/adapter.h>
#include <jtag/interface.h>
#include <transport/transport.h>
#include "bitbang.h"

#include <sys/mman.h>

/* GPIO controller base addresses of the RV1106 (RV1103 is the same die).
 * Taken from the "gpio@..." nodes of rv1106.dtsi.
 */
#define ROCKCHIPGPIO_NUM_GPIO_PER_CHIP 32
#define ROCKCHIPGPIO_NUM_GPIO_CHIPS 5

/* Registers of the GPIO controller version 2 (version id 0x01000C2B or
 * 0x0101157C at offset 0x78). The data and direction registers are split into
 * a low (pins 0..15) and a high (pins 16..31) half. The upper 16 bits of a
 * write are a write-enable mask for the lower 16 bits, so a single store
 * changes one pin without a read-modify-write cycle.
 */
#define ROCKCHIPGPIO_SWPORT_DR_L 0x00
#define ROCKCHIPGPIO_SWPORT_DR_H 0x04
#define ROCKCHIPGPIO_SWPORT_DDR_L 0x08
#define ROCKCHIPGPIO_SWPORT_DDR_H 0x0C
#define ROCKCHIPGPIO_EXT_PORT 0x70
#define ROCKCHIPGPIO_VERSION_ID 0x78

#define ROCKCHIPGPIO_VERSION_V2 0x01000C2B
#define ROCKCHIPGPIO_VERSION_V2_1 0x0101157C

enum rockchipgpio_initial_gpio_mode {
	ROCKCHIPGPIO_GPIO_MODE_INPUT,
	ROCKCHIPGPIO_GPIO_MODE_OUTPUT_LOW,
	ROCKCHIPGPIO_GPIO_MODE_OUTPUT_HIGH,
};

static uint32_t rockchipgpio_chip_hw_addr[ROCKCHIPGPIO_NUM_GPIO_CHIPS] = {
	0xFF380000,	/* GPIO0 */
	0xFF530000,	/* GPIO1 */
	0xFF540000,	/* GPIO2 */
	0xFF550000,	/* GPIO3 */
	0xFF560000,	/* GPIO4 */
};

/* Memory-mapped address pointers, only for the chips that are used */
static volatile uint32_t *rockchipgpio_chip_mmap_addr[ROCKCHIPGPIO_NUM_GPIO_CHIPS];

static enum rockchipgpio_initial_gpio_mode initial_gpio_mode[ADAPTER_GPIO_IDX_NUM];

/* Transition delay coefficients, calibrated on a Luckfox Pico Mini B
 * (RV1103, Cortex-A7 at 1.2 GHz) from the time of 64 KiB SWD memory reads
 * at 100..4000 kHz: one delay loop takes 4.2 ns, one SWCLK cycle without
 * delay 0.63 us, i.e. at most about 1.6 MHz.
 */
static int speed_coeff = 238000;
static int speed_offset = 149;
static unsigned int jtag_delay;

static const struct adapter_gpio_config *adapter_gpio_config;

static bool is_gpio_config_valid(const struct adapter_gpio_config *gpio_config)
{
	return gpio_config->chip_num < ROCKCHIPGPIO_NUM_GPIO_CHIPS
		&& gpio_config->gpio_num < ROCKCHIPGPIO_NUM_GPIO_PER_CHIP;
}

static inline volatile uint32_t *reg_addr(unsigned int chip, unsigned int offset)
{
	return rockchipgpio_chip_mmap_addr[chip] + offset / 4;
}

/* Write one bit of a split, write-masked register (DR or DDR) */
static inline void write_masked_bit(const struct adapter_gpio_config *gpio_config, unsigned int offset_l,
	unsigned int value)
{
	unsigned int gpio = gpio_config->gpio_num;
	unsigned int offset = offset_l + (gpio >= 16 ? 4 : 0);
	uint32_t bit = BIT(gpio & 15);

	*reg_addr(gpio_config->chip_num, offset) = (bit << 16) | (value ? bit : 0);
}

static inline uint32_t read_bit(const struct adapter_gpio_config *gpio_config, unsigned int offset_l)
{
	unsigned int gpio = gpio_config->gpio_num;
	unsigned int offset = offset_l + (gpio >= 16 ? 4 : 0);

	return (*reg_addr(gpio_config->chip_num, offset) >> (gpio & 15)) & 1;
}

static inline void set_input(const struct adapter_gpio_config *gpio_config)
{
	write_masked_bit(gpio_config, ROCKCHIPGPIO_SWPORT_DDR_L, 0);
}

static inline void set_output(const struct adapter_gpio_config *gpio_config)
{
	write_masked_bit(gpio_config, ROCKCHIPGPIO_SWPORT_DDR_L, 1);
}

static inline void set_level(const struct adapter_gpio_config *gpio_config, unsigned int value)
{
	write_masked_bit(gpio_config, ROCKCHIPGPIO_SWPORT_DR_L, value);
}

static int get_gpio_value(const struct adapter_gpio_config *gpio_config)
{
	uint32_t value = *reg_addr(gpio_config->chip_num, ROCKCHIPGPIO_EXT_PORT);
	value = (value >> gpio_config->gpio_num) & 1;
	return value ^ (gpio_config->active_low ? 1 : 0);
}

static void set_gpio_value(const struct adapter_gpio_config *gpio_config, int value)
{
	value = value ^ (gpio_config->active_low ? 1 : 0);
	switch (gpio_config->drive) {
	case ADAPTER_GPIO_DRIVE_MODE_PUSH_PULL:
		set_level(gpio_config, value);
		/* For performance reasons assume the GPIO is already set as an output
		 * and therefore the call can be omitted here.
		 */
		break;
	case ADAPTER_GPIO_DRIVE_MODE_OPEN_DRAIN:
		if (value) {
			set_input(gpio_config);
		} else {
			set_level(gpio_config, 0);
			set_output(gpio_config);
		}
		break;
	case ADAPTER_GPIO_DRIVE_MODE_OPEN_SOURCE:
		if (value) {
			set_level(gpio_config, 1);
			set_output(gpio_config);
		} else {
			set_input(gpio_config);
		}
		break;
	}
}

static enum rockchipgpio_initial_gpio_mode get_gpio_mode(const struct adapter_gpio_config *gpio_config)
{
	if (!read_bit(gpio_config, ROCKCHIPGPIO_SWPORT_DDR_L))
		return ROCKCHIPGPIO_GPIO_MODE_INPUT;

	/* Return output level too so that pin mode can be fully restored */
	if (read_bit(gpio_config, ROCKCHIPGPIO_SWPORT_DR_L))
		return ROCKCHIPGPIO_GPIO_MODE_OUTPUT_HIGH;
	return ROCKCHIPGPIO_GPIO_MODE_OUTPUT_LOW;
}

static const char *get_gpio_mode_name(enum rockchipgpio_initial_gpio_mode gpio_mode)
{
	switch (gpio_mode) {
	case ROCKCHIPGPIO_GPIO_MODE_INPUT:
		return "input";
	case ROCKCHIPGPIO_GPIO_MODE_OUTPUT_LOW:
		return "output (low)";
	case ROCKCHIPGPIO_GPIO_MODE_OUTPUT_HIGH:
		return "output (high)";
	}
	return "unknown";
}

static void initialize_gpio(enum adapter_gpio_config_index idx)
{
	if (!is_gpio_config_valid(&adapter_gpio_config[idx]))
		return;

	initial_gpio_mode[idx] = get_gpio_mode(&adapter_gpio_config[idx]);
	LOG_DEBUG("saved GPIO mode for %s (GPIO %d %d): %s",
			adapter_gpio_get_name(idx), adapter_gpio_config[idx].chip_num, adapter_gpio_config[idx].gpio_num,
			get_gpio_mode_name(initial_gpio_mode[idx]));

	if (adapter_gpio_config[idx].pull != ADAPTER_GPIO_PULL_NONE) {
		LOG_WARNING("rockchipgpio does not support pull-up or pull-down settings (signal %s)",
			adapter_gpio_get_name(idx));
	}

	switch (adapter_gpio_config[idx].init_state) {
	case ADAPTER_GPIO_INIT_STATE_INACTIVE:
		set_gpio_value(&adapter_gpio_config[idx], 0);
		break;
	case ADAPTER_GPIO_INIT_STATE_ACTIVE:
		set_gpio_value(&adapter_gpio_config[idx], 1);
		break;
	case ADAPTER_GPIO_INIT_STATE_INPUT:
		set_input(&adapter_gpio_config[idx]);
		break;
	}

	/* Direction for non push-pull is already set by set_gpio_value() */
	if (adapter_gpio_config[idx].drive == ADAPTER_GPIO_DRIVE_MODE_PUSH_PULL
		&& adapter_gpio_config[idx].init_state != ADAPTER_GPIO_INIT_STATE_INPUT)
		set_output(&adapter_gpio_config[idx]);
}

static void restore_gpio(enum adapter_gpio_config_index idx)
{
	if (!is_gpio_config_valid(&adapter_gpio_config[idx]))
		return;

	switch (initial_gpio_mode[idx]) {
	case ROCKCHIPGPIO_GPIO_MODE_INPUT:
		set_input(&adapter_gpio_config[idx]);
		break;
	case ROCKCHIPGPIO_GPIO_MODE_OUTPUT_LOW:
		set_level(&adapter_gpio_config[idx], 0);
		set_output(&adapter_gpio_config[idx]);
		break;
	case ROCKCHIPGPIO_GPIO_MODE_OUTPUT_HIGH:
		set_level(&adapter_gpio_config[idx], 1);
		set_output(&adapter_gpio_config[idx]);
		break;
	}
}

static void rockchipgpio_delay(void)
{
	for (unsigned int i = 0; i < jtag_delay; ++i)
		asm volatile ("");
}

static enum bb_value rockchipgpio_read(void)
{
	return get_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_TDO]) ? BB_HIGH : BB_LOW;
}

static int rockchipgpio_write(int tck, int tms, int tdi)
{
	set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_TDI], tdi);
	set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_TMS], tms);
	set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_TCK], tck); /* Write clock last */

	rockchipgpio_delay();

	return ERROR_OK;
}

static int rockchipgpio_swd_write(int swclk, int swdio)
{
	set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO], swdio);
	set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWCLK], swclk); /* Write clock last */

	rockchipgpio_delay();

	return ERROR_OK;
}

/* (1) assert or (0) deassert reset lines */
static int rockchipgpio_reset(int trst, int srst)
{
	/* As the "adapter reset_config" command keeps the srst and trst gpio drive
	 * mode settings in sync we can use our standard set_gpio_value() function
	 * that honours drive mode and active low.
	 */
	if (is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_SRST]))
		set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_SRST], srst);

	if (is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_TRST]))
		set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_TRST], trst);

	LOG_DEBUG("trst %d gpio: %d %d, srst %d gpio: %d %d",
		trst,
		(int)adapter_gpio_config[ADAPTER_GPIO_IDX_TRST].chip_num,
		(int)adapter_gpio_config[ADAPTER_GPIO_IDX_TRST].gpio_num,
		srst,
		(int)adapter_gpio_config[ADAPTER_GPIO_IDX_SRST].chip_num,
		(int)adapter_gpio_config[ADAPTER_GPIO_IDX_SRST].gpio_num);
	return ERROR_OK;
}

static void rockchipgpio_swdio_drive(bool is_output)
{
	if (is_output) {
		if (is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO_DIR]))
			set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO_DIR], 1);
		set_output(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO]);
	} else {
		set_input(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO]);
		if (is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO_DIR]))
			set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO_DIR], 0);
	}
}

static int rockchipgpio_swdio_read(void)
{
	return get_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO]);
}

static int rockchipgpio_blink(bool on)
{
	if (is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_LED]))
		set_gpio_value(&adapter_gpio_config[ADAPTER_GPIO_IDX_LED], on ? 1 : 0);

	return ERROR_OK;
}

static const struct bitbang_interface rockchipgpio_bitbang = {
	.read = rockchipgpio_read,
	.write = rockchipgpio_write,
	.swdio_read = rockchipgpio_swdio_read,
	.swdio_drive = rockchipgpio_swdio_drive,
	.swd_write = rockchipgpio_swd_write,
	.blink = rockchipgpio_blink
};

static int rockchipgpio_convert_speed(unsigned int speed_khz, unsigned int *clock_delay)
{
	if (!speed_khz) {
		LOG_DEBUG("RCLK not supported");
		return ERROR_FAIL;
	}

	int delay = speed_coeff / speed_khz - speed_offset;
	if (delay < 0)
		delay = 0;

	*clock_delay = delay;
	return ERROR_OK;
}

static int rockchipgpio_get_real_speed(unsigned int clock_delay, unsigned int *speed_khz)
{
	*speed_khz = speed_coeff / (clock_delay + speed_offset);
	return ERROR_OK;
}

static int rockchipgpio_set_speed(unsigned int clock_delay)
{
	jtag_delay = clock_delay;
	return ERROR_OK;
}

COMMAND_HANDLER(rockchipgpio_handle_speed_coeffs)
{
	if (CMD_ARGC == 2) {
		COMMAND_PARSE_NUMBER(int, CMD_ARGV[0], speed_coeff);
		COMMAND_PARSE_NUMBER(int, CMD_ARGV[1], speed_offset);
	} else if (CMD_ARGC != 0) {
		return ERROR_COMMAND_SYNTAX_ERROR;
	}

	command_print(CMD, "Rockchip GPIO config: speed_coeffs = %d, speed_offset = %d",
				  speed_coeff, speed_offset);
	return ERROR_OK;
}

COMMAND_HANDLER(rockchipgpio_handle_chip_base)
{
	unsigned int chip;

	if (CMD_ARGC < 1 || CMD_ARGC > 2)
		return ERROR_COMMAND_SYNTAX_ERROR;

	COMMAND_PARSE_NUMBER(uint, CMD_ARGV[0], chip);
	if (chip >= ROCKCHIPGPIO_NUM_GPIO_CHIPS) {
		command_print(CMD, "chip number must be below %d", ROCKCHIPGPIO_NUM_GPIO_CHIPS);
		return ERROR_COMMAND_ARGUMENT_INVALID;
	}
	if (CMD_ARGC == 2)
		COMMAND_PARSE_NUMBER(u32, CMD_ARGV[1], rockchipgpio_chip_hw_addr[chip]);

	command_print(CMD, "Rockchip GPIO%u base: 0x%08" PRIx32, chip, rockchipgpio_chip_hw_addr[chip]);
	return ERROR_OK;
}

static const struct command_registration rockchipgpio_subcommand_handlers[] = {
	{
		.name = "speed_coeffs",
		.handler = rockchipgpio_handle_speed_coeffs,
		.mode = COMMAND_CONFIG,
		.help = "SPEED_COEFF and SPEED_OFFSET for delay calculations.",
		.usage = "[SPEED_COEFF SPEED_OFFSET]",
	},
	{
		.name = "chip_base",
		.handler = rockchipgpio_handle_chip_base,
		.mode = COMMAND_CONFIG,
		.help = "Physical base address of a GPIO controller (for other Rockchip SoCs).",
		.usage = "chip [address]",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration rockchipgpio_command_handlers[] = {
	{
		.name = "rockchipgpio",
		.mode = COMMAND_ANY,
		.help = "perform rockchipgpio management",
		.chain = rockchipgpio_subcommand_handlers,
		.usage = "",
	},
	COMMAND_REGISTRATION_DONE
};

static struct jtag_interface rockchipgpio_interface = {
	.supported = DEBUG_CAP_TMS_SEQ,
	.execute_queue = bitbang_execute_queue,
};

static bool rockchipgpio_jtag_mode_possible(void)
{
	if (!is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_TCK]))
		return false;
	if (!is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_TMS]))
		return false;
	if (!is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_TDI]))
		return false;
	if (!is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_TDO]))
		return false;
	return true;
}

static bool rockchipgpio_swd_mode_possible(void)
{
	if (!is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWCLK]))
		return false;
	if (!is_gpio_config_valid(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO]))
		return false;
	return true;
}

static void rockchipgpio_munmap(void)
{
	for (unsigned int i = 0; i < ROCKCHIPGPIO_NUM_GPIO_CHIPS; ++i) {
		if (!rockchipgpio_chip_mmap_addr[i])
			continue;
		if (munmap((void *)rockchipgpio_chip_mmap_addr[i], sysconf(_SC_PAGE_SIZE)) < 0)
			LOG_ERROR("Cannot unmap GPIO memory for chip %u: %s", i, strerror(errno));
		rockchipgpio_chip_mmap_addr[i] = NULL;
	}
}

/* Map only the GPIO controllers that some configured signal uses: a controller
 * that is disabled in the device tree may have its clock gated, and reading it
 * would hang the bus.
 */
static bool chip_in_use(unsigned int chip)
{
	for (unsigned int idx = 0; idx < ADAPTER_GPIO_IDX_NUM; ++idx) {
		if (is_gpio_config_valid(&adapter_gpio_config[idx]) && adapter_gpio_config[idx].chip_num == chip)
			return true;
	}
	return false;
}

static int rockchipgpio_init(void)
{
	LOG_INFO("Rockchip GPIO JTAG/SWD bitbang driver");

	bitbang_interface = &rockchipgpio_bitbang;
	adapter_gpio_config = adapter_gpio_get_config();

	if (transport_is_jtag() && !rockchipgpio_jtag_mode_possible()) {
		LOG_ERROR("Require tck, tms, tdi and tdo gpios for JTAG mode");
		return ERROR_JTAG_INIT_FAILED;
	}

	if (transport_is_swd() && !rockchipgpio_swd_mode_possible()) {
		LOG_ERROR("Require swclk and swdio gpio for SWD mode");
		return ERROR_JTAG_INIT_FAILED;
	}

	int dev_mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (dev_mem_fd < 0) {
		LOG_ERROR("open /dev/mem: %s", strerror(errno));
		return ERROR_JTAG_INIT_FAILED;
	}

	for (unsigned int i = 0; i < ROCKCHIPGPIO_NUM_GPIO_CHIPS; ++i) {
		if (!chip_in_use(i))
			continue;

		void *addr = mmap(NULL, sysconf(_SC_PAGE_SIZE), PROT_READ | PROT_WRITE,
				MAP_SHARED, dev_mem_fd, rockchipgpio_chip_hw_addr[i]);
		if (addr == MAP_FAILED) {
			LOG_ERROR("mmap GPIO%u: %s", i, strerror(errno));
			rockchipgpio_munmap();
			close(dev_mem_fd);
			return ERROR_JTAG_INIT_FAILED;
		}
		rockchipgpio_chip_mmap_addr[i] = addr;

		uint32_t version = *reg_addr(i, ROCKCHIPGPIO_VERSION_ID);
		if (version != ROCKCHIPGPIO_VERSION_V2 && version != ROCKCHIPGPIO_VERSION_V2_1) {
			LOG_ERROR("GPIO%u at 0x%08" PRIx32 ": unsupported controller version 0x%08" PRIx32,
				i, rockchipgpio_chip_hw_addr[i], version);
			rockchipgpio_munmap();
			close(dev_mem_fd);
			return ERROR_JTAG_INIT_FAILED;
		}
		LOG_DEBUG("GPIO%u at 0x%08" PRIx32 ", version 0x%08" PRIx32, i, rockchipgpio_chip_hw_addr[i], version);
	}
	close(dev_mem_fd);

	/* The pins must already be muxed to GPIO (the reset default on RV1106 for
	 * pins that no device tree node claims). This driver does not touch the
	 * IOMUX registers.
	 */

	/* Initialize SRST first to avoid signal conflict in
	 * connect_assert_srst mode */
	initialize_gpio(ADAPTER_GPIO_IDX_SRST);

	if (transport_is_jtag()) {
		initialize_gpio(ADAPTER_GPIO_IDX_TDO);
		initialize_gpio(ADAPTER_GPIO_IDX_TDI);
		initialize_gpio(ADAPTER_GPIO_IDX_TMS);
		initialize_gpio(ADAPTER_GPIO_IDX_TCK);
		initialize_gpio(ADAPTER_GPIO_IDX_TRST);
	}

	if (transport_is_swd()) {
		/* swdio and its buffer should be initialized in the order that prevents
		 * two outputs from being connected together.
		 */
		if (adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO].init_state == ADAPTER_GPIO_INIT_STATE_INPUT) {
			initialize_gpio(ADAPTER_GPIO_IDX_SWDIO);
			initialize_gpio(ADAPTER_GPIO_IDX_SWDIO_DIR);
		} else {
			initialize_gpio(ADAPTER_GPIO_IDX_SWDIO_DIR);
			initialize_gpio(ADAPTER_GPIO_IDX_SWDIO);
		}

		initialize_gpio(ADAPTER_GPIO_IDX_SWCLK);
	}

	initialize_gpio(ADAPTER_GPIO_IDX_LED);

	return ERROR_OK;
}

static int rockchipgpio_quit(void)
{
	if (transport_is_jtag()) {
		restore_gpio(ADAPTER_GPIO_IDX_TDO);
		restore_gpio(ADAPTER_GPIO_IDX_TDI);
		restore_gpio(ADAPTER_GPIO_IDX_TMS);
		restore_gpio(ADAPTER_GPIO_IDX_TCK);
		restore_gpio(ADAPTER_GPIO_IDX_TRST);
	}

	if (transport_is_swd()) {
		/* Restore swdio/swdio_dir to their initial modes, even if that means
		 * connecting two outputs. Begin by making swdio an input so that the
		 * current and final states of swdio and swdio_dir do not have to be
		 * considered to calculate the safe restoration order.
		 */
		set_input(&adapter_gpio_config[ADAPTER_GPIO_IDX_SWDIO]);
		restore_gpio(ADAPTER_GPIO_IDX_SWDIO_DIR);
		restore_gpio(ADAPTER_GPIO_IDX_SWDIO);

		restore_gpio(ADAPTER_GPIO_IDX_SWCLK);
	}

	restore_gpio(ADAPTER_GPIO_IDX_SRST);
	restore_gpio(ADAPTER_GPIO_IDX_LED);

	rockchipgpio_munmap();

	return ERROR_OK;
}

struct adapter_driver rockchipgpio_adapter_driver = {
	.name = "rockchipgpio",
	.transport_ids = TRANSPORT_JTAG | TRANSPORT_SWD,
	.transport_preferred_id = TRANSPORT_SWD,
	.commands = rockchipgpio_command_handlers,

	.init = rockchipgpio_init,
	.quit = rockchipgpio_quit,
	.reset = rockchipgpio_reset,
	.convert_speed = rockchipgpio_convert_speed,
	.set_speed = rockchipgpio_set_speed,
	.get_real_speed = rockchipgpio_get_real_speed,

	.jtag_ops = &rockchipgpio_interface,
	.swd_ops = &bitbang_swd,
};
