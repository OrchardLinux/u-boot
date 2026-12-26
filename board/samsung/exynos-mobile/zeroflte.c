// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Galaxy S6 (zeroflte, Exynos 7420)
 *
 * Registers and sequences from uniLoader's board-zeroflte.c (David Wronek,
 * Ivaylo Ivanov) and the Galaxy S6 port in yaxiaiyuting/sad-linux
 * (loader/0001-uniloader-g9209-full.patch), run there on an SM-G9209.
 */

#include <stdio.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>

#include "zeroflte.h"

#define DECON_TRIGGER		0x139306b0UL	/* DECON_INT + HW_SW_TRIG_CONTROL */

#define CMU_PERIS_PCLK		0x10040900UL
#define WDT_WTCON		0x10020000UL
#define WDT_WTCLRINT		0x1002000cUL

/*
 * The Cortex-A57 cluster's debug block. Samsung's kernel wakes it before it
 * starts the first of those cores; without that, PSCI's CPU_ON hangs.
 */
#define PMU_ATLAS_DBG		0x105c2440UL
#define PMU_ATLAS_DBG_WAKEUP		GENMASK(17, 16)

#define GPD2_CON		0x134700e0UL
#define GPD2_DAT		0x134700e4UL
#define SDA			2
#define SCL			3
#define PIN_CON(pin)		(0xfU << ((pin) * 4))

#define MUIC_ID			0x00
#define MUIC_STATUS1		0x04
#define MUIC_STATUS1_ADC	GENMASK(4, 0)
#define MUIC_STATUS2		0x05
#define MUIC_STATUS2_VBUS	BIT(6)
#define MUIC_CONTROL1		0x0c
#define MUIC_CONTROL1_SWITCH	GENMASK(5, 0)
#define MUIC_CONTROL1_USB	0x09
#define MUIC_WRITE		0x4a
#define MUIC_READ		0x4b

void zeroflte_early_init(void)
{
	/* The panel has its own memory: refresh it from ours all the time. */
	writel(0x2058, DECON_TRIGGER);

	/* The firmware hands over a running watchdog. */
	setbits_le32(CMU_PERIS_PCLK, BIT(7));
	writel(0, WDT_WTCON);
	writel(1, WDT_WTCLRINT);

	setbits_le32(PMU_ATLAS_DBG, PMU_ATLAS_DBG_WAKEUP);
}

/* I2C by hand on HSI2C1's pins: drive low, or let the pull-ups drive high. */
static void line(unsigned int pin, bool high)
{
	clrsetbits_le32(GPD2_CON, PIN_CON(pin), (high ? 0 : 1) << (pin * 4));
	udelay(5);
}

static int clock_high(void)
{
	int i;

	line(SCL, true);
	for (i = 0; i < 1000; i++) {
		if (readl(GPD2_DAT) & BIT(SCL))
			return 0;
		udelay(1);
	}

	return -ETIMEDOUT;
}

static int start(void)
{
	line(SDA, true);
	if (clock_high())
		return -ETIMEDOUT;
	line(SDA, false);
	line(SCL, false);

	return 0;
}

static void stop(void)
{
	line(SCL, false);
	line(SDA, false);
	clock_high();
	line(SDA, true);
}

static int send(u8 value)
{
	bool nack;
	int bit;

	for (bit = 7; bit >= 0; bit--) {
		line(SDA, value & BIT(bit));
		if (clock_high())
			return -ETIMEDOUT;
		line(SCL, false);
	}
	line(SDA, true);
	if (clock_high())
		return -ETIMEDOUT;
	nack = readl(GPD2_DAT) & BIT(SDA);
	line(SCL, false);

	return nack ? -EREMOTEIO : 0;
}

static int muic_read(u8 reg, u8 *value)
{
	int bit, ret;

	ret = start() ?: send(MUIC_WRITE) ?: send(reg) ?:
	      start() ?: send(MUIC_READ);
	if (ret)
		goto out;

	*value = 0;
	line(SDA, true);
	for (bit = 0; bit < 8; bit++) {
		ret = clock_high();
		if (ret)
			goto out;
		*value = (*value << 1) | !!(readl(GPD2_DAT) & BIT(SDA));
		line(SCL, false);
	}
	/* One byte: no acknowledge, then the stop. */
	line(SDA, true);
	ret = clock_high();
	line(SCL, false);
out:
	stop();

	return ret;
}

static int muic_write(u8 reg, u8 value)
{
	int ret = start() ?: send(MUIC_WRITE) ?: send(reg) ?: send(value);

	stop();

	return ret;
}

/* Connect the port's data lines to the processor, for a plain USB cable. */
static int muic_to_usb(void)
{
	u8 id, status1, status2, control;
	int ret;

	ret = muic_read(MUIC_ID, &id) ?: muic_read(MUIC_STATUS1, &status1) ?:
	      muic_read(MUIC_STATUS2, &status2) ?:
	      muic_read(MUIC_CONTROL1, &control);
	if (ret)
		return ret;

	printf("MUIC:  id %02x status %02x %02x switch %02x\n", id, status1,
	       status2, control);

	if ((status1 & MUIC_STATUS1_ADC) != MUIC_STATUS1_ADC ||
	    !(status2 & MUIC_STATUS2_VBUS))
		return -ENOTCONN;
	if ((control & MUIC_CONTROL1_SWITCH) == MUIC_CONTROL1_USB)
		return 0;

	return muic_write(MUIC_CONTROL1,
			  (control & ~MUIC_CONTROL1_SWITCH) | MUIC_CONTROL1_USB);
}

void zeroflte_misc_init(void)
{
	u32 con = readl(GPD2_CON), dat = readl(GPD2_DAT);
	const u32 pins = PIN_CON(SDA) | PIN_CON(SCL);
	const u32 bits = BIT(SDA) | BIT(SCL);
	int ret = -EBUSY;

	clrbits_le32(GPD2_CON, pins);
	clrbits_le32(GPD2_DAT, bits);
	udelay(5);
	if ((readl(GPD2_DAT) & bits) == bits)
		ret = muic_to_usb();
	if (ret)
		printf("MUIC:  not switched to USB (%d)\n", ret);

	clrsetbits_le32(GPD2_DAT, bits, dat & bits);
	clrsetbits_le32(GPD2_CON, pins, con & pins);
}
