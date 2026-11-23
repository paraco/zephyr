/*
 * SPDX-FileCopyrightText: 2026 Seunghoon Park
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Rockchip RK3568/RK3566 OTP controller.
 *
 * The OTP clock gates and soft resets are in the CRU; their offsets and bits
 * are taken from the RK3568 TRM Part 1 (CRU_GATE_CON26, CRU_GATE_CON34,
 * CRU_SOFTRST_CON22, CRU_SOFTRST_CON28). Those registers are "hiword mask"
 * registers: the upper 16 bits select which of the lower 16 bits are written.
 */

#define DT_DRV_COMPAT rockchip_rk3568_otp

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/otp.h>
#include <zephyr/drivers/syscon.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(otp_rockchip_rk3568, CONFIG_OTP_LOG_LEVEL);

/* CRU registers; gate bit set = clock off, soft reset bit set = in reset */
#define RK_CRU_GATE26           0x0368
#define RK_CRU_GATE26_OTPC_BITS (BIT(11) | BIT(10) | BIT(9))
#define RK_CRU_GATE34           0x0388
#define RK_CRU_GATE34_PHY_BITS  BIT(13)
#define RK_CRU_RST22            0x0458
#define RK_CRU_RST22_OTPC_BITS  (BIT(14) | BIT(13) | BIT(12))
#define RK_CRU_RST28            0x0470
#define RK_CRU_RST28_PHY_BITS   (BIT(15) | BIT(14))

#define RK_HIWORD_ON(bits)  (((uint32_t)(bits) << 16) | (uint32_t)(bits))
#define RK_HIWORD_OFF(bits) ((uint32_t)(bits) << 16)

/* OTP controller registers */
#define RK_OTP_REG_SBPI_CTL    0x0020
#define RK_OTP_REG_SBPI_NCMD   0x0024
#define RK_OTP_REG_UMODE       0x0100
#define RK_OTP_REG_UADDR       0x0104
#define RK_OTP_REG_UGO         0x0108
#define RK_OTP_REG_UDATA_STAT  0x0120
#define RK_OTP_REG_UDATA       0x0124
#define RK_OTP_REG_IRQ_STAT    0x0304
#define RK_OTP_REG_SBPI_CMD(n) (0x1000 + 4 * (n))

/* Write-enable mask for the low half of a hiword register */
#define RK_OTP_HW_MASK(bits) ((uint32_t)(bits) << 16)

#define RK_OTP_IRQ_SBPI_DONE  BIT(1)
#define RK_OTP_IRQ_UDATA_DONE BIT(2)

#define RK_OTP_UMODE_ON   BIT(0)
#define RK_OTP_UGO_START  BIT(0)
#define RK_OTP_SBPI_START BIT(0)

/* SBPI_CTL: target address in bits 31:24 (write enable) and 15:8 (value) */
#define RK_OTP_SBPI_TARGET_MASK GENMASK(31, 24)
#define RK_OTP_SBPI_TARGET_POS  8
#define RK_OTP_SBPI_TARGET      0x02U

/* SBPI command bytes */
#define RK_OTP_SBPI_WRITE_REG 0xC0U
#define RK_OTP_SBPI_REG_ECC   0x3AU
#define RK_OTP_ECC_MODE_VAL   0x00U

/* Status bits of RK_OTP_REG_UDATA_STAT */
#define RK_OTP_STAT_ECC_BAD     0xC0U
#define RK_OTP_STAT_ECC_UNFIXED 0x20U

#define RK_OTP_WAIT_US      10000
#define RK_OTP_WAIT_STEP_US 10
#define RK_OTP_SETTLE_US    5

/* The OTP is read in 16-bit words; the first 0x80 bytes are readable */
#define RK_OTP_WORD_SIZE 2U
#define RK_OTP_SIZE      0x80U

struct rk_otp_config {
	DEVICE_MMIO_ROM;
	const struct device *cru;
	size_t size;
};

struct rk_otp_data {
	DEVICE_MMIO_RAM;
	struct k_mutex lock;
};

/* Write one hiword CRU register; "set" selects the bits' value */
static int rk_cru_update(const struct device *cru, uint32_t reg, uint32_t bits, bool set)
{
	return syscon_write_reg(cru, reg, set ? RK_HIWORD_ON(bits) : RK_HIWORD_OFF(bits));
}

static int rk_otp_clocks(const struct device *cru, bool run)
{
	int ret;

	ret = rk_cru_update(cru, RK_CRU_GATE26, RK_CRU_GATE26_OTPC_BITS, !run);
	if (ret < 0) {
		return ret;
	}

	return rk_cru_update(cru, RK_CRU_GATE34, RK_CRU_GATE34_PHY_BITS, !run);
}

static int rk_otp_reset(const struct device *cru)
{
	static const struct {
		uint32_t reg;
		uint32_t bits;
	} lines[] = {
		{RK_CRU_RST22, RK_CRU_RST22_OTPC_BITS},
		{RK_CRU_RST28, RK_CRU_RST28_PHY_BITS},
	};
	int ret;

	for (int assert_line = 1; assert_line >= 0; assert_line--) {
		for (size_t i = 0; i < ARRAY_SIZE(lines); i++) {
			ret = rk_cru_update(cru, lines[i].reg, lines[i].bits, assert_line);
			if (ret < 0) {
				return ret;
			}
		}
		k_busy_wait(RK_OTP_SETTLE_US);
	}

	return 0;
}

/* Wait for a completion bit in the status register, then acknowledge it */
static int rk_otp_wait_irq(mm_reg_t base, uint32_t bit)
{
	if (!WAIT_FOR((sys_read32(base + RK_OTP_REG_IRQ_STAT) & bit) != 0U, RK_OTP_WAIT_US,
		      k_busy_wait(RK_OTP_WAIT_STEP_US))) {
		return -ETIMEDOUT;
	}

	sys_write32(bit, base + RK_OTP_REG_IRQ_STAT);

	return 0;
}

/* Send a command sequence to the OTP macro over its serial command bus */
static int rk_otp_sbpi_send(mm_reg_t base, uint8_t target, const uint32_t *cmds, size_t n)
{
	sys_write32(RK_OTP_SBPI_TARGET_MASK | (target << RK_OTP_SBPI_TARGET_POS),
		    base + RK_OTP_REG_SBPI_CTL);
	sys_write32(RK_OTP_HW_MASK(GENMASK(15, 0)) | (n - 1U), base + RK_OTP_REG_SBPI_NCMD);

	for (size_t i = 0; i < n; i++) {
		sys_write32(cmds[i], base + RK_OTP_REG_SBPI_CMD(i));
	}

	sys_write32(RK_OTP_HW_MASK(RK_OTP_SBPI_START) | RK_OTP_SBPI_START,
		    base + RK_OTP_REG_SBPI_CTL);

	return rk_otp_wait_irq(base, RK_OTP_IRQ_SBPI_DONE);
}

static int rk_otp_sbpi_set_ecc_mode(mm_reg_t base)
{
	const uint32_t cmds[] = {
		RK_OTP_SBPI_WRITE_REG | RK_OTP_SBPI_REG_ECC,
		RK_OTP_ECC_MODE_VAL,
	};

	return rk_otp_sbpi_send(base, RK_OTP_SBPI_TARGET, cmds, ARRAY_SIZE(cmds));
}

/* Read one 16-bit word at word address "waddr" */
static int rk_otp_read_word(mm_reg_t base, uint32_t waddr, uint16_t *word)
{
	uint32_t stat;
	int ret;

	sys_write32(RK_OTP_HW_MASK(GENMASK(15, 0)) | waddr, base + RK_OTP_REG_UADDR);
	sys_write32(RK_OTP_HW_MASK(RK_OTP_UGO_START) | RK_OTP_UGO_START, base + RK_OTP_REG_UGO);

	ret = rk_otp_wait_irq(base, RK_OTP_IRQ_UDATA_DONE);
	if (ret < 0) {
		return ret;
	}

	stat = sys_read32(base + RK_OTP_REG_UDATA_STAT);
	if ((stat & RK_OTP_STAT_ECC_BAD) == RK_OTP_STAT_ECC_BAD ||
	    (stat & RK_OTP_STAT_ECC_UNFIXED) != 0U) {
		LOG_ERR("OTP word %u: ECC error (status 0x%08x)", waddr, stat);
		return -EIO;
	}

	*word = (uint16_t)(sys_read32(base + RK_OTP_REG_UDATA) & 0xffffU);

	return 0;
}

/* Read the 16-bit words covering words "first" to "last" (inclusive) into "words" */
static int rk_otp_read_words(mm_reg_t base, uint32_t first, uint32_t last, uint16_t *words)
{
	int ret = 0;

	sys_write32(RK_OTP_HW_MASK(RK_OTP_UMODE_ON) | RK_OTP_UMODE_ON, base + RK_OTP_REG_UMODE);
	k_busy_wait(RK_OTP_SETTLE_US);

	for (uint32_t w = first; w <= last; w++) {
		ret = rk_otp_read_word(base, w, &words[w - first]);
		if (ret < 0) {
			break;
		}
	}

	sys_write32(RK_OTP_HW_MASK(RK_OTP_UMODE_ON), base + RK_OTP_REG_UMODE);

	return ret;
}

static int rk_otp_read(const struct device *dev, off_t offset, void *buf, size_t size)
{
	const struct rk_otp_config *config = dev->config;
	struct rk_otp_data *data = dev->data;
	mm_reg_t base = DEVICE_MMIO_GET(dev);
	uint8_t *out = buf;
	uint16_t words[RK_OTP_SIZE / RK_OTP_WORD_SIZE];
	uint32_t first;
	uint32_t last;
	int ret;

	if (buf == NULL || offset < 0 || (size_t)offset > config->size ||
	    size > config->size - (size_t)offset) {
		return -EINVAL;
	}

	if (size == 0U) {
		return 0;
	}

	first = (uint32_t)offset / RK_OTP_WORD_SIZE;
	last = ((uint32_t)offset + size - 1U) / RK_OTP_WORD_SIZE;

	/* One read at a time: the controller has a single command and data window. */
	ret = k_mutex_lock(&data->lock, K_FOREVER);
	if (ret != 0) {
		return ret;
	}

	/*
	 * The clocks are only running while a read is in progress. They are
	 * closed again afterwards, whether or not the read worked.
	 */
	ret = rk_otp_clocks(config->cru, true);
	if (ret == 0) {
		ret = rk_otp_reset(config->cru);
	}
	if (ret == 0) {
		ret = rk_otp_sbpi_set_ecc_mode(base);
	}
	if (ret == 0) {
		ret = rk_otp_read_words(base, first, last, words);
	}

	(void)rk_otp_clocks(config->cru, false);

	(void)k_mutex_unlock(&data->lock);

	if (ret < 0) {
		LOG_ERR("Failed to read OTP (%d)", ret);
		return ret;
	}

	/* Words are little endian; skip the leading byte of an odd offset */
	for (size_t i = 0; i < size; i++) {
		size_t pos = (size_t)offset + i;
		uint16_t w = words[pos / RK_OTP_WORD_SIZE - first];

		out[i] = (uint8_t)(w >> (8U * (pos % RK_OTP_WORD_SIZE)));
	}

	return 0;
}

static int rk_otp_init(const struct device *dev)
{
	const struct rk_otp_config *config = dev->config;
	struct rk_otp_data *data = dev->data;
	int ret;

	if (!device_is_ready(config->cru)) {
		return -ENODEV;
	}

	ret = k_mutex_init(&data->lock);
	if (ret != 0) {
		return ret;
	}

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);

	return 0;
}

static DEVICE_API(otp, rk_otp_api) = {
	.read = rk_otp_read,
};

#define RK_OTP_INIT(n)                                                                             \
	static const struct rk_otp_config rk_otp_config_##n = {                                    \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.cru = DEVICE_DT_GET(DT_INST_PHANDLE(n, rockchip_cru)),                            \
		.size = RK_OTP_SIZE,                                                               \
	};                                                                                         \
                                                                                                   \
	static struct rk_otp_data rk_otp_data_##n;                                                 \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, rk_otp_init, NULL, &rk_otp_data_##n, &rk_otp_config_##n,          \
			      POST_KERNEL, CONFIG_OTP_INIT_PRIORITY, &rk_otp_api);

DT_INST_FOREACH_STATUS_OKAY(RK_OTP_INIT)
