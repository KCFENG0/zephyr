/*
 * Copyright (c) 2020 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nuvoton_npcm4xx_i2c

#include <drivers/clock_control.h>
#include <dt-bindings/i2c/i2c.h>
#include <drivers/i2c.h>
#include "drivers/i2c_npcm4xx.h"
#include <soc.h>

#include <logging/log.h>
LOG_MODULE_REGISTER(i2c_npcm4xx, LOG_LEVEL_ERR);

/* Configure TX and RX buffer size for I2C DMA
 * This setting applies to all (12c1a, 12c1b, 12c2a ...)
 */
#define CONFIG_I2C_MAX_TX_SIZE 256
#define CONFIG_I2C_MAX_RX_SIZE 256

/* Default maximum time we allow for an I2C transfer (unit:ms) */
#define I2C_TRANS_TIMEOUT K_MSEC(500)

/* Default max waiting time for i2c ready (unit:ms) */
#define I2C_WAITING_TIME K_MSEC(1000)

/* Default expecting time for bus to be free (unit:us) */
#define I2C_WAITING_FREE_TIME 100

/* Hardware Timeout configuration (unit:ms) */
#define CONFIG_MASTER_HW_TIMEOUT_EN 'N'
#define CONFIG_MASTER_HW_TIMEOUT_CLK_LOW_TIME 25
#define CONFIG_MASTER_HW_TIMEOUT_CLK_CYCLE_TIME 50

#define CONFIG_SLAVE_HW_TIMEOUT_EN 'N'
#define CONFIG_SLAVE_HW_TIMEOUT_CLK_LOW_TIME 25
#define CONFIG_SLAVE_HW_TIMEOUT_CLK_CYCLE_TIME 50

/* Data abort timeout */
#define ABORT_TIMEOUT 10000
#define I2C_SLAVE_NUM 10

#define I2C_RECOVER_BUS_DELAY_US 5

/* multi-master: longest wait for another controller to release the bus (SMBus tTIMEOUT max) */
#define I2C_BUS_FREE_TIMEOUT_MS 35
/* SMBus tHIGH max: SCL and SDA high for longer than this means the bus is idle */
#define I2C_BUS_IDLE_TIME_US 50
#define I2C_BUS_IDLE_POLL_US 5

#define I2C_NPCM4XX_SMBUS_BLOCK_MAX 32

/* I2C operation state */
enum i2c_npcm4xx_oper_state {
	I2C_NPCM4XX_OPER_STA_IDLE,
	I2C_NPCM4XX_OPER_STA_START,
	I2C_NPCM4XX_OPER_STA_WRITE,
	I2C_NPCM4XX_OPER_STA_READ,
	I2C_NPCM4XX_OPER_STA_QUICK,
};

enum i2c_npcm4xx_slave_addrno {
    I2C_SLAVE_ADDR_1,
    I2C_SLAVE_ADDR_2,
    I2C_SLAVE_ADDR_3,
    I2C_SLAVE_ADDR_4,
    I2C_SLAVE_ADDR_5,
    I2C_SLAVE_ADDR_6,
    I2C_SLAVE_ADDR_7,
    I2C_SLAVE_ADDR_8,
    I2C_SLAVE_ADDR_9,
    I2C_SLAVE_ADDR_10,
};

/* Device configuration */
struct i2c_npcm4xx_config {
	uintptr_t base;                 /* i2c controller base address */
	struct npcm4xx_clk_cfg clk_cfg; /* clock configuration */
	uint32_t default_bitrate;
	uint8_t irq;                    /* i2c controller irq */
	uint32_t wait_free_time;
	uint32_t scllt;
	uint32_t sclht;
	uint8_t multi_master;
};

/*rx_buf and tx_buf address must 4-align for DMA */
#pragma pack(4)
struct i2c_npcm4xx_data {
	struct k_sem lock_sem;  /* mutex of i2c controller */
	struct k_sem sync_sem;  /* semaphore used for synchronization */
	enum i2c_npcm4xx_oper_state master_oper_state;
	enum i2c_npcm4xx_oper_state slave_oper_state;
	uint32_t bitrate;
	uint32_t source_clk;
	uint16_t rx_cnt;
	uint16_t tx_cnt;
	uint8_t dev_addr; /* device address (8 bits) */
	uint8_t rx_buf[CONFIG_I2C_MAX_TX_SIZE];
	uint8_t tx_buf[CONFIG_I2C_MAX_RX_SIZE];
	uint8_t *rx_msg_buf;
	bool rx_recv_len; /* read msg starts with a byte count */
	bool rx_len_known; /* the SMBus block byte count has been read and validated */
	uint16_t rx_cap; /* capacity of the caller's buffer when rx_recv_len */
	int err_code;
	bool lost_bus; /* the pending master transfer lost arbitration */
	struct i2c_slave_config *slave_cfg[I2C_SLAVE_NUM];
	uint8_t value[I2C_SLAVE_NUM];
	enum i2c_npcm4xx_slave_addrno match_addr_no;
};
#pragma pack()


/* Driver convenience defines */
#define I2C_DRV_CONFIG(dev) ((const struct i2c_npcm4xx_config *)(dev)->config)

#define I2C_DRV_DATA(dev) ((struct i2c_npcm4xx_data *)(dev)->data)

#define I2C_INSTANCE(dev) (struct i2c_reg *)(I2C_DRV_CONFIG(dev)->base)


/* This macro should be set only when in Master mode or when requesting Master mode.
 * Set START bit to CTL1 register of I2C module, but exclude STOP bit, ACK bit.
 */
static inline void i2c_npcm4xx_start(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = (inst->SMBnCTL1 & ~0x13) | BIT(NPCM4XX_SMBnCTL1_START);
}

static inline void i2c_npcm4xx_stop(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	(inst)->SMBnCTL1 = ((inst)->SMBnCTL1 & ~0x13) | BIT(NPCM4XX_SMBnCTL1_STOP);
}

static inline void i2c_npcm4xx_enable_stall(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = (inst->SMBnCTL1 & ~0x13) | BIT(NPCM4XX_SMBnCTL1_STASTRE);
}

static inline void i2c_npcm4xx_disable_stall(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = inst->SMBnCTL1 & ~(0x13 | BIT(NPCM4XX_SMBnCTL1_STASTRE));
}

static inline void i2c_npcm4xx_nack(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->SMBnCTL1 = (inst->SMBnCTL1 & ~0x13) | BIT(NPCM4XX_SMBnCTL1_ACK);
}

static void i2c_npcm4xx_start_DMA(const struct device *dev,
				  uint32_t addr, uint16_t len)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	/* address */
	inst->DMA_ADDR1 = (uint8_t)((addr) >> 0);
	inst->DMA_ADDR2 = (uint8_t)((addr) >> 8);
	inst->DMA_ADDR3 = (uint8_t)((addr) >> 16);
	inst->DMA_ADDR4 = (uint8_t)((addr) >> 24);

	/* length */
	inst->DATA_LEN1 = (uint8_t)((len) >> 0);
	inst->DATA_LEN2 = (uint8_t)((len) >> 8);

	/* clear interrupt bit */
	inst->DMA_CTRL = BIT(NPCM4XX_DMA_CTRL_DMA_INT_CLR);

	/* Set DMA enable */
	inst->DMA_CTRL = BIT(NPCM4XX_DMA_CTRL_DMA_EN);
}

/* return Negative Acknowledge when DMA received last byte. */
static void i2c_npcm4xx_DMA_lastbyte(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	inst->DMA_CTRL = (inst->DMA_CTRL & ~BIT(NPCM4XX_DMA_CTRL_DMA_INT_CLR)) |
			 BIT(NPCM4XX_DMA_CTRL_LAST_PEC);
}

static uint16_t i2c_npcm4xx_get_dma_cnt(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	return (uint16_t)(((uint16_t)(inst->DATA_CNT1) << 8) + (uint16_t)(inst->DATA_CNT2));

}

void Set_Cumulative_ClockLow_Timeout(const struct device *dev, uint8_t interval_ms)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	uint8_t div;

	div = data->source_clk / 1000 / 1000;
	div = div - 1;
	if ((div < 0x03) || (div > 0x3F)) {
		return;
	}
	inst->SMBnCTL2 |= BIT(NPCM4XX_SMBnCTL2_ENABLE);
	inst->TIMEOUT_EN = (div << NPCM4XX_TIMEOUT_EN_TO_CKDIV);
	inst->TIMEOUT_ST |= BIT(NPCM4XX_TIMEOUT_ST_T_OUTST1_EN);
	inst->TIMEOUT_ST = BIT(NPCM4XX_TIMEOUT_ST_T_OUTST1);
	inst->TIMEOUT_CTL2 = interval_ms;
}

void Set_Cumulative_ClockCycle_Timeout(const struct device *dev, uint8_t interval_ms)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	uint8_t div;

	div = data->source_clk / 1000 / 1000;
	div = div - 1;
	if ((div < 0x03) || (div > 0x3F)) {
		return;
	}
	inst->SMBnCTL2 |= BIT(NPCM4XX_SMBnCTL2_ENABLE);
	inst->TIMEOUT_EN = (div << NPCM4XX_TIMEOUT_EN_TO_CKDIV);
	inst->TIMEOUT_ST |= BIT(NPCM4XX_TIMEOUT_ST_T_OUTST2_EN);
	inst->TIMEOUT_ST = BIT(NPCM4XX_TIMEOUT_ST_T_OUTST2);
	inst->TIMEOUT_CTL1 = interval_ms;
}

static void i2c_npcm4xx_reset_module(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	uint32_t ctl1_tmp;
	uint32_t timeout_en_tmp;

	ctl1_tmp = inst->SMBnCTL1;
	timeout_en_tmp = inst->TIMEOUT_EN;

	/* Disable and then Enable I2C module */
	inst->SMBnCTL2 &= ~BIT(NPCM4XX_SMBnCTL2_ENABLE);
	inst->SMBnCTL2 |= BIT(NPCM4XX_SMBnCTL2_ENABLE);

	inst->SMBnCTL1 = (ctl1_tmp & (BIT(NPCM4XX_SMBnCTL1_INTEN) | BIT(NPCM4XX_SMBnCTL1_EOBINTE) |
				      BIT(NPCM4XX_SMBnCTL1_GCMEN) | BIT(NPCM4XX_SMBnCTL1_NMINTE)));
	inst->TIMEOUT_EN = timeout_en_tmp;

	data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
}

static void i2c_npcm4xx_abort_data(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	uint16_t timeout = ABORT_TIMEOUT;

	/* Generate a STOP condition */
	i2c_npcm4xx_stop(dev);

	/* Clear NEGACK, STASTR and BER bits */
	inst->SMBnST = (BIT(NPCM4XX_SMBnST_STASTR) |
			BIT(NPCM4XX_SMBnST_NEGACK) |
			BIT(NPCM4XX_SMBnST_BER));

	/* Wait till STOP condition is generated */
	while (--timeout) {
		if ((inst->SMBnCTL1 & BIT(NPCM4XX_SMBnCTL1_STOP)) == 0x00) {
			break;
		}
	}

	/* Clear BB (BUS BUSY) bit */
	inst->SMBnCST = BIT(NPCM4XX_SMBnCST_BB);
}

static uint16_t i2c_npcm4xx_get_DMA_cnt(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	return (uint16_t)(((uint16_t)(inst->DATA_CNT1) << 8) + (uint16_t)(inst->DATA_CNT2));
}

static void i2c_npcm4xx_set_baudrate(const struct device *dev, uint32_t bus_freq)
{
	uint32_t reg_tmp;
	const struct i2c_npcm4xx_config *const config = I2C_DRV_CONFIG(dev);
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	const struct device *const clk_dev = device_get_binding(NPCM4XX_CLK_CTRL_NAME);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);

	if (clock_control_get_rate(clk_dev, (clock_control_subsys_t *)&config->clk_cfg,
				   &data->source_clk) != 0) {
		LOG_ERR("Get %s clock source.", dev->name);
	}

	LOG_DBG("i2c clock source: %d", data->source_clk);

	reg_tmp = (data->source_clk) / (bus_freq * 4);

	if (bus_freq < 400000) {
		if (reg_tmp < 8) {
			reg_tmp = 8;
		} else if (reg_tmp > 511) {
			reg_tmp = 511;
		}

		/* Disable fast mode and fast mode plus */
		inst->SMBnCTL3 &= ~BIT(NPCM4XX_SMBnCTL3_400K_MODE);
		SET_FIELD(inst->SMBnCTL2, NPCM4XX_SMBnCTL2_SCLFRQ60_FIELD, reg_tmp & 0x7f);
		SET_FIELD(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SCLFRQ87_FIELD, reg_tmp >> 7);

		/* Set HLDT (48MHz, HLDT = 17, Hold Time = 360ns) */
		if (data->source_clk >= 40000000) {
			inst->SMBnCTL4 = 17;
		} else if (data->source_clk >= 20000000) {
			inst->SMBnCTL4 = 9;
		} else {
			inst->SMBnCTL4 = 7;
		}
	} else {
		if (reg_tmp < 5) {
			reg_tmp = 5;
		} else if (reg_tmp > 255) {
			reg_tmp = 255;
		}

		/* Enable fast mode and fast mode plus */
		inst->SMBnCTL3 |= BIT(NPCM4XX_SMBnCTL3_400K_MODE);
		SET_FIELD(inst->SMBnCTL2, NPCM4XX_SMBnCTL2_SCLFRQ60_FIELD, 0);
		SET_FIELD(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SCLFRQ87_FIELD, 0);
		if ( (config->scllt == 0) || (config->sclht == 0) ) {
			inst->SMBnSCLHT = reg_tmp - 3;
			inst->SMBnSCLLT = reg_tmp - 1;
		} else {
			inst->SMBnSCLHT = config->sclht;
			inst->SMBnSCLLT = config->scllt;
		}

		/* Set HLDT (48MHz, HLDT = 17, Hold Time = 360ns) */
		if (data->source_clk >= 40000000) {
			inst->SMBnCTL4 = 17;
		} else if (data->source_clk >= 20000000) {
			inst->SMBnCTL4 = 9;
		} else {
			inst->SMBnCTL4 = 7;
		}
	}
}

static void i2c_npcm4xx_notify(const struct device *dev, int error)
{
#if (CONFIG_MASTER_HW_TIMEOUT_EN == 'Y')
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
#endif
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);

#if (CONFIG_MASTER_HW_TIMEOUT_EN == 'Y')
	/* Disable HW Timeout */
	inst->TIMEOUT_EN &= ~BIT(NPCM4XX_TIMEOUT_EN_TIMEOUT_EN);
#endif

	data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
	data->err_code = error;

	k_sem_give(&data->sync_sem);
}

static int i2c_npcm4xx_wait_completion(const struct device *dev)
{
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	int ret;

	ret = k_sem_take(&data->sync_sem, I2C_TRANS_TIMEOUT);
	if (ret != 0) {
		i2c_npcm4xx_reset_module(dev);
		data->err_code = -ETIMEDOUT;
	}

	return data->err_code;
}

/* NPCX specific I2C controller functions */
static int i2c_npcm4xx_mutex_lock(const struct device *dev, k_timeout_t timeout)
{
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);

	return k_sem_take(&data->lock_sem, timeout);
}

static void i2c_npcm4xx_mutex_unlock(const struct device *dev)
{
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);

	k_sem_give(&data->lock_sem);
}

bool is_i2c_npcm_device_master_status_idle(const struct device *dev)
{
	if (dev == NULL) {
		LOG_ERR("%s dev null", __func__);
		return false;
	}

	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);

	return (data->master_oper_state == I2C_NPCM4XX_OPER_STA_IDLE);
}

int i2c_npcm_device_disable(const struct device *dev)
{
	int loop, loop_limit = 30;

	if (dev == NULL) {
		LOG_ERR("%s dev null", __func__);
		return -EBUSY;
	}

	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	if (i2c_npcm4xx_mutex_lock(dev, I2C_WAITING_TIME) != 0) {
		LOG_ERR("%s unable to lock", __func__);
		return -EBUSY;
	}

	for (loop = 0; loop < loop_limit; loop ++) {
		if (data->master_oper_state != I2C_NPCM4XX_OPER_STA_IDLE) {
			k_busy_wait(1000);
		} else {
			inst->SMBnCTL2 &= ~BIT(NPCM4XX_SMBnCTL2_ENABLE);
			break;
		}
	}

	if (loop >= loop_limit) {
		LOG_ERR("%s dev still busy!", __func__);
		i2c_npcm4xx_mutex_unlock(dev);
		return -EBUSY;
	}

	i2c_npcm4xx_mutex_unlock(dev);

	return 0;
}

static void i2c_conf_slave(const struct device *dev, int index, uint8_t value)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	switch (index) {
		case 0:
			inst->SMBnADDR1 = value;
			break;
		case 1:
			inst->SMBnADDR2 = value;
			break;
		case 2:
			inst->SMBnADDR3 = value;
			break;
		case 3:
			inst->SMBnADDR4 = value;
			break;
		case 4:
			inst->SMBnADDR5 = value;
			break;
		case 5:
			inst->SMBnADDR6 = value;
			break;
		case 6:
			inst->SMBnADDR7 = value;
			break;
		case 7:
			inst->SMBnADDR8 = value;
			break;
		case 8:
			inst->SMBnADDR9 = value;
			break;
		case 9:
			inst->SMBnADDR10 = value;
			break;
	}
}



static void i2c_npcm4xx_slave_stop(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	struct i2c_slave_config *cfg = data->slave_cfg[data->match_addr_no];
	const struct i2c_slave_callbacks *slave_cb = cfg ? cfg->callbacks : NULL;
	uint16_t len;

	if (!slave_cb) {
		data->slave_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
	} else if (data->slave_oper_state == I2C_NPCM4XX_OPER_STA_READ) {
		len = 0;
		while (len < i2c_npcm4xx_get_dma_cnt(dev)) {
			slave_cb->write_received(cfg, data->rx_buf[len]);
			len++;
		}
	}
	if (data->slave_oper_state != I2C_NPCM4XX_OPER_STA_IDLE) {
		slave_cb->stop(cfg);
	}
	data->slave_oper_state = I2C_NPCM4XX_OPER_STA_START;
	/* clear STOP flag */
	inst->SMBnST = BIT(NPCM4XX_SMBnST_SLVSTP);
}

static void i2c_npcm4xx_master_isr(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);

	/* --------------------------------------------- */
	/* Timeout occurred                              */
	/* --------------------------------------------- */
#if (CONFIG_MASTER_HW_TIMEOUT_EN == 'Y')
	if (inst->TIMEOUT_ST & BIT(NPCM4XX_TIMEOUT_ST_T_OUTST1)) {
		/* clear timeout flag */
		inst->TIMEOUT_ST = BIT(NPCM4XX_TIMEOUT_ST_T_OUTST1);
		i2c_npcm4xx_reset_module(dev);
		i2c_npcm4xx_notify(dev, -ETIMEDOUT);
	}
	if (inst->TIMEOUT_ST & BIT(NPCM4XX_TIMEOUT_ST_T_OUTST2)) {
		/* clear timeout flag */
		inst->TIMEOUT_ST = BIT(NPCM4XX_TIMEOUT_ST_T_OUTST2);
		i2c_npcm4xx_reset_module(dev);
		i2c_npcm4xx_notify(dev, -ETIMEDOUT);
	}
#endif

	/* --------------------------------------------- */
	/* NACK occurred                                 */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_NEGACK)) {
		i2c_npcm4xx_abort_data(dev);
		/* Clear DMA flag */
		inst->DMA_CTRL = BIT(NPCM4XX_DMA_CTRL_DMA_INT_CLR);
		data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
		i2c_npcm4xx_notify(dev, -ENXIO);
	}

	/* --------------------------------------------- */
	/* BUS ERROR occurred                            */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_BER)) {
		i2c_npcm4xx_abort_data(dev);
		data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
		i2c_npcm4xx_reset_module(dev);
		i2c_npcm4xx_notify(dev, -EAGAIN);
	}

	/* --------------------------------------------- */
	/* SDA status is set - transmit or receive       */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_SDAST)) {
		if (data->master_oper_state == I2C_NPCM4XX_OPER_STA_START) {
			if (data->tx_cnt == 0 && data->rx_cnt == 0) {
				/* Quick command (SMBUS protocol) */
				data->master_oper_state = I2C_NPCM4XX_OPER_STA_QUICK;
				i2c_npcm4xx_enable_stall(dev);
				/* quick read or quick write is determined by address */
				inst->SMBnSDA = data->dev_addr;
			} else if (data->tx_cnt == 0 && data->rx_cnt > 0) {
				/* receive mode */
				data->master_oper_state = I2C_NPCM4XX_OPER_STA_READ;
				i2c_npcm4xx_enable_stall(dev);
				/* send read address */
				inst->SMBnSDA = data->dev_addr | 0x1;
			} else if (data->tx_cnt > 0) {
				/* transmit mode */
				data->master_oper_state = I2C_NPCM4XX_OPER_STA_WRITE;
				/* send write address */
				inst->SMBnSDA = data->dev_addr & 0xFE;
			}
		} else if (data->master_oper_state == I2C_NPCM4XX_OPER_STA_WRITE) {
			/* Set DMA register to send data */
			i2c_npcm4xx_start_DMA(dev, (uint32_t)data->tx_buf, data->tx_cnt);
		} else if (data->master_oper_state == I2C_NPCM4XX_OPER_STA_READ &&
			   data->rx_recv_len && !data->rx_len_known) {
			/* SMBus block read: the byte-count byte has arrived in
			 * single-byte (non-DMA) mode. Clamp it to the SMBus max
			 * and the caller's buffer capacity, then arm DMA for the
			 * data phase.
			 */
			uint8_t count = inst->SMBnSDA;

			if (count < 1) {
				count = 1;
			}
			if (count > I2C_NPCM4XX_SMBUS_BLOCK_MAX) {
				count = I2C_NPCM4XX_SMBUS_BLOCK_MAX;
			}
			if ((uint16_t)count + 1 > data->rx_cap) {
				count = (uint8_t)(data->rx_cap - 1);
			}

			data->rx_buf[0] = count;
			data->rx_len_known = true;
			data->rx_cnt = 1 + count;
			i2c_npcm4xx_DMA_lastbyte(dev);
			i2c_npcm4xx_start_DMA(dev, (uint32_t)(data->rx_buf + 1), count);
		} else {
			/* Error */
		}
	}

	/* --------------------------------------------- */
	/* stall occurred                                */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_STASTR)) {
		if (data->master_oper_state == I2C_NPCM4XX_OPER_STA_READ) {
			if (data->rx_recv_len && !data->rx_len_known) {
				/* SMBus block read: the byte count is not yet
				 * known, so it must be received in single-byte
				 * mode (the NPCM4XX DMA engine only supports one
				 * DMA_EN per START condition). SDAST will fire
				 * once that byte arrives; DMA is armed afterwards
				 * for the data phase.
				 */
			} else {
				/* Set DMA register to read data */
				i2c_npcm4xx_DMA_lastbyte(dev);
				i2c_npcm4xx_start_DMA(dev, (uint32_t)data->rx_buf, data->rx_cnt);
			}
		} else if (data->master_oper_state == I2C_NPCM4XX_OPER_STA_QUICK) {
			i2c_npcm4xx_stop(dev);
			data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
			i2c_npcm4xx_notify(dev, 0);
		} else {
			/* error */
		}

		i2c_npcm4xx_disable_stall(dev);
		/* clear STASTR flag */
		inst->SMBnST = BIT(NPCM4XX_SMBnST_STASTR);
	}

	/* --------------------------------------------- */
	/* DMA IRQ occurred                              */
	/* --------------------------------------------- */
	if (inst->DMA_CTRL & BIT(NPCM4XX_DMA_CTRL_DMA_IRQ)) {
		if (data->master_oper_state == I2C_NPCM4XX_OPER_STA_WRITE) {
			/* Transmit mode */
			if (data->rx_cnt == 0) {
				/* no need to receive data */
				int i;
				data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
				i2c_npcm4xx_notify(dev, 0);
				i2c_npcm4xx_stop(dev);
				/* restore slave addr setting */
				for (i = 0; i < I2C_SLAVE_NUM; i++) {
					i2c_conf_slave(dev, i, data->value[i]);
				}
			} else {
				data->master_oper_state = I2C_NPCM4XX_OPER_STA_READ;
				i2c_npcm4xx_enable_stall(dev);
				i2c_npcm4xx_start(dev);
				inst->SMBnSDA = (data->dev_addr | 0x1);
			}
		} else {
			/* received mode */
			int i;
			i2c_npcm4xx_stop(dev);
			data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
			if (!data->rx_recv_len) {
				data->rx_cnt = i2c_npcm4xx_get_DMA_cnt(dev);
			}
			i2c_npcm4xx_notify(dev, 0);
		}
		/* Clear DMA flag */
		inst->DMA_CTRL = BIT(NPCM4XX_DMA_CTRL_DMA_INT_CLR);
	}
}

static void i2c_npcm4xx_slave_isr(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	uint16_t len;
	uint8_t overflow_data;


#if (CONFIG_SLAVE_HW_TIMEOUT_EN == 'Y')
	/* --------------------------------------------- */
	/* Timeout occurred                              */
	/* --------------------------------------------- */
	if (inst->TIMEOUT_ST & BIT(NPCM4XX_TIMEOUT_ST_T_OUTST1)) {
		LOG_ERR("slave: HW timeout");
		data->slave_oper_state = I2C_NPCM4XX_OPER_STA_START;
		inst->TIMEOUT_ST = BIT(NPCM4XX_TIMEOUT_ST_T_OUTST1);
		i2c_npcm4xx_reset_module(dev);
	}
	if (inst->TIMEOUT_ST & BIT(NPCM4XX_TIMEOUT_ST_T_OUTST2)) {
		LOG_ERR("slave: HW timeout");
		data->slave_oper_state = I2C_NPCM4XX_OPER_STA_START;
		inst->TIMEOUT_ST = BIT(NPCM4XX_TIMEOUT_ST_T_OUTST2);
		i2c_npcm4xx_reset_module(dev);
	}
#endif

	/* --------------------------------------------- */
	/* NACK occurred                                 */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_NEGACK)) {
		inst->SMBnST = BIT(NPCM4XX_SMBnST_NEGACK);
	}

	/* --------------------------------------------- */
	/* BUS ERROR occurred                            */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_BER)) {
		if (data->slave_oper_state != I2C_NPCM4XX_OPER_STA_QUICK) {
			LOG_ERR("slave: bus error");
		}
		data->slave_oper_state = I2C_NPCM4XX_OPER_STA_START;
		/* clear BER */
		inst->SMBnST = BIT(NPCM4XX_SMBnST_BER);
		i2c_npcm4xx_reset_module(dev);
	}

	/* --------------------------------------------- */
	/* DMA IRQ occurred                              */
	/* --------------------------------------------- */
	if (inst->DMA_CTRL & BIT(NPCM4XX_DMA_CTRL_DMA_IRQ)) {
		if (data->slave_oper_state == I2C_NPCM4XX_OPER_STA_READ) {
			/* if DMA overflow, send NACK to Master, and next IRQ is SDAST alert */
			i2c_npcm4xx_nack(dev);
		}
		/* clear DMA flag */
		inst->DMA_CTRL = BIT(NPCM4XX_DMA_CTRL_DMA_INT_CLR);
	}

	/* --------------------------------------------- */
	/* Address match occurred                        */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_NMATCH)) {
		uint8_t i = 0;
		const struct i2c_slave_callbacks *slave_cb;

		if (inst->SMBnCST2 & BIT(NPCM4XX_SMBnCST2_MATCHA1F))
			i = I2C_SLAVE_ADDR_1;
		else if (inst->SMBnCST2 & BIT(NPCM4XX_SMBnCST2_MATCHA2F))
			i = I2C_SLAVE_ADDR_2;
		else if (inst->SMBnCST2 & BIT(NPCM4XX_SMBnCST2_MATCHA3F))
			i = I2C_SLAVE_ADDR_3;
		else if (inst->SMBnCST2 & BIT(NPCM4XX_SMBnCST2_MATCHA4F))
			i = I2C_SLAVE_ADDR_4;
		else if (inst->SMBnCST2 & BIT(NPCM4XX_SMBnCST2_MATCHA5F))
			i = I2C_SLAVE_ADDR_5;
		else if (inst->SMBnCST2 & BIT(NPCM4XX_SMBnCST2_MATCHA6F))
			i = I2C_SLAVE_ADDR_6;
		else if (inst->SMBnCST2 & BIT(NPCM4XX_SMBnCST2_MATCHA7F))
			i = I2C_SLAVE_ADDR_7;
		else if (inst->SMBnCST3 & BIT(NPCM4XX_SMBnCST3_MATCHA8F))
			i = I2C_SLAVE_ADDR_8;
		else if (inst->SMBnCST3 & BIT(NPCM4XX_SMBnCST3_MATCHA9F))
			i = I2C_SLAVE_ADDR_9;
		else if (inst->SMBnCST3 & BIT(NPCM4XX_SMBnCST3_MATCHA10F))
			i = I2C_SLAVE_ADDR_10;

		data->match_addr_no = i;
		slave_cb = data->slave_cfg[data->match_addr_no]->callbacks;

		if (inst->SMBnST & BIT(NPCM4XX_SMBnST_XMIT)) {
			/* slave received Read-Address */
			if (data->slave_oper_state != I2C_NPCM4XX_OPER_STA_START) {
				/* slave received data before */
				len = 0;
				while (len < i2c_npcm4xx_get_dma_cnt(dev)) {
					slave_cb->write_received(data->slave_cfg[i],
								 data->rx_buf[len]);
					len++;
				}
			}

			/* prepare tx data */
			if (slave_cb->read_requested(data->slave_cfg[i], data->tx_buf) == 0) {
				len = 0;
				while (++len < sizeof(data->tx_buf)) {
					if (slave_cb->read_processed(data->slave_cfg[i],
							data->tx_buf + len) != 0) {
						break;
					}
				}
				data->tx_cnt = len;
			} else {
				/* slave has no data to send */
				data->tx_cnt = 0;
			}

			data->slave_oper_state = I2C_NPCM4XX_OPER_STA_WRITE;

			if (data->tx_cnt != 0) {
				/* Set DMA register to send data */
				i2c_npcm4xx_start_DMA(dev, (uint32_t)data->tx_buf, data->tx_cnt);
			} else {
				data->slave_oper_state = I2C_NPCM4XX_OPER_STA_QUICK;
			}
		} else {
			/* slave received Write-Address */
			data->slave_oper_state = I2C_NPCM4XX_OPER_STA_READ;
			/* Set DMA register to get data */
			i2c_npcm4xx_start_DMA(dev, (uint32_t)data->rx_buf, sizeof(data->rx_buf));
			slave_cb->write_requested(data->slave_cfg[i]);
		}
		/* Clear address match bit & SDA pull high */
		inst->SMBnST = BIT(NPCM4XX_SMBnST_NMATCH);
	}

	/* --------------------------------------------- */
	/* SDA status is set - transmit or receive       */
	/* --------------------------------------------- */
	/*
	 * A START pending as master is generated right after the STOP that
	 * ends a slave write, so MASTER and SDAST can already be set here.
	 * That SDAST asks for the master address byte: leave it to the master
	 * handler instead of taking it for a slave overflow.
	 */
	if ((inst->SMBnST & (BIT(NPCM4XX_SMBnST_SDAST) | BIT(NPCM4XX_SMBnST_MASTER))) ==
	    BIT(NPCM4XX_SMBnST_SDAST)) {
		const struct i2c_slave_callbacks *slave_cb =
			data->slave_cfg[data->match_addr_no]->callbacks;

		if (data->slave_oper_state == I2C_NPCM4XX_OPER_STA_READ) {
			/* Over Flow */
			overflow_data = inst->SMBnSDA;

			len = 0;
			while (len < i2c_npcm4xx_get_dma_cnt(dev)) {
				if (slave_cb->write_received(data->slave_cfg[data->match_addr_no],
							data->rx_buf[len])) {
					break;
				}
				len++;
			}
			slave_cb->write_received(data->slave_cfg[data->match_addr_no], overflow_data);
			data->slave_oper_state = I2C_NPCM4XX_OPER_STA_START;
		} else {
			/* No Enough DMA data to send */
			inst->SMBnSDA = 0xFF;
		}
	}

	/* --------------------------------------------- */
	/* Slave STOP occurred                           */
	/* --------------------------------------------- */
	if (inst->SMBnST & BIT(NPCM4XX_SMBnST_SLVSTP)) {
		i2c_npcm4xx_slave_stop(dev);
	}
}

static uint8_t i2c_ret_slave(const struct device *dev, int index)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	switch (index) {
		case 0:
			return inst->SMBnADDR1;
		case 1:
			return inst->SMBnADDR2;
		case 2:
			return inst->SMBnADDR3;
		case 3:
			return inst->SMBnADDR4;
		case 4:
			return inst->SMBnADDR5;
		case 5:
			return inst->SMBnADDR6;
		case 6:
			return inst->SMBnADDR7;
		case 7:
			return inst->SMBnADDR8;
		case 8:
			return inst->SMBnADDR9;
		case 9:
			return inst->SMBnADDR10;
	}

	return 0;
}

static void i2c_set_slave_addr(const struct device *dev, int index, uint8_t slave_addr)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);

	/* set slave addr */
	i2c_conf_slave(dev, index, (slave_addr | BIT(NPCM4XX_SMBnADDR_SAEN)));

	/* Enable I2C address match interrupt */
	if (!(inst->SMBnCTL1 & BIT(NPCM4XX_SMBnCTL1_NMINTE)))
		inst->SMBnCTL1 |= BIT(NPCM4XX_SMBnCTL1_NMINTE);
}


static int i2c_npcm4xx_slave_register(const struct device *dev,
				      struct i2c_slave_config *cfg)
{
	struct i2c_npcm4xx_data *data = I2C_DRV_DATA(dev);
	int ret = 0, free_index = -1, i;

	if (!cfg) {
		return -EINVAL;
	}
	if (cfg->flags & I2C_SLAVE_FLAGS_ADDR_10_BITS) {
		return -ENOTSUP;
	}
	if (i2c_npcm4xx_mutex_lock(dev, I2C_WAITING_TIME) != 0) {
		return -EBUSY;
	}

	for (i = 0; i < I2C_SLAVE_NUM; i++) {
		if (!data->slave_cfg[i]) {
			if (free_index == -1)
				free_index = i;
			continue;
		}

		if (data->slave_cfg[i]->address == cfg->address) {
			/* slave is already registered */
			ret = -EBUSY;
			goto exit;
		}
	}

	if (free_index == -1) {
		ret = -EBUSY;
		goto exit;
	}

	data->slave_cfg[free_index] = cfg;
	data->slave_oper_state = I2C_NPCM4XX_OPER_STA_START;
	/* set slave addr, cfg->address is 7 bit address */
	i2c_set_slave_addr(dev, free_index, cfg->address);

exit:
	i2c_npcm4xx_mutex_unlock(dev);
	return ret;
}

static int i2c_npcm4xx_slave_unregister(const struct device *dev,
					struct i2c_slave_config *config)
{
	int i, found_index = -1;
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *data = I2C_DRV_DATA(dev);

	if (data->slave_oper_state != I2C_NPCM4XX_OPER_STA_START &&
	    data->master_oper_state != I2C_NPCM4XX_OPER_STA_IDLE) {
		return -EBUSY;
	}

	if (i2c_npcm4xx_mutex_lock(dev, I2C_WAITING_TIME) != 0) {
		return -EBUSY;
	}

	for (i = 0; i < I2C_SLAVE_NUM; i++) {
		if (!data->slave_cfg[i])
			continue;

		if (data->slave_cfg[i]->address == config->address) {
			found_index = i;
			break;
		}
	}

	if (found_index == -1) {
		i2c_npcm4xx_mutex_unlock(dev);
		return -EINVAL;
	}

	/* clear slave addr */
	i2c_conf_slave(dev, found_index, 0);

	/* clear all interrupt status */
	inst->SMBnST = 0xFF;

	data->slave_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
	data->slave_cfg[found_index] = 0;

	/* Disable I2C address match interrupt
	 * only if all the slave addresses are
	 * removed.
	 */
	for (i = 0; i < I2C_SLAVE_NUM; i++) {
		if (data->slave_cfg[i])
			break;
	}

	if (i == I2C_SLAVE_NUM)
		inst->SMBnCTL1 &= ~BIT(NPCM4XX_SMBnCTL1_NMINTE);

	i2c_npcm4xx_mutex_unlock(dev);

	return 0;
}

/* Disable/enable the module (drops any transfer) and keep serving as a slave */
static void i2c_npcm4xx_reset_keep_slaves(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	bool registered = false;
	int i;

	i2c_npcm4xx_reset_module(dev);
	/* also clears a DMA_EN left from the dropped transfer */
	inst->DMA_CTRL = BIT(NPCM4XX_DMA_CTRL_DMA_INT_CLR);

	for (i = 0; i < I2C_SLAVE_NUM; i++) {
		if (data->slave_cfg[i]) {
			registered = true;
			i2c_set_slave_addr(dev, i, data->slave_cfg[i]->address);
		}
	}
	data->slave_oper_state = registered ? I2C_NPCM4XX_OPER_STA_START :
					      I2C_NPCM4XX_OPER_STA_IDLE;
}

static bool i2c_npcm4xx_lines_high(struct i2c_reg *const inst)
{
	return IS_BIT_SET(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SCL_LVL) &&
	       IS_BIT_SET(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SDA_LVL);
}

static bool i2c_npcm4xx_slave_active(struct i2c_npcm4xx_data *data)
{
	return data->slave_oper_state == I2C_NPCM4XX_OPER_STA_READ ||
	       data->slave_oper_state == I2C_NPCM4XX_OPER_STA_WRITE ||
	       data->slave_oper_state == I2C_NPCM4XX_OPER_STA_QUICK;
}

/*
 * multi-master: wait until no other master owns the bus. Own addresses stay
 * enabled meanwhile, so a transaction addressed to this module is still
 * served. Never clock SCL here: that would corrupt the other transaction.
 */
static int i2c_npcm4xx_wait_bus_free(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	int64_t deadline = k_uptime_get() + I2C_BUS_FREE_TIMEOUT_MS;
	uint32_t idle_us;

	do {
		if (!(inst->SMBnCST & BIT(NPCM4XX_SMBnCST_BB))) {
			return 0;
		}

		/*
		 * BB is only cleared by a STOP. If both lines stay high longer
		 * than SMBus tHIGH(max) no transaction is in progress, so the
		 * STOP was missed (e.g. the module was enabled mid-transaction).
		 */
		for (idle_us = 0; idle_us < I2C_BUS_IDLE_TIME_US;
		     idle_us += I2C_BUS_IDLE_POLL_US) {
			if (!i2c_npcm4xx_lines_high(inst) ||
			    !(inst->SMBnCST & BIT(NPCM4XX_SMBnCST_BB))) {
				break;
			}
			k_busy_wait(I2C_BUS_IDLE_POLL_US);
		}
		if (!(inst->SMBnCST & BIT(NPCM4XX_SMBnCST_BB))) {
			return 0;
		}
		if (idle_us >= I2C_BUS_IDLE_TIME_US) {
			inst->SMBnCST = BIT(NPCM4XX_SMBnCST_BB);
			return 0;
		}

		k_msleep(1);
	} while (k_uptime_get() < deadline);

	return -EAGAIN;
}

/*
 * After a lost arbitration the module may not generate another START until
 * it is disabled and enabled again (SMB Bus Error Recovery). Do that once
 * the other master is done, unless it addresses this module again.
 */
static void i2c_npcm4xx_reset_after_ber(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	unsigned int key = irq_lock();

	if (!(inst->SMBnCST & BIT(NPCM4XX_SMBnCST_BB)) &&
	    !(inst->SMBnST & BIT(NPCM4XX_SMBnST_NMATCH)) &&
	    !i2c_npcm4xx_slave_active(data)) {
		i2c_npcm4xx_reset_keep_slaves(dev);
	}
	irq_unlock(key);
}

static void i2c_npcm4xx_mm_isr(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *data = I2C_DRV_DATA(dev);
	uint8_t st = inst->SMBnST;

	/*
	 * BER while requesting or owning the bus as master means the module
	 * lost arbitration (MASTER is already cleared). It keeps matching the
	 * address of the master that won, so do not reset it here: drop the
	 * master transfer and let a match reach the slave handler. The
	 * transfer resets the module once the bus is free again.
	 */
	if ((st & BIT(NPCM4XX_SMBnST_BER)) && !(st & BIT(NPCM4XX_SMBnST_MASTER)) &&
	    data->master_oper_state != I2C_NPCM4XX_OPER_STA_IDLE) {
		inst->SMBnST = BIT(NPCM4XX_SMBnST_BER) | BIT(NPCM4XX_SMBnST_NEGACK) |
			       BIT(NPCM4XX_SMBnST_STASTR);
		inst->SMBnCTL1 &= ~(BIT(NPCM4XX_SMBnCTL1_START) | BIT(NPCM4XX_SMBnCTL1_STOP));
		/* also clears a DMA_EN set up for the dropped transfer */
		inst->DMA_CTRL = BIT(NPCM4XX_DMA_CTRL_DMA_INT_CLR);
		data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
		data->lost_bus = true;
		i2c_npcm4xx_notify(dev, -EAGAIN);
		st = inst->SMBnST;
	}

	/*
	 * A master transfer can be pending while another master addresses
	 * this module. NMATCH/SLVSTP are write-1-to-clear and NMATCH stalls
	 * the bus, so they must reach the slave handler or the interrupt
	 * never deasserts.
	 */
	if (!(st & BIT(NPCM4XX_SMBnST_MASTER)) &&
	    ((st & (BIT(NPCM4XX_SMBnST_NMATCH) | BIT(NPCM4XX_SMBnST_SLVSTP))) ||
	     i2c_npcm4xx_slave_active(data))) {
		i2c_npcm4xx_slave_isr(dev);
	} else if (data->master_oper_state != I2C_NPCM4XX_OPER_STA_IDLE) {
		/* A slave write may have ended right before we got the bus */
		if (inst->SMBnST & BIT(NPCM4XX_SMBnST_SLVSTP)) {
			i2c_npcm4xx_slave_stop(dev);
		}
		i2c_npcm4xx_master_isr(dev);
	} else if (data->slave_oper_state == I2C_NPCM4XX_OPER_STA_IDLE) {
		/* clear all interrupt status */
		inst->SMBnST = 0xFF;
	} else {
		i2c_npcm4xx_slave_isr(dev);
	}
}

/* I2C controller isr function */
static void i2c_npcm4xx_isr(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *data = I2C_DRV_DATA(dev);

	if (I2C_DRV_CONFIG(dev)->multi_master) {
		i2c_npcm4xx_mm_isr(dev);
		return;
	}

	if (data->master_oper_state != I2C_NPCM4XX_OPER_STA_IDLE) {
		i2c_npcm4xx_master_isr(dev);
	} else {
		if (data->slave_oper_state == I2C_NPCM4XX_OPER_STA_IDLE) {
			/* clear all interrupt status */
			inst->SMBnST = 0xFF;
		} else {
			i2c_npcm4xx_slave_isr(dev);
		}
	}
}


/* I2C controller driver registration */
static int i2c_npcm4xx_init(const struct device *dev)
{
	int ret;
	const struct i2c_npcm4xx_config *const config = I2C_DRV_CONFIG(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	const struct device *const clk_dev = device_get_binding(NPCM4XX_CLK_CTRL_NAME);
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	uint8_t i;



	LOG_DBG("Device name: %s", dev->name);


	/* Turn on device clock first and get source clock freq. */
	if (clock_control_on(clk_dev, (clock_control_subsys_t *) &config->clk_cfg) != 0) {
		LOG_ERR("Turn on %s clock fail.", dev->name);
		return -EIO;
	}

	/* reset data */
	gdma_memset_u8((uint8_t *)data, 0, sizeof(struct i2c_npcm4xx_data));

	/* Set default baud rate for i2c*/
	data->bitrate = config->default_bitrate;
	LOG_DBG("bitrate: %d", data->bitrate);
	i2c_npcm4xx_set_baudrate(dev, data->bitrate);

	/* Enable I2C module */
	inst->SMBnCTL2 |= BIT(NPCM4XX_SMBnCTL2_ENABLE);
	/* Enable I2C interrupt */
	inst->SMBnCTL1 |= BIT(NPCM4XX_SMBnCTL1_INTEN);

	/* initialize mutux and semaphore for i2c controller */
	ret = k_sem_init(&data->lock_sem, 1, 1);
	ret = k_sem_init(&data->sync_sem, 0, 1);

	/* Initialize driver status machine */
	data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;

	for (i = 0; i < I2C_SLAVE_NUM; i++) {
		data->slave_cfg[i] = NULL;
	}

	return 0;
}

static int i2c_npcm4xx_configure(const struct device *dev, uint32_t dev_config)
{
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);

	if (!(dev_config & I2C_MODE_MASTER)) {
		return -ENOTSUP;
	}

	if (dev_config & I2C_ADDR_10_BITS) {
		return -ENOTSUP;
	}

	switch (I2C_SPEED_GET(dev_config)) {
	case I2C_SPEED_STANDARD:
		/* 100 Kbit/s */
		data->bitrate = I2C_BITRATE_STANDARD;
		break;

	case I2C_SPEED_FAST:
		/* 400 Kbit/s */
		data->bitrate = I2C_BITRATE_FAST;
		break;

	case I2C_SPEED_FAST_PLUS:
		/* 1 Mbit/s */
		data->bitrate = I2C_BITRATE_FAST_PLUS;
		break;

	default:
		/* Not supported */
		return -ERANGE;
	}

	i2c_npcm4xx_set_baudrate(dev, data->bitrate);

	return 0;
}

static int i2c_npcm4xx_combine_msg(const struct device *dev,
				   struct i2c_msg *msgs, uint8_t num_msgs,
				   struct i2c_msg **rx_msg)
{
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	uint8_t step = 0;
	uint8_t i;

	for (i = 0U; i < num_msgs; i++) {
		struct i2c_msg *msg = msgs + i;

		if ((msg->flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
			/* support more than one write msg in a transfer */
			if (step == 0) {
				gdma_memcpy_u8(data->tx_buf + data->tx_cnt, msg->buf, msg->len);
				data->tx_cnt += msg->len;
			} else {
				return -1;
			}
		} else {
			/* just support one read msg in a transfer */
			if (step == 1) {
				return -1;
			}
			step = 1;
			*rx_msg = msg;
			data->rx_msg_buf = msg->buf;
			if (msg->flags & I2C_MSG_RECV_LEN) {
				/* SMBus block read: msg->len is the buffer
				 * capacity (byte count + data). Only read the
				 * leading byte count for now; the ISR arms a
				 * second DMA for the data once it knows N.
				 */
				if (msg->len < 2 || msg->len > sizeof(data->rx_buf)) {
					return -1;
				}
				data->rx_recv_len = true;
				data->rx_len_known = false;
				data->rx_cap = (uint16_t)msg->len;
				data->rx_cnt = 1;
			} else {
				data->rx_recv_len = false;
				data->rx_cnt = msg->len;
			}
		}
	}
	return 0;
}

int i2c_npcm4xx_recover_bus(const struct device *dev)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	bool done = false;
	int32_t iter = 27;

	if (IS_BIT_SET(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SCL_LVL) &&
		IS_BIT_SET(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SDA_LVL)) {
		i2c_npcm4xx_abort_data(dev);
		data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
		i2c_npcm4xx_reset_module(dev);
		LOG_INF("bus recovery skipped, bus is not stuck");
		return 0;
	}

	/* Repeat the following sequence until SDA is released */
	do {
		/* Issue a single SCL toggle */
		inst->SMBnCST |= BIT(NPCM4XX_SMBnCST_TGSCL);
		k_busy_wait(I2C_RECOVER_BUS_DELAY_US);

		/* If SDA line is inactive (high), stop */
		if (IS_BIT_SET(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SDA_LVL)) {
			done = true;
		}

	} while (!done && iter--);

	i2c_npcm4xx_abort_data(dev);
	data->master_oper_state = I2C_NPCM4XX_OPER_STA_IDLE;
	i2c_npcm4xx_reset_module(dev);

	if (!(IS_BIT_SET(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SCL_LVL) &&
		IS_BIT_SET(inst->SMBnCTL3, NPCM4XX_SMBnCTL3_SDA_LVL))) {
		return -EBUSY;
	}

	return 0;
}

static int i2c_npcm4xx_transfer(const struct device *dev, struct i2c_msg *msgs,
				uint8_t num_msgs, uint16_t addr)
{
	struct i2c_reg *const inst = I2C_INSTANCE(dev);
	const struct i2c_npcm4xx_config *const config = I2C_DRV_CONFIG(dev);
	struct i2c_npcm4xx_data *const data = I2C_DRV_DATA(dev);
	struct i2c_msg *rx_msg = NULL;
	int i, ret, retry;
	bool bus_busy, slave_active;

	if (i2c_npcm4xx_mutex_lock(dev, I2C_WAITING_TIME) != 0)
		return -EBUSY;

	if (!(inst->SMBnCTL2 & BIT(NPCM4XX_SMBnCTL2_ENABLE))) {
		i2c_npcm4xx_mutex_unlock(dev);
		return -ENODEV;
	}

	if (config->multi_master) {
		ret = i2c_npcm4xx_wait_bus_free(dev);
		if (ret != 0) {
			i2c_npcm4xx_mutex_unlock(dev);
			return ret;
		}
		/*
		 * Own addresses stay enabled: if another master wins
		 * arbitration and addresses this module, it is served as a
		 * slave and the transfer is retried instead of NACKing it.
		 */
		for (i = 0; i < I2C_SLAVE_NUM; i++) {
			data->value[i] = i2c_ret_slave(dev, i);
		}
		bus_busy = false;
	} else {
		for (retry = 0; retry < 3; retry++) {
			slave_active = i2c_npcm4xx_slave_active(data);

			bus_busy = (inst->SMBnCST & BIT(NPCM4XX_SMBnCST_BB)) || slave_active;
			if (!bus_busy) {
				/* save original slave addr setting and disable all the slave devices */
				for (i = 0; i < I2C_SLAVE_NUM; i++) {
					data->value[i] = i2c_ret_slave(dev, i);
					i2c_conf_slave(dev, i,
						       (data->value[i] & ~BIT(NPCM4XX_SMBnADDR_SAEN)));
				}
				break;
			}
			k_busy_wait(config->wait_free_time);
		}
	}

	if (bus_busy) {
		ret = i2c_npcm4xx_recover_bus(dev);
		if (ret) {
			i2c_npcm4xx_mutex_unlock(dev);
			return ret;
		}
	}

	/* prepare data to transfer */
	data->rx_cnt = 0;
	data->tx_cnt = 0;
	data->rx_recv_len = false;
	data->rx_len_known = false;
	data->dev_addr = addr << 1;
	data->master_oper_state = I2C_NPCM4XX_OPER_STA_START;
	data->err_code = 0;
	data->lost_bus = false;
	if (i2c_npcm4xx_combine_msg(dev, msgs, num_msgs, &rx_msg) < 0) {
		/* restore slave addr setting */
		for (i = 0; i < I2C_SLAVE_NUM; i++) {
			i2c_conf_slave(dev, i, data->value[i]);
		}
		i2c_npcm4xx_mutex_unlock(dev);
		return -EPROTONOSUPPORT;
	}

	if (data->rx_cnt == 0 && data->tx_cnt == 0) {
		/* Quick command */
		if (num_msgs != 1) {
			/* restore slave addr setting */
			for (i = 0; i < I2C_SLAVE_NUM; i++) {
				i2c_conf_slave(dev, i, data->value[i]);
			}
			/* Quick command must have one msg */
			i2c_npcm4xx_mutex_unlock(dev);
			return -EPROTONOSUPPORT;
		}
		if ((msgs->flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
			/* set address to write address */
			data->dev_addr = data->dev_addr & 0xFE;
		} else {
			/* set address to read address */
			data->dev_addr = data->dev_addr | 0x1;
		}
	}

#if (CONFIG_MASTER_HW_TIMEOUT_EN == 'Y')
	/* Set I2C HW timeout value */
	Set_Cumulative_ClockCycle_Timeout(dev, CONFIG_MASTER_HW_TIMEOUT_CLK_CYCLE_TIME);
	Set_Cumulative_ClockLow_Timeout(dev, CONFIG_MASTER_HW_TIMEOUT_CLK_LOW_TIME);
	/* Enable HW Timeout */
	inst->TIMEOUT_EN |= BIT(NPCM4XX_TIMEOUT_EN_TIMEOUT_EN);
#endif

	k_sem_reset(&data->sync_sem);

	i2c_npcm4xx_start(dev);

	ret = i2c_npcm4xx_wait_completion(dev);

	if (data->rx_cnt != 0) {
		gdma_memcpy_u8(data->rx_msg_buf, data->rx_buf, data->rx_cnt);
		if (data->rx_recv_len && ret == 0) {
			/* report the actual length back to the caller, Linux
			 * I2C_M_RECV_LEN style (byte count + data).
			 */
			rx_msg->len = data->rx_cnt;
		}
	}


	if (data->err_code == -EAGAIN) {
		if (!config->multi_master) {
			ret = i2c_npcm4xx_recover_bus(dev);
		} else {
			/*
			 * Another master owns the bus now. Let it finish; only
			 * clock the bus free if it never does. The message was
			 * not sent either way, so the caller has to retry it.
			 */
			if (!data->lost_bus || i2c_npcm4xx_wait_bus_free(dev) != 0) {
				(void)i2c_npcm4xx_recover_bus(dev);
			} else {
				i2c_npcm4xx_reset_after_ber(dev);
			}
			ret = -EAGAIN;
		}
	}

	/* restore slave addr setting */
	for (i = 0; i < I2C_SLAVE_NUM; i++) {
		i2c_conf_slave(dev, i, data->value[i]);
	}

	i2c_npcm4xx_mutex_unlock(dev);

	return ret;
}

static const struct i2c_driver_api i2c_npcm4xx_driver_api = {
	.configure = i2c_npcm4xx_configure,
	.transfer = i2c_npcm4xx_transfer,
	.slave_register = i2c_npcm4xx_slave_register,
	.slave_unregister = i2c_npcm4xx_slave_unregister,
	.recover_bus = i2c_npcm4xx_recover_bus,
};


/* I2C controller init macro functions */
#define I2C_NPCM4XX_CTRL_INIT_FUNC(inst) _CONCAT(i2c_npcm4xx_init_, inst)
#define I2C_NPCM4XX_CTRL_INIT_FUNC_DECL(inst) \
	static int i2c_npcm4xx_init_##inst(const struct device *dev)
#define I2C_NPCM4XX_CTRL_INIT_FUNC_IMPL(inst)			     \
	static int i2c_npcm4xx_init_##inst(const struct device *dev) \
	{							     \
		int ret;					     \
								     \
		ret = i2c_npcm4xx_init(dev);			     \
		IRQ_CONNECT(DT_INST_IRQN(inst),			     \
			    DT_INST_IRQ(inst, priority),	     \
			    i2c_npcm4xx_isr,			     \
			    DEVICE_DT_INST_GET(inst),		     \
			    0);					     \
		irq_enable(DT_INST_IRQN(inst));			     \
								     \
		return ret;					     \
	}


#define I2C_NPCM4XX_CTRL_INIT(inst)						 \
	I2C_NPCM4XX_CTRL_INIT_FUNC_DECL(inst);					 \
										 \
	static const struct i2c_npcm4xx_config i2c_npcm4xx_cfg_##inst = {	 \
		.base = DT_INST_REG_ADDR(inst),					 \
		.clk_cfg = NPCM4XX_DT_CLK_CFG_ITEM(inst),			 \
		.default_bitrate = DT_INST_PROP(inst, clock_frequency),		 \
		.irq = DT_INST_IRQN(inst),					 \
		.wait_free_time = DT_INST_PROP_OR(inst, wait_free_time,		 \
				  I2C_WAITING_FREE_TIME),	 		 \
		.scllt = DT_INST_PROP_OR(inst, scllt,		                 \
				  0),	 		                         \
		.sclht = DT_INST_PROP_OR(inst, sclht,		                 \
				  0),	 		                         \
		.multi_master = DT_INST_PROP_OR(inst, multi_master, 0),          \
	};									 \
										 \
	static struct i2c_npcm4xx_data i2c_npcm4xx_data_##inst;			 \
										 \
	DEVICE_DT_INST_DEFINE(inst,						 \
			      I2C_NPCM4XX_CTRL_INIT_FUNC(inst),			 \
			      NULL,						 \
			      &i2c_npcm4xx_data_##inst, &i2c_npcm4xx_cfg_##inst, \
			      PRE_KERNEL_1, CONFIG_KERNEL_INIT_PRIORITY_DEVICE,	 \
			      &i2c_npcm4xx_driver_api);				 \
										 \
	I2C_NPCM4XX_CTRL_INIT_FUNC_IMPL(inst)

DT_INST_FOREACH_STATUS_OKAY(I2C_NPCM4XX_CTRL_INIT)
