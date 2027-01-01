/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * SPI NOR flashes on Infineon's SMIF, used through the registers (no memory
 * mapping). The peripheral driver library reads the flash's SFDP table for its
 * commands and sector sizes. Reads use four data lines where the flash's quad
 * mode is on, else two.
 */

#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <cy_smif.h>
#include <cy_smif_memslot.h>

LOG_MODULE_REGISTER(flash_infineon_smif_nor, CONFIG_FLASH_LOG_LEVEL);

#define SMIF_TIMEOUT_US 10000U
/* S25FS256S has up to 5 regions of different sector sizes */
#define NOR_REGIONS     8

#define NOR_CMD_WRITE_ENABLE   0x06U
#define NOR_CMD_READ_STATUS    0x05U
#define NOR_CMD_READ_CONFIG    0x35U
#define NOR_CMD_READ_SFDP      0x5AU
#define NOR_CMD_READ_ID        0x9FU
#define NOR_CMD_RESET_ENABLE   0x66U
#define NOR_CMD_RESET          0x99U
#define NOR_CMD_WRITE_ANY      0x71U
#define NOR_STATUS_BUSY        BIT(0)
#define NOR_CONFIG_QUAD        BIT(1)
#define S25FS_CR1V_ADDRESS     0x800002U
#define NOR_RESET_TIME_US      100U

/* The SMIF block */

#define DT_DRV_COMPAT infineon_smif

struct smif_config {
	SMIF_Type *base;
	const struct pinctrl_dev_config *pcfg;
};

struct smif_data {
	cy_stc_smif_context_t context;
	/* One transfer at a time, whichever flash it is for */
	struct k_mutex lock;
};

static int smif_init(const struct device *dev)
{
	static const cy_stc_smif_config_t smif_config = {
		.mode = (uint32_t)CY_SMIF_NORMAL,
		.deselectDelay = 7U,
		.rxClockSel = (uint32_t)CY_SMIF_SEL_INV_INTERNAL_CLK,
		.blockEvent = (uint32_t)CY_SMIF_BUS_ERROR,
	};
	const struct smif_config *config = dev->config;
	struct smif_data *data = dev->data;
	int ret;

	ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}
	if (Cy_SMIF_Init(config->base, &smif_config, SMIF_TIMEOUT_US, &data->context) !=
	    CY_SMIF_SUCCESS) {
		return -EIO;
	}
	Cy_SMIF_Enable(config->base, &data->context);
	k_mutex_init(&data->lock);

	return 0;
}

#define SMIF_INIT(n)                                                                               \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static struct smif_data smif_data_##n;                                                     \
	static const struct smif_config smif_config_##n = {                                        \
		.base = (SMIF_Type *)DT_INST_REG_ADDR(n),                                          \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, smif_init, NULL, &smif_data_##n, &smif_config_##n, POST_KERNEL,   \
			      CONFIG_FLASH_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(SMIF_INIT)

/* A flash on it */

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT infineon_smif_nor

struct smif_nor_config {
	const struct device *smif;
	cy_en_smif_slave_select_t slave;
	cy_en_smif_data_select_t data_select;
	bool quad_enable_s25fs;
};

struct smif_nor_data {
	cy_stc_smif_mem_config_t mem;
	cy_stc_smif_mem_device_cfg_t device;
	/* The commands and regions the library fills in from the SFDP table */
	cy_stc_smif_mem_cmd_t read_cmd;
	cy_stc_smif_mem_cmd_t write_enable_cmd;
	cy_stc_smif_mem_cmd_t write_disable_cmd;
	cy_stc_smif_mem_cmd_t erase_cmd;
	cy_stc_smif_mem_cmd_t chip_erase_cmd;
	cy_stc_smif_mem_cmd_t program_cmd;
	cy_stc_smif_mem_cmd_t read_wip_cmd;
	cy_stc_smif_mem_cmd_t read_qe_cmd;
	cy_stc_smif_mem_cmd_t write_qe_cmd;
	cy_stc_smif_mem_cmd_t sfdp_cmd;
	cy_stc_smif_hybrid_region_info_t regions[NOR_REGIONS];
	cy_stc_smif_hybrid_region_info_t *region_ptrs[NOR_REGIONS];
#if defined(CONFIG_FLASH_PAGE_LAYOUT)
	struct flash_pages_layout layout[NOR_REGIONS];
	size_t layout_size;
#endif
};

static SMIF_Type *smif_nor_base(const struct device *dev)
{
	const struct smif_nor_config *config = dev->config;

	return ((const struct smif_config *)config->smif->config)->base;
}

static struct smif_data *smif_nor_bus(const struct device *dev)
{
	const struct smif_nor_config *config = dev->config;

	return config->smif->data;
}

/* One command on a single data line, with its parameters and then data either way */
static int smif_nor_command(const struct device *dev, uint8_t command, const uint8_t *param,
			    uint32_t param_len, uint32_t dummy_cycles, const uint8_t *tx,
			    uint8_t *rx, uint32_t len)
{
	const struct smif_nor_config *config = dev->config;
	SMIF_Type *base = smif_nor_base(dev);
	cy_stc_smif_context_t *context = &smif_nor_bus(dev)->context;
	bool more = (dummy_cycles != 0U) || (len != 0U);
	cy_en_smif_status_t status;

	status = Cy_SMIF_TransmitCommand(base, command, CY_SMIF_WIDTH_SINGLE, param, param_len,
					 CY_SMIF_WIDTH_SINGLE, config->slave, more ? 0U : 1U,
					 context);
	if (status == CY_SMIF_SUCCESS && dummy_cycles != 0U) {
		status = Cy_SMIF_SendDummyCycles(base, dummy_cycles);
	}
	if (status == CY_SMIF_SUCCESS && rx != NULL) {
		status = Cy_SMIF_ReceiveDataBlocking(base, rx, len, CY_SMIF_WIDTH_SINGLE, context);
	}
	if (status == CY_SMIF_SUCCESS && tx != NULL) {
		status = Cy_SMIF_TransmitDataBlocking(base, tx, len, CY_SMIF_WIDTH_SINGLE, context);
	}
	while (Cy_SMIF_BusyCheck(base)) {
	}

	return status == CY_SMIF_SUCCESS ? 0 : -EIO;
}

/*
 * S25FS-S: set the quad bit in the volatile copy of configuration register 1,
 * which lasts until the flash is reset or powered down.
 */
static int smif_nor_quad_enable_s25fs(const struct device *dev)
{
	const uint8_t address[] = {S25FS_CR1V_ADDRESS >> 16, (S25FS_CR1V_ADDRESS >> 8) & 0xff,
				   S25FS_CR1V_ADDRESS & 0xff};
	uint8_t value;
	uint8_t status;
	int ret;

	ret = smif_nor_command(dev, NOR_CMD_READ_CONFIG, NULL, 0, 0, NULL, &value, 1);
	if (ret < 0 || (value & NOR_CONFIG_QUAD) != 0U) {
		return ret;
	}
	value |= NOR_CONFIG_QUAD;
	ret = smif_nor_command(dev, NOR_CMD_WRITE_ENABLE, NULL, 0, 0, NULL, NULL, 0);
	if (ret < 0) {
		return ret;
	}
	ret = smif_nor_command(dev, NOR_CMD_WRITE_ANY, address, sizeof(address), 0, &value, NULL,
			       1);
	for (int i = 0; ret == 0 && i < 1000; i++) {
		ret = smif_nor_command(dev, NOR_CMD_READ_STATUS, NULL, 0, 0, NULL, &status, 1);
		if (ret == 0 && (status & NOR_STATUS_BUSY) == 0U) {
			return 0;
		}
		k_busy_wait(10);
	}

	return ret < 0 ? ret : -ETIMEDOUT;
}

static bool smif_nor_out_of_range(const struct device *dev, off_t offset, size_t len)
{
	struct smif_nor_data *data = dev->data;
	uint32_t size = data->device.memSize;

	return offset < 0 || (size_t)offset > size || len > size - (size_t)offset;
}

/* Whether a sector starts at this address, or the flash ends there */
static bool smif_nor_sector_starts_at(const struct smif_nor_data *data, uint32_t address)
{
	const cy_stc_smif_mem_device_cfg_t *device = &data->device;

	if (device->hybridRegionCount == 0U) {
		return address % device->eraseSize == 0U;
	}
	for (uint32_t i = 0; i < device->hybridRegionCount; i++) {
		const cy_stc_smif_hybrid_region_info_t *region = &data->regions[i];
		uint32_t within = address - region->regionAddress;

		if (address >= region->regionAddress &&
		    within < region->sectorsCount * region->eraseSize) {
			return within % region->eraseSize == 0U;
		}
	}

	return address == device->memSize;
}

static int smif_nor_read(const struct device *dev, off_t offset, void *buf, size_t len)
{
	struct smif_nor_data *data = dev->data;
	struct smif_data *bus = smif_nor_bus(dev);
	cy_en_smif_status_t status;

	if (smif_nor_out_of_range(dev, offset, len)) {
		return -EINVAL;
	}
	if (len == 0U) {
		return 0;
	}

	k_mutex_lock(&bus->lock, K_FOREVER);
	status = Cy_SMIF_MemRead(smif_nor_base(dev), &data->mem, (uint32_t)offset, buf, len,
				 &bus->context);
	k_mutex_unlock(&bus->lock);

	return status == CY_SMIF_SUCCESS ? 0 : -EIO;
}

static int smif_nor_write(const struct device *dev, off_t offset, const void *buf, size_t len)
{
	struct smif_nor_data *data = dev->data;
	struct smif_data *bus = smif_nor_bus(dev);
	cy_en_smif_status_t status;

	if (smif_nor_out_of_range(dev, offset, len)) {
		return -EINVAL;
	}
	if (len == 0U) {
		return 0;
	}

	k_mutex_lock(&bus->lock, K_FOREVER);
	status = Cy_SMIF_MemWrite(smif_nor_base(dev), &data->mem, (uint32_t)offset, buf, len,
				  &bus->context);
	k_mutex_unlock(&bus->lock);

	return status == CY_SMIF_SUCCESS ? 0 : -EIO;
}

static int smif_nor_erase(const struct device *dev, off_t offset, size_t size)
{
	struct smif_nor_data *data = dev->data;
	struct smif_data *bus = smif_nor_bus(dev);
	cy_en_smif_status_t status;

	if (smif_nor_out_of_range(dev, offset, size)) {
		return -EINVAL;
	}
	/* The library would widen the range to whole sectors and erase those */
	if (!smif_nor_sector_starts_at(data, (uint32_t)offset) ||
	    !smif_nor_sector_starts_at(data, (uint32_t)(offset + size))) {
		return -EINVAL;
	}
	if (size == 0U) {
		return 0;
	}

	k_mutex_lock(&bus->lock, K_FOREVER);
	if (offset == 0 && size == data->device.memSize) {
		status = Cy_SMIF_MemEraseChip(smif_nor_base(dev), &data->mem, &bus->context);
	} else {
		status = Cy_SMIF_MemEraseSector(smif_nor_base(dev), &data->mem, (uint32_t)offset,
						size, &bus->context);
	}
	k_mutex_unlock(&bus->lock);

	return status == CY_SMIF_SUCCESS ? 0 : -EIO;
}

static const struct flash_parameters *smif_nor_get_parameters(const struct device *dev)
{
	static const struct flash_parameters parameters = {
		.write_block_size = 1,
		.erase_value = 0xff,
	};

	ARG_UNUSED(dev);

	return &parameters;
}

static int smif_nor_get_size(const struct device *dev, uint64_t *size)
{
	struct smif_nor_data *data = dev->data;

	*size = data->device.memSize;

	return 0;
}

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
static void smif_nor_page_layout(const struct device *dev, const struct flash_pages_layout **layout,
				 size_t *layout_size)
{
	struct smif_nor_data *data = dev->data;

	*layout = data->layout;
	*layout_size = data->layout_size;
}
#endif

#if defined(CONFIG_FLASH_JESD216_API)
static int smif_nor_sfdp_read(const struct device *dev, off_t offset, void *buf, size_t len)
{
	const uint8_t address[] = {(offset >> 16) & 0xff, (offset >> 8) & 0xff, offset & 0xff};
	struct smif_data *bus = smif_nor_bus(dev);
	int ret;

	k_mutex_lock(&bus->lock, K_FOREVER);
	ret = smif_nor_command(dev, NOR_CMD_READ_SFDP, address, sizeof(address), 8, NULL, buf, len);
	k_mutex_unlock(&bus->lock);

	return ret;
}

static int smif_nor_read_jedec_id(const struct device *dev, uint8_t *id)
{
	struct smif_data *bus = smif_nor_bus(dev);
	int ret;

	k_mutex_lock(&bus->lock, K_FOREVER);
	ret = smif_nor_command(dev, NOR_CMD_READ_ID, NULL, 0, 0, NULL, id, 3);
	k_mutex_unlock(&bus->lock);

	return ret;
}
#endif

static DEVICE_API(flash, smif_nor_api) = {
	.read = smif_nor_read,
	.write = smif_nor_write,
	.erase = smif_nor_erase,
	.get_parameters = smif_nor_get_parameters,
	.get_size = smif_nor_get_size,
#if defined(CONFIG_FLASH_PAGE_LAYOUT)
	.page_layout = smif_nor_page_layout,
#endif
#if defined(CONFIG_FLASH_JESD216_API)
	.sfdp_read = smif_nor_sfdp_read,
	.read_jedec_id = smif_nor_read_jedec_id,
#endif
};

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
static void smif_nor_build_layout(struct smif_nor_data *data)
{
	const cy_stc_smif_mem_device_cfg_t *device = &data->device;

	if (device->hybridRegionCount == 0U) {
		data->layout[0].pages_size = device->eraseSize;
		data->layout[0].pages_count = device->memSize / device->eraseSize;
		data->layout_size = 1;
		return;
	}
	for (uint32_t i = 0; i < device->hybridRegionCount; i++) {
		data->layout[i].pages_size = data->regions[i].eraseSize;
		data->layout[i].pages_count = data->regions[i].sectorsCount;
	}
	data->layout_size = device->hybridRegionCount;
}
#endif

static int smif_nor_init(const struct device *dev)
{
	const struct smif_nor_config *config = dev->config;
	struct smif_nor_data *data = dev->data;
	SMIF_Type *base = smif_nor_base(dev);
	cy_stc_smif_context_t *context = &smif_nor_bus(dev)->context;
	cy_en_smif_status_t status;
	bool quad = false;
	int ret;

	if (!device_is_ready(config->smif)) {
		return -ENODEV;
	}
	Cy_SMIF_SetDataSelect(base, config->slave, config->data_select);

	/* Whatever ran before may have left the flash in another mode */
	ret = smif_nor_command(dev, NOR_CMD_RESET_ENABLE, NULL, 0, 0, NULL, NULL, 0);
	if (ret == 0) {
		ret = smif_nor_command(dev, NOR_CMD_RESET, NULL, 0, 0, NULL, NULL, 0);
	}
	k_busy_wait(NOR_RESET_TIME_US);
	if (ret == 0 && config->quad_enable_s25fs) {
		ret = smif_nor_quad_enable_s25fs(dev);
	}
	if (ret < 0) {
		LOG_ERR("%s: cannot reset it", dev->name);
		return ret;
	}

	/* How to read the table itself is the caller's to say */
	data->sfdp_cmd = (cy_stc_smif_mem_cmd_t){
		.command = NOR_CMD_READ_SFDP,
		.cmdWidth = CY_SMIF_WIDTH_SINGLE,
		.addrWidth = CY_SMIF_WIDTH_SINGLE,
		.mode = CY_SMIF_NO_COMMAND_OR_MODE,
		.modeWidth = CY_SMIF_WIDTH_SINGLE,
		.dummyCycles = 8U,
		.dataWidth = CY_SMIF_WIDTH_SINGLE,
	};
	data->device.readSfdpCmd = &data->sfdp_cmd;
	data->device.readCmd = &data->read_cmd;
	data->device.writeEnCmd = &data->write_enable_cmd;
	data->device.writeDisCmd = &data->write_disable_cmd;
	data->device.eraseCmd = &data->erase_cmd;
	data->device.chipEraseCmd = &data->chip_erase_cmd;
	data->device.programCmd = &data->program_cmd;
	data->device.readStsRegWipCmd = &data->read_wip_cmd;
	data->device.readStsRegQeCmd = &data->read_qe_cmd;
	data->device.writeStsRegQeCmd = &data->write_qe_cmd;
	for (int i = 0; i < NOR_REGIONS; i++) {
		data->region_ptrs[i] = &data->regions[i];
	}
	data->device.hybridRegionInfo = data->region_ptrs;
	data->mem.slaveSelect = config->slave;
	data->mem.dataSelect = config->data_select;
	data->mem.flags = CY_SMIF_FLAG_DETECT_SFDP;
	data->mem.deviceCfg = &data->device;

	status = Cy_SMIF_MemInitSfdpMode(base, &data->mem, CY_SMIF_WIDTH_QUAD, CY_SMIF_SFDP_QER_0,
					 context);
	if (status == CY_SMIF_SUCCESS && data->read_cmd.dataWidth == CY_SMIF_WIDTH_QUAD &&
	    (Cy_SMIF_MemIsQuadEnabled(base, &data->mem, &quad, context) != CY_SMIF_SUCCESS ||
	     !quad)) {
		/* Turning quad mode on could mean writing its non-volatile registers */
		LOG_WRN("%s: quad mode is off, reading on two lines", dev->name);
		data->device.hybridRegionInfo = data->region_ptrs;
		status = Cy_SMIF_MemInitSfdpMode(base, &data->mem, CY_SMIF_WIDTH_DUAL,
						 CY_SMIF_SFDP_QER_0, context);
	}
	if (status != CY_SMIF_SUCCESS || data->device.memSize == 0U) {
		LOG_ERR("%s: no flash with an SFDP table found (%x)", dev->name,
			(unsigned int)status);
		return -ENODEV;
	}
#if defined(CONFIG_FLASH_PAGE_LAYOUT)
	smif_nor_build_layout(data);
#endif
	LOG_INF("%s: %u MiB, reads on %u lines", dev->name, data->device.memSize >> 20,
		data->read_cmd.dataWidth == CY_SMIF_WIDTH_QUAD ? 4U : 2U);

	return 0;
}

#define SMIF_NOR_INIT(n)                                                                           \
	static struct smif_nor_data smif_nor_data_##n;                                             \
	static const struct smif_nor_config smif_nor_config_##n = {                                \
		.smif = DEVICE_DT_GET(DT_INST_PARENT(n)),                                          \
		.slave = (cy_en_smif_slave_select_t)BIT(DT_INST_REG_ADDR(n)),                      \
		.data_select = (cy_en_smif_data_select_t)(DT_INST_PROP(n, data_line) / 2),         \
		.quad_enable_s25fs = DT_INST_PROP(n, quad_enable_s25fs),                           \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, smif_nor_init, NULL, &smif_nor_data_##n, &smif_nor_config_##n,    \
			      POST_KERNEL, CONFIG_FLASH_INIT_PRIORITY, &smif_nor_api);

DT_INST_FOREACH_STATUS_OKAY(SMIF_NOR_INIT)
