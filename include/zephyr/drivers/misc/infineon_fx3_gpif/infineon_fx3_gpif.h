/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Infineon EZ-USB FX3 GPIF II
 *
 * GPIF II is a programmable state machine driving the processor port pins
 * (FX3 TRM chapter 7, registers in 10.7). An application describes the
 * state machine as a table of states, each with its outputs and up to two
 * exits, together with the interface registers, and loads it with
 * fx3_gpif_load(). fx3_gpif_switch() then starts it in a given state.
 * Data moves through the per-thread egress and ingress data registers
 * (register mode).
 *
 * The meanings of the alpha, beta and lambda bits are those of the FX3
 * SDK's cyu3gpif.h; the TRM does not list them.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_INFINEON_FX3_GPIF_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_INFINEON_FX3_GPIF_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * GPIF_CONFIG.PP_MODE for fx3_gpif_config::config: P-Port mode, in which an
 * external processor reaches the P-Port registers over the interface
 * (accesses with address bit A7 set) and sets up its own transfers (TRM
 * 7.4.6.1, 7.4.7.3). Needs an address of at least 8 bits. Untested.
 */
#define FX3_GPIF_CONFIG_PP_MODE BIT(30)

/** Number of states the waveform memory holds. */
#define FX3_GPIF_MAX_STATES    256
/** Number of distinct exit functions (GPIF_FUNCTION registers). */
#define FX3_GPIF_MAX_FUNCTIONS 32
/** Number of threads (data and address paths). */
#define FX3_GPIF_NUM_THREADS   4

/**
 * @name Alphas: outputs that act in the state's first clock
 * @{
 */
#define FX3_GPIF_ALPHA_DQ_OEN   BIT(0)       /**< drive the data bus */
#define FX3_GPIF_ALPHA_UPD_DOUT BIT(1)       /**< load output data from the egress path */
#define FX3_GPIF_ALPHA_SAMP_DIN BIT(2)       /**< sample the data bus */
#define FX3_GPIF_ALPHA_SAMP_AIN BIT(3)       /**< sample the address bus */
#define FX3_GPIF_ALPHA_USER(n)  BIT(4 + (n)) /**< user alpha 0-3, see ctrl_bus_select */
/** @} */

/**
 * @name Betas: actions, one clock later than the alphas
 * @{
 */
#define FX3_GPIF_BETA_USER(n)    BIT(n)               /**< user beta 0-3, see ctrl_bus_select */
#define FX3_GPIF_BETA_THREAD(t)  ((uint32_t)(t) << 4) /**< thread the data actions use */
#define FX3_GPIF_BETA_POP_RQ     BIT(6)  /**< take a word from the egress (read) queue */
#define FX3_GPIF_BETA_PUSH_WQ    BIT(7)  /**< put a word into the ingress (write) queue */
#define FX3_GPIF_BETA_POP_ARQ    BIT(8)  /**< take an address from the egress queue */
#define FX3_GPIF_BETA_PUSH_AWQ   BIT(9)  /**< put an address into the ingress queue */
#define FX3_GPIF_BETA_ADDR_OEN   BIT(10) /**< drive the address bus */
#define FX3_GPIF_BETA_CTRL_OEN   BIT(11) /**< drive the control outputs */
#define FX3_GPIF_BETA_INC_CTRL   BIT(12) /**< count the control counter */
#define FX3_GPIF_BETA_RST_CTRL   BIT(13) /**< reset the control counter */
#define FX3_GPIF_BETA_INC_ADDR   BIT(14) /**< count the address counter */
#define FX3_GPIF_BETA_RST_ADDR   BIT(15) /**< reset the address counter */
#define FX3_GPIF_BETA_INC_DATA   BIT(16) /**< count the data counter */
#define FX3_GPIF_BETA_RST_DATA   BIT(17) /**< reset the data counter */
#define FX3_GPIF_BETA_INTR_CPU   BIT(18) /**< interrupt the CPU */
#define FX3_GPIF_BETA_INTR_HOST  BIT(19) /**< interrupt the interface's host */
#define FX3_GPIF_BETA_UPD_AOUT   BIT(20) /**< load the output address */
#define FX3_GPIF_BETA_REG_ACCESS BIT(21) /**< data goes through the data registers */
#define FX3_GPIF_BETA_INIT_CRC   BIT(22)
#define FX3_GPIF_BETA_CALC_CRC   BIT(23)
#define FX3_GPIF_BETA_USE_CRC    BIT(24)
#define FX3_GPIF_BETA_SET_DRQ    BIT(25)
#define FX3_GPIF_BETA_CLR_DRQ    BIT(26)
#define FX3_GPIF_BETA_THR_DONE   BIT(27)
#define FX3_GPIF_BETA_THR_WRAPUP BIT(28)
#define FX3_GPIF_BETA_SEND_EOP   BIT(29)
#define FX3_GPIF_BETA_SEND_EOT   BIT(30)
#define FX3_GPIF_BETA_PP_ACCESS  BIT(31)
/** @} */

/**
 * @name Lambdas: inputs of the exit functions
 * @{
 */
#define FX3_GPIF_LAMBDA_CTRL(n)    (n) /**< CTRL[n] input, 0-15 */
#define FX3_GPIF_LAMBDA_DOUT_VALID 16U /**< egress data register holds a word */
#define FX3_GPIF_LAMBDA_DIN_VALID  17U /**< ingress data register holds a word */
#define FX3_GPIF_LAMBDA_CTRL_CNT   18U /**< control counter hit its limit */
#define FX3_GPIF_LAMBDA_ADDR_CNT   19U /**< address counter hit its limit */
#define FX3_GPIF_LAMBDA_DATA_CNT   20U /**< data counter hit its limit */
#define FX3_GPIF_LAMBDA_CTRL_CMP   21U
#define FX3_GPIF_LAMBDA_ADDR_CMP   22U
#define FX3_GPIF_LAMBDA_DATA_CMP   23U
#define FX3_GPIF_LAMBDA_DMA_THRES  24U
#define FX3_GPIF_LAMBDA_DMA_AREADY 25U
#define FX3_GPIF_LAMBDA_DMA_DREADY 26U
#define FX3_GPIF_LAMBDA_CRC_ERROR  27U
#define FX3_GPIF_LAMBDA_ONE        28U /**< always 1 */
#define FX3_GPIF_LAMBDA_INTR_ACTV  29U
#define FX3_GPIF_LAMBDA_CPU        30U /**< set by fx3_gpif_set_cpu_lambda() */
/** @} */

/**
 * @name Exit functions as 16-bit truth tables of the inputs a-d
 *
 * Combine with C bit operators: FX3_GPIF_FN_A & ~FX3_GPIF_FN_B is "a and
 * not b".
 * @{
 */
#define FX3_GPIF_FN_A     0xAAAAU
#define FX3_GPIF_FN_B     0xCCCCU
#define FX3_GPIF_FN_C     0xF0F0U
#define FX3_GPIF_FN_D     0xFF00U
#define FX3_GPIF_FN_TRUE  0xFFFFU
#define FX3_GPIF_FN_FALSE 0x0000U
/** @} */

/**
 * @name Events for fx3_gpif_set_callback(): the GPIF_INTR bits (TRM 10.7.6)
 * @{
 */
#define FX3_GPIF_EVT_DONE             BIT(0) /**< the machine reached its DONE state */
#define FX3_GPIF_EVT_INTR             BIT(1) /**< a state's FX3_GPIF_BETA_INTR_CPU */
#define FX3_GPIF_EVT_SWITCH_TIMEOUT   BIT(2)
#define FX3_GPIF_EVT_CRC_ERROR        BIT(3)
#define FX3_GPIF_EVT_ADDR_COUNT_HIT   BIT(4) /**< address counter at its limit */
#define FX3_GPIF_EVT_DATA_COUNT_HIT   BIT(5)
#define FX3_GPIF_EVT_CTRL_COUNT_HIT   BIT(6)
#define FX3_GPIF_EVT_ADDR_COMP_HIT    BIT(7)
#define FX3_GPIF_EVT_DATA_COMP_HIT    BIT(8)
#define FX3_GPIF_EVT_CTRL_COMP_HIT    BIT(9)
#define FX3_GPIF_EVT_EG_DATA_EMPTY(t) BIT(16 + (t))
#define FX3_GPIF_EVT_IN_DATA_VALID(t) BIT(20 + (t))
/** A GPIF error (PIB_INTR.GPIF_ERR); always reported, with its code. */
#define FX3_GPIF_EVT_ERROR            BIT(31)
/** @} */

/**
 * @name GPIF error codes (PIB_ERROR.GPIF_ERR_CODE, as named in the FX3 SDK)
 * @{
 */
#define FX3_GPIF_ERR_INADDR_OVERWRITE 1U /**< ingress address overwritten before read */
#define FX3_GPIF_ERR_EGADDR_INVALID   2U /**< egress address read before written */
#define FX3_GPIF_ERR_DATA_READ        3U /**< read from a data thread that is not ready */
#define FX3_GPIF_ERR_DATA_WRITE       4U /**< write to a data thread that is not ready */
#define FX3_GPIF_ERR_ADDR_READ        5U
#define FX3_GPIF_ERR_ADDR_WRITE       6U
#define FX3_GPIF_ERR_INVALID_STATE    8U /**< the machine reached an invalid state */
/** @} */

/**
 * Called in interrupt context with the events that occurred.
 *
 * @param events FX3_GPIF_EVT_* that occurred and were enabled
 * @param state the state that raised FX3_GPIF_EVT_INTR (GPIF_STATUS)
 * @param err FX3_GPIF_ERR_* with FX3_GPIF_EVT_ERROR, else 0
 */
typedef void (*fx3_gpif_callback_t)(const struct device *dev, uint32_t events, uint8_t state,
				    uint8_t err, void *user_data);

/**
 * One state of a GPIF II state machine.
 *
 * In each clock the state's left function is evaluated first: if true, the
 * machine goes to @p left; otherwise, if the right function is true, to
 * @p right; otherwise it stays. Its alphas and betas apply while it is
 * active; the alphas are the same whichever exit it then takes.
 *
 * A loaded machine is armed and does nothing until fx3_gpif_switch() starts
 * it. A state started by a switch should only pass the machine on: the
 * outputs and functions of a state come with a transition into it, and a
 * switch is none. Make it an always-true exit to the first working state.
 *
 * Exit functions are needed only for states that some exit leads to; the
 * driver collects the distinct truth tables of those.
 */
struct fx3_gpif_state {
	uint8_t alpha;     /**< FX3_GPIF_ALPHA_* */
	uint32_t beta;     /**< FX3_GPIF_BETA_* */
	uint8_t lambda[4]; /**< inputs a-d of both functions (FX3_GPIF_LAMBDA_*) */
	uint16_t left_fn;  /**< FX3_GPIF_FN_* truth table of the left exit */
	uint16_t right_fn; /**< truth table of the right exit, FX3_GPIF_FN_FALSE for none */
	uint8_t left;      /**< state after the left exit */
	uint8_t right;     /**< state after the right exit */
	uint8_t repeat;    /**< extra clocks the state lasts before its exits count */
	/** The betas in beta_once_mask act in the state's first clock only. */
	bool beta_once;
};

/**
 * A GPIF II interface: the state machine and its registers. The register
 * values are written as given; see TRM 10.7 for their fields.
 */
struct fx3_gpif_config {
	const struct fx3_gpif_state *states;
	uint16_t num_states;
	/** State machine clock in Hz from the PIB clock, or 0 for the PCLK input. */
	uint32_t clock_hz;
	/** GPIF_CONFIG without ENABLE and CLK_SOURCE, which the driver sets. */
	uint32_t config;
	uint32_t bus_config;
	uint32_t bus_config2;
	uint32_t ad_config;
	uint32_t ctrl_bus_direction;
	uint32_t ctrl_bus_default;
	uint32_t ctrl_bus_polarity;
	uint32_t ctrl_bus_toggle;
	/** CTRL[n] source: 0-3 user alphas 0-3, 4-7 user betas 0-3, and so on. */
	uint8_t ctrl_bus_select[16];
	uint32_t ctrl_count_config;
	uint32_t ctrl_count_reset;
	uint32_t ctrl_count_limit;
	uint32_t addr_count_config;
	uint32_t addr_count_reset;
	uint32_t addr_count_limit;
	uint32_t state_count_config;
	uint32_t state_count_limit;
	uint32_t data_count_config;
	uint32_t data_count_reset;
	uint32_t data_count_limit;
	uint32_t ctrl_comp_value;
	uint32_t ctrl_comp_mask;
	uint32_t data_comp_value;
	uint32_t data_comp_mask;
	uint32_t addr_comp_value;
	uint32_t addr_comp_mask;
	uint32_t thread_config[FX3_GPIF_NUM_THREADS];
	/** Betas that a state's beta_once applies to (GPIF_BETA_DEASSERT). */
	uint32_t beta_once_mask;
	/** User alphas before the first state change (WAVEFORM_CTRL.ALPHA_INIT). */
	uint8_t alpha_init;
};

/**
 * Stop the state machine and load an interface. The machine is then armed;
 * fx3_gpif_switch() starts it. On an error it stays stopped, with nothing
 * loaded.
 *
 * @retval 0 on success
 * @retval -EINVAL a state refers to a state that does not exist
 * @retval -ENOSPC more than FX3_GPIF_MAX_FUNCTIONS distinct exit functions
 * @retval -ENOTSUP the clock rate cannot be set
 */
int fx3_gpif_load(const struct device *dev, const struct fx3_gpif_config *cfg);

/**
 * Move the loaded state machine to @p state, leaving the current one at once.
 *
 * @retval -EIO nothing is loaded
 */
int fx3_gpif_switch(const struct device *dev, uint8_t state);

/** Stop the state machine; fx3_gpif_load() is needed again before a switch. */
int fx3_gpif_stop(const struct device *dev);

/**
 * Current state of the state machine. Between a load and the first switch
 * this is still the state the previous machine was last in (0 after reset).
 */
uint8_t fx3_gpif_get_state(const struct device *dev);

/**
 * Wait until the state machine is in @p state.
 *
 * @retval -EAGAIN not reached within @p timeout
 */
int fx3_gpif_wait_state(const struct device *dev, uint8_t state, k_timeout_t timeout);

/**
 * Set the event callback and the events it receives; FX3_GPIF_EVT_ERROR is
 * always included. A NULL @p cb disables the events.
 *
 * The data handshake of the read and write calls does not use events: the
 * EG_DATA_EMPTY and IN_DATA_VALID status bits lag behind the data
 * registers (seen on the kit).
 */
int fx3_gpif_set_callback(const struct device *dev, uint32_t events, fx3_gpif_callback_t cb,
			  void *user_data);

/**
 * @name PIB_INTR sources besides the GPIF's own (TRM 10.6.2)
 * @{
 */
#define FX3_GPIF_PIB_INTR_RD_MB_EMPTY BIT(0) /**< the processor has read the read mailbox */
#define FX3_GPIF_PIB_INTR_WR_MB_FULL  BIT(1) /**< the processor has written the write mailbox */
/** @} */

/**
 * Called in interrupt context with the FX3_GPIF_PIB_INTR_* bits that are
 * set and enabled. The handler clears the ones it handled in PIB_INTR
 * (write 1 to clear).
 */
typedef void (*fx3_gpif_pib_handler_t)(const struct device *dev, uint32_t intr, void *user_data);

/**
 * Handle the PIB interrupt sources in @p mask (FX3_GPIF_PIB_INTR_*), which
 * share the GPIF's interrupt, for a driver of the same block such as the
 * P-Port mailbox. Replaces any earlier handler; a zero @p mask disables
 * them.
 *
 * @retval -EINVAL @p mask has other bits, or a mask without a handler
 */
int fx3_gpif_set_pib_handler(const struct device *dev, uint32_t mask,
			     fx3_gpif_pib_handler_t handler, void *user_data);

/** Set or clear FX3_GPIF_LAMBDA_CPU. */
void fx3_gpif_set_cpu_lambda(const struct device *dev, bool value);

/**
 * Hand one word to @p thread's egress data register, once the state machine
 * has taken the previous one.
 *
 * Only the state machine marks a word taken (TRM 10.7.30, EG_DATA_VALID):
 * a word that no machine took stays in the register across fx3_gpif_stop()
 * and fx3_gpif_load(), and the next machine to take a word gets it.
 *
 * @retval -EAGAIN the previous word was not taken within @p timeout
 */
int fx3_gpif_write_word(const struct device *dev, uint8_t thread, uint32_t word,
			k_timeout_t timeout);

/**
 * Wait until the state machine has taken the word last written to
 * @p thread's egress data register.
 *
 * @retval -EAGAIN not taken within @p timeout
 */
int fx3_gpif_wait_egress(const struct device *dev, uint8_t thread, k_timeout_t timeout);

/**
 * Take one word from @p thread's ingress data register.
 *
 * @retval -EAGAIN no word arrived within @p timeout
 */
int fx3_gpif_read_word(const struct device *dev, uint8_t thread, uint32_t *word,
		       k_timeout_t timeout);

/**
 * Drop any word waiting in @p thread's ingress data register, for example
 * one a read machine fetched ahead before it was stopped.
 */
void fx3_gpif_flush_ingress(const struct device *dev, uint8_t thread);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MISC_INFINEON_FX3_GPIF_H_ */
