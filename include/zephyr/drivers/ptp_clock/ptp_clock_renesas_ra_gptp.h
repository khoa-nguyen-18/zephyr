/*
 * Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Renesas RA gPTP timer PTP clock driver
 *
 * Internal interface of the Renesas RA gPTP timer PTP clock driver for other drivers.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_PTP_CLOCK_PTP_CLOCK_RENESAS_RA_GPTP_H_
#define ZEPHYR_INCLUDE_DRIVERS_PTP_CLOCK_PTP_CLOCK_RENESAS_RA_GPTP_H_

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/slist.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @cond INTERNAL_HIDDEN */

struct ptp_clock_renesas_ra_gptp_step_callback;

/**
 * @brief Handler called after the gPTP timer was stepped.
 *
 * Called after ptp_clock_set() or ptp_clock_adjust() moved the timer, possibly with interrupts
 * locked: the handler must not block.
 *
 * @param dev PTP clock that was stepped.
 * @param cb Callback the handler was registered with.
 * @param step_ns Size of the step in nanoseconds, negative when the timer was set back.
 */
typedef void (*ptp_clock_renesas_ra_gptp_step_handler_t)(
	const struct device *dev, struct ptp_clock_renesas_ra_gptp_step_callback *cb,
	int64_t step_ns);

/** @brief Step callback, owned by the caller. */
struct ptp_clock_renesas_ra_gptp_step_callback {
	/** Node of the callback list of the PTP clock. */
	sys_snode_t node;
	/** Handler called after each step. */
	ptp_clock_renesas_ra_gptp_step_handler_t handler;
};

/**
 * @brief Add a step callback to a gPTP timer PTP clock.
 *
 * The callback must stay valid for the lifetime of the PTP clock and be added before the timer
 * is stepped.
 *
 * @param dev Renesas RA gPTP timer PTP clock.
 * @param cb Callback with its handler set.
 */
void ptp_clock_renesas_ra_gptp_step_callback_add(
	const struct device *dev, struct ptp_clock_renesas_ra_gptp_step_callback *cb);

/** @endcond */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_PTP_CLOCK_PTP_CLOCK_RENESAS_RA_GPTP_H_ */
