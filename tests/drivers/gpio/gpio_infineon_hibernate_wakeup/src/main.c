/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/ztest.h>

#include <cy_syspm.h>

/* P0.4 is Hibernate wakeup pin 1 on the PSOC 6 02 die. */
#define WAKEUP_PIN 4U

static const struct device *const port = DEVICE_DT_GET(DT_NODELABEL(gpio_prt0));

static bool wakeup_armed(void)
{
	return (SRSS_PWR_HIBERNATE & CY_SYSPM_HIB_WAKEUP_PIN1_MASK) != 0U;
}

static bool wakeup_active_high(void)
{
	return (SRSS_PWR_HIBERNATE & CY_SYSPM_HIB_WAKEUP_PIN1_POLARITY_HIGH_MASK) != 0U;
}

static void arm_low_level_wakeup(void)
{
	zassert_ok(gpio_pin_interrupt_configure(port, WAKEUP_PIN,
						GPIO_INT_LEVEL_LOW | GPIO_INT_WAKEUP));
	zassert_true(wakeup_armed());
	zassert_false(wakeup_active_high());
}

ZTEST(gpio_infineon_hibernate_wakeup, test_rejected_request_keeps_wakeup)
{
	arm_low_level_wakeup();

	/* Level interrupts without GPIO_INT_WAKEUP are not supported. */
	zassert_equal(gpio_pin_interrupt_configure(port, WAKEUP_PIN, GPIO_INT_LEVEL_HIGH),
		      -ENOTSUP);
	zassert_true(wakeup_armed());
	zassert_false(wakeup_active_high());

	/* Edge wakeup cannot be armed for Hibernate. */
	zassert_equal(gpio_pin_interrupt_configure(port, WAKEUP_PIN,
						   GPIO_INT_EDGE_RISING | GPIO_INT_WAKEUP),
		      -ENOTSUP);
	zassert_true(wakeup_armed());
	zassert_false(wakeup_active_high());
}

ZTEST(gpio_infineon_hibernate_wakeup, test_accepted_request_replaces_wakeup)
{
	arm_low_level_wakeup();
	zassert_ok(gpio_pin_interrupt_configure(port, WAKEUP_PIN, GPIO_INT_EDGE_FALLING));
	zassert_false(wakeup_armed());

	arm_low_level_wakeup();
	zassert_ok(gpio_pin_interrupt_configure(port, WAKEUP_PIN, GPIO_INT_DISABLE));
	zassert_false(wakeup_armed());
}

ZTEST(gpio_infineon_hibernate_wakeup, test_high_level_wakeup)
{
	zassert_ok(gpio_pin_interrupt_configure(port, WAKEUP_PIN,
						GPIO_INT_LEVEL_HIGH | GPIO_INT_WAKEUP));
	zassert_true(wakeup_armed());
	zassert_true(wakeup_active_high());
}

static void *setup(void)
{
	zassert_true(device_is_ready(port));
	zassert_ok(gpio_pin_configure(port, WAKEUP_PIN, GPIO_INPUT | GPIO_PULL_UP));
	return NULL;
}

static void after(void *fixture)
{
	ARG_UNUSED(fixture);
	(void)gpio_pin_interrupt_configure(port, WAKEUP_PIN, GPIO_INT_DISABLE);
	Cy_SysPm_ClearHibernateWakeupSource(CY_SYSPM_HIBERNATE_PIN1_HIGH);
}

ZTEST_SUITE(gpio_infineon_hibernate_wakeup, NULL, setup, NULL, after, NULL);
