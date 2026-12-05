/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/poweroff.h>

#include <cmsis_core.h>
#include <cy_mcwdt.h>
#include <cy_syspm.h>
#include <cy_syslib.h>
#include <cy_wdt.h>

LOG_MODULE_REGISTER(soc_poweroff, CONFIG_SOC_LOG_LEVEL);

/* A registered SysPm callback, such as the RTC's while a backup-domain write
 * is synchronized, rejects Hibernate only for a few low-frequency clock cycles.
 */
#define POWEROFF_ENTRY_ATTEMPTS   10U
#define POWEROFF_RETRY_DELAY_MS   1U
/* Generous bound for the transition after the Hibernate request. */
#define POWEROFF_ENTRY_TIMEOUT_MS 100U
/* MCWDT recovery reset: CLK_LF cycles (about 0.5 s from the 32 kHz WCO or ILO),
 * well above the entry attempts above.
 */
#define POWEROFF_RECOVERY_MATCH   16384U
/* A counter starts after two CLK_LF cycles; the PDL recommends waiting 93 us. */
#define POWEROFF_MCWDT_WAIT_US    93U

/* Reset the device if it is still running after the recovery timeout. The
 * PDL enters Hibernate through WFI and returns only if something wakes the
 * CPU, so a request that is neither honoured nor woken would otherwise hang.
 * The MCWDT runs from CLK_LF and is not powered in Hibernate, so it cannot
 * cut a successful Hibernate short. The counter is free for this use: nothing
 * returns from sys_poweroff().
 */
static void poweroff_arm_recovery_reset(void)
{
	MCWDT_STRUCT_Type *mcwdt = MCWDT_STRUCT0;

	Cy_MCWDT_Unlock(mcwdt);
	Cy_MCWDT_Disable(mcwdt, CY_MCWDT_CTR0, POWEROFF_MCWDT_WAIT_US);
	Cy_MCWDT_SetMode(mcwdt, CY_MCWDT_COUNTER0, CY_MCWDT_MODE_RESET);
	Cy_MCWDT_SetClearOnMatch(mcwdt, CY_MCWDT_COUNTER0, 1U);
	Cy_MCWDT_SetMatch(mcwdt, CY_MCWDT_COUNTER0, POWEROFF_RECOVERY_MATCH, 0U);
	Cy_MCWDT_ResetCounters(mcwdt, CY_MCWDT_CTR0, POWEROFF_MCWDT_WAIT_US);
	Cy_MCWDT_Enable(mcwdt, CY_MCWDT_CTR0, POWEROFF_MCWDT_WAIT_US);
}

/* The WDT keeps running in Hibernate while the ILO is kept on for it, and its
 * first match there is a reset. Stop it so it cannot end Hibernate early; the
 * MCWDT recovery reset takes over its role until Hibernate is entered.
 */
static void poweroff_stop_watchdog(void)
{
	if (Cy_WDT_IsEnabled()) {
		Cy_WDT_Unlock();
		Cy_WDT_Disable();
	}
}

void z_sys_poweroff(void)
{
	cy_en_syspm_status_t status = CY_SYSPM_FAIL;

	poweroff_arm_recovery_reset();
	poweroff_stop_watchdog();

	/* Hibernate keeps only the backup domain and the wakeup logic; any
	 * wakeup (pin, RTC alarm or XRES) restarts the device through reset.
	 */
	for (uint32_t attempt = 0U; attempt < POWEROFF_ENTRY_ATTEMPTS; attempt++) {
		status = Cy_SysPm_SystemEnterHibernate();
		if (status == CY_SYSPM_SUCCESS) {
			break;
		}
		Cy_SysLib_Delay(POWEROFF_RETRY_DELAY_MS);
	}

	if (status == CY_SYSPM_SUCCESS) {
		/* The I/O state is frozen and the transition is under way. */
		Cy_SysLib_Delay(POWEROFF_ENTRY_TIMEOUT_MS);
	}

	/* Hibernate was rejected or not entered. A reset is the only way out that
	 * does not depend on a wakeup source, and it is reported as a software reset.
	 * A CPU that stays in WFI is reset by the MCWDT instead (a watchdog reset).
	 */
	LOG_PANIC();
	LOG_ERR("Hibernate entry failed (%d), resetting", (int)status);
	NVIC_SystemReset();
}
