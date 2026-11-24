// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2015 MediaTek Inc.
 *
 * Extracted from drivers/power/mt81xx/mt_battery_meter.c (HW_FG paths),
 * mt_battery_common.c (UI level, battery thread) and mt_switch_charging.c
 * (charge state machine), LOS 18.1 3.18 kernel for the GPD XD+.
 *
 * Config as built: CONFIG_SOC_BY_HW_FG, CONFIG_MTK_ENABLE_AGING_ALGORITHM,
 * CONFIG_SWCHR_POWER_PATH, CONFIG_MTK_KERNEL_POWER_OFF_CHARGING,
 * CONFIG_MTK_PUMP_EXPRESS_PLUS_SUPPORT, CONFIG_CONFIG_DIS_CHECK_BATTERY; not
 * CONFIG_POWER_EXT, JEITA, LIFETIME_DATA, CYCLE_AGING_DATA,
 * QMAX_UPDATE_BY_CHARGED_CAPACITY, FIXED_T25_FOR_NO_BATTERY,
 * DISABLE_POWER_ON_OFF_VOLTAGE_LIMITATION, BAT_LOW_TEMP_PROTECT_ENABLE,
 * STOP_CHARGING_IN_TAKLING.
 *
 * Names, integer arithmetic and statement order follow the vendor; kernel
 * plumbing (kthread, hrtimer, mutexes, wakelocks, sysfs, proc, uevents) is
 * replaced by explicit calls: mtkfg_start(), mtkfg_periodic(),
 * mtkfg_chrdet_irq(), mtkfg_suspend(), mtkfg_resume().
 */
#include "mtkfg_core.h"

#ifdef __KERNEL__
#include <linux/kernel.h>
#define mtkfg_abs(x) abs(x)
#define mtkfg_llabs(x) abs(x)
#else
#include <stdlib.h>
#define mtkfg_abs(x) abs(x)
#define mtkfg_llabs(x) llabs(x)
#endif

static const struct mtkfg_hal *hal;

/* ============================================================ // */
/* logging */
/* ============================================================ // */
static int Enable_FGADC_LOG = BM_LOG_ERROR;
static int Enable_BATDRV_LOG = BAT_LOG_FULL;

#define bm_print(num, fmt, ...) \
do { \
	if (Enable_FGADC_LOG >= (int)num && hal->log) \
		hal->log(hal->ctx, num, fmt, ##__VA_ARGS__); \
} while (0)

#define battery_log(num, fmt, ...) \
do { \
	if (Enable_BATDRV_LOG >= (int)num && hal->log) \
		hal->log(hal->ctx, num, fmt, ##__VA_ARGS__); \
} while (0)

#undef pr_warn
#define pr_warn(fmt, ...) \
do { if (hal->log) hal->log(hal->ctx, 0, fmt, ##__VA_ARGS__); } while (0)

/* ============================================================ // */
/* platform shims */
/* ============================================================ // */
static void msleep(unsigned int ms)
{
	if (hal->msleep)
		hal->msleep(hal->ctx, ms);
}

static int get_boot_reason(void)
{
	return hal->get_boot_reason(hal->ctx);
}

static int get_boot_mode(void)
{
	return hal->get_boot_mode(hal->ctx);
}

static bool mt_usb_is_device(void)
{
	return hal->usb_is_device ? hal->usb_is_device(hal->ctx) : true;
}

/* mt_battery_common.h inline wrappers around g_bat.charger */
static void bat_charger_enable(bool enable)
{
	if (hal->chr_enable)
		hal->chr_enable(hal->ctx, enable);
}

static void bat_charger_enable_power_path(bool enable)
{
	if (hal->chr_enable_power_path)
		hal->chr_enable_power_path(hal->ctx, enable);
}

static bool bat_charger_is_pcm_timer_trigger(void)
{
	return hal->chr_is_pcm_timer_trigger ? hal->chr_is_pcm_timer_trigger(hal->ctx) : false;
}

static int bat_charger_get_charger_type(void)
{
	return hal->chr_type ? hal->chr_type(hal->ctx) : STANDARD_CHARGER;
}

static int bat_charger_get_battery_status(void)
{
	return hal->chr_battery_status ? hal->chr_battery_status(hal->ctx) : 0;
}

static bool bat_charger_get_detect_status(void)
{
	return hal->chr_detect(hal->ctx);
}

static bool bat_charger_get_charging_status(void)
{
	return hal->chr_charging_done(hal->ctx);
}

/* ============================================================ // */
/* mt_battery_meter.c: global variable */
/* ============================================================ // */
static s32 g_currentfactor = 100;

static BATTERY_METER_CONTROL battery_meter_ctrl;

static bool gFG_Is_Charging;
static bool gFG_Is_Init;
static struct mt_battery_meter_custom_data *p_bat_meter_data;

static int g_R_BAT_SENSE;
static int g_R_I_SENSE;
static int g_R_CHARGER_1;
static int g_R_CHARGER_2;
static int g_R_FG_offset;

static int fg_qmax_update_for_aging_flag = 1;

/* debug purpose */
static s32 g_hw_ocv_debug;
static s32 g_hw_soc_debug;
static s32 g_sw_soc_debug;
static s32 g_rtc_soc_debug;

/* HW FG */
static s32 gFG_DOD0;
static s32 gFG_DOD1;
static s32 gFG_columb;
static s32 gFG_voltage;
static s32 gFG_current;
static s32 gFG_capacity;
static s32 gFG_capacity_by_c;
static s32 gFG_capacity_by_c_init;
static s32 gFG_capacity_by_v;
static s32 gFG_capacity_by_v_init;
static s32 gFG_temp = 100;
static s32 gFG_resistance_bat;
static s32 gFG_compensate_value;
static s32 gFG_ori_voltage;
static s32 gFG_BATT_CAPACITY;
static s32 gFG_voltage_init;
static s32 gFG_15_vlot = 3700;
static s32 gFG_BATT_CAPACITY_init_high_current = 1200;
static s32 gFG_BATT_CAPACITY_aging = 1200;

static s32 g_sw_vbat_temp;
static s32 g_hw_ocv_before_sleep;

static long time_before_sleep;	/* struct timespec .tv_sec */

/* voltage mode */
static s32 gfg_percent_check_point = 50;
static s32 volt_mode_update_timer;
static s32 volt_mode_update_time_out = 6;	/* 1mins */

/* EM */
static s32 g_fg_dbg_bat_hwocv;
static s32 g_fg_dbg_bat_volt;
static s32 g_fg_dbg_bat_current;
static s32 g_fg_dbg_bat_zcv;
static s32 g_fg_dbg_bat_temp;
static s32 g_fg_dbg_bat_r;
static s32 g_fg_dbg_bat_car;
static s32 g_fg_dbg_bat_qmax;
static s32 g_fg_dbg_d0;
static s32 g_fg_dbg_d1;
static s32 g_fg_dbg_percentage;
static s32 g_fg_dbg_percentage_fg;
static s32 g_fg_dbg_percentage_voltmode;

static s32 FGbatteryIndex;
static s32 FGbatteryVoltageSum;
static s32 gFG_voltage_AVG;
static s32 gFG_vbat_offset;
static s32 g_tracking_point;
static s32 FGvbatVoltageBuffer[36];	/* tmp fix */

static s32 g_rtc_fg_soc;

/* aging mechanism */
static s32 aging_ocv_1;
static s32 aging_ocv_2;
static s32 aging_car_1;
static s32 aging_car_2;
static s32 aging_dod_1;
static s32 aging_dod_2;
static long aging_resume_time_1;
static long aging_resume_time_2;

#define SELF_DISCHARGE_CHECK_THRESHOLD 3
#define OCV_RECOVER_TIME 1800
#define DOD1_ABOVE_THRESHOLD 30
#define DOD2_BELOW_THRESHOLD 70
#define MIN_DOD_DIFF_THRESHOLD 60
#define MIN_AGING_FACTOR 90

/* Temperature window size */
#define TEMP_AVERAGE_SIZE	12

static int meter_reset_count;

/* forward declarations (mt_battery_common.c) */
static bool bat_is_charger_exist(void);
static u32 bat_get_ui_percentage(void);
static s32 battery_meter_get_battery_voltage(void);
static s32 battery_meter_get_battery_temperature(void);

/* ============================================================ // */
static int get_r_fg_value(void)
{
	return p_bat_meter_data->r_fg_value + g_R_FG_offset;
}

static int BattThermistorConverTemp(int Res)
{
	int i = 0;
	int RES1 = 0, RES2 = 0;
	int TBatt_Value = -200, TMP1 = 0, TMP2 = 0;
	int saddles = p_bat_meter_data->battery_ntc_table_saddles;
	struct BATT_TEMPERATURE *batt_temp_table =
	    (struct BATT_TEMPERATURE *)p_bat_meter_data->p_batt_temperature_table;

	if (Res >= batt_temp_table[0].TemperatureR) {
		TBatt_Value = batt_temp_table[0].BatteryTemp;
	} else if (Res <= batt_temp_table[saddles - 1].TemperatureR) {
		TBatt_Value = batt_temp_table[saddles - 1].BatteryTemp;
	} else {
		RES1 = batt_temp_table[0].TemperatureR;
		TMP1 = batt_temp_table[0].BatteryTemp;

		for (i = 0; i <= saddles - 1; i++) {
			if (Res >= batt_temp_table[i].TemperatureR) {
				RES2 = batt_temp_table[i].TemperatureR;
				TMP2 = batt_temp_table[i].BatteryTemp;
				break;
			}

			RES1 = batt_temp_table[i].TemperatureR;
			TMP1 = batt_temp_table[i].BatteryTemp;
		}

		TBatt_Value = (((Res - RES2) * TMP1) + ((RES1 - Res) * TMP2)) / (RES1 - RES2);
	}

	return TBatt_Value;
}

static s32 fgauge_get_Q_max(s16 temperature)
{
	s32 ret_Q_max = 0;
	s32 low_temperature = 0, high_temperature = 0;
	s32 low_Q_max = 0, high_Q_max = 0;

	if (temperature <= p_bat_meter_data->tempearture_t1) {
		low_temperature = (-10);
		low_Q_max = p_bat_meter_data->q_max_neg_10;
		high_temperature = p_bat_meter_data->tempearture_t1;
		high_Q_max = p_bat_meter_data->q_max_pos_0;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else if (p_bat_meter_data->p_battery_profile_t1_5 &&
			temperature <= p_bat_meter_data->temperature_t1_5) {
			low_temperature = p_bat_meter_data->tempearture_t1;
			low_Q_max = p_bat_meter_data->q_max_pos_0;
			high_temperature = p_bat_meter_data->temperature_t1_5;
			high_Q_max = p_bat_meter_data->q_max_pos_10;

			if (temperature < low_temperature)
				temperature = low_temperature;

	} else if (temperature <= p_bat_meter_data->temperature_t2) {

		if (p_bat_meter_data->p_battery_profile_t1_5) {
			low_temperature = p_bat_meter_data->temperature_t1_5;
			low_Q_max = p_bat_meter_data->q_max_pos_10;
		} else {
			low_temperature = p_bat_meter_data->tempearture_t1;
			low_Q_max = p_bat_meter_data->q_max_pos_0;
		}
		high_temperature = p_bat_meter_data->temperature_t2;
		high_Q_max = p_bat_meter_data->q_max_pos_25;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else {
		low_temperature = p_bat_meter_data->temperature_t2;
		low_Q_max = p_bat_meter_data->q_max_pos_25;
		high_temperature = p_bat_meter_data->temperature_t3;
		high_Q_max = p_bat_meter_data->q_max_pos_50;

		if (temperature > high_temperature)
			temperature = high_temperature;

	}

	ret_Q_max = low_Q_max + (((temperature - low_temperature) * (high_Q_max - low_Q_max)
				 ) / (high_temperature - low_temperature)
	    );

	bm_print(BM_LOG_FULL, "[fgauge_get_Q_max] Q_max = %d\r\n", ret_Q_max);

	return ret_Q_max;
}

static s32 fgauge_get_Q_max_high_current(s16 temperature)
{
	s32 ret_Q_max = 0;
	s32 low_temperature = 0, high_temperature = 0;
	s32 low_Q_max = 0, high_Q_max = 0;

	if (temperature <= p_bat_meter_data->tempearture_t1) {
		low_temperature = (-10);
		low_Q_max = p_bat_meter_data->q_max_neg_10_h_current;
		high_temperature = p_bat_meter_data->tempearture_t1;
		high_Q_max = p_bat_meter_data->q_max_pos_0_h_current;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else if (p_bat_meter_data->p_battery_profile_t1_5 &&
		temperature <= p_bat_meter_data->temperature_t1_5) {
		low_temperature = p_bat_meter_data->tempearture_t1;
		low_Q_max = p_bat_meter_data->q_max_pos_0_h_current;
		high_temperature = p_bat_meter_data->temperature_t1_5;
		high_Q_max = p_bat_meter_data->q_max_pos_10_h_current;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else if (temperature <= p_bat_meter_data->temperature_t2) {

		if (p_bat_meter_data->p_battery_profile_t1_5) {
			low_temperature = p_bat_meter_data->temperature_t1_5;
			low_Q_max = p_bat_meter_data->q_max_pos_10_h_current;
		} else {
			low_temperature = p_bat_meter_data->tempearture_t1;
			low_Q_max = p_bat_meter_data->q_max_pos_0_h_current;
		}
		high_temperature = p_bat_meter_data->temperature_t2;
		high_Q_max = p_bat_meter_data->q_max_pos_25_h_current;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else {
		low_temperature = p_bat_meter_data->temperature_t2;
		low_Q_max = p_bat_meter_data->q_max_pos_25_h_current;
		high_temperature = p_bat_meter_data->temperature_t3;
		high_Q_max = p_bat_meter_data->q_max_pos_50_h_current;

		if (temperature > high_temperature)
			temperature = high_temperature;

	}

	ret_Q_max = low_Q_max + (((temperature - low_temperature) * (high_Q_max - low_Q_max)
				 ) / (high_temperature - low_temperature)
	    );

	bm_print(BM_LOG_FULL, "[fgauge_get_Q_max_high_current] Q_max = %d\r\n", ret_Q_max);

	return ret_Q_max;
}

/* The vendor returned 25 regardless; this board's NTC works. */
static int BattVoltToTemp(int dwVolt)
{
	s64 TRes_temp;
	s64 TRes;
	int sBaTTMP = -100;
	s64 critical_low_v;
	struct BATT_TEMPERATURE *batt_temp_table =
	    (struct BATT_TEMPERATURE *)p_bat_meter_data->p_batt_temperature_table;

	critical_low_v =
	    (batt_temp_table[0].TemperatureR * (s64) p_bat_meter_data->rbat_pull_up_volt);
	critical_low_v = critical_low_v /
	       (batt_temp_table[0].TemperatureR + p_bat_meter_data->rbat_pull_up_volt);

	/* Open or shorted NTC: a fixed 25, as the vendor reported. */
	if (dwVolt >= critical_low_v || dwVolt <= 0)
		return 25;

	TRes_temp = (p_bat_meter_data->rbat_pull_up_r * (s64) dwVolt);
	TRes_temp = TRes_temp / (p_bat_meter_data->rbat_pull_up_volt - dwVolt);

	TRes = (TRes_temp * p_bat_meter_data->rbat_pull_down_r);
	TRes = TRes / mtkfg_llabs(p_bat_meter_data->rbat_pull_down_r - TRes_temp);

	/* convert register to temperature */
	sBaTTMP = BattThermistorConverTemp((int)TRes);

	return sBaTTMP;
}

static int force_get_tbat(void)
{
	int bat_temperature_volt = 0;
	int bat_temperature_val = 0;
	int fg_r_value = 0;
	s32 fg_current_temp = 0;
	bool fg_current_state = false;
	int bat_temperature_volt_temp = 0;
	int ret = 0;

	static int vbat_on_discharge, current_discharge;
	static int vbat_on_charge, current_charge;
	int resident_R = 0;
	static bool battery_check_done;
	static bool battery_exist;
	u32 baton_count = 0;
	u32 i;

	if (gFG_Is_Init == false)
		return 0;

	if (battery_check_done == false) {
		for (i = 0; i < 3; i++)
			baton_count += bat_charger_get_battery_status();

		if (baton_count >= 3) {
			pr_warn("[BATTERY] No battery detected.\n");
			battery_exist = false;
		} else {
			battery_exist = true;
		}
		battery_check_done = true;
	}
	(void)battery_exist;

	/* Get V_BAT_Temperature */
	bat_temperature_volt = 2;
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_ADC_V_BAT_TEMP, &bat_temperature_volt);

	if (bat_temperature_volt != 0) {
		fg_r_value = get_r_fg_value();

		ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT, &fg_current_temp);
		ret =
		    battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT_SIGN, &fg_current_state);
		fg_current_temp = fg_current_temp / 10;

		if (fg_current_state == true) {
			if (vbat_on_charge == 0) {
				vbat_on_charge = bat_temperature_volt;
				current_charge = fg_current_temp;
			}
			bat_temperature_volt_temp = bat_temperature_volt;
			bat_temperature_volt =
			    bat_temperature_volt - ((fg_current_temp * fg_r_value) / 1000);
		} else {
			if (vbat_on_discharge == 0) {
				vbat_on_discharge = bat_temperature_volt;
				current_discharge = fg_current_temp;
			}
			bat_temperature_volt_temp = bat_temperature_volt;
			bat_temperature_volt =
			    bat_temperature_volt + ((fg_current_temp * fg_r_value) / 1000);
		}

		if (vbat_on_charge != 0 && vbat_on_discharge != 0) {
			if (current_charge + current_discharge != 0) {
				resident_R =
				    (1000 * (vbat_on_charge - vbat_on_discharge)) /
				    (current_charge + current_discharge) -
				    p_bat_meter_data->r_fg_value;
				bm_print(BM_LOG_FULL, "[auto K for resident R] %d\n", resident_R);
			}
			vbat_on_charge = 0;
			vbat_on_discharge = 0;
		}

		bat_temperature_val = BattVoltToTemp(bat_temperature_volt);
	}
	(void)ret;

	bm_print(BM_LOG_FULL, "[force_get_tbat] %d,%d,%d,%d,%d,%d\n",
		 bat_temperature_volt_temp, bat_temperature_volt, fg_current_state, fg_current_temp,
		 fg_r_value, bat_temperature_val);

	return bat_temperature_val;
}

static int fgauge_get_saddles(void)
{
	if (p_bat_meter_data)
		return p_bat_meter_data->battery_profile_saddles;
	else
		return 0;
}

static int fgauge_get_saddles_r_table(void)
{
	if (p_bat_meter_data)
		return p_bat_meter_data->battery_r_profile_saddles;
	else
		return 0;
}

static struct BATTERY_PROFILE_STRUCT *fgauge_get_profile(u32 temperature)
{
	if (temperature == (u32)p_bat_meter_data->temperature_t0)
		return p_bat_meter_data->p_battery_profile_t0;
	else if (temperature == (u32)p_bat_meter_data->tempearture_t1)
		return p_bat_meter_data->p_battery_profile_t1;
	else if (temperature == (u32)p_bat_meter_data->temperature_t1_5)
		return p_bat_meter_data->p_battery_profile_t1_5;
	else if (temperature == (u32)p_bat_meter_data->temperature_t2)
		return p_bat_meter_data->p_battery_profile_t2;
	else if (temperature == (u32)p_bat_meter_data->temperature_t3)
		return p_bat_meter_data->p_battery_profile_t3;
	else if (temperature == (u32)p_bat_meter_data->temperature_t)
		return p_bat_meter_data->p_battery_profile_temperature;
	else
		return NULL;
}

static struct R_PROFILE_STRUCT *fgauge_get_profile_r_table(u32 temperature)
{
	if (temperature == (u32)p_bat_meter_data->temperature_t0)
		return p_bat_meter_data->p_r_profile_t0;
	else if (temperature == (u32)p_bat_meter_data->tempearture_t1)
		return p_bat_meter_data->p_r_profile_t1;
	else if (temperature == (u32)p_bat_meter_data->temperature_t1_5)
		return p_bat_meter_data->p_r_profile_t1_5;
	else if (temperature == (u32)p_bat_meter_data->temperature_t2)
		return p_bat_meter_data->p_r_profile_t2;
	else if (temperature == (u32)p_bat_meter_data->temperature_t3)
		return p_bat_meter_data->p_r_profile_t3;
	else if (temperature == (u32)p_bat_meter_data->temperature_t)
		return p_bat_meter_data->p_r_profile_temperature;
	else
		return NULL;
}

static s32 fgauge_read_capacity_by_v(s32 voltage)
{
	int i = 0, saddles = 0;
	struct BATTERY_PROFILE_STRUCT *profile_p;
	s32 ret_percent = 0;

	profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t);
	if (profile_p == NULL) {
		bm_print(BM_LOG_CRTI, "[FGADC] fgauge get ZCV profile : fail !\r\n");
		return 100;
	}

	saddles = fgauge_get_saddles();

	if (voltage > (profile_p + 0)->voltage)
		return 100;	/* battery capacity, not dod */

	if (voltage < (profile_p + saddles - 1)->voltage)
		return 0;	/* battery capacity, not dod */

	for (i = 0; i < saddles - 1; i++) {
		if ((voltage <= (profile_p + i)->voltage)
		    && (voltage >= (profile_p + i + 1)->voltage)) {
			ret_percent =
			    (profile_p + i)->percentage +
			    (((((profile_p + i)->voltage) -
			       voltage) * (((profile_p + i + 1)->percentage) -
					   ((profile_p + i)->percentage))
			     ) / (((profile_p + i)->voltage) - ((profile_p + i + 1)->voltage))
			    );

			break;
		}

	}
	ret_percent = 100 - ret_percent;

	return ret_percent;
}

static s32 fgauge_read_v_by_capacity(int bat_capacity)
{
	int i = 0, saddles = 0;
	struct BATTERY_PROFILE_STRUCT *profile_p;
	s32 ret_volt = 0;

	profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t);
	if (profile_p == NULL) {
		bm_print(BM_LOG_CRTI,
			 "[fgauge_read_v_by_capacity] fgauge get ZCV profile : fail !\r\n");
		return 3700;
	}

	saddles = fgauge_get_saddles();

	if (bat_capacity < (profile_p + 0)->percentage)
		return 3700;

	if (bat_capacity > (profile_p + saddles - 1)->percentage)
		return 3700;

	for (i = 0; i < saddles - 1; i++) {
		if ((bat_capacity >= (profile_p + i)->percentage)
		    && (bat_capacity <= (profile_p + i + 1)->percentage)) {
			ret_volt =
			    (profile_p + i)->voltage -
			    (((bat_capacity -
			       ((profile_p + i)->percentage)) * (((profile_p + i)->voltage) -
								 ((profile_p + i + 1)->voltage))
			     ) / (((profile_p + i + 1)->percentage) - ((profile_p + i)->percentage))
			    );

			break;
		}
	}

	return ret_volt;
}

static s32 fgauge_read_d_by_v(s32 volt_bat)
{
	int i = 0, saddles = 0;
	struct BATTERY_PROFILE_STRUCT *profile_p;
	s32 ret_d = 0;

	profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t);
	if (profile_p == NULL) {
		bm_print(BM_LOG_CRTI, "[FGADC] fgauge get ZCV profile : fail !\r\n");
		return 100;
	}

	saddles = fgauge_get_saddles();

	if (volt_bat > (profile_p + 0)->voltage)
		return 0;

	if (volt_bat < (profile_p + saddles - 1)->voltage)
		return 100;

	for (i = 0; i < saddles - 1; i++) {
		if ((volt_bat <= (profile_p + i)->voltage)
		    && (volt_bat >= (profile_p + i + 1)->voltage)) {
			ret_d =
			    (profile_p + i)->percentage +
			    (((((profile_p + i)->voltage) -
			       volt_bat) * (((profile_p + i + 1)->percentage) -
					    ((profile_p + i)->percentage))
			     ) / (((profile_p + i)->voltage) - ((profile_p + i + 1)->voltage))
			    );

			break;
		}

	}

	return ret_d;
}

static s32 fgauge_read_r_bat_by_v(s32 voltage)
{
	int i = 0, saddles = 0;
	struct R_PROFILE_STRUCT *profile_p;
	s32 ret_r = 0;

	profile_p = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t);
	if (profile_p == NULL) {
		bm_print(BM_LOG_ERROR, "[FGADC] fgauge get R-Table profile : fail !\r\n");
		return 0;
	}

	saddles = fgauge_get_saddles_r_table();

	if (voltage > (profile_p + 0)->voltage)
		return (profile_p + 0)->resistance;

	if (voltage < (profile_p + saddles - 1)->voltage)
		return (profile_p + saddles - 1)->resistance;

	for (i = 0; i < saddles - 1; i++) {
		if ((voltage <= (profile_p + i)->voltage)
		    && (voltage >= (profile_p + i + 1)->voltage)) {
			ret_r =
			    (profile_p + i)->resistance +
			    (((((profile_p + i)->voltage) -
			       voltage) * (((profile_p + i + 1)->resistance) -
					   ((profile_p + i)->resistance))
			     ) / (((profile_p + i)->voltage) - ((profile_p + i + 1)->voltage))
			    );
			break;
		}
	}

	return ret_r;
}

static void fgauge_construct_battery_profile(s32 temperature,
					     struct BATTERY_PROFILE_STRUCT *temp_profile_p)
{
	struct BATTERY_PROFILE_STRUCT *low_profile_p, *high_profile_p;
	s32 low_temperature, high_temperature;
	int i, saddles;
	s32 temp_v_1 = 0, temp_v_2 = 0;

	if (temperature <= p_bat_meter_data->tempearture_t1) {
		low_profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t0);
		high_profile_p = fgauge_get_profile(p_bat_meter_data->tempearture_t1);
		low_temperature = (-10);
		high_temperature = p_bat_meter_data->tempearture_t1;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else if (p_bat_meter_data->p_battery_profile_t1_5 &&
		temperature <= p_bat_meter_data->temperature_t1_5) {
		low_profile_p = fgauge_get_profile(p_bat_meter_data->tempearture_t1);
		high_profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t1_5);
		low_temperature = p_bat_meter_data->tempearture_t1;
		high_temperature = p_bat_meter_data->temperature_t1_5;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else if (temperature <= p_bat_meter_data->temperature_t2) {

		if (p_bat_meter_data->p_battery_profile_t1_5) {
			low_profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t1_5);
			low_temperature = p_bat_meter_data->temperature_t1_5;
		} else {
			low_profile_p = fgauge_get_profile(p_bat_meter_data->tempearture_t1);
			low_temperature = p_bat_meter_data->tempearture_t1;
		}

		high_profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t2);
		high_temperature = p_bat_meter_data->temperature_t2;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else {
		low_profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t2);
		high_profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t3);
		low_temperature = p_bat_meter_data->temperature_t2;
		high_temperature = p_bat_meter_data->temperature_t3;

		if (temperature > high_temperature)
			temperature = high_temperature;
	}

	saddles = fgauge_get_saddles();

	for (i = 0; i < saddles; i++) {
		if (((high_profile_p + i)->voltage) > ((low_profile_p + i)->voltage)) {
			temp_v_1 = (high_profile_p + i)->voltage;
			temp_v_2 = (low_profile_p + i)->voltage;

			(temp_profile_p + i)->voltage = temp_v_2 +
			    (((temperature - low_temperature) * (temp_v_1 - temp_v_2)
			     ) / (high_temperature - low_temperature)
			    );
		} else {
			temp_v_1 = (low_profile_p + i)->voltage;
			temp_v_2 = (high_profile_p + i)->voltage;

			(temp_profile_p + i)->voltage = temp_v_2 +
			    (((high_temperature - temperature) * (temp_v_1 - temp_v_2)
			     ) / (high_temperature - low_temperature)
			    );
		}

		(temp_profile_p + i)->percentage = (high_profile_p + i)->percentage;
	}

	/* Dumpt new battery profile */
	for (i = 0; i < saddles; i++) {
		bm_print(BM_LOG_CRTI, "<DOD,Voltage> at %d = <%d,%d>\r\n",
			 temperature, (temp_profile_p + i)->percentage,
			 (temp_profile_p + i)->voltage);
	}

}

static void fgauge_construct_r_table_profile(s32 temperature, struct R_PROFILE_STRUCT *temp_profile_p)
{
	struct R_PROFILE_STRUCT *low_profile_p, *high_profile_p;
	s32 low_temperature, high_temperature;
	int i, saddles;
	s32 temp_v_1 = 0, temp_v_2 = 0;
	s32 temp_r_1 = 0, temp_r_2 = 0;

	if (temperature <= p_bat_meter_data->tempearture_t1) {
		low_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t0);
		high_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->tempearture_t1);
		low_temperature = (-10);
		high_temperature = p_bat_meter_data->tempearture_t1;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else if (p_bat_meter_data->p_battery_profile_t1_5 &&
		temperature <= p_bat_meter_data->temperature_t1_5) {
		low_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->tempearture_t1);
		high_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t1_5);
		low_temperature = p_bat_meter_data->tempearture_t1;
		high_temperature = p_bat_meter_data->temperature_t1_5;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else if (temperature <= p_bat_meter_data->temperature_t2) {

		if (p_bat_meter_data->p_battery_profile_t1_5) {
			low_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t1_5);
			low_temperature = p_bat_meter_data->temperature_t1_5;
		} else {
			low_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->tempearture_t1);
			low_temperature = p_bat_meter_data->tempearture_t1;
		}

		high_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t2);
		high_temperature = p_bat_meter_data->temperature_t2;

		if (temperature < low_temperature)
			temperature = low_temperature;

	} else {
		low_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t2);
		high_profile_p = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t3);
		low_temperature = p_bat_meter_data->temperature_t2;
		high_temperature = p_bat_meter_data->temperature_t3;

		if (temperature > high_temperature)
			temperature = high_temperature;
	}

	saddles = fgauge_get_saddles_r_table();

	/* Interpolation for V_BAT */
	for (i = 0; i < saddles; i++) {
		if (((high_profile_p + i)->voltage) > ((low_profile_p + i)->voltage)) {
			temp_v_1 = (high_profile_p + i)->voltage;
			temp_v_2 = (low_profile_p + i)->voltage;

			(temp_profile_p + i)->voltage = temp_v_2 +
			    (((temperature - low_temperature) * (temp_v_1 - temp_v_2)
			     ) / (high_temperature - low_temperature)
			    );
		} else {
			temp_v_1 = (low_profile_p + i)->voltage;
			temp_v_2 = (high_profile_p + i)->voltage;

			(temp_profile_p + i)->voltage = temp_v_2 +
			    (((high_temperature - temperature) * (temp_v_1 - temp_v_2)
			     ) / (high_temperature - low_temperature)
			    );
		}
	}

	/* Interpolation for R_BAT */
	for (i = 0; i < saddles; i++) {
		if (((high_profile_p + i)->resistance) > ((low_profile_p + i)->resistance)) {
			temp_r_1 = (high_profile_p + i)->resistance;
			temp_r_2 = (low_profile_p + i)->resistance;

			(temp_profile_p + i)->resistance = temp_r_2 +
			    (((temperature - low_temperature) * (temp_r_1 - temp_r_2)
			     ) / (high_temperature - low_temperature)
			    );
		} else {
			temp_r_1 = (low_profile_p + i)->resistance;
			temp_r_2 = (high_profile_p + i)->resistance;

			(temp_profile_p + i)->resistance = temp_r_2 +
			    (((high_temperature - temperature) * (temp_r_1 - temp_r_2)
			     ) / (high_temperature - low_temperature)
			    );
		}
	}

	/* Dumpt new r-table profile */
	for (i = 0; i < saddles; i++) {
		bm_print(BM_LOG_CRTI, "<Rbat,VBAT> at %d = <%d,%d>\r\n",
			 temperature, (temp_profile_p + i)->resistance,
			 (temp_profile_p + i)->voltage);
	}

}

/* CONFIG_CUSTOM_BATTERY_CYCLE_AGING_DATA and LIFETIME_DATA_SUPPORT are off: both empty. */
static void update_qmax_by_cycle(void)
{
}

static void update_qmax_by_aging_factor(void)
{
}

static void update_qmax_by_temp(void)
{
	gFG_BATT_CAPACITY = fgauge_get_Q_max(gFG_temp);
	gFG_BATT_CAPACITY_init_high_current = fgauge_get_Q_max_high_current(gFG_temp);
	gFG_BATT_CAPACITY_aging = gFG_BATT_CAPACITY;

	update_qmax_by_cycle();
	update_qmax_by_aging_factor();

	bm_print(BM_LOG_CRTI,
		 "[fgauge_update_dod] gFG_BATT_CAPACITY=%d, gFG_BATT_CAPACITY_aging=%d, gFG_BATT_CAPACITY_init_high_current=%d\r\n",
		 gFG_BATT_CAPACITY, gFG_BATT_CAPACITY_aging, gFG_BATT_CAPACITY_init_high_current);
}

static void fgauge_construct_table_by_temp(void)
{
	u32 i;
	static s32 init_temp = true;
	static s32 curr_temp, last_temp, avg_temp;
	static s32 battTempBuffer[TEMP_AVERAGE_SIZE];
	static s32 temperature_sum;
	static u8 tempIndex;

	gFG_temp = battery_meter_get_battery_temperature();
	curr_temp = gFG_temp;

	/* Temperature window init */
	if (init_temp == true) {
		for (i = 0; i < TEMP_AVERAGE_SIZE; i++)
			battTempBuffer[i] = curr_temp;

		last_temp = curr_temp;
		temperature_sum = curr_temp * TEMP_AVERAGE_SIZE;
		init_temp = false;
	}
	/* Temperature sliding window */
	temperature_sum -= battTempBuffer[tempIndex];
	temperature_sum += curr_temp;
	battTempBuffer[tempIndex] = curr_temp;
	avg_temp = (temperature_sum) / TEMP_AVERAGE_SIZE;

	if (avg_temp != last_temp) {
		bm_print(BM_LOG_FULL,
			 "[fgauge_construct_table_by_temp] reconstruct table by temperature change from (%d) to (%d)\r\n",
			 last_temp, avg_temp);
		fgauge_construct_r_table_profile(curr_temp,
						 fgauge_get_profile_r_table
						 (p_bat_meter_data->temperature_t));
		fgauge_construct_battery_profile(curr_temp,
						 fgauge_get_profile
						 (p_bat_meter_data->temperature_t));
		last_temp = avg_temp;
		update_qmax_by_temp();
	}

	tempIndex = (tempIndex + 1) % TEMP_AVERAGE_SIZE;
}

/*
	ZCV table is created by 600mA loading.
	Here we calculate average current and get a factor based on 600mA.
*/
static void fgauge_get_current_factor(void)
{
	u32 i;
	static s32 init_current = true;
	static s32 inst_current, avg_current;
	static s32 battCurrentBuffer[TEMP_AVERAGE_SIZE];
	static s32 current_sum;
	static u8 tempcurrentIndex;

	if (true == gFG_Is_Charging) {
		init_current = true;
		g_currentfactor = 100;
		bm_print(BM_LOG_CRTI, "[fgauge_get_current_factor] Charging!!\r\n");
		return;
	}

	inst_current = gFG_current;

	if (init_current == true) {
		for (i = 0; i < TEMP_AVERAGE_SIZE; i++)
			battCurrentBuffer[i] = inst_current;

		current_sum = inst_current * TEMP_AVERAGE_SIZE;
		init_current = false;
	}

	/* current sliding window */
	current_sum -= battCurrentBuffer[tempcurrentIndex];
	current_sum += inst_current;
	battCurrentBuffer[tempcurrentIndex] = inst_current;
	avg_current = (current_sum) / TEMP_AVERAGE_SIZE;

	g_currentfactor = avg_current * 100 / p_bat_meter_data->cv_current;	/* calculate factor by 600ma */

	bm_print(BM_LOG_CRTI, "[fgauge_get_current_factor] %d,%d,%d,%d\r\n",
		 inst_current, avg_current, g_currentfactor, gFG_Is_Charging);

	tempcurrentIndex = (tempcurrentIndex + 1) % TEMP_AVERAGE_SIZE;
}

/*
	ZCV table has battery OCV-to-resistance information.
	Based on a given discharging current value, we can get a new estimated Qmax.
	Qmax is defined as OCV -I*R < power off voltage.
	Default power off voltage is 3400mV.
*/
static s32 fgauge_get_Q_max_high_current_by_current(s32 i_current, s16 val_temp)
{
	s32 ret_Q_max = 0;
	s32 iIndex = 0, saddles = 0;
	s32 OCV_temp = 0, Rbat_temp = 0, V_drop = 0;
	struct R_PROFILE_STRUCT *p_profile_r;
	struct BATTERY_PROFILE_STRUCT *p_profile_battery;
	s32 threshold = SYSTEM_OFF_VOLTAGE;
	/* for Qmax initialization */
	ret_Q_max = fgauge_get_Q_max_high_current(val_temp);

	/* get Rbat and OCV table of the current temperature */
	p_profile_r = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t);
	p_profile_battery = fgauge_get_profile(p_bat_meter_data->temperature_t);
	if (p_profile_r == NULL || p_profile_battery == NULL) {
		bm_print(BM_LOG_ERROR, "get R-Table profile/OCV table profile : fail !\r\n");
		return ret_Q_max;
	}

	if (0 == p_profile_r->resistance || 0 == p_profile_battery->voltage) {
		bm_print(BM_LOG_ERROR, "get R-Table profile/OCV table profile : not ready !\r\n");
		return ret_Q_max;
	}

	saddles = fgauge_get_saddles();

	/* get Qmax in current temperature (>3.4) */
	for (iIndex = 0; iIndex < saddles - 1; iIndex++) {
		OCV_temp = (p_profile_battery + iIndex)->voltage;
		Rbat_temp = (p_profile_r + iIndex)->resistance;
		V_drop = (i_current * Rbat_temp) / 10000;

		if (OCV_temp - V_drop < threshold) {
			if (iIndex <= 1)
				ret_Q_max = p_bat_meter_data->step_of_qmax;
			else
				ret_Q_max = (iIndex - 1) * p_bat_meter_data->step_of_qmax;
			break;
		}
	}

	bm_print(BM_LOG_CRTI, "[fgauge_get_Q_max_by_current] %d,%d,%d,%d,%d\r\n",
		 i_current, iIndex, OCV_temp, Rbat_temp, ret_Q_max);

	return ret_Q_max;
}

static void dod_init(void)
{
	int ret = 0;
	/* use get_hw_ocv----------------------------------------------------------------- */
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_OCV, &gFG_voltage);
	gFG_capacity_by_v = fgauge_read_capacity_by_v(gFG_voltage);
	(void)ret;

	g_hw_ocv_debug = gFG_voltage;
	g_hw_soc_debug = gFG_capacity_by_v;
	g_sw_soc_debug = gFG_capacity_by_v_init;
	g_fg_dbg_bat_hwocv = gFG_voltage;

	bm_print(BM_LOG_FULL, "[FGADC] get_hw_ocv=%d, HW_SOC=%d, SW_SOC = %d\n",
		 gFG_voltage, gFG_capacity_by_v, gFG_capacity_by_v_init);

	/* compare with hw_ocv & sw_ocv, check if less than or equal to 5% tolerance */
	if (mtkfg_abs(gFG_capacity_by_v_init - gFG_capacity_by_v) > 5)
		gFG_capacity_by_v = gFG_capacity_by_v_init;

	/* ------------------------------------------------------------------------------- */

	g_rtc_fg_soc = get_rtc_spare_fg_value();
	g_rtc_soc_debug = g_rtc_fg_soc;

	pr_warn("%s: %d, %d, %d, %d\n", __func__, g_hw_ocv_debug, g_hw_soc_debug, g_sw_soc_debug,
		  g_rtc_soc_debug);

	/* decrease rtc soc by 1 if swocv is less by threshold 15% */
	if (g_rtc_fg_soc > 1 && g_rtc_fg_soc >= gFG_capacity_by_v_init + 15) {
		g_rtc_fg_soc -= 1;
		set_rtc_spare_fg_value(g_rtc_fg_soc);
	}

	/* increase rtc soc by 1 if swocv is more by threshold 10% */
	if (bat_is_charger_exist() == true &&
	    g_rtc_fg_soc > 1 && gFG_capacity_by_v_init - g_rtc_fg_soc > 10) {
		g_rtc_fg_soc += 1;
		set_rtc_spare_fg_value(g_rtc_fg_soc);
	}

	if (((g_rtc_fg_soc != 0)
	     &&
	     ((mtkfg_abs(g_rtc_fg_soc - gFG_capacity_by_v) <
	       p_bat_meter_data->poweron_delta_capacity_tolerance)
	      || (mtkfg_abs(g_rtc_fg_soc - gFG_capacity_by_v_init) <
		  p_bat_meter_data->poweron_delta_capacity_tolerance))
	     &&
	     ((gFG_capacity_by_v > p_bat_meter_data->poweron_low_capacity_tolerance
	       || bat_is_charger_exist() == true)))
	    || ((g_rtc_fg_soc != 0)
		&& (get_boot_reason() == BR_WDT_BY_PASS_PWK || get_boot_reason() == BR_WDT
		    || get_boot_mode() == RECOVERY_BOOT))) {

		gFG_capacity_by_v = g_rtc_fg_soc;
	}
	bm_print(BM_LOG_FULL, "[FGADC] g_rtc_fg_soc=%d, gFG_capacity_by_v=%d\n",
		 g_rtc_fg_soc, gFG_capacity_by_v);

	if (gFG_capacity_by_v == 0 && bat_is_charger_exist() == true) {
		gFG_capacity_by_v = 1;

		bm_print(BM_LOG_FULL, "[FGADC] gFG_capacity_by_v=%d\n", gFG_capacity_by_v);
	}
	gFG_capacity = gFG_capacity_by_v;
	gFG_capacity_by_c_init = gFG_capacity;
	gFG_capacity_by_c = gFG_capacity;

	gFG_DOD0 = 100 - gFG_capacity;
	gFG_DOD1 = gFG_DOD0;

	gfg_percent_check_point = gFG_capacity;

	gFG_15_vlot = fgauge_read_v_by_capacity((100 - g_tracking_point));
	bm_print(BM_LOG_FULL, "[FGADC] gFG_15_vlot = %dmV\n", gFG_15_vlot);
}

static void update_fg_dbg_tool_value(void)
{
	g_fg_dbg_bat_volt = gFG_voltage_init;

	if (gFG_Is_Charging == true)
		g_fg_dbg_bat_current = gFG_current;
	else
		g_fg_dbg_bat_current = -gFG_current;

	g_fg_dbg_bat_zcv = gFG_voltage;

	g_fg_dbg_bat_temp = gFG_temp;

	g_fg_dbg_bat_r = gFG_resistance_bat;

	g_fg_dbg_bat_car = gFG_columb;

	g_fg_dbg_bat_qmax = gFG_BATT_CAPACITY_aging;

	g_fg_dbg_d0 = gFG_DOD0;

	g_fg_dbg_d1 = gFG_DOD1;

	g_fg_dbg_percentage = bat_get_ui_percentage();

	g_fg_dbg_percentage_fg = gFG_capacity_by_c;

	g_fg_dbg_percentage_voltmode = gfg_percent_check_point;
}

static s32 fgauge_compensate_battery_voltage_recursion(s32 ori_voltage, s32 recursion_time)
{
	s32 ret_compensate_value = 0;
	s32 temp_voltage_1 = ori_voltage;
	s32 temp_voltage_2 = temp_voltage_1;
	int i = 0;

	for (i = 0; i < recursion_time; i++) {
		gFG_resistance_bat = fgauge_read_r_bat_by_v(temp_voltage_2);	/* Ohm */
		ret_compensate_value =
		    (gFG_current * (gFG_resistance_bat + p_bat_meter_data->r_fg_value)) / 1000;
		ret_compensate_value = (ret_compensate_value + (10 / 2)) / 10;

		if (gFG_Is_Charging == true)
			ret_compensate_value = ret_compensate_value - (ret_compensate_value * 2);

		temp_voltage_2 = temp_voltage_1 + ret_compensate_value;

		bm_print(BM_LOG_FULL,
			 "[fgauge_compensate_battery_voltage_recursion] %d,%d,%d,%d\r\n",
			 temp_voltage_1, temp_voltage_2, gFG_resistance_bat, ret_compensate_value);
	}

	gFG_resistance_bat = fgauge_read_r_bat_by_v(temp_voltage_2);	/* Ohm */
	ret_compensate_value =
	    (gFG_current *
	     (gFG_resistance_bat + p_bat_meter_data->r_fg_value +
	      p_bat_meter_data->fg_meter_resistance)) / 1000;
	ret_compensate_value = (ret_compensate_value + (10 / 2)) / 10;

	if (gFG_Is_Charging == true)
		ret_compensate_value = ret_compensate_value - (ret_compensate_value * 2);

	gFG_compensate_value = ret_compensate_value;

	bm_print(BM_LOG_FULL, "[fgauge_compensate_battery_voltage_recursion] %d,%d,%d,%d\r\n",
		 temp_voltage_1, temp_voltage_2, gFG_resistance_bat, ret_compensate_value);

	return ret_compensate_value;
}

static s32 fgauge_get_dod0(s32 voltage, s32 temperature, bool bOcv)
{
	s32 dod0 = 0;
	int i = 0, saddles = 0, jj = 0;
	struct BATTERY_PROFILE_STRUCT *profile_p;
	struct R_PROFILE_STRUCT *profile_p_r_table;
	int ret = 0;

/* R-Table (First Time) */
	/* Re-constructure r-table profile according to current temperature */
	profile_p_r_table = fgauge_get_profile_r_table(p_bat_meter_data->temperature_t);
	if (profile_p_r_table == NULL) {
		bm_print(BM_LOG_ERROR,
			 "[FGADC] fgauge_get_profile_r_table : create table fail !\r\n");
		return 0;
	}
	fgauge_construct_r_table_profile(temperature, profile_p_r_table);

	/* Re-constructure battery profile according to current temperature */
	profile_p = fgauge_get_profile(p_bat_meter_data->temperature_t);
	if (profile_p == NULL) {
		bm_print(BM_LOG_CRTI, "[FGADC] fgauge_get_profile : create table fail !\r\n");
		return 100;
	}
	fgauge_construct_battery_profile(temperature, profile_p);

	/* Get total saddle points from the battery profile */
	saddles = fgauge_get_saddles();

	/* If the input voltage is not OCV, compensate to ZCV due to battery loading */
	/* Compasate battery voltage from current battery voltage */
	jj = 0;
	if (bOcv == false) {
		while (gFG_current == 0) {
			ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT, &gFG_current);
			if (jj > 10)
				break;
			jj++;
		}

		voltage = voltage + fgauge_compensate_battery_voltage_recursion(voltage, 5);	/* mV */
		bm_print(BM_LOG_FULL, "[FGADC] compensate_battery_voltage, voltage=%d\r\n",
			 voltage);
	}
	(void)ret;
	/* If battery voltage is less then mimimum profile voltage, then return 100 */
	/* If battery voltage is greater then maximum profile voltage, then return 0 */
	if (voltage > (profile_p + 0)->voltage)
		return 0;

	if (voltage < (profile_p + saddles - 1)->voltage)
		return 100;

	/* get DOD0 according to current temperature */
	for (i = 0; i < saddles - 1; i++) {
		if ((voltage <= (profile_p + i)->voltage)
		    && (voltage >= (profile_p + i + 1)->voltage)) {
			dod0 =
			    (profile_p + i)->percentage +
			    (((((profile_p + i)->voltage) -
			       voltage) * (((profile_p + i + 1)->percentage) -
					   ((profile_p + i)->percentage))
			     ) / (((profile_p + i)->voltage) - ((profile_p + i + 1)->voltage))
			    );

			break;
		}
	}

	return dod0;
}

static s32 fgauge_update_dod(void)
{
	s32 FG_dod_1 = 0;
	int adjust_coulomb_counter = p_bat_meter_data->car_tune_value;

	if (gFG_DOD0 > 100) {
		gFG_DOD0 = 100;
		bm_print(BM_LOG_FULL, "[fgauge_update_dod] gFG_DOD0 set to 100, gFG_columb=%d\r\n",
			 gFG_columb);
	} else if (gFG_DOD0 < 0) {
		gFG_DOD0 = 0;
		bm_print(BM_LOG_FULL, "[fgauge_update_dod] gFG_DOD0 set to 0, gFG_columb=%d\r\n",
			 gFG_columb);
	} else {
	}

	FG_dod_1 = gFG_DOD0 - ((gFG_columb * 100) / gFG_BATT_CAPACITY_aging);

	bm_print(BM_LOG_FULL,
		 "[fgauge_update_dod] FG_dod_1=%d, adjust_coulomb_counter=%d, gFG_columb=%d, gFG_DOD0=%d, gFG_temp=%d, gFG_BATT_CAPACITY=%d\r\n",
		 FG_dod_1, adjust_coulomb_counter, gFG_columb, gFG_DOD0, gFG_temp,
		 gFG_BATT_CAPACITY);
	(void)adjust_coulomb_counter;

	if (FG_dod_1 > 100) {
		FG_dod_1 = 100;
		bm_print(BM_LOG_FULL, "[fgauge_update_dod] FG_dod_1 set to 100, gFG_columb=%d\r\n",
			 gFG_columb);
	} else if (FG_dod_1 < 0) {
		FG_dod_1 = 0;
		bm_print(BM_LOG_FULL, "[fgauge_update_dod] FG_dod_1 set to 0, gFG_columb=%d\r\n",
			 gFG_columb);
	} else {
	}

	return FG_dod_1;
}

static s32 fgauge_read_capacity(s32 type)
{
	s32 voltage;
	s32 temperature;
	s32 dvalue = 0;

	s32 temp_val = 0;

	if (type == 0) {	/* for initialization */
		/* Use voltage to calculate capacity */
		voltage = battery_meter_get_battery_voltage();	/* in unit of mV */
		temperature = battery_meter_get_battery_temperature();
		dvalue = fgauge_get_dod0(voltage, temperature, false);	/* need compensate vbat */
	} else {
		/* Use DOD0 and columb counter to calculate capacity */
		dvalue = fgauge_update_dod();	/* DOD1 = DOD0 + (-CAR)/Qmax */
	}

	gFG_DOD1 = dvalue;

	temp_val = dvalue;
	dvalue = 100 - temp_val;

	if (dvalue <= 1) {
		dvalue = 1;
		bm_print(BM_LOG_FULL, "[fgauge_read_capacity] dvalue<=1 and set dvalue=1 !!\r\n");
	}

	return dvalue;
}

static void fg_voltage_mode(void)
{
	if (bat_is_charger_exist() == true) {
		/* SOC only UP when charging */
		if (gFG_capacity_by_v > gfg_percent_check_point)
			gfg_percent_check_point++;

	} else {
		/* SOC only Done when dis-charging */
		if (gFG_capacity_by_v < gfg_percent_check_point)
			gfg_percent_check_point--;

	}

	bm_print(BM_LOG_FULL,
		 "[FGADC_VoltageMothod] gFG_capacity_by_v=%d,gfg_percent_check_point=%d\r\n",
		 gFG_capacity_by_v, gfg_percent_check_point);
}

static void fgauge_algo_run(void)
{
	int i = 0;
	int ret = 0;

	/* Reconstruct table if temp changed; */
	fgauge_construct_table_by_temp();

/* 1. Get Raw Data */
	gFG_voltage = battery_meter_get_battery_voltage();
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT, &gFG_current);
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT_SIGN, &gFG_Is_Charging);

	gFG_voltage_init = gFG_voltage;
	gFG_voltage = gFG_voltage + fgauge_compensate_battery_voltage_recursion(gFG_voltage, 5);	/* mV */
	gFG_voltage = gFG_voltage + p_bat_meter_data->ocv_board_compesate;

	if (p_bat_meter_data->enable_ocv2cv_trans)
		fgauge_get_current_factor();

	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CAR, &gFG_columb);
	(void)ret;

/* 1.1 Average FG_voltage */
    /**************** Averaging : START ****************/
	if (gFG_voltage >= gFG_voltage_AVG)
		gFG_vbat_offset = (gFG_voltage - gFG_voltage_AVG);
	else
		gFG_vbat_offset = (gFG_voltage_AVG - gFG_voltage);

	if (gFG_vbat_offset <= p_bat_meter_data->min_error_offset) {
		FGbatteryVoltageSum -= FGvbatVoltageBuffer[FGbatteryIndex];
		FGbatteryVoltageSum += gFG_voltage;
		FGvbatVoltageBuffer[FGbatteryIndex] = gFG_voltage;

		gFG_voltage_AVG = FGbatteryVoltageSum / p_bat_meter_data->fg_vbat_average_size;
		gFG_voltage = gFG_voltage_AVG;

		FGbatteryIndex++;
		if (FGbatteryIndex >= p_bat_meter_data->fg_vbat_average_size)
			FGbatteryIndex = 0;

		bm_print(BM_LOG_FULL, "[FG_BUFFER] ");
		for (i = 0; i < p_bat_meter_data->fg_vbat_average_size; i++)
			bm_print(BM_LOG_FULL, "%d,", FGvbatVoltageBuffer[i]);

		bm_print(BM_LOG_FULL, "\r\n");
	} else {
		bm_print(BM_LOG_FULL, "[FG] Over MinErrorOffset:V=%d,Avg_V=%d, ", gFG_voltage,
			 gFG_voltage_AVG);

		gFG_voltage = gFG_voltage_AVG;

		bm_print(BM_LOG_FULL, "Avg_V need write back to V : V=%d,Avg_V=%d.\r\n",
			 gFG_voltage, gFG_voltage_AVG);
	}

/* 2. Calculate battery capacity by VBAT */
	gFG_capacity_by_v = fgauge_read_capacity_by_v(gFG_voltage);

/* 3. Calculate battery capacity by Coulomb Counter */
	gFG_capacity_by_c = fgauge_read_capacity(1);

/* 4. voltage mode */
	if (volt_mode_update_timer >= volt_mode_update_time_out) {
		volt_mode_update_timer = 0;

		fg_voltage_mode();
	} else {
		volt_mode_update_timer++;
	}

/* 5. Logging */
	bm_print(BM_LOG_CRTI, "[FGADC] GG init cond. hw_ocv=%d, HW_SOC=%d, SW_SOC=%d, RTC_SOC=%d\n",
		 g_hw_ocv_debug, g_hw_soc_debug, g_sw_soc_debug, g_rtc_soc_debug);

	bm_print(BM_LOG_CRTI,
		 "[FGADC] %d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
		 gFG_Is_Charging, gFG_current, gFG_columb, gFG_voltage, gFG_capacity_by_v,
		 gFG_capacity_by_c, gFG_capacity_by_c_init, gFG_BATT_CAPACITY,
		 gFG_BATT_CAPACITY_aging, gFG_compensate_value, gFG_ori_voltage,
		 p_bat_meter_data->ocv_board_compesate, p_bat_meter_data->r_fg_board_slope,
		 gFG_voltage_init, p_bat_meter_data->min_error_offset, gFG_DOD0, gFG_DOD1,
		 p_bat_meter_data->car_tune_value, p_bat_meter_data->aging_tuning_value);
	update_fg_dbg_tool_value();
}

static void fgauge_algo_run_init(void)
{
	int i = 0;
	int ret = 0;

	/* disable power path to avoid elevated voltage by charger */
	bat_charger_enable(false);
	bat_charger_enable_power_path(false);
	msleep(100);

/* 1. Get Raw Data */
	gFG_voltage = battery_meter_get_battery_voltage();
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT, &gFG_current);
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT_SIGN, &gFG_Is_Charging);

	bat_charger_enable(true);
	bat_charger_enable_power_path(true);

	gFG_voltage_init = gFG_voltage;
	gFG_voltage = gFG_voltage + fgauge_compensate_battery_voltage_recursion(gFG_voltage, 5);	/* mV */
	gFG_voltage = gFG_voltage + p_bat_meter_data->ocv_board_compesate;

	pr_warn("cv:%d ocv:%d i:%d r:%d\n", gFG_voltage_init, gFG_voltage, gFG_current,
		  gFG_resistance_bat);

	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CAR, &gFG_columb);
	(void)ret;

/* 1.1 Average FG_voltage */
	for (i = 0; i < p_bat_meter_data->fg_vbat_average_size; i++)
		FGvbatVoltageBuffer[i] = gFG_voltage;

	FGbatteryVoltageSum = gFG_voltage * p_bat_meter_data->fg_vbat_average_size;
	gFG_voltage_AVG = gFG_voltage;

/* 2. Calculate battery capacity by VBAT */
	gFG_capacity_by_v = fgauge_read_capacity_by_v(gFG_voltage);
	gFG_capacity_by_v_init = gFG_capacity_by_v;

/* 3. Calculate battery capacity by Coulomb Counter */
	gFG_capacity_by_c = fgauge_read_capacity(1);

/* 4. update DOD0 */

	dod_init();

/* 5. Logging */
	bm_print(BM_LOG_FULL,
		 "[FGADC] %d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
		 gFG_Is_Charging, gFG_current, gFG_columb, gFG_voltage, gFG_capacity_by_v,
		 gFG_capacity_by_c, gFG_capacity_by_c_init, gFG_BATT_CAPACITY,
		 gFG_BATT_CAPACITY_aging, gFG_compensate_value, gFG_ori_voltage,
		 p_bat_meter_data->ocv_board_compesate, p_bat_meter_data->r_fg_board_slope,
		 gFG_voltage_init, p_bat_meter_data->min_error_offset, gFG_DOD0, gFG_DOD1,
		 p_bat_meter_data->car_tune_value, p_bat_meter_data->aging_tuning_value);
	update_fg_dbg_tool_value();
}

static void fgauge_initialization(void)
{
	int i = 0;
	u32 ret = 0;

	/* 1. HW initialization */
	ret = battery_meter_ctrl(BATTERY_METER_CMD_HW_FG_INIT, p_bat_meter_data);

	gFG_Is_Init = true;

	/* 2. SW algorithm initialization */
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_OCV, &gFG_voltage);

	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT, &gFG_current);
	i = 0;
	while (gFG_current == 0) {
		ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT, &gFG_current);
		if (i > 10) {
			bm_print(BM_LOG_CRTI, "[fgauge_initialization] gFG_current == 0\n");
			break;
		}
		i++;
	}

	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CAR, &gFG_columb);
	gFG_temp = battery_meter_get_battery_temperature();
	gFG_capacity = fgauge_read_capacity(0);

	gFG_capacity_by_c_init = gFG_capacity;
	gFG_capacity_by_c = gFG_capacity;
	gFG_capacity_by_v = gFG_capacity;

	gFG_DOD0 = 100 - gFG_capacity;

	gFG_BATT_CAPACITY = fgauge_get_Q_max(gFG_temp);

	gFG_BATT_CAPACITY_init_high_current = fgauge_get_Q_max_high_current(gFG_temp);
	gFG_BATT_CAPACITY_aging = fgauge_get_Q_max(gFG_temp);

	ret = battery_meter_ctrl(BATTERY_METER_CMD_DUMP_REGISTER, NULL);
	(void)ret;

	bm_print(BM_LOG_CRTI, "[fgauge_initialization] Done\n");
}

/* ============================================================ // */
static s32 battery_meter_get_battery_voltage(void)
{
	int ret = 0;
	int val = 5;

	if (battery_meter_ctrl == NULL || gFG_Is_Init == false)
		return 0;

	val = 5;		/* set avg times */
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_ADC_V_BAT_SENSE, &val);
	(void)ret;

	g_sw_vbat_temp = val;

	return val;
}

/* CONFIG_SWCHR_POWER_PATH */
static s32 battery_meter_get_charging_current(void)
{
	return 0;
}

static bool battery_meter_get_battery_current_sign(void)
{
	int ret = 0;
	bool val = 0;

	if (battery_meter_ctrl == NULL || gFG_Is_Init == false)
		return 0;

	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CURRENT_SIGN, &val);
	(void)ret;

	return val;
}

static s32 battery_meter_get_battery_temperature(void)
{
	return force_get_tbat();
}

static s32 battery_meter_get_charger_voltage(void)
{
	int ret = 0;
	int val = 0;

	if (battery_meter_ctrl == NULL || gFG_Is_Init == false)
		return 0;

	val = 5;		/* set avg times */
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_ADC_V_CHARGER, &val);
	(void)ret;

	return val;
}

static bool battery_meter_ocv2cv_trans_support(void)
{
	if (p_bat_meter_data)
		return p_bat_meter_data->enable_ocv2cv_trans ? true : false;
	else
		return false;
}

static s32 battery_meter_get_battery_soc(void)
{
	return gFG_capacity_by_c;
}

/* Here we compensate D1 by a factor from Qmax with loading. */
static s32 battery_meter_trans_battery_percentage(s32 d_val)
{
	s32 d_val_before = 0;
	s32 temp_val = 0;
	s32 C_0mA = 0;
	s32 C_600mA = 0;
	s32 C_current = 0;
	s32 i_avg_current = 0;

	d_val_before = d_val;
	temp_val = battery_meter_get_battery_temperature();
	C_0mA = fgauge_get_Q_max(temp_val);

	/* discharging and current > 600ma */
	i_avg_current = g_currentfactor * (p_bat_meter_data->cv_current / 100);
	if (false == gFG_Is_Charging && g_currentfactor > 100) {
		C_600mA = fgauge_get_Q_max_high_current(temp_val);
		C_current = fgauge_get_Q_max_high_current_by_current(i_avg_current, temp_val);
		if (C_current < C_600mA)
			C_600mA = C_current;
	} else
		C_600mA = fgauge_get_Q_max_high_current(temp_val);

	if (C_0mA > C_600mA)
		d_val = d_val + (((C_0mA - C_600mA) * (d_val)) / C_600mA);

	if (d_val > 100)
		d_val = 100;

	bm_print(BM_LOG_CRTI, "[battery_meter_trans_battery_percentage] %d,%d,%d,%d,%d,%d\r\n",
		 temp_val, C_0mA, C_600mA, d_val_before, d_val, g_currentfactor);

	return d_val;
}

static s32 battery_meter_get_battery_percentage(void)
{
	if (bat_is_charger_exist() == false)
		fg_qmax_update_for_aging_flag = 1;

	fgauge_algo_run();

	/* We keep gFG_capacity_by_c as capacity before compensation */
	/* Compensated capacity is returned for UI SOC tracking */
	if (p_bat_meter_data->enable_ocv2cv_trans)
		return 100 - battery_meter_trans_battery_percentage(100 - gFG_capacity_by_c);
	else
		return gFG_capacity_by_c;
}

static s32 battery_meter_initial(void)
{
	fgauge_initialization();
	fgauge_algo_run_init();
	bm_print(BM_LOG_CRTI, "[battery_meter_initial] CONFIG_SOC_BY_HW_FG done\n");

	gFG_Is_Init = true;

	return 0;
}

static void reset_parameter_car(void)
{
	int ret = 0;

	ret = battery_meter_ctrl(BATTERY_METER_CMD_HW_RESET, NULL);
	(void)ret;
	gFG_columb = 0;

	aging_ocv_1 = 0;
	aging_ocv_2 = 0;
}

static void reset_parameter_dod_full(u32 ui_percentage)
{
	bm_print(BM_LOG_CRTI, "[battery_meter_reset]1 DOD0=%d,DOD1=%d,ui=%d\n", gFG_DOD0, gFG_DOD1,
		 ui_percentage);
	gFG_DOD0 = 100 - ui_percentage;
	gFG_DOD1 = gFG_DOD0;
	bm_print(BM_LOG_CRTI, "[battery_meter_reset]2 DOD0=%d,DOD1=%d,ui=%d\n", gFG_DOD0, gFG_DOD1,
		 ui_percentage);
}

static s32 battery_meter_reset(bool bUI_SOC)
{
	u32 ui_percentage = bat_get_ui_percentage();

	if (p_bat_meter_data->enable_ocv2cv_trans) {
		if (false == bUI_SOC) {
			ui_percentage = battery_meter_get_battery_soc();
				bm_print(BM_LOG_FULL, "[battery_meter_reset] use meter soc: %d\n",
				 ui_percentage);
		}
	}

	/* CONFIG_QMAX_UPDATE_BY_CHARGED_CAPACITY is off */

	reset_parameter_car();
	reset_parameter_dod_full(ui_percentage);
	meter_reset_count++;

	return 0;
}

static s32 battery_meter_get_battery_zcv(void)
{
	return gFG_voltage;
}

static s32 battery_meter_get_battery_nPercent_zcv(void)
{
	return gFG_15_vlot;	/* 15% zcv,  15% can be customized by 100-g_tracking_point */
}

static s32 battery_meter_get_battery_nPercent_UI_SOC(void)
{
	return g_tracking_point;	/* tracking point */
}

static s32 battery_meter_get_tempR(s32 dwVolt)
{
	int TRes;

	if (gFG_Is_Init == false)
		return 0;

	TRes =
	    (p_bat_meter_data->rbat_pull_up_r * dwVolt) / (p_bat_meter_data->rbat_pull_up_volt -
							   dwVolt);

	return TRes;
}

static s32 battery_meter_get_tempV(void)
{
	int ret = 0;
	int val = 0;

	if (battery_meter_ctrl == NULL || gFG_Is_Init == false)
		return 0;

	val = 1;		/* set avg times */
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_ADC_V_BAT_TEMP, &val);
	(void)ret;
	return val;
}

static s32 battery_meter_get_VSense(void)
{
	int ret = 0;
	int val = 0;

	if (battery_meter_ctrl == NULL || gFG_Is_Init == false)
		return 0;

	val = 1;		/* set avg times */
	ret = battery_meter_ctrl(BATTERY_METER_CMD_GET_ADC_V_I_SENSE, &val);
	(void)ret;
	return val;
}

static void init_meter_global_data(void)
{
	g_R_BAT_SENSE = p_bat_meter_data->r_bat_sense;
	g_R_I_SENSE = p_bat_meter_data->r_i_sense;
	g_R_CHARGER_1 = p_bat_meter_data->r_charger_1;
	g_R_CHARGER_2 = p_bat_meter_data->r_charger_2;
	g_R_FG_offset = p_bat_meter_data->cust_r_fg_offset;
	g_tracking_point = p_bat_meter_data->cust_tracking_point;
}

static void battery_meter_suspend(void)
{
	time_before_sleep = hal->boottime_s(hal->ctx);
	battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_OCV, &g_hw_ocv_before_sleep);

	bm_print(BM_LOG_CRTI, "[battery_meter_suspend]\n");
}

static void battery_aging_check(void)
{
	s32 hw_ocv_after_sleep;
	s32 vbat;
	s32 DOD_hwocv;
	s32 DOD_now;
	s32 qmax_aging = 0;
	s32 dod_gap = 10;
	long time_after_sleep;

	battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_OCV, &hw_ocv_after_sleep);
	g_fg_dbg_bat_hwocv = hw_ocv_after_sleep;

	vbat = battery_meter_get_battery_voltage();

	bm_print(BM_LOG_CRTI, "@@@ HW_OCV=%d, VBAT=%d\n", hw_ocv_after_sleep, vbat);
	(void)vbat;

	time_after_sleep = hal->boottime_s(hal->ctx);

	bm_print(BM_LOG_CRTI, "@@@ suspend_time %lu resume time %lu\n", time_before_sleep,
		 time_after_sleep);

	/* aging */
	if (time_after_sleep - time_before_sleep > OCV_RECOVER_TIME) {
		if (aging_ocv_1 == 0) {
			aging_ocv_1 = hw_ocv_after_sleep;
			battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CAR, &aging_car_1);
			aging_resume_time_1 = time_after_sleep;

			if (fgauge_read_d_by_v(aging_ocv_1) > DOD1_ABOVE_THRESHOLD) {
				aging_ocv_1 = 0;
				bm_print(BM_LOG_CRTI,
					 "[aging check] reset and find next aging_ocv1 for better precision\n");
			}
		} else if (aging_ocv_2 == 0) {
			aging_ocv_2 = hw_ocv_after_sleep;
			battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CAR, &aging_car_2);
			aging_resume_time_2 = time_after_sleep;

			if (fgauge_read_d_by_v(aging_ocv_2) < DOD2_BELOW_THRESHOLD) {
				aging_ocv_2 = 0;
				bm_print(BM_LOG_CRTI,
					 "[aging check] reset and find next aging_ocv2 for better precision\n");
			}
		} else {
			aging_ocv_1 = aging_ocv_2;
			aging_car_1 = aging_car_2;
			aging_resume_time_1 = aging_resume_time_2;

			aging_ocv_2 = hw_ocv_after_sleep;
			battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CAR, &aging_car_2);
			aging_resume_time_2 = time_after_sleep;
		}
		(void)aging_resume_time_1;
		(void)aging_resume_time_2;

		if (aging_ocv_2 > 0) {
			aging_dod_1 = fgauge_read_d_by_v(aging_ocv_1);
			aging_dod_2 = fgauge_read_d_by_v(aging_ocv_2);

			/* TODO: check if current too small to get accurate car */

			/* check dod region to avoid hwocv error margin */
			dod_gap = MIN_DOD_DIFF_THRESHOLD;

			/* check if DOD gap bigger than setting */
			if (aging_dod_2 > aging_dod_1 && (aging_dod_2 - aging_dod_1) >= dod_gap) {
				/* do aging calculation */
				qmax_aging =
				    (100 * (aging_car_1 - aging_car_2)) / (aging_dod_2 -
									   aging_dod_1);

				/* update if aging over 10%. */
				if (gFG_BATT_CAPACITY > qmax_aging
				    && ((gFG_BATT_CAPACITY - qmax_aging) >
					(gFG_BATT_CAPACITY / (100 - MIN_AGING_FACTOR)))) {
					bm_print(BM_LOG_CRTI,
						 "[aging check] before apply aging, qmax_aging(%d) qmax_now(%d) ocv1(%d) dod1(%d) car1(%d) ocv2(%d) dod2(%d) car2(%d)\n",
						 qmax_aging, gFG_BATT_CAPACITY, aging_ocv_1,
						 aging_dod_1, aging_car_1, aging_ocv_2, aging_dod_2,
						 aging_car_2);

					if (gFG_BATT_CAPACITY_aging > qmax_aging) {
						bm_print(BM_LOG_CRTI,
							 "[aging check] new qmax_aging %d old qmax_aging %d\n",
							 qmax_aging, gFG_BATT_CAPACITY_aging);
						gFG_BATT_CAPACITY_aging = qmax_aging;
						gFG_DOD0 = aging_dod_2;
						gFG_DOD1 = gFG_DOD0;
						reset_parameter_car();
					} else {
						bm_print(BM_LOG_CRTI,
							 "[aging check] current qmax_aging %d is smaller than calculated qmax_aging %d\n",
							 gFG_BATT_CAPACITY_aging, qmax_aging);
					}
					aging_ocv_1 = 0;
					aging_ocv_2 = 0;
				} else {
					aging_ocv_2 = 0;
					bm_print(BM_LOG_CRTI,
						 "[aging check] show no degrade, qmax_aging(%d) qmax_now(%d) ocv1(%d) dod1(%d) car1(%d) ocv2(%d) dod2(%d) car2(%d)\n",
						 qmax_aging, gFG_BATT_CAPACITY, aging_ocv_1,
						 aging_dod_1, aging_car_1, aging_ocv_2, aging_dod_2,
						 aging_car_2);
					bm_print(BM_LOG_CRTI,
						 "[aging check] reset and find next aging_ocv2\n");
				}
			} else {
				aging_ocv_2 = 0;
				bm_print(BM_LOG_CRTI,
					 "[aging check] reset and find next aging_ocv2\n");
			}
			bm_print(BM_LOG_CRTI,
				 "[aging check] qmax_aging(%d) qmax_now(%d) ocv1(%d) dod1(%d) car1(%d) ocv2(%d) dod2(%d) car2(%d)\n",
				 qmax_aging, gFG_BATT_CAPACITY, aging_ocv_1, aging_dod_1,
				 aging_car_1, aging_ocv_2, aging_dod_2, aging_car_2);
		}
	}
	/* self-discharging */
	if (time_after_sleep - time_before_sleep > OCV_RECOVER_TIME) {	/* 30 mins */

		DOD_hwocv = fgauge_read_d_by_v(hw_ocv_after_sleep);

		if (DOD_hwocv < DOD1_ABOVE_THRESHOLD || DOD_hwocv > DOD2_BELOW_THRESHOLD) {

			/* update columb counter to get DOD_now. */
			battery_meter_ctrl(BATTERY_METER_CMD_GET_HW_FG_CAR, &gFG_columb);
			DOD_now = 100 - fgauge_read_capacity(1);

			if (DOD_hwocv > DOD_now
			    && (DOD_hwocv - DOD_now > SELF_DISCHARGE_CHECK_THRESHOLD)) {
				gFG_DOD0 = DOD_hwocv;
				gFG_DOD1 = gFG_DOD0;
				reset_parameter_car();
				pr_warn
				    ("[self-discharge check] reset to HWOCV. dod_ocv(%d) dod_now(%d)\n",
				     DOD_hwocv, DOD_now);
			}
			pr_warn("[self-discharge check] dod_ocv(%d) dod_now(%d)\n", DOD_hwocv,
				  DOD_now);
		}
	}
	bm_print(BM_LOG_CRTI, "sleeptime=(%lu)s, be_ocv=(%d), af_ocv=(%d), D0=(%d), car=(%d)\n",
		 time_after_sleep - time_before_sleep, g_hw_ocv_before_sleep,
		 hw_ocv_after_sleep, gFG_DOD0, gFG_columb);
}

static void battery_meter_resume(void)
{
	if (bat_is_charger_exist() == false)
		battery_aging_check();

	bm_print(BM_LOG_CRTI, "[battery_meter_resume]\n");
}

/* ============================================================ // */
/* mt_battery_common.c */
/* ============================================================ // */
struct PMU_ChargerStruct BMT_status;

static int g_battery_thermal_throttling_flag = 3;
static int battery_cmd_thermal_test_mode;
static int battery_cmd_thermal_test_mode_value;

static bool g_call_state = CALL_IDLE;
static bool g_charging_full_reset_bat_meter;
static int g_platform_boot_mode;
static bool battery_meter_initilized;
static bool g_cmd_hold_charging;
static bool battery_suspended;
static bool g_refresh_ui_soc;
static bool fg_battery_shutdown;
static struct mt_battery_charging_custom_data *p_bat_charging_data;
static bool need_clear_current_window;
static bool g_overTemp;	/* kal_bool KAL_FALSE */
#define RECOVERY_CHARGING_TEMPERATURE  35

#define BATTERY_AVERAGE_DATA_NUMBER	3
#define BATTERY_AVERAGE_SIZE	30

/* Thread related */
static int bat_thread_wakeup;	/* atomic_t */
static bool chr_wake_up_bat;	/* charger in/out to wake up battery thread */
static bool bat_meter_timeout;

/* g_bat */
static bool g_bat_init_done = true;
static bool g_bat_usb_connect_ready = true;

/* battery_main (power_supply) fields battery_update() writes */
static int BAT_STATUS = MTKFG_PS_STATUS_NOT_CHARGING;
static int BAT_CAPACITY = -1;	/* CONFIG_MTK_PUMP_EXPRESS_PLUS_SUPPORT */

/* mt_switch_charging.c */
#define FULL_CHECK_TIMES		6
static int full_check_count;

static bool upmu_is_chr_det(void)
{
	u32 tmp32;

	tmp32 = bat_charger_get_detect_status();

	if (tmp32 == 0)
		return false;

	/* mt_usb_pd_support() is the weak false */
	if (mt_usb_is_device()) {
		battery_log(BAT_LOG_FULL, "[upmu_is_chr_det] Charger exist and USB is not host\n");

		return true;
	}

	battery_log(BAT_LOG_FULL, "[upmu_is_chr_det] Charger exist but USB is host\n");
	return false;
}

static inline void _do_wake_up_bat_thread(void)
{
	bat_thread_wakeup++;
}

/* for charger plug-in/out */
static void wake_up_bat(void)
{
	chr_wake_up_bat = true;
	_do_wake_up_bat_thread();
}

/* for meter update */
static void wake_up_bat_update_meter(void)
{
	bat_meter_timeout = true;
	_do_wake_up_bat_thread();
}

static void mt_battery_update_EM(void)
{
	BAT_CAPACITY = BMT_status.UI_SOC;

	if ((BMT_status.UI_SOC == 100) && BMT_status.charger_exist)
		BAT_STATUS = MTKFG_PS_STATUS_FULL;
}

static bool mt_battery_100Percent_tracking_check(void)
{
	bool resetBatteryMeter = false;
	u32 cust_sync_time;
	static u32 timer_counter;

	cust_sync_time = p_bat_charging_data->onehundred_percent_tracking_time;
	if (timer_counter == 0)
		timer_counter = (cust_sync_time / BAT_TASK_PERIOD);

	if (BMT_status.bat_full == true) {	/* charging full first, UI tracking to 100% */

		if (BMT_status.bat_in_recharging_state == true) {
			if (BMT_status.UI_SOC >= 100)
				BMT_status.UI_SOC = 100;

			resetBatteryMeter = false;
		} else if (BMT_status.UI_SOC >= 100) {
			BMT_status.UI_SOC = 100;

			if ((g_charging_full_reset_bat_meter == true)
			    && (BMT_status.bat_charging_state == CHR_BATFULL)) {
				resetBatteryMeter = true;
				g_charging_full_reset_bat_meter = false;
			} else {
				resetBatteryMeter = false;
			}
		} else {
			/* increase UI percentage every xxs */
			if (timer_counter >= (cust_sync_time / BAT_TASK_PERIOD)) {
				timer_counter = 1;
				BMT_status.UI_SOC++;
			} else {
				timer_counter++;

				return resetBatteryMeter;
			}

			resetBatteryMeter = true;
		}

		battery_log(BAT_LOG_FULL,
			    "[Battery] mt_battery_100percent_tracking(), Charging full first UI(%d), reset(%d) \r\n",
			    BMT_status.UI_SOC, resetBatteryMeter);
	} else {
		/* charging is not full,  UI keep 99% if reaching 100%, */

		if (BMT_status.UI_SOC >= 99 && battery_meter_get_battery_current_sign()) {
			BMT_status.UI_SOC = 99;
			resetBatteryMeter = true;

			battery_log(BAT_LOG_FULL,
				    "[Battery] mt_battery_100percent_tracking(), UI full first, keep (%d) \r\n",
				    BMT_status.UI_SOC);
		}

		timer_counter = (cust_sync_time / BAT_TASK_PERIOD);

	}

	return resetBatteryMeter;
}

static bool mt_battery_nPercent_tracking_check(void)
{
	bool resetBatteryMeter = false;
	static u32 timer_counter;

	if (timer_counter == 0)
		timer_counter = (p_bat_charging_data->npercent_tracking_time / BAT_TASK_PERIOD);

	if (BMT_status.nPrecent_UI_SOC_check_point == 0)
		return false;

	/* fuel gauge ZCV < 15%, but UI > 15%,  15% can be customized */
	if ((BMT_status.ZCV <= BMT_status.nPercent_ZCV)
	    && ((u32)BMT_status.UI_SOC > BMT_status.nPrecent_UI_SOC_check_point)) {
		if (timer_counter ==
		    (u32)(p_bat_charging_data->npercent_tracking_time / BAT_TASK_PERIOD)) {
			BMT_status.UI_SOC--;	/* every x sec decrease UI percentage */
			timer_counter = 1;
		} else {
			timer_counter++;
			return resetBatteryMeter;
		}

		resetBatteryMeter = true;

		battery_log(BAT_LOG_CRTI,
			    "[Battery]mt_battery_nPercent_tracking_check(), ZCV(%d) <= BMT_status.nPercent_ZCV(%d), UI_SOC=%d., tracking UI_SOC=%d \r\n",
			    BMT_status.ZCV, BMT_status.nPercent_ZCV, BMT_status.UI_SOC,
			    BMT_status.nPrecent_UI_SOC_check_point);
	} else if ((BMT_status.ZCV > BMT_status.nPercent_ZCV)
		   && ((u32)BMT_status.UI_SOC == BMT_status.nPrecent_UI_SOC_check_point)) {
		/* UI less than 15 , but fuel gague is more than 15, hold UI 15% */
		timer_counter = (p_bat_charging_data->npercent_tracking_time / BAT_TASK_PERIOD);
		resetBatteryMeter = true;

		battery_log(BAT_LOG_CRTI,
			    "[Battery]mt_battery_nPercent_tracking_check() ZCV(%d) > BMT_status.nPercent_ZCV(%d) and UI SOC (%d), then keep %d. \r\n",
			    BMT_status.ZCV, BMT_status.nPercent_ZCV, BMT_status.UI_SOC,
			    BMT_status.nPrecent_UI_SOC_check_point);
	} else {
		timer_counter = (p_bat_charging_data->npercent_tracking_time / BAT_TASK_PERIOD);
	}
	return resetBatteryMeter;

}

static bool mt_battery_0Percent_tracking_check(void)
{
	bool resetBatteryMeter = true;

	if (BMT_status.UI_SOC <= 0)
		BMT_status.UI_SOC = 0;
	else
		BMT_status.UI_SOC--;

	battery_log(BAT_LOG_CRTI,
		    "[Battery] mt_battery_0Percent_tracking_check(), VBAT < %d UI_SOC = (%d)\r\n",
		    SYSTEM_OFF_VOLTAGE, BMT_status.UI_SOC);

	return resetBatteryMeter;
}

static void mt_battery_Sync_UI_Percentage_to_Real(void)
{
	static u32 timer_counter;

	if (BMT_status.bat_in_recharging_state == true) {
		BMT_status.UI_SOC = 100;
		return;
	}

	if ((BMT_status.UI_SOC > BMT_status.SOC) && ((BMT_status.UI_SOC != 1))) {
		/* reduce after xxs */
		if (g_refresh_ui_soc
		    || timer_counter ==
		    (u32)(p_bat_charging_data->sync_to_real_tracking_time / BAT_TASK_PERIOD)) {
			BMT_status.UI_SOC--;
			timer_counter = 0;
			g_refresh_ui_soc = false;
		} else {
			timer_counter++;
		}

		battery_log(BAT_LOG_CRTI,
			    "Sync UI percentage to Real one, BMT_status.UI_SOC=%d, BMT_status.SOC=%d, counter = %d\r\n",
			    BMT_status.UI_SOC, BMT_status.SOC, timer_counter);
	} else {
		timer_counter = 0;

		if (BMT_status.UI_SOC == -1)
			BMT_status.UI_SOC = BMT_status.SOC;
		else if (BMT_status.charger_exist && BMT_status.bat_charging_state != CHR_ERROR) {
			if (BMT_status.UI_SOC < BMT_status.SOC
			    && (BMT_status.SOC - BMT_status.UI_SOC > 1))
				BMT_status.UI_SOC++;
			else
				BMT_status.UI_SOC = BMT_status.SOC;
		}
	}

	if (BMT_status.UI_SOC <= 0) {
		BMT_status.UI_SOC = 1;
		battery_log(BAT_LOG_CRTI, "[Battery]UI_SOC get 0 first (%d)\r\n",
			    BMT_status.UI_SOC);
	}
}

static void battery_update(void)
{
	bool resetBatteryMeter = false;

	if (BMT_status.charger_exist && (BMT_status.bat_charging_state != CHR_ERROR)
	    && !g_cmd_hold_charging) {
		if (BMT_status.bat_exist) {	/* charging */
			if (BMT_status.bat_vol <= SYSTEM_OFF_VOLTAGE)
				resetBatteryMeter = mt_battery_0Percent_tracking_check();
			else
				resetBatteryMeter = mt_battery_100Percent_tracking_check();

			BAT_STATUS = MTKFG_PS_STATUS_CHARGING;
		} else {	/* No Battery, Only Charger */

			BAT_STATUS = MTKFG_PS_STATUS_UNKNOWN;
			BMT_status.UI_SOC = 0;
		}

	} else {		/* Only Battery */

		BAT_STATUS = MTKFG_PS_STATUS_DISCHARGING;
		if (BMT_status.bat_vol <= SYSTEM_OFF_VOLTAGE)
			resetBatteryMeter = mt_battery_0Percent_tracking_check();
		else
			resetBatteryMeter = mt_battery_nPercent_tracking_check();
	}

	if (resetBatteryMeter == true)
		battery_meter_reset(true);
	else
		mt_battery_Sync_UI_Percentage_to_Real();

	battery_log(BAT_LOG_FULL, "UI_SOC=(%d), resetBatteryMeter=(%d)\n",
		    BMT_status.UI_SOC, resetBatteryMeter);

	if (battery_meter_ocv2cv_trans_support()) {
		/* We store capacity before loading compenstation in RTC */
		if (battery_meter_get_battery_soc() <= 1)
			set_rtc_spare_fg_value(1);
		else
			set_rtc_spare_fg_value(battery_meter_get_battery_soc());	/*use battery_soc */
	} else {
		/* set RTC SOC to 1 to avoid SOC jump in charger boot. */
		if (BMT_status.UI_SOC <= 1)
			set_rtc_spare_fg_value(1);
		else
			set_rtc_spare_fg_value(BMT_status.UI_SOC);
	}
	battery_log(BAT_LOG_FULL, "RTC_SOC=(%d)\n", get_rtc_spare_fg_value());

	mt_battery_update_EM();
}

static bool bat_is_charger_exist(void)
{
	return bat_charger_get_detect_status();
}

static u32 bat_get_ui_percentage(void)
{
	/* for plugging out charger in recharge phase, using SOC as UI_SOC */
	if (chr_wake_up_bat == true)
		return BMT_status.SOC;
	else
		return BMT_status.UI_SOC;
}

static void mt_battery_average_method_init(u32 *bufferdata, u32 data, s32 *sum)
{
	u32 i;
	static bool batteryBufferFirst = true;
	static bool previous_charger_exist;
	static bool previous_in_recharge_state;
	static u8 index;

	/* reset charging current window while plug in/out */
	if (need_clear_current_window) {
		if (BMT_status.charger_exist) {
			if (previous_charger_exist == false) {
				batteryBufferFirst = true;
				previous_charger_exist = true;
				if ((BMT_status.charger_type == STANDARD_CHARGER)
				    || (BMT_status.charger_type == APPLE_1_0A_CHARGER)
				    || (BMT_status.charger_type == APPLE_2_1A_CHARGER)
				    || (BMT_status.charger_type == CHARGING_HOST))
					data = 650;	/* mA */
				else	/* USB or non-stadanrd charger */
					data = 450;	/* mA */
			} else if ((previous_in_recharge_state == false)
				   && (BMT_status.bat_in_recharging_state == true)) {
				batteryBufferFirst = true;
				if ((BMT_status.charger_type == STANDARD_CHARGER)
				    || (BMT_status.charger_type == APPLE_1_0A_CHARGER)
				    || (BMT_status.charger_type == APPLE_2_1A_CHARGER)
				    || (BMT_status.charger_type == CHARGING_HOST))
					data = 650;	/* mA */
				else	/* USB or non-stadanrd charger */
					data = 450;	/* mA */
			}

			previous_in_recharge_state = BMT_status.bat_in_recharging_state;
		} else {
			if (previous_charger_exist == true) {
				batteryBufferFirst = true;
				previous_charger_exist = false;
				data = 0;
			}
		}
	}

	battery_log(BAT_LOG_FULL, "batteryBufferFirst =%d, data= (%d)\n", batteryBufferFirst, data);

	if (batteryBufferFirst == true) {
		for (i = 0; i < BATTERY_AVERAGE_SIZE; i++)
			bufferdata[i] = data;

		*sum = data * BATTERY_AVERAGE_SIZE;
	}

	index++;
	if (index >= BATTERY_AVERAGE_DATA_NUMBER) {
		index = BATTERY_AVERAGE_DATA_NUMBER;
		batteryBufferFirst = false;
	}
}

static u32 mt_battery_average_method(u32 *bufferdata, u32 data, s32 *sum, u8 batteryIndex)
{
	u32 avgdata;

	mt_battery_average_method_init(bufferdata, data, sum);

	*sum -= bufferdata[batteryIndex];
	*sum += data;
	bufferdata[batteryIndex] = data;
	avgdata = (*sum) / BATTERY_AVERAGE_SIZE;

	battery_log(BAT_LOG_FULL, "bufferdata[%d]= (%d)\n", batteryIndex, bufferdata[batteryIndex]);
	return avgdata;
}

static int filter_battery_temperature(int instant_temp)
{
	int check_count;

	/* recheck 3 times for critical temperature */
	for (check_count = 0; check_count < 3; check_count++) {
		if (instant_temp > p_bat_charging_data->max_discharge_temperature
			|| instant_temp < p_bat_charging_data->min_discharge_temperature) {

			instant_temp = battery_meter_get_battery_temperature();
			pr_warn("recheck battery temperature result: %d\n", instant_temp);
			msleep(20);
			continue;
		}
	}
	return instant_temp;
}

static void mt_battery_GetBatteryData(void)
{
	u32 bat_vol, charger_vol, Vsense, ZCV;
	s32 ICharging, temperature, temperatureR, temperatureV, SOC;
	s32 avg_temperature;
	static s32 bat_sum, icharging_sum, temperature_sum;
	static s32 batteryVoltageBuffer[BATTERY_AVERAGE_SIZE];
	static s32 batteryCurrentBuffer[BATTERY_AVERAGE_SIZE];
	static s32 batteryTempBuffer[BATTERY_AVERAGE_SIZE];
	static u8 batteryIndex;
	static s32 previous_SOC = -1;

	bat_vol = battery_meter_get_battery_voltage();
	Vsense = battery_meter_get_VSense();
	ICharging = battery_meter_get_charging_current();
	charger_vol = battery_meter_get_charger_voltage();
	temperature = battery_meter_get_battery_temperature();
	temperatureV = battery_meter_get_tempV();
	temperatureR = battery_meter_get_tempR(temperatureV);

	if (bat_meter_timeout == true) {
		SOC = battery_meter_get_battery_percentage();
		bat_meter_timeout = false;
	} else {
		if (previous_SOC == -1)
			SOC = battery_meter_get_battery_percentage();
		else
			SOC = previous_SOC;
	}

	ZCV = battery_meter_get_battery_zcv();

	need_clear_current_window = true;
	BMT_status.ICharging =
	    mt_battery_average_method((u32 *)&batteryCurrentBuffer[0], ICharging, &icharging_sum,
				      batteryIndex);
	need_clear_current_window = false;
	if (previous_SOC == -1 && bat_vol <= SYSTEM_OFF_VOLTAGE) {
		battery_log(BAT_LOG_CRTI,
			    "battery voltage too low, use ZCV to init average data.\n");
		BMT_status.bat_vol =
		    mt_battery_average_method((u32 *)&batteryVoltageBuffer[0], ZCV, &bat_sum,
					      batteryIndex);
	} else {
		BMT_status.bat_vol =
		    mt_battery_average_method((u32 *)&batteryVoltageBuffer[0], bat_vol, &bat_sum,
					      batteryIndex);
	}
	avg_temperature =
	    mt_battery_average_method((u32 *)&batteryTempBuffer[0], temperature, &temperature_sum,
				      batteryIndex);

	if (p_bat_charging_data->use_avg_temperature)
		BMT_status.temperature = avg_temperature;
	else
		BMT_status.temperature = filter_battery_temperature(temperature);

	if ((g_battery_thermal_throttling_flag == 1) || (g_battery_thermal_throttling_flag == 3)) {
		if (battery_cmd_thermal_test_mode == 1) {
			BMT_status.temperature = battery_cmd_thermal_test_mode_value;
			battery_log(BAT_LOG_FULL,
				    "[Battery] In thermal_test_mode , Tbat=%d\n",
				    BMT_status.temperature);
		}
	}

	BMT_status.Vsense = Vsense;
	BMT_status.charger_vol = charger_vol;
	BMT_status.temperatureV = temperatureV;
	BMT_status.temperatureR = temperatureR;
	BMT_status.SOC = SOC;
	BMT_status.ZCV = ZCV;

	if (BMT_status.charger_exist == false && !battery_meter_ocv2cv_trans_support()) {
		if (BMT_status.SOC > previous_SOC && previous_SOC >= 0)
			BMT_status.SOC = previous_SOC;
	}

	previous_SOC = BMT_status.SOC;

	batteryIndex++;
	if (batteryIndex >= BATTERY_AVERAGE_SIZE)
		batteryIndex = 0;

	battery_log(BAT_LOG_CRTI,
		    "AvgVbat=(%d),bat_vol=(%d),AvgI=(%d),I=(%d),VChr=(%d),AvgT=(%d),T=(%d),pre_SOC=(%d),SOC=(%d),ZCV=(%d)\n",
		    BMT_status.bat_vol, bat_vol, BMT_status.ICharging, ICharging,
		    BMT_status.charger_vol, BMT_status.temperature, temperature,
		    previous_SOC, BMT_status.SOC, BMT_status.ZCV);
}

static int mt_battery_CheckBatteryTemp(void)
{
	int status = PMU_STATUS_OK;

	if (BMT_status.temperature >= p_bat_charging_data->max_charge_temperature) {
		battery_log(BAT_LOG_CRTI, "[BATTERY] Battery Over Temperature !!\n\r");
		status = PMU_STATUS_FAIL;
		g_overTemp = true;
	}
	if ((g_overTemp == true) && (BMT_status.temperature <= RECOVERY_CHARGING_TEMPERATURE)) {
		battery_log(BAT_LOG_CRTI, "[BATTERY] recovery charging after over temperature!! \n\r");
		g_overTemp = false;
		status = PMU_STATUS_OK;
		BMT_status.bat_charging_state = CHR_PRE;
	}
	return status;
}

static int mt_battery_CheckChargerVoltage(void)
{
	int status = PMU_STATUS_OK;

	if (BMT_status.charger_exist) {
		if (p_bat_charging_data->v_charger_enable == 1) {
			if (BMT_status.charger_vol <= (u32)p_bat_charging_data->v_charger_min) {
				battery_log(BAT_LOG_CRTI, "[BATTERY]Charger under voltage!!\r\n");
				BMT_status.bat_charging_state = CHR_ERROR;
				status = PMU_STATUS_FAIL;
			}
		}
		if (BMT_status.charger_vol >= (u32)p_bat_charging_data->v_charger_max) {
			battery_log(BAT_LOG_CRTI, "[BATTERY]Charger over voltage !!\r\n");
			BMT_status.charger_protect_status = charger_OVER_VOL;
			BMT_status.bat_charging_state = CHR_ERROR;
			status = PMU_STATUS_FAIL;
		}
	}

	return status;
}

static int mt_battery_CheckChargingTime(void)
{
	int status = PMU_STATUS_OK;

	if ((g_battery_thermal_throttling_flag == 2) || (g_battery_thermal_throttling_flag == 3)) {
		battery_log(BAT_LOG_FULL, "[TestMode] Disable Safety Timer.\n");
	} else {
		/* Charging OT */
		if (BMT_status.total_charging_time >= MAX_CHARGING_TIME) {
			battery_log(BAT_LOG_CRTI, "[BATTERY] Charging Over Time.\n");

			status = PMU_STATUS_FAIL;
		}
	}

	return status;
}

static void mt_battery_CheckBatteryStatus(void)
{
	if (mt_battery_CheckBatteryTemp() != PMU_STATUS_OK) {
		BMT_status.bat_charging_state = CHR_ERROR;
		return;
	}

	if (mt_battery_CheckChargerVoltage() != PMU_STATUS_OK) {
		BMT_status.bat_charging_state = CHR_ERROR;
		return;
	}

	if (mt_battery_CheckChargingTime() != PMU_STATUS_OK) {
		BMT_status.bat_charging_state = CHR_ERROR;
		return;
	}

	if (g_cmd_hold_charging == true) {
		BMT_status.bat_charging_state = CHR_CMD_HOLD;
		return;
	} else if (BMT_status.bat_charging_state == CHR_CMD_HOLD) {
		BMT_status.bat_charging_state = CHR_PRE;
		return;
	}

}

static void mt_battery_thermal_check(void)
{
	if ((g_battery_thermal_throttling_flag == 1) || (g_battery_thermal_throttling_flag == 3)) {
		if (battery_cmd_thermal_test_mode == 1) {
			BMT_status.temperature = battery_cmd_thermal_test_mode_value;
			battery_log(BAT_LOG_FULL,
				    "[Battery] In thermal_test_mode , Tbat=%d\n",
				    BMT_status.temperature);
		}
		if (BMT_status.temperature >= p_bat_charging_data->max_discharge_temperature) {
			if ((g_platform_boot_mode == META_BOOT)
			    || (g_platform_boot_mode == ADVMETA_BOOT)
			    || (g_platform_boot_mode == ATE_FACTORY_BOOT)) {
				battery_log(BAT_LOG_FULL,
					    "[BATTERY] boot mode = %d, bypass temperature check\n",
					    g_platform_boot_mode);
			} else {
				battery_log(BAT_LOG_ERROR,
					    "[Battery] Tbat(%d)>=%d, system need power down.\n",
					    p_bat_charging_data->max_discharge_temperature,
					    BMT_status.temperature);

				BAT_CAPACITY = 0;

				/* can not power down due to charger exist, so need reset system */
				if (hal->power_off)
					hal->power_off(hal->ctx, BMT_status.charger_exist);
			}
		}
	}
}

static void bat_charger_type_detection(void)
{
	if (BMT_status.charger_type == CHARGER_UNKNOWN)
		BMT_status.charger_type = bat_charger_get_charger_type();
}

static void mt_battery_charger_detect_check(void)
{
	static bool fg_first_detect;

	if (upmu_is_chr_det() == true) {

		BMT_status.charger_exist = true;

		/* re-detect once after 10s if it is non-standard type */
		if (BMT_status.charger_type == NONSTANDARD_CHARGER && fg_first_detect) {
			BMT_status.charger_type = bat_charger_get_charger_type();
			fg_first_detect = false;
		}

		if (BMT_status.charger_type == CHARGER_UNKNOWN) {
			bat_charger_type_detection();
			if (BMT_status.charger_type != CHARGER_UNKNOWN)
				fg_first_detect = true;
		}

		battery_log(BAT_LOG_FULL, "[BAT_thread]Cable in, CHR_Type_num=%d\r\n",
			    BMT_status.charger_type);

	} else {
		fg_first_detect = false;

		BMT_status.charger_exist = false;
		BMT_status.charger_type = CHARGER_UNKNOWN;
		BMT_status.bat_full = false;
		BMT_status.bat_in_recharging_state = false;
		BMT_status.bat_charging_state = CHR_PRE;
		BMT_status.total_charging_time = 0;
		BMT_status.PRE_charging_time = 0;
		BMT_status.CC_charging_time = 0;
		BMT_status.TOPOFF_charging_time = 0;
		BMT_status.POSTFULL_charging_time = 0;

		if (g_platform_boot_mode == KERNEL_POWER_OFF_CHARGING_BOOT
		    || g_platform_boot_mode == LOW_POWER_OFF_CHARGING_BOOT) {
			if (upmu_is_chr_det() == false) {
				pr_warn("Unplug Charger/USB In Kernel Power Off Charging Mode!  Shutdown OS!\r\n");
				if (hal->power_off)
					hal->power_off(hal->ctx, false);
			}
		}

		if (g_cmd_hold_charging) {
			g_cmd_hold_charging = false;
			bat_charger_enable_power_path(true);
		}

		battery_log(BAT_LOG_FULL, "[BAT_thread]Cable out \r\n");
	}
}

static void mt_battery_update_status(void)
{
	if (battery_meter_initilized == true)
		battery_update();
}

static void do_chrdet_int_task(void)
{
	if (upmu_is_chr_det() == true) {
		BMT_status.charger_exist = true;
	} else {
		BMT_status.charger_exist = false;
		BMT_status.charger_type = CHARGER_UNKNOWN;

		if (g_platform_boot_mode == KERNEL_POWER_OFF_CHARGING_BOOT
		    || g_platform_boot_mode == LOW_POWER_OFF_CHARGING_BOOT) {
			if (upmu_is_chr_det() == false) {
				pr_warn("Unplug Charger/USB In Kernel Power Off Charging Mode!  Shutdown OS!\r\n");
				if (hal->power_off)
					hal->power_off(hal->ctx, false);
			}
		}
		/* PE+: is_ta_connect = false; ta_check_chr_type = ta_cable_out_occur = true */
	}

	if (BMT_status.UI_SOC == 100 && BMT_status.charger_exist) {
		BMT_status.bat_charging_state = CHR_BATFULL;
		BMT_status.bat_full = true;
		g_charging_full_reset_bat_meter = true;
	}
	wake_up_bat();
}

/* ---- mt_switch_charging.c: the state machine, charger I/O reduced to enable ---- */
static bool charging_full_check(void)
{
	bool status = bat_charger_get_charging_status();

	if (status) {
		full_check_count++;
		if (full_check_count >= FULL_CHECK_TIMES)
			return true;
		else
			return false;
	} else
		full_check_count = 0;

	return status;
}

static void pchr_turn_on_charging(void)
{
	bool charging_enable = true;

	if (BMT_status.bat_charging_state == CHR_ERROR) {
		battery_log(BAT_LOG_CRTI, "[BATTERY] Charger Error, turn OFF charging !\n");

		charging_enable = false;

	} else if ((g_platform_boot_mode == META_BOOT) || (g_platform_boot_mode == ADVMETA_BOOT)) {
		charging_enable = false;
	}
	/* else: current limits, CV voltage, PE+ tuning are charger I/O */

	/* enable/disable charging */
	bat_charger_enable(charging_enable);
}

static int BAT_PreChargeModeAction(void)
{
	BMT_status.PRE_charging_time += BAT_TASK_PERIOD;
	BMT_status.CC_charging_time = 0;
	BMT_status.TOPOFF_charging_time = 0;
	BMT_status.total_charging_time += BAT_TASK_PERIOD;

	/*  Enable charger */
	pchr_turn_on_charging();

	if (BMT_status.UI_SOC == 100) {
		BMT_status.bat_charging_state = CHR_BATFULL;
		BMT_status.bat_full = true;
		g_charging_full_reset_bat_meter = true;
	} else if (BMT_status.bat_vol > (u32)p_bat_charging_data->v_pre2cc_thres) {
		BMT_status.bat_charging_state = CHR_CC;
	}

	return PMU_STATUS_OK;
}

static int BAT_ConstantCurrentModeAction(void)
{
	BMT_status.PRE_charging_time = 0;
	BMT_status.CC_charging_time += BAT_TASK_PERIOD;
	BMT_status.TOPOFF_charging_time = 0;
	BMT_status.total_charging_time += BAT_TASK_PERIOD;

	/*  Enable charger */
	pchr_turn_on_charging();

	if (charging_full_check() == true) {
		BMT_status.bat_charging_state = CHR_BATFULL;
		BMT_status.bat_full = true;
		g_charging_full_reset_bat_meter = true;
	}

	return PMU_STATUS_OK;
}

static int BAT_BatteryFullAction(void)
{
	battery_log(BAT_LOG_CRTI, "[BATTERY] Battery full !!\n\r");

	BMT_status.bat_full = true;
	BMT_status.total_charging_time = 0;
	BMT_status.PRE_charging_time = 0;
	BMT_status.CC_charging_time = 0;
	BMT_status.TOPOFF_charging_time = 0;
	BMT_status.POSTFULL_charging_time = 0;
	BMT_status.bat_in_recharging_state = false;

	/* config cc setting once for plug-in with 100% UI SOC case */
	if (g_charging_full_reset_bat_meter)
		pchr_turn_on_charging();

	if (charging_full_check() == false) {
		battery_log(BAT_LOG_CRTI, "[BATTERY] Battery Re-charging !!\n\r");

		if (BMT_status.SOC < 100) {
			battery_log(BAT_LOG_CRTI, "[BATTERY] Leave Re-charging !!\n\r");
			BMT_status.bat_in_recharging_state = false;
			BMT_status.bat_charging_state = CHR_CC;
			BMT_status.bat_full = false;
			return PMU_STATUS_OK;
		}

		BMT_status.bat_in_recharging_state = true;
		BMT_status.bat_charging_state = CHR_BATFULL;
	}

	return PMU_STATUS_OK;
}

static int BAT_BatteryHoldAction(void)
{
	if (BMT_status.bat_vol < (u32)p_bat_charging_data->talking_recharge_voltage
	    || g_call_state == CALL_IDLE) {
		BMT_status.bat_charging_state = CHR_CC;
		battery_log(BAT_LOG_CRTI, "[BATTERY] Exit Hold mode and Enter CC mode !!\n\r");
	}

	bat_charger_enable(false);

	return PMU_STATUS_OK;
}

static int BAT_BatteryCmdHoldAction(void)
{
	BMT_status.bat_full = false;
	BMT_status.bat_in_recharging_state = false;
	BMT_status.total_charging_time = 0;
	BMT_status.PRE_charging_time = 0;
	BMT_status.CC_charging_time = 0;
	BMT_status.TOPOFF_charging_time = 0;
	BMT_status.POSTFULL_charging_time = 0;

	/*  Disable charger */
	bat_charger_enable(false);
	bat_charger_enable_power_path(false);

	return PMU_STATUS_OK;
}

static int BAT_BatteryStatusFailAction(void)
{
	BMT_status.total_charging_time = 0;
	BMT_status.PRE_charging_time = 0;
	BMT_status.CC_charging_time = 0;
	BMT_status.TOPOFF_charging_time = 0;
	BMT_status.POSTFULL_charging_time = 0;

	/*  Disable charger */
	bat_charger_enable(false);

	return PMU_STATUS_OK;
}

static void mt_battery_charging_algorithm(void)
{
	switch (BMT_status.bat_charging_state) {
	case CHR_PRE:
		BAT_PreChargeModeAction();
		break;

	case CHR_CC:
		BAT_ConstantCurrentModeAction();
		break;

	case CHR_BATFULL:
		BAT_BatteryFullAction();
		break;

	case CHR_HOLD:
		BAT_BatteryHoldAction();
		break;

	case CHR_CMD_HOLD:
		BAT_BatteryCmdHoldAction();
		break;

	case CHR_ERROR:
		BAT_BatteryStatusFailAction();
		break;
	}
}

static void BAT_thread(void)
{
	if (battery_meter_initilized == false) {
		battery_meter_initial();	/* move from battery_probe() to decrease booting time */
		BMT_status.nPercent_ZCV = battery_meter_get_battery_nPercent_zcv();
		battery_meter_initilized = true;
	}

	if (g_bat_usb_connect_ready)
		mt_battery_charger_detect_check();

	if (fg_battery_shutdown)
		return;

	mt_battery_GetBatteryData();

	if (fg_battery_shutdown)
		return;

	mt_battery_thermal_check();
	/* mt_battery_notify_check(): notify codes only */

	if (BMT_status.charger_exist && !fg_battery_shutdown) {
		mt_battery_CheckBatteryStatus();
		mt_battery_charging_algorithm();
	}

	if (!BMT_status.charger_exist)
		bat_charger_enable(false);

	mt_battery_update_status();
	/* battery_pump_express_charger_check(): PE+ voltage negotiation only */
}

/* ============================================================ // */
/* bat_thread_kthread() as explicit calls */
/* ============================================================ // */
static mtkfg_observer observer;
static void *observer_ctx;
static long kt_deadline_ms;	/* hrtimer expiry of the current wait */
static long kt_period_ms;	/* ktime of the next wait */
static long kt_resume_ms;	/* a timer that expired in suspend fires here */
static bool kt_system_suspended;

static void kthread_run_body(long t_ms, char why)
{
	if (g_bat_init_done && !battery_suspended) {
		BAT_thread();
		if (observer)
			observer(observer_ctx, t_ms, why);
	}
	kt_deadline_ms = t_ms + kt_period_ms;
}

void mtkfg_set_observer(mtkfg_observer fn, void *octx)
{
	observer = fn;
	observer_ctx = octx;
}

void mtkfg_probe(const struct mtkfg_hal *h, struct mt_battery_meter_custom_data *meter,
		 struct mt_battery_charging_custom_data *charging)
{
	hal = h;
	mtkfg_mt6397_set_hal(h);

	/* battery_meter_probe() */
	p_bat_meter_data = meter;
	init_meter_global_data();
	battery_meter_ctrl = bm_ctrl_cmd;

	/* battery_probe() */
	p_bat_charging_data = charging;
	g_platform_boot_mode = get_boot_mode();

	BMT_status.bat_exist = true;	/* phone must have battery */
	BMT_status.charger_exist = false;	/* for default, no charger */
	BMT_status.bat_vol = 0;
	BMT_status.ICharging = 0;
	BMT_status.temperature = 0;
	BMT_status.charger_vol = 0;
	BMT_status.total_charging_time = 0;
	BMT_status.PRE_charging_time = 0;
	BMT_status.CC_charging_time = 0;
	BMT_status.TOPOFF_charging_time = 0;
	BMT_status.POSTFULL_charging_time = 0;
	BMT_status.SOC = 0;
	BMT_status.UI_SOC = -1;

	BMT_status.bat_charging_state = CHR_PRE;
	BMT_status.bat_in_recharging_state = false;
	BMT_status.bat_full = false;
	BMT_status.nPercent_ZCV = 0;
	BMT_status.nPrecent_UI_SOC_check_point = battery_meter_get_battery_nPercent_UI_SOC();
}

void mtkfg_start(long now_ms)
{
	kt_period_ms = 3 * 1000;	/* first wait: ktime_set(3, 0) */
	kthread_run_body(now_ms, 'B');
}

/* One return from wait_event_hrtimeout() and the loop back to BAT_thread(). */
static void kthread_wakeup(long t_ms, bool timeout, char why)
{
	if (timeout)
		bat_meter_timeout = true;
	else
		bat_thread_wakeup--;

	if (!fg_battery_shutdown)
		kt_period_ms = BAT_TASK_PERIOD * 1000;

	if (chr_wake_up_bat == true) {	/* for charger plug in/ out */

		if (g_bat_init_done)
			battery_meter_reset(false);
		chr_wake_up_bat = false;

		battery_log(BAT_LOG_CRTI,
			    "[BATTERY] Charger plug in/out, Call battery_meter_reset. (%d)\n",
			    BMT_status.UI_SOC);
	}

	kthread_run_body(t_ms, why);
}

void mtkfg_periodic(long now_ms)
{
	for (;;) {
		long t;

		if (kt_system_suspended)
			return;
		if (bat_thread_wakeup > 0) {
			kthread_wakeup(now_ms, false, 'E');
			continue;
		}
		if (kt_deadline_ms > now_ms)
			return;
		t = kt_deadline_ms > kt_resume_ms ? kt_deadline_ms : kt_resume_ms;
		kthread_wakeup(t, true, 'T');
	}
}

void mtkfg_chrdet_irq(void)
{
	do_chrdet_int_task();
}

void mtkfg_suspend(long now_ms)
{
	(void)now_ms;
	battery_meter_suspend();
	/* battery_suspend() */
	battery_suspended = true;
	kt_system_suspended = true;
}

void mtkfg_resume(long now_ms)
{
	kt_system_suspended = false;
	kt_resume_ms = now_ms;
	battery_meter_resume();
	/* battery_resume() */
	battery_suspended = false;
	g_refresh_ui_soc = true;
	if (bat_charger_is_pcm_timer_trigger())
		wake_up_bat_update_meter();
}

void mtkfg_get_state(struct mtkfg_state *st)
{
	st->gFG_DOD0 = gFG_DOD0;
	st->gFG_DOD1 = gFG_DOD1;
	st->gFG_columb = gFG_columb;
	st->gFG_voltage = gFG_voltage;
	st->gFG_voltage_init = gFG_voltage_init;
	st->gFG_current = gFG_current;
	st->gFG_Is_Charging = gFG_Is_Charging;
	st->gFG_capacity_by_c = gFG_capacity_by_c;
	st->gFG_capacity_by_v = gFG_capacity_by_v;
	st->gFG_capacity_by_v_init = gFG_capacity_by_v_init;
	st->gFG_BATT_CAPACITY = gFG_BATT_CAPACITY;
	st->gFG_BATT_CAPACITY_aging = gFG_BATT_CAPACITY_aging;
	st->gFG_compensate_value = gFG_compensate_value;
	st->gFG_resistance_bat = gFG_resistance_bat;
	st->g_currentfactor = g_currentfactor;
	st->gfg_percent_check_point = gfg_percent_check_point;
	st->g_hw_ocv_debug = g_hw_ocv_debug;
	st->g_hw_soc_debug = g_hw_soc_debug;
	st->g_sw_soc_debug = g_sw_soc_debug;
	st->g_rtc_soc_debug = g_rtc_soc_debug;
	st->g_rtc_fg_soc = g_rtc_fg_soc;
	st->gFG_15_vlot = gFG_15_vlot;
	st->gFG_capacity = gFG_capacity;
	st->gFG_capacity_by_c_init = gFG_capacity_by_c_init;
	st->BMT_status = BMT_status;
	st->BAT_STATUS = BAT_STATUS;
	st->BAT_CAPACITY = BAT_CAPACITY;
	st->g_charging_full_reset_bat_meter = g_charging_full_reset_bat_meter;
	st->rtc_spare = get_rtc_spare_fg_value();
	st->reset_count = meter_reset_count;
}
