/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2015 MediaTek Inc.
 *
 * Extracted from drivers/power/mt81xx/{mt_battery_meter,mt_battery_common,
 * mt_switch_charging,mt6397_fgadc}.c and their headers (LOS 18.1 3.18 kernel).
 *
 * MediaTek HW_FG fuel gauge and UI-level logic as plain C. Everything that
 * touches hardware or the platform goes through struct mtkfg_hal.
 */
#ifndef MTKFG_CORE_H
#define MTKFG_CORE_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef int8_t s8;
typedef uint8_t u8;
typedef int16_t s16;
typedef uint16_t u16;
typedef int32_t s32;
typedef uint32_t u32;
typedef int64_t s64;
typedef uint64_t u64;
#endif

/* ---- mt_battery_custom_data.h ---- */
struct BATTERY_PROFILE_STRUCT {
	s32 percentage;
	s32 voltage;
};

struct R_PROFILE_STRUCT {
	s32 resistance;		/* Ohm */
	s32 voltage;
};

struct BATTERY_CYCLE_STRUCT {
	s32 cycle;
	s32 aging_factor;
};

struct BATT_TEMPERATURE {
	s32 BatteryTemp;
	s32 TemperatureR;
};

struct mt_battery_meter_custom_data {
	/* ADC Channel Number */
	int cust_tabt_number;
	int vbat_channel_number;
	int isense_channel_number;
	int vcharger_channel_number;
	int vbattemp_channel_number;

	/*ADC resistor  */
	int r_bat_sense;
	int r_i_sense;
	int r_charger_1;
	int r_charger_2;

	int temperature_t0;
	int tempearture_t1;
	int temperature_t1_5;
	int temperature_t2;
	int temperature_t3;
	int temperature_t;

	int fg_meter_resistance;

	int q_max_pos_50;
	int q_max_pos_25;
	int q_max_pos_10;
	int q_max_pos_0;
	int q_max_neg_10;

	int q_max_pos_50_h_current;
	int q_max_pos_25_h_current;
	int q_max_pos_10_h_current;
	int q_max_pos_0_h_current;
	int q_max_neg_10_h_current;

	/* Discharge Percentage */
	int oam_d5;

	int cust_tracking_point;
	int cust_r_sense;
	int cust_hw_cc;
	int aging_tuning_value;
	int cust_r_fg_offset;

	int ocv_board_compesate;	/* mV */
	int r_fg_board_base;
	int r_fg_board_slope;
	int car_tune_value;

	/* HW Fuel gague  */
	int current_detect_r_fg;
	int min_error_offset;
	int fg_vbat_average_size;
	int r_fg_value;

	int poweron_delta_capacity_tolerance;
	int poweron_low_capacity_tolerance;
	int poweron_max_vbat_tolerance;
	int poweron_delta_vbat_tolerance;

	int vbat_normal_wakeup;
	int vbat_low_power_wakeup;
	int normal_wakeup_period;
	int low_power_wakeup_period;
	int close_poweroff_wakeup_period;

	/* ocv2cv transform */
	int enable_ocv2cv_trans;
	int step_of_qmax; /*mAh*/
	int cv_current; /*0.1mA*/

	/* meter table */
	int rbat_pull_up_r;
	int rbat_pull_down_r;
	int rbat_pull_up_volt;

	int battery_profile_saddles;
	int battery_r_profile_saddles;
	int battery_aging_table_saddles;
	int battery_ntc_table_saddles;

	void *p_batt_temperature_table;
	void *p_battery_profile_t0;
	void *p_battery_profile_t1;
	void *p_battery_profile_t1_5;
	void *p_battery_profile_t2;
	void *p_battery_profile_t3;
	void *p_r_profile_t0;
	void *p_r_profile_t1;
	void *p_r_profile_t1_5;
	void *p_r_profile_t2;
	void *p_r_profile_t3;
	void *p_battery_profile_temperature;
	void *p_r_profile_temperature;
	void *p_battery_aging_table;
};

/* Only the fields the extracted paths read are kept. */
struct mt_battery_charging_custom_data {
	int talking_recharge_voltage;
	int max_discharge_temperature;
	int min_discharge_temperature;
	int max_charge_temperature;
	int min_charge_temperature;
	int err_charge_temperature;
	int use_avg_temperature;
	int v_pre2cc_thres;
	int v_charger_enable;
	int v_charger_max;
	int v_charger_min;
	int onehundred_percent_tracking_time;
	int npercent_tracking_time;
	int sync_to_real_tracking_time;
	int battery_cv_voltage;
};

/* ---- mt_battery_common.h ---- */
#define PRE_CHARGE_VOLTAGE                  3200
#define SYSTEM_OFF_VOLTAGE                  3400
#define MAX_CHARGING_TIME                   (12*60*60)	/* 12hr */
#define BAT_TASK_PERIOD                     10	/* 10sec */

#define charger_OVER_VOL	    1

#define  CHR_PRE                        0x1000
#define  CHR_CC                         0x1001
#define  CHR_TOP_OFF                    0x1002
#define  CHR_POST_FULL                  0x1003
#define  CHR_BATFULL                    0x1004
#define  CHR_ERROR                      0x1005
#define  CHR_HOLD                       0x1006
#define  CHR_CMD_HOLD                   0x1007

#define CALL_IDLE 0
#define CALL_ACTIVE 1

enum PMU_STATUS {
	PMU_STATUS_OK = 0,
	PMU_STATUS_FAIL = 1,
};

struct PMU_ChargerStruct {
	bool bat_exist;
	bool bat_full;
	s32 bat_charging_state;
	u32 bat_vol;
	bool bat_in_recharging_state;
	u32 Vsense;
	bool charger_exist;
	u32 charger_vol;
	s32 charger_protect_status;
	s32 ICharging;
	s32 IBattery;
	s32 temperature;
	s32 temperatureR;
	s32 temperatureV;
	u32 total_charging_time;
	u32 PRE_charging_time;
	u32 CC_charging_time;
	u32 TOPOFF_charging_time;
	u32 POSTFULL_charging_time;
	u32 charger_type;
	s32 SOC;
	s32 UI_SOC;
	u32 nPercent_ZCV;
	u32 nPrecent_UI_SOC_check_point;
	u32 ZCV;
};

/* mt_charging.h */
enum CHARGER_TYPE {
	CHARGER_UNKNOWN = 0,
	STANDARD_HOST,		/* USB : 450mA */
	CHARGING_HOST,
	NONSTANDARD_CHARGER,	/* AC : 450mA~1A */
	STANDARD_CHARGER,	/* AC : ~1A */
	APPLE_2_1A_CHARGER,	/* 2.1A apple charger */
	APPLE_1_0A_CHARGER,	/* 1A apple charger */
	APPLE_0_5A_CHARGER,	/* 0.5A apple charger */
	TYPEC_1_5A_CHARGER, /* TypeC 5V1.5A charger */
	TYPEC_3A_CHARGER, /*TypeC 5V3A charger */
	TYPEC_PD_5V_CHARGER, /* PD 5V charger */
	TYPEC_PD_12V_CHARGER, /* PD 12V charger */
};

/* mt_boot_reason.h */
enum boot_reason_t {
	BR_POWER_KEY = 0,
	BR_USB,
	BR_RTC,
	BR_WDT,
	BR_WDT_BY_PASS_PWK,
	BR_TOOL_BY_PASS_PWK,
	BR_2SEC_REBOOT,
	BR_UNKNOWN
};

/* mt_boot_common.h (subset) */
#define NORMAL_BOOT				0
#define META_BOOT				1
#define RECOVERY_BOOT				2
#define ADVMETA_BOOT				5
#define ATE_FACTORY_BOOT			6
#define KERNEL_POWER_OFF_CHARGING_BOOT		8
#define LOW_POWER_OFF_CHARGING_BOOT		9

/* power_supply status values used by battery_update() */
#define MTKFG_PS_STATUS_UNKNOWN		0
#define MTKFG_PS_STATUS_CHARGING	1
#define MTKFG_PS_STATUS_DISCHARGING	2
#define MTKFG_PS_STATUS_NOT_CHARGING	3
#define MTKFG_PS_STATUS_FULL		4

/* bm_print / battery_log levels */
#define BM_LOG_ERROR 0
#define BM_LOG_CRTI 1
#define BM_LOG_FULL 2

#define BAT_LOG_ERROR 0
#define BAT_LOG_CRTI 1
#define BAT_LOG_FULL 2

/* ---- PMIC registers the HAL is asked about (MT6397/MT6391) ---- */
#define MTKFG_FGADC_CON0	0x0618
#define MTKFG_RTC_AL_HOU	0x001c	/* offset from the RTC base */

struct mtkfg_fg_regs {
	u16 fg_current_out;	/* FGADC_CON8 */
	u16 fg_car_35_32;	/* FGADC_CON1[3:0] */
	u16 fg_car_31_16;	/* FGADC_CON2 */
	u16 fg_car_15_00;	/* FGADC_CON3 */
};

/*
 * Everything outside the algorithm. ctx is passed back unchanged. Units are
 * the ones the vendor functions this replaces return; see NOTES.md.
 */
struct mtkfg_hal {
	void *ctx;

	/* FGADC_CON0[7:0] enable sequence and the 0x7100 reset (fgauge_initialization) */
	void (*fg_hw_init)(void *ctx);
	/* Write FGADC_CON0[15:8] = cmd >> 8 (0x7100 = clear charge/time/offset) */
	void (*fg_cmd)(void *ctx, u16 cmd);
	/*
	 * One latch cycle started with command cmd (0x0200 read, 0x7300 read
	 * after reset). Return false when the latch never came (timeout 1);
	 * regs must still hold what the registers read, as the vendor reads anyway.
	 */
	bool (*fg_latch_read)(void *ctx, u16 cmd, struct mtkfg_fg_regs *regs);
	/* AUXADC_ADC20[9:0], RG_ADC_OUT_WAKEUP_SWCHR_TRIM: the power-on VBAT latch */
	u32 (*hw_ocv_raw)(void *ctx);
	/* PMIC_IMM_GetOneChannelValue(ch, times, 1): mV (ch2 is mV * 100) */
	s32 (*auxadc_mv)(void *ctx, int channel, int times);
	/* 16-bit RTC register read/write and the write trigger */
	u16 (*rtc_read)(void *ctx, u16 reg);
	void (*rtc_write)(void *ctx, u16 reg, u16 val);
	void (*rtc_write_trigger)(void *ctx);

	/* Charger driver (bq25892 behind g_bat.charger) */
	bool (*chr_detect)(void *ctx);		/* PMIC RGS_CHRDET (VBUS) */
	bool (*chr_charging_done)(void *ctx);	/* bq25892 CHRG_STAT == 3 */
	int (*chr_type)(void *ctx);		/* enum CHARGER_TYPE */
	int (*chr_battery_status)(void *ctx);	/* 1 = no battery */
	bool (*chr_is_pcm_timer_trigger)(void *ctx);
	void (*chr_enable)(void *ctx, bool en);
	void (*chr_enable_power_path)(void *ctx, bool en);
	bool (*usb_is_device)(void *ctx);	/* mt_usb_is_device() */

	int (*get_boot_reason)(void *ctx);	/* enum boot_reason_t */
	int (*get_boot_mode)(void *ctx);	/* *_BOOT */

	void (*msleep)(void *ctx, unsigned int ms);
	/* get_monotonic_boottime() seconds, for suspend/resume */
	long (*boottime_s)(void *ctx);
	/* orderly_poweroff / platform reset request (thermal) */
	void (*power_off)(void *ctx, bool reset);

	void (*log)(void *ctx, int level, const char *fmt, ...)
		__attribute__((format(printf, 3, 4)));
};

/* Snapshot of the state the replay prints. */
struct mtkfg_state {
	/* meter */
	s32 gFG_DOD0, gFG_DOD1, gFG_columb, gFG_voltage, gFG_voltage_init, gFG_current;
	bool gFG_Is_Charging;
	s32 gFG_capacity_by_c, gFG_capacity_by_v, gFG_capacity_by_v_init;
	s32 gFG_BATT_CAPACITY, gFG_BATT_CAPACITY_aging, gFG_compensate_value;
	s32 gFG_resistance_bat, g_currentfactor, gfg_percent_check_point;
	s32 g_hw_ocv_debug, g_hw_soc_debug, g_sw_soc_debug, g_rtc_soc_debug, g_rtc_fg_soc;
	s32 gFG_15_vlot, gFG_capacity, gFG_capacity_by_c_init;
	/* common */
	struct PMU_ChargerStruct BMT_status;
	int BAT_STATUS, BAT_CAPACITY;
	bool g_charging_full_reset_bat_meter;
	int rtc_spare;		/* what get_rtc_spare_fg_value() reads now */
	int reset_count;	/* battery_meter_reset() calls so far */
};

/* Called after every BAT_thread() run; why: 'B' boot, 'T' timer, 'E' event. */
typedef void (*mtkfg_observer)(void *octx, long t_ms, char why);

/* Probes (battery_meter_probe + battery_probe) with the board data. */
void mtkfg_probe(const struct mtkfg_hal *hal, struct mt_battery_meter_custom_data *meter,
		 struct mt_battery_charging_custom_data *charging);
void mtkfg_set_observer(mtkfg_observer fn, void *octx);
/* First bat_thread_kthread pass: runs BAT_thread() (meter init happens here). */
void mtkfg_start(long now_ms);
/* Run every kthread wakeup due up to now_ms (3 s first, then BAT_TASK_PERIOD). */
void mtkfg_periodic(long now_ms);
/* Charger detect interrupt (ops_chrdet_int_handler). */
void mtkfg_chrdet_irq(void);
void mtkfg_suspend(long now_ms);
void mtkfg_resume(long now_ms);
void mtkfg_get_state(struct mtkfg_state *st);

/* mtkfg_mt6397.c: battery_meter_ctrl backend and the RTC spare bits */
s32 bm_ctrl_cmd(int cmd, void *data);
void mtkfg_mt6397_set_hal(const struct mtkfg_hal *hal);
int set_rtc_spare_fg_value(int val);
int get_rtc_spare_fg_value(void);

/* mtkfg_data_p1v1.c */
void mtkfg_p1v1_data(struct mt_battery_meter_custom_data **meter,
		     struct mt_battery_charging_custom_data **charging);

/* mt_battery_meter_hal.h */
enum BATTERY_METER_CTRL_CMD {
	BATTERY_METER_CMD_HW_FG_INIT,
	BATTERY_METER_CMD_GET_HW_FG_CURRENT,
	BATTERY_METER_CMD_GET_HW_FG_CURRENT_SIGN,
	BATTERY_METER_CMD_GET_HW_FG_CAR,
	BATTERY_METER_CMD_HW_RESET,
	BATTERY_METER_CMD_GET_ADC_V_BAT_SENSE,
	BATTERY_METER_CMD_GET_ADC_V_I_SENSE,
	BATTERY_METER_CMD_GET_ADC_V_BAT_TEMP,
	BATTERY_METER_CMD_GET_ADC_V_CHARGER,
	BATTERY_METER_CMD_GET_HW_OCV,
	BATTERY_METER_CMD_DUMP_REGISTER,
	BATTERY_METER_CMD_NUMBER
};

typedef s32(*BATTERY_METER_CONTROL) (int cmd, void *data);

#endif
