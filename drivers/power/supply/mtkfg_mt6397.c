// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2015 MediaTek Inc.
 *
 * Extracted from drivers/power/mt81xx/mt6397_fgadc.c, plus the RTC spare
 * helpers from drivers/misc/mediatek/rtc/mtk_rtc_common.c and
 * mtk_rtc_hal_common.c with the mt6391 rtc_spare_reg table.
 *
 * The register arithmetic is kept as is; only the PMIC access goes through
 * struct mtkfg_hal (one call per latch/read/clear cycle).
 */
#include "mtkfg_core.h"

#define VOLTAGE_FULL_RANGE     1200
#define ADC_PRECISE           1024	/* 10 bits */
#define UNIT_FGCURRENT     (158122)	/* 158.122 uA */

static const struct mtkfg_hal *hal;

#define pr_fg(fmt, ...) \
	do { if (hal && hal->log) hal->log(hal->ctx, 3, fmt, ##__VA_ARGS__); } while (0)

static s32 g_hw_ocv_tune_value = 8;	/* hwocv chip calibration value */
static bool g_fg_is_charging;

/* Last completed sample, reused when a data-ready poll times out. */
static s32 g_fg_last_current;
static bool g_fg_last_is_charging;

static struct mt_battery_meter_custom_data *bat_meter_data;

void mtkfg_mt6397_set_hal(const struct mtkfg_hal *h)
{
	hal = h;
}

static s32 use_chip_trim_value(s32 not_trim_val)
{
	return not_trim_val;
}

/* CONFIG_SWCHR_POWER_PATH=y: the swchr trim channel. */
static int get_hw_ocv(void)
{
	s32 adc_result_reg = 0;
	s32 adc_result = 0;
	s32 r_val_temp = 4;

	adc_result_reg = hal->hw_ocv_raw(hal->ctx);
	adc_result = (adc_result_reg * r_val_temp * VOLTAGE_FULL_RANGE) / ADC_PRECISE;
	pr_fg("[oam] get_hw_ocv (swchr) : adc_result_reg=%d, adc_result=%d\n",
	      adc_result_reg, adc_result);

	adc_result += g_hw_ocv_tune_value;
	return adc_result;
}

static s32 fgauge_read_current_locked(void *data);

static s32 fgauge_initialization(void *data)
{
	s32 current_temp = 0;
	int m = 0;

	bat_meter_data = (struct mt_battery_meter_custom_data *) data;

	/* (1)-(4) enable, current mode, auto-calibration, 32 kHz; then reset HW FG */
	hal->fg_hw_init(hal->ctx);

	/* make sure init finish */
	m = 0;
	while (current_temp == 0) {
		fgauge_read_current_locked(&current_temp);
		m++;
		if (m > 1000) {
			pr_fg("[fgauge_initialization] timeout!\r\n");
			break;
		}
	}

	return 0;
}

static s32 fgauge_read_current_locked(void *data)
{
	u16 uvalue16 = 0;
	s32 dvalue = 0;
	bool timeout = false;
	s64 Temp_Value = 0;
	s32 Current_Compensate_Value = 0;
	s32 r_fg_board_slope = bat_meter_data->r_fg_board_slope;
	s32 r_fg_board_base = bat_meter_data->r_fg_board_base;
	s32 car_tune_value = bat_meter_data->car_tune_value;
	s32 r_fg_value = bat_meter_data->r_fg_value;
	struct mtkfg_fg_regs regs = { 0 };

	/* (1)-(8): READ command, wait latch, read, clear, wait, release */
	timeout = !hal->fg_latch_read(hal->ctx, 0x0200, &regs);
	uvalue16 = regs.fg_current_out;

	/* Never latched: the register still holds the previous sequence's
	 * sample, so return the last completed one instead of decoding it.
	 */
	if (timeout) {
		g_fg_is_charging = g_fg_last_is_charging;
		*(s32 *) (data) = g_fg_last_current;
		return 0;
	}

	/* calculate the real world data */
	dvalue = (u32) uvalue16;
	if (dvalue == 0) {
		Temp_Value = (s64) dvalue;
		g_fg_is_charging = false;
	} else if (dvalue > 32767) {
		/* > 0x8000 */
		Temp_Value = (s64) (dvalue - 65535);
		Temp_Value = Temp_Value - (Temp_Value * 2);
		g_fg_is_charging = false;
	} else {
		Temp_Value = (s64) dvalue;
		g_fg_is_charging = true;
	}

	Temp_Value = Temp_Value * UNIT_FGCURRENT;
	Temp_Value = (s64)((u64)Temp_Value / 100000);	/* do_div */
	dvalue = (u32) Temp_Value;

	/* Auto adjust value */
	if (r_fg_value != 20)
		dvalue = (dvalue * 20) / r_fg_value;

	/* K current */
	if (r_fg_board_slope != r_fg_board_base)
		dvalue = ((dvalue * r_fg_board_base) + (r_fg_board_slope / 2)) / r_fg_board_slope;

	/* current compensate */
	if (g_fg_is_charging == true)
		dvalue = dvalue + Current_Compensate_Value;
	else
		dvalue = dvalue - Current_Compensate_Value;

	dvalue = ((dvalue * car_tune_value) / 100);

	dvalue = use_chip_trim_value(dvalue);

	pr_fg("[fgauge_read_current] final current=%d (ratio=%d)\n", dvalue, car_tune_value);

	g_fg_last_current = dvalue;
	g_fg_last_is_charging = g_fg_is_charging;

	*(s32 *) (data) = dvalue;

	return 0;
}

static s32 fgauge_read_current(void *data)
{
	return fgauge_read_current_locked(data);
}

static s32 fgauge_read_current_sign(void *data)
{
	*(bool *) (data) = g_fg_is_charging;

	return 0;
}

static s32 fgauge_read_columb_internal(void *data, int reset)
{
	u32 uvalue32_CAR = 0;
	u32 uvalue32_CAR_MSB = 0;
	s32 dvalue_CAR = 0;
	int Temp_Value = 0;
	s32 r_fg_value = bat_meter_data->r_fg_value;
	s32 car_tune_value = bat_meter_data->car_tune_value;
	struct mtkfg_fg_regs regs = { 0 };

	/* (1) READ (0x0200) or READ after reset (0x7300); (2)-(8) as in the current read */
	if (reset == 0)
		hal->fg_latch_read(hal->ctx, 0x0200, &regs);
	else
		hal->fg_latch_read(hal->ctx, 0x7300, &regs);

	/* (3)    Read FG_CURRENT_OUT[28:14] */
	/* (4)    Read FG_CURRENT_OUT[35] */
	uvalue32_CAR = (regs.fg_car_15_00) >> 14;
	uvalue32_CAR |= ((regs.fg_car_31_16) & 0x3FFF) << 2;

	uvalue32_CAR_MSB = (regs.fg_car_35_32 & 0x0F) >> 3;

	/* calculate the real world data */
	dvalue_CAR = (s32) uvalue32_CAR;

	if (uvalue32_CAR == 0) {
		Temp_Value = 0;
	} else if (uvalue32_CAR == 65535) {
		/* 0xffff */
		Temp_Value = 0;
	} else if (uvalue32_CAR_MSB == 0x1) {
		/* dis-charging */
		Temp_Value = dvalue_CAR - 65535;	/* keep negative value */
	} else {
		/* charging */
		Temp_Value = (int)dvalue_CAR;
	}
	Temp_Value = (((Temp_Value * 35986) / 10) + (5)) / 10;	/* [28:14]'s LSB=359.86 uAh */
	dvalue_CAR = Temp_Value / 1000;	/* mAh */

	/* Auto adjust value */
	if (r_fg_value != 20)
		dvalue_CAR = (dvalue_CAR * 20) / r_fg_value;

	dvalue_CAR = ((dvalue_CAR * car_tune_value) / 100);

	dvalue_CAR = use_chip_trim_value(dvalue_CAR);

	pr_fg("[fgauge_read_columb_internal] final dvalue_CAR = %d\r\n", dvalue_CAR);

	*(s32 *) (data) = dvalue_CAR;

	return 0;
}

static s32 fgauge_read_columb(void *data)
{
	return fgauge_read_columb_internal(data, 0);
}

static s32 fgauge_hw_reset(void *data)
{
	s32 val_car = 1;

	(void)data;
	while (val_car != 0x0) {
		hal->fg_cmd(hal->ctx, 0x7100);
		fgauge_read_columb_internal(&val_car, 1);
	}

	return 0;
}

static s32 read_adc_v_bat_sense(void *data)
{
	*(s32 *) (data) =
	    hal->auxadc_mv(hal->ctx, bat_meter_data->vbat_channel_number, *(s32 *) (data));

	return 0;
}

static s32 read_adc_v_i_sense(void *data)
{
	*(s32 *) (data) =
	    hal->auxadc_mv(hal->ctx, bat_meter_data->isense_channel_number, *(s32 *) (data));

	return 0;
}

static s32 read_adc_v_bat_temp(void *data)
{
	*(s32 *) (data) =
	    hal->auxadc_mv(hal->ctx, bat_meter_data->vbattemp_channel_number, *(s32 *) (data));

	return 0;
}

static s32 read_adc_v_charger(void *data)
{
	s32 val;

	val = hal->auxadc_mv(hal->ctx, bat_meter_data->vcharger_channel_number, *(s32 *) (data));
	val = val / 100;

	*(s32 *) (data) = val;

	return 0;
}

static s32 read_hw_ocv(void *data)
{
	*(s32 *) (data) = get_hw_ocv();
	return 0;
}

static s32 dump_register_fgadc(void *data)
{
	(void)data;
	return 0;
}

static s32(*const bm_func[BATTERY_METER_CMD_NUMBER]) (void *data) = {
	fgauge_initialization,
	fgauge_read_current,
	fgauge_read_current_sign,
	fgauge_read_columb,
	fgauge_hw_reset,
	read_adc_v_bat_sense,
	read_adc_v_i_sense,
	read_adc_v_bat_temp, read_adc_v_charger, read_hw_ocv, dump_register_fgadc};

s32 bm_ctrl_cmd(int cmd, void *data)
{
	s32 status;

	if ((cmd < BATTERY_METER_CMD_NUMBER) && (bm_func[cmd] != NULL))
		status = bm_func[cmd] (data);
	else
		return -1;

	return status;
}

/* ---- RTC spare: RTC_FGSOC = {RTC_AL_HOU, 0x7f, 8} on MT6391/MT6397 ---- */
static const u16 rtc_fgsoc_reg[3] = { MTKFG_RTC_AL_HOU, 0x7f, 8 };

static void hal_rtc_set_spare_register(u16 val)
{
	u16 tmp_val;

	tmp_val = hal->rtc_read(hal->ctx, rtc_fgsoc_reg[0]) &
		  ~(rtc_fgsoc_reg[1] << rtc_fgsoc_reg[2]);
	hal->rtc_write(hal->ctx, rtc_fgsoc_reg[0],
		       tmp_val | ((val & rtc_fgsoc_reg[1]) << rtc_fgsoc_reg[2]));
	hal->rtc_write_trigger(hal->ctx);
}

static u16 hal_rtc_get_spare_register(void)
{
	u16 tmp_val;

	tmp_val = hal->rtc_read(hal->ctx, rtc_fgsoc_reg[0]);
	tmp_val = (tmp_val >> rtc_fgsoc_reg[2]) & rtc_fgsoc_reg[1];
	return tmp_val;
}

int get_rtc_spare_fg_value(void)
{
	/* RTC_AL_HOU bit8~14 */
	return hal_rtc_get_spare_register();
}

int set_rtc_spare_fg_value(int val)
{
	/* RTC_AL_HOU bit8~14 */
	if (val > 100)
		return 1;

	hal_rtc_set_spare_register(val);

	return 0;
}
