/*
 * Copyright (C) 2016 MediaTek Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See http://www.gnu.org/licenses/gpl-2.0.html for more details.
 */

#ifndef __CUST_CHARGER_INIT_H__
#define __CUST_CHARGER_INIT_H__

#define PRECHARGE_CURRENT					540000
#define TERMINATION_CURRENT					200000

/*jeita current setting*/
#define CUSTOM_AC_45_TO_60_TEMP_CHARGER_CURRENT			800000  //temp 45~60 current
#define CUSTOM_AC_45_TO_60_TEMP_INPUT_CHARGER_CURRENT	1200000 //temp 45~60 input current
//#define CUSTOM_AC_10_TO_45_TEMP_CHARGER_CURRENT			2000000  //temp 10~45 current
//#define CUSTOM_AC_10_TO_45_TEMP_INPUT_CHARGER_CURRENT	2000000  //temp 10~45 input current
#define CUSTOM_AC_0_TO_10_TEMP_CHARGER_CURRENT			600000 //temp 0~10 current
#define CUSTOM_AC_0_TO_10_TEMP_INPUT_CHARGER_CURRENT	1200000 //temp 0~10 input current
//JEITA:charging current of the master and the slaver for dual charger case
#define CUSTOM_AC_45_TO_60_TEMP_MASTER_CHARGER_CURRENT		800000 //temp 45~60 current
#define CUSTOM_AC_45_TO_60_TEMP_DEV_CHARGER_CURRENT			700000 //temp 45~60 current
#define CUSTOM_AC_0_TO_10_TEMP_MASTER_CHARGER_CURRENT		700000 //temp 0~10 current
#define CUSTOM_AC_0_TO_10_TEMP_DEV_CHARGER_CURRENT			0 //temp 0~10 current

#if (defined(CONFIG_MTK_PSC5415E_SUPPORT) \
    || defined(CONFIG_MTK_AW32207_SUPPORT)  \
    || defined(CONFIG_MTK_BQ24157_SUPPORT) \
    || defined(CONFIG_MTK_ETA6937_SUPPORT))
enum primary_chg_type {
    NONE = 0,
    PSC5415E,
    AW32207,
    BQ24157,
    ETA6937
};

extern enum primary_chg_type g_primary_chg_type;
#endif

#endif /*__CUST_CHARGER_INIT_H__*/
