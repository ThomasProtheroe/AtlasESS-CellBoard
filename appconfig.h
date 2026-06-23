/* 
 * File:   application.h
 * Description: 
 *  - contains voltage or temperatures thresholds for the BMS software
 *  - macros for calculating ADC values (relative to voltage/temps thresholds)
 * 
 * Author: Calin Bira, made for Plugin Supply (www.pluginsupply.com)
 * 
 * Any reproduction / use / reverse engineering is prohibited unless otherwise 
 *  specified in a written permission notice from Plugin Supply company.
 * 
 * All rights reserved. 
 * Created on June 30, 2014, 8:12 PM
 */

#ifndef APPCONFIG_H
#define	APPCONFIG_H

//#include "commons.h"

///////////////////////////////////////////////////////////////////////
//
// Voltage setpoints
//  These are the actual voltage setpoints.
//  The first set is used for debug only.
//  The second set is used durning operation
//
//  Because the battery voltage is being used for the ADC +VRef and
//  reading are taken by reading the 1.2V internal reference, ADC readings
//  are reversed.  A higher battery voltage results in a lower reading.
//
//  If Temperature is within limits, (see below), they control the three
//  outputs as follows.
//
//  BATTERY_OK:
//    Turned on when VBATT > VLOW_ON and VBATT < VHIGH_ON.
//    Turned off when VBATT > VHIGH_OFF or VBATT < VLOW_OFF.
//
//  BALANCE_NOW:
//    Turned on when VBATT > VBAL_ON.
//    Turned off when VBATT < VBAL_OFF.
//
//  OVERANGE:
//    Turned on when VBATT > VHIGH_OFF.
//    Turned off when VBATT < VHIGH_ON.
//
///////////////////////////////////////////////////////////////////////

#define TTCAL 25

#if 0   // for debug
// Debug Voltage set points
    #define VLOW_OFF            4.1     // debug value
    #define VLOW_ON             4.3     // debug value
    #define VBAL_OFF            4.4     // debug value
    #define VCAL                4.5     // debug value
    #define VBAL_ON             4.6     // debug value
    #define VHIGH_ON            4.7     // debug value
    #define VHIGH_OFF           4.9     // debug value
#else   // for debug
// Operating Voltage set points
    #define VVCAL          3.20     // - = Calibrate Voltage
    #define CAL_SETPOINT_VOLTAGE 0.1 // ADC value (in Volts) to enter Cal mode

#endif  
/* LiFeYPO4 Winston 4V
#define VBATT_TOO_LOW   2500
#define VBATT_OK_LOW_ON 2700

#define VBATT_TOO_HIGH   3900
#define VBATT_OK_HIGH_ON 3700
    
#define VBATT_SHOULD_START_BALANCE 3800
#define VBATT_SHOULD_STOP_BALANCE  3600

#define VCHG_TRIPPOINT 3400
#define VDCHG_TRIPPOINT 3000
*/

/* LiFePO4 Headway 3.65V */

#define VBATT_TOO_LOW   2500
#define VBATT_OK_LOW_ON 2800

#define VBATT_TOO_HIGH   3630
#define VBATT_OK_HIGH_ON 3480
    
#define VBATT_SHOULD_START_BALANCE 3530
#define VBATT_SHOULD_STOP_BALANCE  3430

#define VCHG_TRIPPOINT 3400
#define VDCHG_TRIPPOINT 3000

// Sustained high voltage cutoff
// If cell voltage stays at or above this level for SUSTAINED_HIGH_HOURS, trigger overcharge cutoff
#define VBATT_SUSTAINED_HIGH        3500
#define SUSTAINED_HIGH_HOURS        2
#define SUSTAINED_HIGH_COUNTER_TOP  (SUSTAINED_HIGH_HOURS * 3600UL * 1000UL / MESSAGE_LENGTH_TIME)


// Sergey:    
/*
#define VBATT_TOO_LOW   2670
#define VBATT_OK_LOW_ON 2750
    
#define VBATT_SHOULD_START_BALANCE 3500
#define VBATT_SHOULD_STOP_BALANCE  3450
    
#define VBATT_TOO_HIGH   3580
#define VBATT_OK_HIGH_ON 3480
    
#define VCHG_TRIPPOINT 3400
#define VDCHG_TRIPPOINT 3000    
*/

///////////////////////////////////////////////////////////////////////
//
// Temperature set points
//  These voltages were lifted from the MCP9700/9700A data sheet,
//  Figure 2-16, "Output Voltage vs. Ambient Temperature".
//
//  The Temperature overrides the Voltage output controls described
//  above by doing the following:
//
//  If Temperature is above THIGH_OFF or below TLOW_OFF:
//    OVERRANGE On
//    BALANCE_NOW Off
//    BATTERY_OK Off
//
//  The outputs will remain in this state until Temperature is
//  above TLOW_ON and below THIGH_ON.  Then control is returned to
//  the Voltage controls above.
//
///////////////////////////////////////////////////////////////////////

// MCP9700 relation: Voltage = 500mV + 10mV/ degree C + 20mV (for +-2 degrees C)
#define TEMPERATURE_LOW_CHG_SHOULD_STOP  -20
#define TEMPERATURE_LOW_DCHG_SHOULD_STOP -20

#define TEMPERATURE_HIGH_DCHG_SHOULD_STOP 67
#define TEMPERATURE_HIGH_CHG_SHOULD_STOP 57 // TEMP_TOO_HIGH alert

    #define KEEP_WARNING_FOR_X_SECONDS (60) // 60s = 1 minute

    #define MESSAGE_LENGTH_TIME 500UL
    #define KEEP_WARNING_COUNTER_TOP (KEEP_WARNING_FOR_X_SECONDS * 1000UL / MESSAGE_LENGTH_TIME)
    #define BASIC_TIME_UNIT 750UL // ms
    //#define SECONDS_TO_BTU(x) ((x) * (1000 / BASIC_TIME_UNIT))
    //#define RETRANSMISSION_WINDOW_FACTOR 31 // in BASIC_TIME_UNITs, keep it as 2^n -1 eg.15,31,63..
    //#define RETRANSMISSION_DELAY (1000 + (RETRANSMISSION_WINDOW_FACTOR * 2) * BASIC_TIME_UNIT)  //send every X seconds
    #define _XTAL_FREQ (4 * 1000UL * 1000UL) // 4 MHz: can work like this from 2V to 5.5V

#endif	/* APPCONFIG_H */