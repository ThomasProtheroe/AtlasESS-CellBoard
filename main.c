///////////////////////////////////////////////////////////////////////////////
//  
//  main.c
//
//  This program uses a PIC12F617 to measure battery voltage and temperature
//  to control 3 general I/O outputs; BATTERY_OK, BALANCE_NOW, and OVERANGE.   
//   
//  The PIC12F617 pins are configured as follows:                   
//              12F617 pin          Signal                         
//                  1                VCC                           
//                  2                Overcharge Output, active low                         
//                  3                Balance Output, active high                         
//                  4                MCLR/Vpp                
//                  5                Battery Ok, active low                       
//                  6                ICSP Clock/Calibrate        
//                  7                ICSP Data/Temperature ADC input                    
//                  8                Gnd                           
//                                                                 
//  This control is as follows.
//  There are six voltage set points:
//
//  BATTERY_HIGH_OFF ------+ Battery Ok turned Off/Overrange turned On
//
//  BATTERY_HIGH_ON --------------------------------+ Overrange turned Off
//                                                  |
//  BATTERY_BALANCE_OFF --+ Balance turned Off      | Within this range:
//                        |                         | Batery Ok turned On
//  BATTERY_BALANCE_ON  --+ Balance turned On       |
//                                                  |
//  BATTERY_LOW_ON ---------------------------------+
//
//  BATTERY_LOW_OFF <-----+ Battery Ok turned Off
//
//                                                              
///////////////////////////////////////////////////////////////////////////////

/*
General behaviour:

1) If calibration was not performed:
After initial power-up, the GREEN and YELLOW will blink as many times as the ID.
YELLOW led stays ON, and requests calibration (it also keeps the loop broken)

2) If calibration was performed:
After initial power-up, the GREEN and YELLOW will blink as many times as the ID.
If Vcc is within limits, GREEN led will get ON -> regular behaviour (when
 approaching high voltage, RED will be ON, when maximum allowable voltage was reached,
 only YELLOW will be ON (loop broken)

3) While the calibration is performed:
Green LED blinks indicating "calibration in progress"
When complete, Green + Yellow LED blink indication "calibration done, values written in flash memory"
In case of error (eg. flash could not be written with calib. values) Red LED will flash, and it will try again to calibrate.

 History:
 v3.0.50 - setting of CellID is manual (via cellid.h file)
           calibration at startup is enforced
           2 types of data packets: NEW (current state), OLD important
 
 v3.0.51 - updated comments / removed typos
 v3.0.52 - removed RED led flahsing in normal operation (eg. at startup). This caused problems
           when testing with power supplies (getting VCC_TOO_LOW events)
 v3.0.53 - upgraded CELL_ID blinking to blink for tens / units (yellow resp. green)
 v3.0.57 ----> heavy refactoring
            -> changed vcc thresholds,
            -> 64x ADC readouts per function call
            -> added latency each time GPIO is changed
            -> removed old nonimportant messages
 v3.0.62 - updated for 150 bps (to comply with the optomos)
 v3.0.64 - new idea: keep different frequencies.
                 - blink red led to see it is working (after cell Id)
                 - send 10 messages (3.2V 25C before calibration so that you can easilty check optomos is working ok)
                 - datarate reduces slightly to match 150 bps (Ton - Toff mismatch of optomos)
 v3.0.65 - added send_message.c / cellid.h - PACKET_TYPE_ID_MARKER (a type of packet that broadcasts the cell's serial number)
 v3.0.73 - reverted to previous working: no 0xA0 masking
 v3.0.75 - changed voltage levels to what customer requested
 v3.0.84 - refactoring (added cellState.h, etc)
         - use 20-bit oversampling to get 15-bit out of 10-bit ADC
         - removed BTU and guesstimated a loop of two ADC full conversions
 v3.0.85 - compute Vcc in mV and Temperature in C, only once.
 v3.0.86 - cancel OLD packet type with VCC_TOO_LOW in case of charging and VCC_TOO_HIGH in case of discharging
         - increased time gap between packets
 v3.0.87 - removed blinking on startup: blinkCellIdGreenYellowLeds. Kept only red led blinking
 v3.0.88 - increased number of maximum cells to 128
                 - added settings for both 4V and 3.65V LiFePO4 cells
                 - added protection for (CELL_ID >= MAXIMUM_CELLS) 
                 - added debouncing of state only when VOLTAGE_TOO_LOW;
                        on all other states, go immediately there
 v3.0.89 - Added option to keep yellow light on for longer time when VCC TOO HIGH 
 v3.0.90 - Added option to blink:
                yellow light long-on-short-off (for a longer time) when VCC_TOO_HIGH
                yellow light long-off-short-on (for a longer time) when VCC_TOO_LOW
 */

#if !defined(__i386__) && !defined(_X86_) && !defined (__x86_64__) && !defined(__arm__)
#include <xc.h>
#endif

#include "appconfig.h"
#include "hardware.h"
#include "flash.h"
#include "send_message.h"
#include "cycleCounterFSM.h"
#include "cellid.h"

///////////////////////////////////////////////////////////////////////
//
// global definitions
//
///////////////////////////////////////////////////////////////////////
#define TRUE    1
#define FALSE   0

#define FEATURE_ON      1
#define FEATURE_OFF     0

///////////////////////////////////////////////////////////////////////
//
// switches
//
///////////////////////////////////////////////////////////////////////
#define USE_VOLTAGE_CALIBRATION         TRUE
#define USE_TEMPERATURE                 TRUE

///////////////////////////////////////////////////////////////////////
//
// hardware defines
//                                                            
///////////////////////////////////////////////////////////////////////
// PIC Initialization
//    GPIO0 - Input, TEMP_OUT
//    GPIO1 - ICSP_CLK (unused in program)
//    GPIO2 - Output, BATT_OK and COMM_OUT (sending reports)
//    GPIO3 - Input, Vcc
//    GPIO4 - Output, BALANCE_NOW
//    GPIO5 - Output, OVERCHARGE
#define TEMP_IN             0x01    // GPIObits.GP0
#define CAL_IN              0x02    // GPIObits.GP1
#define BATT_OK_OUT         0x04    // GPIObits.GP2
#define MCLR_IN             0x08    // GPIObits.GP3
#define BALANCE_OUT         0x10    // GPIObits.GP4
#define OVERCHARGE_OUT      0x20    // GPIObits.GP5

#define CELL_OUTPUTS        (~BATT_OK_OUT & ~BALANCE_OUT & ~OVERCHARGE_OUT)
#define CELL_INPUTS         (TEMP_IN | CAL_IN)
#define CELL_ADC_INPUTS     (TEMP_IN | CAL_IN)

// LEDs
// LEDs
/*
#define OVERCHARGE_GPIO     5
#define BATT_OK_GPIO        2
#define BALANCE_NOW_GPIO    4

#define OVERCHARGE_OFF      (1 << OVERCHARGE_GPIO)
#define OVERCHARGE_ON       (~OVERCHARGE_OFF)

#define BATT_OK_OFF         (1 << BATT_OK_GPIO)
#define BATT_OK_ON          (~BATT_OK_OFF)

#define BALANCE_ON          (1 << BALANCE_NOW_GPIO)
#define BALANCE_OFF         (~BALANCE_ON)
 */

#define OVERCHARGE_ON       0xDF
#define OVERCHARGE_OFF      0x20

#define BATT_OK_ON          0xFB
#define BATT_OK_OFF         0x04

#define BALANCE_OFF         0xEF
#define BALANCE_ON          0x10


#define ALL_OUTPUTS_OFF     BALANCE_OFF

void hwinit() {
#if !defined(__i386__) && !defined(_X86_) && !defined (__x86_64__) && !defined(__arm__)
    // PIC Initialization
    asm("BANKSEL _GPIO");
    GPIO = ALL_OUTPUTS_OFF;
    asm("BANKSEL _ANSEL");
    ANSEL = 0x00;
    asm("BANKSEL _TRISIO");
    TRISIO = CELL_INPUTS; // GPIO0, GPIO1, & GPIO3 are Inputs
    asm("BANKSEL _GPIO");

    asm("BANKSEL _ANSEL");
    //#define ANSEL_ADC_FOSC      0x20    // Fosc/32
#define ANSEL_ADC_FOSC      0x60    // Fosc/64 => @ 4 MHz we have 16us * 11 = 176 us / 10-bit conversion
    ANSEL = (ANSEL_ADC_FOSC | CELL_ADC_INPUTS); // GPIO0 & GPIO3 are analog inputs
    asm("BANKSEL _GPIO");
#else
    // nothing to do on simulator, except maybe for setting a time constant
#endif
}

///////////////////////////////////////////////////////////////////////
//
// Config bits
//
///////////////////////////////////////////////////////////////////////
//__CONFIG(CP_OFF & WDT_OFF & BOREN_OFF & /*MCLRE_ON*/MCLRE_OFF & PWRTE_OFF & OSC_INTRC_NOCLKOUT & IOSCFS_4MHZ & WRT_OFF);
#pragma config FOSC = INTOSCIO  // Oscillator Selection bits (INTOSCIO oscillator: I/O function on RA4/AN3/T1G/OSC2/CLKOUT, I/O function on RA5/T1CKI/OSC1/CLKIN)
#pragma config WDTE = OFF       // Watchdog Timer Enable bit (WDT disabled and can be enabled by SWDTEN bit of the WDTCON register)
#pragma config PWRTE = OFF      // Power-up Timer Enable bit (PWRT disabled)
#pragma config MCLRE = ON       // MCLR Pin Function Select bit (MCLR pin is MCLR function and weak internal pull-up is enabled)
#pragma config CP = ON          // Code Protection bit (Program memory is code protected)
#pragma config IOSCFS = 4MHZ    // Internal Oscillator Frequency Select (4 MHz)
#pragma config BOREN = OFF      // Brown-out Reset Selection bits (BOR disabled)
#pragma config WRT = OFF        // Flash Program Memory Self Write Enable bits (Write protection off)

unsigned char checkCalibrationFlag() {
    // Calibrate ADC (if CAL_IN pulled low)
    if (getCalibrate() > VCAL_ENTER)
        return 1; // no calib
    return 0; // do calib
}

// reserve memory here, so we can directly write to
// CAL_BASE_ADDR / OTHER_BASE_ADDR location without fear of writing over
// programcode. 16 Bytes is the minimum size of erased data unit
#if defined(__i386__) || defined(_X86_) || defined (__x86_64__) || defined (__arm__)

const unsigned char calArrayNVM[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
const unsigned char others1ArrayNVM[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
const unsigned char others2ArrayNVM[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

#else
const unsigned char calArrayNVM[16] @ CAL_BASE_ADDR;

const unsigned char others1ArrayNVM[16] @ OTHERS1_BASE_ADDR;
const unsigned char others2ArrayNVM[16] @ OTHERS2_BASE_ADDR;
#endif

void progCalibration(unsigned short int *calArray) {
    writeProgramMemory(CAL_BASE_ADDR, calArray);
}

void delayMore() {
    __delay_ms(200);
}

/*
void delayMinutes(UINT8 minutes)
{
    for (UINT8 i = 0; i < minutes*60; i++)
        __delay_ms(1000);
}

void delay5sec()
{
    __delay_ms(5000);
}*/

void blinkCellIdGreenYellowLeds() {
    UINT8 Units = CELL_ID % 10;
    UINT8 Tens = CELL_ID / 10;

    while (1) {
        if (Tens > 0) {
            Tens--;
            GPIO &= OVERCHARGE_ON & BALANCE_OFF;
        } // YELLOW ON
        if (Units > 0) {
            Units--;
            GPIO &= BATT_OK_ON & BALANCE_OFF;
        } // GREEN ON
        delayMore();
        GPIO = ALL_OUTPUTS_OFF; // turn all LEDs OFF
        delayMore();
        if ((Tens == 0) && (Units == 0)) break;
    }
}

void performCalibration() {
    unsigned char cnt = 0;
    unsigned short int calArray[SIZE_OF_WRITING];

#if (SIZE_OF_WRITING != 4)
#error You should initialize the calArray properly !
    //for (unsigned char i=0; i<SIZE_OF_WRITING; i++) calArray[i] = 0x3fff;
#endif
    calArray[0] = 0x3fff;
    calArray[1] = 0x3fff;
    calArray[2] = 0x3fff;
    calArray[3] = 0x3fff;

    progCalibration(&calArray[0]); //clear memory

    while (cnt < CAL_DONE) // if calib not yet performed
    {
        cnt++;
        GPIO &= BATT_OK_ON; // blink BATT_OK LED to indicate Voltage Calibrate working

        calArray[CAL_VBATT_OFFSET] = getBattery(); // get VBATT conversion - absolute calibrate value
        progCalibration(&calArray[0]);
        if (calArray[CAL_VBATT_OFFSET] != readProgramMemory(CAL_VBATT_ADDR)) {
            cnt = 0;
            GPIO = BALANCE_ON; // show red warning
        }
        delayMore();
        GPIO = ALL_OUTPUTS_OFF; // turn all LEDs OFF
        delayMore();
    }

    //calibration was successful
    calArray[CAL_FLAG_OFFSET] = CAL_READY_FLAG;
    progCalibration(&calArray[0]); // write CAL_READY_FLAG and cellID

    while (checkCalibrationFlag() == 0) {
        GPIO &= OVERCHARGE_ON & BATT_OK_ON; // show calibration finished
        delayMore();
        GPIO = ALL_OUTPUTS_OFF; // turn all LEDs OFF
        delayMore();
    }
}

////////////////////////////////////////////////////////////////////////////////
//
// The main loop
//
////////////////////////////////////////////////////////////////////////////////
unsigned short int batteryVoltage_mV;

unsigned short int getProcessedVoltage_mV() {
    return batteryVoltage_mV;
}

signed char batteryTemperature_C;

signed char getProcessedTemperature_C() {
    return batteryTemperature_C;
}

unsigned char isBMScalibrated() {
    return (readProgramMemory(CAL_FLAG_ADDR) == CAL_READY_FLAG);
}

void loadShowCellID() {
    initReport(CELL_ID);
    //delayMore();
    //blinkCellIdGreenYellowLeds();

    GPIO = BALANCE_ON; // show red is working
    delayMore();
    //GPIO    =   ALL_OUTPUTS_OFF;            // turn all LEDs OFF
    //delayMore();
}

void checkCalibration() {
    if (checkCalibrationFlag() == 0)
        performCalibration();
}

void sendInitalMessages() {
    batteryTemperature_C = TTCAL;
    batteryVoltage_mV = (unsigned short int) (VVCAL * 1000);

    GPIO &= BATT_OK_ON; // green led on

    for (UINT8 i = 0; i < 5; i++) {
        registerEvent(CELL_OK);

        delayMore();
        sendMessage();
        delayMore();

        batteryVoltage_mV--;
    }
    GPIO = ALL_OUTPUTS_OFF; // turn all LEDs OFF
}

#define BLINKING_OFF  0
#define BLINKING_SHORT 1
#define BLINKING_LONG 3
#define BLINKING_ON 4

#define BLINKING_MASK 3

#define ALLOWED_DEBOUNCE_LOOPS (5000 / BASIC_TIME_UNIT) // 5 seconds
#define ALLOWED_DEBOUNCE_BALANCE_LOOPS (5000 / BASIC_TIME_UNIT) // 5 seconds

void main(void) {
    unsigned char BlinkingValue = BLINKING_OFF;
    unsigned long int KeepWarningForXseconds = 0;
    unsigned short int debounceLoops = 0;

    unsigned short int debounceBalanceUpLoops = 0;
    unsigned short int debounceBalanceDownLoops = 0;

    unsigned long int sustainedHighCounter = 0;
    unsigned long int sustainedHighWarning = 0;

    long rawBatt, rawTemp;
    int battery;
    int inhibitCellOk = 0;

    hwinit();
    //randInit();
    loadShowCellID();
    sendInitalMessages();

    //while (1)    { testSendByte();  delayBTU(); }
    // if not calibrated, wait for calibration
    while (CAL_READY_FLAG != readProgramMemory(CAL_FLAG_ADDR)) {
        GPIO &= OVERCHARGE_ON; // mark calibration not performed
        checkCalibration();
    }

#if !defined(__i386__) && !defined(_X86_) && !defined (__x86_64__) && !defined(__arm__)
    while (1) // endless loop
#else
    while (!isInterrupted())
#endif
    {
        //if (GPIO & BATT_OK_OFF) GPIO &= BATT_OK_ON;
        //else GPIO |= BATT_OK_OFF;
        //checkCalibration();

        rawBatt = getBattery(); // get a battery conversion

        //rawBatt = 1230UL * 1024UL / 3300UL;
#if USE_VOLTAGE_CALIBRATION
        if (isBMScalibrated())
            battery = rawBatt - (readProgramMemory(CAL_VBATT_ADDR) - CAL_VBATT_SET);
        else
#endif  //#if USE_VOLTAGE_CALIBRATION
        battery = rawBatt;
        batteryVoltage_mV = ((long) (ADC_REF_X100 * 10.0 * ADC_RESOLUTION_CONSTANT)) / (long) battery;

        rawTemp = getTemperature(); // get a Temperature conversion
        //rawTemp = (800UL * 1024UL) / 3300UL;
        batteryTemperature_C = (rawTemp * ADC_REF_X100) / rawBatt - 50;
        // check temperature set points and set flag 

        registerEvent(CELL_OK);
        // check battery set points for outputs

        if (batteryVoltage_mV > VBATT_SHOULD_START_BALANCE) {
            registerEvent(CELL_VCC_GETTING_HIGH);
            if (debounceBalanceUpLoops++ > ALLOWED_DEBOUNCE_BALANCE_LOOPS) {
                GPIO |= BALANCE_ON; // BALANCE (Red) On                
                debounceBalanceUpLoops = 0;
                debounceBalanceDownLoops = 0;
            }
        } else if (batteryVoltage_mV < VBATT_SHOULD_STOP_BALANCE) {
            if (debounceBalanceDownLoops++ > ALLOWED_DEBOUNCE_BALANCE_LOOPS) {
                GPIO &= BALANCE_OFF; // BALANCE (Red) Off
                debounceBalanceUpLoops = 0;
                debounceBalanceDownLoops = 0;
            }
        }

        if (batteryVoltage_mV < VBATT_TOO_LOW) {
            registerEvent(CELL_VCC_TOO_LOW);
            if (debounceLoops++ > ALLOWED_DEBOUNCE_LOOPS) {
                GPIO |= BATT_OK_OFF; // BATT_OK (Green) Off
                registerEvent(CELL_VCC_TOO_LOW);
                debounceLoops = 0;
                KeepWarningForXseconds = KEEP_WARNING_COUNTER_TOP;
                BlinkingValue = BLINKING_SHORT;
                //delayMinutes(1);
                //delay5sec();
            }
        } else if (batteryVoltage_mV > VBATT_TOO_HIGH) {
            //if (debounceLoops++ > ALLOWED_DEBOUNCE_LOOPS)
            {
                GPIO |= BATT_OK_OFF; // BATT_OK (Green) Off

                GPIO &= OVERCHARGE_ON; // OVERCHARGE (Yellow) On
                KeepWarningForXseconds = KEEP_WARNING_COUNTER_TOP;
                BlinkingValue = BLINKING_LONG;

                registerEvent(CELL_VCC_TOO_HIGH);
                //debounceLoops = 0;
                //delay5sec();
            }
        } else if ((batteryVoltage_mV > VBATT_OK_LOW_ON) && (batteryVoltage_mV < VBATT_OK_HIGH_ON)) {
            GPIO &= BATT_OK_ON; // BATT_OK (Green) On
            if (KeepWarningForXseconds == 0)
                GPIO |= OVERCHARGE_OFF; // OVERCHARGE (Yellow) Off

            debounceLoops = 0;
        }

        // Sustained high voltage cutoff: if voltage held >= VBATT_SUSTAINED_HIGH for 2 hours, treat as overcharge
        if (batteryVoltage_mV >= VBATT_SUSTAINED_HIGH) {
            if (sustainedHighCounter < SUSTAINED_HIGH_COUNTER_TOP) {
                sustainedHighCounter++;
            } else {
                GPIO |= BATT_OK_OFF;    // BATT_OK (Green) Off
                sustainedHighWarning = KEEP_WARNING_COUNTER_TOP;
                registerEvent(CELL_VCC_TOO_HIGH);
            }
        } else {
            sustainedHighCounter = 0;
        }

#ifdef USE_TEMPERATURE
        if ((batteryTemperature_C < TEMPERATURE_LOW_CHG_SHOULD_STOP) && (batteryVoltage_mV > VCHG_TRIPPOINT)) {
            GPIO |= BATT_OK_OFF; // BATT_OK (Green) Off
            registerEvent(CELL_TEMPERATURE_TOO_LOW_FOR_CHARGING);
            //delay5sec();
        } else if ((batteryTemperature_C < TEMPERATURE_LOW_DCHG_SHOULD_STOP) && (batteryVoltage_mV < VDCHG_TRIPPOINT)) {
            GPIO |= BATT_OK_OFF; // BATT_OK (Green) Off
            registerEvent(CELL_TEMPERATURE_TOO_LOW_FOR_DISCHARGING);
            //delay5sec();
        } else if ((batteryTemperature_C > TEMPERATURE_HIGH_CHG_SHOULD_STOP) && (batteryVoltage_mV > VCHG_TRIPPOINT)) {
            GPIO |= BATT_OK_OFF; // BATT_OK (Green) Off
            registerEvent(CELL_TEMPERATURE_TOO_LOW_FOR_DISCHARGING);
            //delay5sec();
        } else if ((batteryVoltage_mV > VBATT_OK_LOW_ON) && (batteryVoltage_mV < VBATT_OK_HIGH_ON)) {
            GPIO &= BATT_OK_ON; // BATT_OK (Green) On
            //delay5sec();
        }
#endif

        sendMessageIfTime(GPIO & BATT_OK_OFF);
        if (KeepWarningForXseconds > 0) {
            if ((KeepWarningForXseconds & BLINKING_MASK) < BlinkingValue)
                GPIO &= OVERCHARGE_ON; // OVERCHARGE (Yellow) On
            else
                GPIO |= OVERCHARGE_OFF; // OVERCHARGE (Yellow) Off

            KeepWarningForXseconds--;
        }

        if (sustainedHighWarning > 0) {
            if ((sustainedHighWarning & BLINKING_MASK) < BLINKING_LONG)
                GPIO |= BALANCE_ON;  // BALANCE (Red) On
            else
                GPIO &= BALANCE_OFF; // BALANCE (Red) Off

            sustainedHighWarning--;
        }

        //sendMessage();
    } //while(1)
} //main()
//end - main.c
