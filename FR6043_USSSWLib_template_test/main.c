/* --COPYRIGHT--,BSD
 * Copyright (C) 2019 Texas Instruments Incorporated - http://www.ti.com/
 *
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the
 * distribution.
 *
 * Neither the name of Texas Instruments Incorporated nor the names of
 * its contributors may be used to endorse or promote products derived
 * from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * --/COPYRIGHT--*/
#include "main.h"
#include <math.h>
#include <msp430.h>
#include <string.h>

// Define M_PI if not already defined
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// ============================================================================
// Global Variables
// ============================================================================

USS_Algorithms_Results AlgorithmsResults;

static void check_code(USS_message_code Code, USS_message_code ExpectedCode);
static void handle_pll_unlock_event(void);
static void disable_application_interrupts(void);
static void enable_application_interrupts(void);

// Wind measurement function declarations
float MeanWindSpeedNS(void);
float MeanWindSpeedEW(void);

#if APPLICATION_ENABLE_UART_DEBUG
// UART helper functions
static void uart_tx_byte(char String);
static void uart_tx_hex_byte(uint8_t Data);
static uint8_t nibble_to_hex(uint8_t Nibble);
static void uart_tx_uss_result(uint8_t Delimiter, float *Data);

// Wind processing helpers
static float calculate_wind_direction(float NSSpeed, float EWSpeed);
static float calculate_wind_magnitude(float NSSpeed, float EWSpeed);
static void get_wind_direction_string(float Degrees, char *DirectionStr);

// Transducer switching helpers
static void set_bit(void);
static void switch_to_ns_sensors(void);
static void switch_to_ew_sensors(void);

// Wind speed calculation
static float get_wind_ew(uint8_t Delimiter, float *Data);
static float get_wind_ns(uint8_t Delimiter, float *Data);
#endif

// ============================================================================
// Wind Data Globals
// ============================================================================

float WindSpeedNS = 0;
float WindSpeedEW = 0;
static float WindSpeedEWOld = 0;
static float WindSpeedNSOld = 0;
int CountNS = 0;
int CountEW = 0;
int Samples = 20;   // Number of samples for averaging
int SpikeCount = 0; // Counter for filtering sudden spikes
float FinalWS;      // Running sum of wind speeds
float AvgWindSpeed; // Final averaged wind speed
// Wind direction variables
float WindDirectionDegrees = 0;
float WindMagnitude = 0;
float WindDirectionNS = 0;
float WindDirectionEW = 0;
bool BothMeasurementsReady = false;

float l;
float dta;
float sqdta;
float sqroot;
float x;

// ============================================================================
// Main Program
// ============================================================================

int main(void)
{
  WDTCTL = WDTPW | WDTHOLD; // Stop watchdog timer

  // (Initialization of USS algorithms and PLL verification omitted for
  // brevity…)

#if (APPLICATION_ENABLE_CHANNEL_SWAP == true)
  uint16_t AppSwapInterval = APPLICATION_CHANNEL_SWAP_INTERVAL;
#endif

#if (APPLICATION_ENABLE_ABSTOF_DTOF_OFFSET_CALIBRATION == true)
  USS_dTof_absTof_offset_results AbstoFDtofTestResults;
  USS_dTof_absTof_offset_test_config AbstoFDtofTestConfig = {
      .numOfTestIterations = APPLICATION_ABSTOF_DTOF_OFFSET_UPDATE_INTERVAL,
      .isUseLPMCapture = APPLICATION_ABSTOF_DTOF_OFFSET_LPM_CAPTURE,
      .isCalculateUpsAbsTofOffset =
          APPLICATION_ABSTOF_DTOF_OFFSET_CALC_UPS_ABSTOF,
      .isCalculateDnsAbsTofOffset =
          APPLICATION_ABSTOF_DTOF_OFFSET_CALC_DNS_ABSTOF,
      .isCalculateDToFOffset = APPLICATION_ABSTOF_DTOF_OFFSET_CALC_DTOF,
  };
#endif

  volatile USS_message_code Code;
  USS_Algorithms_Results AlgResults;
  USS_calibration_hspll_results TestResults;

  // Register PLL unlock event
  USS_registerHSPLLInterruptCallback(USS_HSPLL_Interrupt_PLLUNLOCK,
                                     &handle_pll_unlock_event);

  Code = USS_configureUltrasonicMeasurement(&gUssSWConfig);
  check_code(Code, USS_message_code_no_error);

#if ((USS_ALG_ABS_TOF_COMPUTATION_MODE ==            \
      USS_ALG_ABS_TOF_COMPUTATION_MODE_LOBE_WIDE) || \
     (USS_ALG_ABS_TOF_COMPUTATION_MODE ==            \
      USS_ALG_ABS_TOF_COMPUTATION_MODE_HILBERT_WIDE))
  // Reference binary pattern are only needed by
  // USS_Alg_AbsToF_Calculation_Option_lobeWide and
  // USS_Alg_AbsToF_Calculation_Option_hilbertWide AbsToF computation options
  if ((USS_Alg_AbsToF_Calculation_Option_lobeWide ==
       gUssSWConfig.algorithmsConfig->absToFOption) ||
      (USS_Alg_AbsToF_Calculation_Option_hilbertWide ==
       gUssSWConfig.algorithmsConfig->absToFOption))
  {
#if defined(_MSP430_HAS_SAPH_A_)
    if (USS_measurement_pulse_generation_mode_multi_tone ==
        gUssSWConfig.measurementConfig->pulseConfig->pulseGenMode)
    {
      Code = USS_generateMultiToneBinaryPattern(&gUssSWConfig);
      check_code(Code, USS_message_code_no_error);
    }
#endif
    if (USS_measurement_pulse_generation_mode_multi_tone !=
        gUssSWConfig.measurementConfig->pulseConfig->pulseGenMode)
    {
      Code = USS_generateMonoDualToneBinaryPattern(&gUssSWConfig);
      check_code(Code, USS_message_code_no_error);
    }
  }

#if (APPLICATION_ENABLE_BINARY_PATTERN_SIZE_SCALING == true)
  gUssSWConfig.algorithmsConfig->binaryPatternLength =
      (gUssSWConfig.captureConfig->sampleSize /
       APPLICATION_BINARY_PATTERN_SCALE_FACTOR);
#endif

#endif

  // Application must ensure no application level interrupts occur while
  // verifying HSPLL Frequency
  disable_application_interrupts();

  Code = USS_verifyHSPLLFrequency(&gUssSWConfig, &TestResults);

  // Application can re-enable interrupts after HSPLL verification
  enable_application_interrupts();

  check_code(Code, USS_message_code_no_error);

  gUssSWConfig.algorithmsConfig->clockRelativeError = _IQ27div(
      (int32_t)(TestResults.actualTestCount - TestResults.expectedResult),
      TestResults.expectedResult);

  Code = USS_initAlgorithms(&gUssSWConfig);
  check_code(Code, USS_message_code_no_error);

#if (APPLICATION_ENABLE_SIGNAL_GAIN_CALIBRATION == true)
  Code = USS_calibrateSignalGain(&gUssSWConfig);
  check_code(Code, USS_message_code_Signal_Gain_Calibration_successful);
#endif

#if (APPLICATION_ENABLE_ABSTOF_DTOF_OFFSET_CALIBRATION == true)
  Code = USS_calculateOffsets(&gUssSWConfig, &AbstoFDtofTestResults,
                              &AbstoFDtofTestConfig);
  check_code(Code, USS_message_code_no_error);

  Code = USS_updateAdditionalCaptureDelay(
      &gUssSWConfig, ((AbstoFDtofTestResults.upsAbsToFOffset +
                       AbstoFDtofTestResults.dnsAbsToFOffset) /
                      2.0f) -
                         APPLICATION_ABSTOF_REFERENCE);
  check_code(Code, USS_message_code_no_error);

  Code = USS_updateDtoFOffset(&gUssSWConfig,
                              (-1.0f * AbstoFDtofTestResults.dToFOffset));
  check_code(Code, USS_message_code_no_error);

#endif

  // Set the background timer period to 1 second
  USS_configAppTimerPeriod(&gUssSWConfig,
                           gUssSWConfig.systemConfig->measurementPeriod);
  bool SwitchBWTransducers;
  SwitchBWTransducers = 1;
  bool SwitchToEW, SwitchToNS = false;

  set_bit(); // Setup GPIO for transducer switching
  while (1)
  {

    // --- Alternate between NS and EW transducers ---
    // Capture ultrasonic measurement for NS or EW,
    // then compute wind components.

#if (APPLICATION_ENABLE_CHANNEL_SWAP == true)
    if (AppSwapInterval == 0)
    {
      Code = USS_swapCaptureChannels(&gUssSWConfig);
      Code = USS_swapAlgorithmsCaptureBuffers(&gUssSWConfig);

      AppSwapInterval = APPLICATION_CHANNEL_SWAP_INTERVAL;
    }
    else
    {
      AppSwapInterval--;
    }
#endif

#if APPLICATION_ENABLE_UART_DEBUG
    if (SwitchBWTransducers)
    {

      switch_to_ns_sensors();
      Code = USS_startLowPowerUltrasonicCapture(&gUssSWConfig);
      check_code(Code, USS_message_code_no_error);

      Code = USS_runAlgorithms(&gUssSWConfig, &AlgResults);
      check_code(Code, USS_message_code_valid_results);

      get_wind_ns(WindSpeedns, &AlgResults.deltaTOF);
      SwitchToNS = true;
      SwitchBWTransducers = 0;

      // Check if we have both measurements to calculate direction
      if (SwitchToEW)
      {
        BothMeasurementsReady = true;
      }
    }

    else
    {
      switch_to_ew_sensors();
      Code = USS_startLowPowerUltrasonicCapture(&gUssSWConfig);
      check_code(Code, USS_message_code_no_error);

      Code = USS_runAlgorithms(&gUssSWConfig, &AlgResults);
      check_code(Code, USS_message_code_valid_results);
      get_wind_ew(WindSpeedew, &AlgResults.deltaTOF);

      SwitchToEW = true;
      SwitchBWTransducers = 1;

      // Check if we have both measurements to calculate direction
      if (SwitchToNS)
      {
        BothMeasurementsReady = true;
      }
    }

    // Calculate and send complete wind data when both measurements are
    // available
    // --- Compute Wind Direction & Magnitude ---

    if (BothMeasurementsReady)
    {
      WindDirectionDegrees =
          calculate_wind_direction(WindDirectionNS, WindDirectionEW);
      WindMagnitude = calculate_wind_magnitude(WindSpeedNS, WindSpeedEW);
      BothMeasurementsReady = false; // Reset flag
    }

#endif
    // --- Average Wind Samples ---
    if (SpikeCount < Samples)
    {
      FinalWS = FinalWS + WindMagnitude;
      SpikeCount++;
    }
    else if (SpikeCount == Samples)
    {
      AvgWindSpeed = FinalWS / Samples;
      // Direction-based correction factor (~1%)
      if (WindDirectionDegrees >= 22.5 && WindDirectionDegrees < 67.5)
      {
        AvgWindSpeed = AvgWindSpeed - AvgWindSpeed * 0.085;
      }
      else if (WindDirectionDegrees >= 112.5 &&
               WindDirectionDegrees < 157.5)
      {
        AvgWindSpeed = AvgWindSpeed - AvgWindSpeed * 0.085;
      }
      else if (WindDirectionDegrees >= 202.5 &&
               WindDirectionDegrees < 247.5)
      {
        AvgWindSpeed = AvgWindSpeed - AvgWindSpeed * 0.085;
      }
      else if (WindDirectionDegrees >= 292.5 &&
               WindDirectionDegrees < 337.5)
      {
        AvgWindSpeed = AvgWindSpeed - AvgWindSpeed * 0.085;
      }
      // Send result via UART
      send_avg_wind_data();

      FinalWS = 0;
      SpikeCount = 0;
      
    }
    // Wait for timer to elapse
    USS_waitForAppTimerElapse(&gUssSWConfig,
                              USS_low_power_mode_option_low_power_mode_3);
  }
}

// ============================================================================
// UART & Wind Calculation Helper Functions
// ============================================================================

#if APPLICATION_ENABLE_UART_DEBUG

// Sends a single byte via UART
void uart_tx_byte(char String)
{
  while (!(UCA1IFG & UCTXIFG))
    ;
  UCA1TXBUF = String;
}

// Converts and sends a byte as two hex characters via UART
void uart_tx_hex_byte(uint8_t Data)
{
  uart_tx_byte(nibble_to_hex(Data >> 4));
  uart_tx_byte(nibble_to_hex(Data & 0x0F));
}

// Converts nibble (0–15) to ASCII hex character
uint8_t nibble_to_hex(uint8_t Nibble)
{
  uint8_t Ret = Nibble;
  if (Nibble < 10)
  {
    Ret += '0';
  }
  else
  {
    Ret += 'A' - 10;
  }

  return (Ret);
}

void set_bit(void) { P2DIR |= BIT6; }

// Switch to NS transducer pair

void switch_to_ns_sensors(void)
{
  // Set P2.6 high for NS measurement
  P2OUT |= BIT6;
  __delay_cycles(16000); // 1ms at 16MHz, only here for switching
}
// Switch to EW transducer pair
void switch_to_ew_sensors(void)
{
  // Set P2.6 low for EW measurement
  P2OUT &= ~(BIT6);
  __delay_cycles(16000); // 1ms at 16MHz, only here for switching
}

// Compute EW wind speed (with spike filtering)
float get_wind_ew(uint8_t Delimiter, float *Data)
{
  float TransducerDistance =
      0.1f;                    // Distance between transducers in meters (10 cm)
  float SpeedOfSound = 343.0f; // Speed of sound in m/s (approx. at 20°C)
  // Calculate wind speed: v_w = (c^2 * Delta_t) / (2 * d)

  if (SpeedOfSound * (*Data) < 0.005)
  {
    WindSpeedEW = ((SpeedOfSound * SpeedOfSound * (*Data)) / (2 * TransducerDistance)) * 1.65;
  }
  else
  {
    uart_tx_byte('T');
    uart_tx_byte('R');
    uart_tx_byte('U');
    uart_tx_byte('E');

    dta = TransducerDistance / (*Data);
    sqdta = dta * dta;
    WindSpeedEW = (sqrtf((SpeedOfSound * SpeedOfSound) + sqdta) - (TransducerDistance / (*Data))) * 1.65;
  }

  WindDirectionEW =
      (SpeedOfSound * SpeedOfSound * (*Data)) / (2 * TransducerDistance);

  if ((WindSpeedEW - WindSpeedEWOld >= 2 ||
       WindSpeedEW - WindSpeedEWOld <= -2) &&
      CountEW < 4)
  {
    WindSpeedEW = WindSpeedEWOld;
    CountEW++;
  }
  else
  {
    WindSpeedEWOld = WindSpeedEW;
    CountEW = 0;
  }

  return WindSpeedEW;
}

// Compute NS wind speed (with spike filtering)
float get_wind_ns(uint8_t Delimiter, float *Data)
{
  float TransducerDistance =
      0.1f;                    // Distance between transducers in meters (6 cm)
  float SpeedOfSound = 343.0f; // Speed of sound in m/s (approx. at 20°C

  if (SpeedOfSound * (*Data) < 0.005)
  {
    WindSpeedNS = ((SpeedOfSound * SpeedOfSound * (*Data)) / (2 * TransducerDistance)) * 1.65;
  }
  else
  {
    uart_tx_byte('T');
    uart_tx_byte('R');
    uart_tx_byte('U');
    uart_tx_byte('E');
    dta = TransducerDistance / (*Data);
    sqdta = dta * dta;
    WindSpeedNS = (sqrtf((SpeedOfSound * SpeedOfSound) + sqdta) - (TransducerDistance / (*Data))) * 1.65;
  }

  WindDirectionNS =
      (SpeedOfSound * SpeedOfSound * (*Data)) / (2 * TransducerDistance);

  if ((WindSpeedNS - WindSpeedNSOld >= 2 ||
       WindSpeedNS - WindSpeedNSOld <= -2) &&
      CountNS < 4)
  {
    WindSpeedNS = WindSpeedNSOld;
    CountNS++;
  }
  else
  {
    WindSpeedNSOld = WindSpeedNS;
    CountNS = 0;
  }

  return WindSpeedNS;
}

// Calculate wind direction (degrees, 0°=North, clockwise positive)
float calculate_wind_direction(float NSSpeed, float EWSpeed)
{
  float AngleRad, AngleDeg;

  // Handle case where both speeds are zero
  if (NSSpeed == 0 && EWSpeed == 0)
  {
    return 0; // No wind direction
  }

  // Calculate angle using atan2 (handles all quadrants correctly)
  // atan2(y, x) where y = NS component, x = EW component
  AngleRad = atan2(NSSpeed, EWSpeed);

  // Convert radians to degrees
  AngleDeg = AngleRad * (180.0f / M_PI);

  // Convert to meteorological convention (0° = North, clockwise positive)
  // Adjust for sensor orientation: East-West wind should show WEST when
  // positive EW value
  AngleDeg = AngleDeg + 90.0f;

  // Ensure angle is in 0-360° range
  if (AngleDeg < 0)
  {
    AngleDeg += 360.0f;
  }
  else if (AngleDeg >= 360.0f)
  {
    AngleDeg -= 360.0f;
  }

  return AngleDeg;
}

// Calculate wind magnitude (speed, m/s)
float calculate_wind_magnitude(float NSSpeed, float EWSpeed)
{
  return sqrt((NSSpeed * NSSpeed) + (EWSpeed * EWSpeed));
}

// Send formatted wind speed + direction result over UART
void send_avg_wind_data(void)
{
  char Buffer[32];
  int IntegerPart;
  int FractionalPart;
  int BufferIndex = 0;
  int decimal_index, frac_index;

  // Send Wind Speed (Magnitude)
  // Print only rounded 2-digit wind speed
  uart_tx_byte('W');
  uart_tx_byte('S');
  uart_tx_byte(',');
  IntegerPart = (int)AvgWindSpeed;
  int frac_raw = (int)((AvgWindSpeed - IntegerPart) * 1000); // 3 decimal places
  int frac2 = frac_raw / 10;                                 // first two digits
  int frac3 = frac_raw % 10;                                 // third digit
  // Round up if third digit >= 5
  if (frac3 >= 5)
  {
    frac2++;
    if (frac2 == 100)
    {
      IntegerPart++;
      frac2 = 0;
    }
  }
  BufferIndex = 0;
  if (IntegerPart == 0)
    Buffer[BufferIndex++] = '0';
  else
  {
    char IntPartDigits[10];
    decimal_index = 0;
    int tempInt = IntegerPart;
    while (tempInt > 0)
    {
      IntPartDigits[decimal_index++] = (tempInt % 10) + '0';
      tempInt /= 10;
    }
    while (decimal_index > 0)
    {
      Buffer[BufferIndex++] = IntPartDigits[--decimal_index];
    }
  }
  Buffer[BufferIndex++] = '.';
  Buffer[BufferIndex++] = (frac2 / 10) + '0';
  Buffer[BufferIndex++] = (frac2 % 10) + '0';
  // Send rounded wind speed string
  for (decimal_index = 0; decimal_index < BufferIndex; decimal_index++)
    uart_tx_byte(Buffer[decimal_index]);

  uart_tx_byte(' ,');
  // Send Wind Direction
  uart_tx_byte('W');
  uart_tx_byte('D');
  uart_tx_byte(',');

  IntegerPart = (int)WindDirectionDegrees;
  FractionalPart =
      (int)((WindDirectionDegrees - IntegerPart) * 10); // 1 decimal place

  BufferIndex = 0;
  if (IntegerPart == 0)
  {
    Buffer[BufferIndex++] = '0';
  }
  else
  {
    char IntPartDigits[10];
    decimal_index = 0;
    while (IntegerPart > 0)
    {
      IntPartDigits[decimal_index++] = (IntegerPart % 10) + '0';
      IntegerPart /= 10;
    }
    while (decimal_index > 0)
    {
      Buffer[BufferIndex++] = IntPartDigits[--decimal_index];
    }
  }

  Buffer[BufferIndex++] = '.';
  Buffer[BufferIndex++] = FractionalPart + '0';

  for (decimal_index = 0; decimal_index < BufferIndex; decimal_index++)
  {
    uart_tx_byte(Buffer[decimal_index]);
  }

  uart_tx_byte('\n');
  uart_tx_byte('\r');
}
#endif

// ============================================================================
// PLL Event Handling
// ============================================================================

void handle_pll_unlock_event(void)
{
  // If USS PLL unlock event is detected rest USS Module and reconfigure
  // measurement
  USS_resetUSSModule(&gUssSWConfig, true);
}

// This is a place holder for the application to disable interrupts which might
// be triggered during HSPLL verification
void disable_application_interrupts(void) {}

// This is a place holder for the application to enable interrupts once
// HSPLL verification has completed
void enable_application_interrupts(void) {}

void check_code(USS_message_code Code, USS_message_code ExpectedCode)
{
  if (Code != ExpectedCode)
  {
    // Trap code
    while (1)
      ;
  }
}