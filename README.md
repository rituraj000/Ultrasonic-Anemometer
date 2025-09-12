# Ultrasonic Anemometer Project

## Project Overview

This project implements an ultrasonic anemometer using the MSP430FR6043 microcontroller with Texas Instruments' Ultrasonic Sensing Solution. The anemometer measures wind speed and direction using the time-of-flight differential method between ultrasonic pulses in orthogonal axes.

## Hardware Requirements

- MSP430FR6043 development board
- Four ultrasonic transducers arranged in North-South and East-West configurations
- External circuitry for transducer switching
- Power supply (3.3V)
- Optional: Serial interface for data output

## Key Features

- Bi-directional wind speed measurement in North-South and East-West axes
- Full 360° wind direction calculation
- Adaptive signal processing using TI's USS software library
- Spike filtering and measurement averaging for reliable readings
- Low-power operation with configurable sampling rates
- Temperature compensation for speed of sound variations
- Direction-based correction factor for improved accuracy

## Technical Specifications

- Wind speed range: 0-60 m/s (estimated)
- Wind direction accuracy: ±1° (estimated)
- Sample rate: Configurable (default ~10Hz)
- Operating temperature: -20°C to +70°C (limited by transducer specifications)
- Measurement principle: Ultrasonic time-of-flight differential

## Software Architecture

The software is built on Texas Instruments' Ultrasonic Sensing Software Library and consists of several key components:

1. **Main Control Logic**: Handles sensor sequencing, measurement scheduling, and power management
2. **USS Library Integration**: Configures and utilizes TI's ultrasonic sensing algorithms
3. **Transducer Switching**: Controls multiplexing between NS and EW transducer pairs
4. **Wind Calculations**: Processes differential time-of-flight measurements into wind vector components
5. **Data Processing**: Implements filtering, averaging and directional corrections
6. **Communication**: Outputs formatted wind data via UART

## Operation Principle

The ultrasonic anemometer operates on the principle that sound waves travel faster downwind and slower upwind. By measuring the time difference between ultrasonic pulses traveling in opposite directions, the wind component along each axis can be calculated.

The system alternates between measuring North-South and East-West components, then combines these vectors to determine both wind speed magnitude and direction. The formula used is:

**Formula of calculating wind speed using ΔTOF:**

When Velocity of Wind is less then 10m/s then the formula is using to calculate wind speed : 
```math
WindSpeed = ((SpeedOfSound)² * Δt) / (2 * TransducerDistance)
```
When Velocity of Wind is More then 10m/s then the formula is using to calculate wind speed : 


```math
WindSpeed = sqrt((SpeedOfSound)²+ (TransducerDistance/Δt)²) - (TransducerDistance/Δt)
```

Once the components along both axes are calculated, the total wind speed is computed using the Pythagorean theorem as follows:
```math
Total Wind Speed= sqrt((NSSpeed)²+(EWSpeed)²)
```

**Formula of calculating wind direction:**

After determining the North-South (NSSpeed) and East-West (EWSpeed) wind components, the wind direction is calculated using the following steps:
```math
Calculate the Angle:  Angle = arctan(NSSpeed,EWSpeed​)
```

```math
Convert to Degrees: Degree = angle × (180/π)
```
Adjust to Meteorological Convention: To align with this standard, add 90° to the computed angle to rotate the coordinate system appropriately.
```math
 Degree = Degree + 90
 ```
Normalize to 0–360° Range: If the resulting angle is negative, add 360°.
 If the resulting angle is 360° or more, subtract 360°.
This ensures that the final wind direction is always within the range of 0° to 360°.
```math
If angle < 0, then angle = angle + 360.
```


Where:

- ΔT = time difference between opposing pulses


## Configuration

The system can be configured through the USS_userConfig.h file, which provides options for:

- Pulse generation parameters (Single, Dual, or Multi-tone)
- Sampling rate and timing
- Signal processing algorithms
- Filtering options
- Communication settings

## Transducer Switching Mechanism

The system uses GPIO pin PJ1 to switch between:

- North-South transducer pair (PJ1 high)
- East-West transducer pair (PJ1 low)

This multiplexing approach allows four transducers to be controlled with minimal additional circuitry.

## Signal Processing

The system employs several signal processing techniques:

- Spike filtering to reject anomalous readings
- Moving average of multiple samples
- Direction-based correction factor for optimizing accuracy at different wind angles
- Hilbert transform for time-of-flight detection

## Usage

1. Power on the device
2. Allow for initial calibration sequence
3. The system will begin continuous measurements, alternating between NS and EW axes
4. Wind speed and direction data is available via the UART interface
   - Format: "WS,xx.xx ,WD,yyy.y" (speed in m/s, direction in degrees)

## Further Development

Potential enhancements for this project include:

- WiFi/BLE connectivity for wireless data transmission
- Enhanced temperature compensation
- Precipitation detection capability
- Integration with weather station networks
- Solar power options for remote deployment

## License

This project uses Texas Instruments' USS Software Library which has its own licensing terms as specified in the source code files.
