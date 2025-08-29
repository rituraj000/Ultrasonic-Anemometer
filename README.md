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

- Wind speed range: 0-25 m/s (estimated)
- Wind direction accuracy: ±5° (estimated)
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

```math
Wind Speed = (c² × ΔT) / (2 × d)
```

Where:

- c = speed of sound in air (~343 m/s at 20°C)
- ΔT = time difference between opposing pulses
- d = distance between transducers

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
