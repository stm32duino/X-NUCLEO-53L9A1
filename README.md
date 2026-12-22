# X-NUCLEO-53L9A1

Arduino library to support the X-NUCLEO-53L9A1 based on VL53L9CX High-Performance 2.3K-Zone 3D All-in-One LiDAR dToF Sensor.

This sensor uses I2C or I3C to communicate. An I2C or I3C instance is required to access the sensor.
The APIs provide the raw distance, amplitude and ambient maps of the sensor in polling mode. They are described in the [VL53L9CX library](https://github.com/stm32duino/VL53L9CX).

## Board configuration

Before stacking the X-NUCLEO-53L9A1 on the Nucleo board, check the following settings:

* J1 (EXT IOVDD) on 3V3, to match the I/O level of a 3.3 V Nucleo board.
* J6 (SENSOR IOVDD) on 1V8.
* J2, J3, J4 and J5 closed, to supply the sensor.
* SW1 (OSC) on INT, to use the 12 MHz oscillator of the expansion board.

The examples reset the sensor through its XSHUT signal, on D1. On some boards, such as the NUCLEO-L476RG, D1 is also the TX pin of `Serial`: set `VL53L9_XSHUT_PIN` to `-1` at the top of the sketch, otherwise nothing is printed. The sensor is then no longer reset by the sketch: after a reset of the Nucleo board alone, press SW2 on the expansion board to reset the sensor, then reset the Nucleo board again.

## Examples

There are 2 examples with the X-NUCLEO-53L9A1 library. Both read the raw distance of each pixel, in mm, and print the distance map as ASCII art.

* X_NUCLEO_53L9A1_HelloWorld_I2C: This example code is to show how to get the distance map of the VL53L9CX sensor in polling mode using I2C communication.

* X_NUCLEO_53L9A1_HelloWorld_I3C: This example code is to show how to get the distance map of the VL53L9CX sensor in polling mode using I3C communication, assigning a dynamic address with SETDASA. It requires a Nucleo board with an I3C peripheral on D14/D15, such as the NUCLEO-H563ZI.

The default resolution (binning 2) needs a buffer of about 15 Kbytes. On boards with little RAM, use a higher `VL53L9_BINNING` at the top of the sketch.

## Data post-processing

The data returned by the library are raw data: they are not post-processed. The depth points are radial distances and are not filtered by any algorithm, so incorrect pixels may still be present in the output. The examples only apply a basic validity check when printing the map, leaving the invalid pixels blank.

ST provides a middleware library for the post-processing of the VL53L9CX data in the [STSW-IMG054](https://www.st.com/en/embedded-software/stsw-img054.html) software package. It is not included in this library.

For more information on this post-processing library, a tuning guide is available in the technical note [VL53L9CX postprocessing pipeline](https://www.st.com/resource/en/technical_note/tn1641-vl53l9cx-postprocessing-pipeline-stmicroelectronics.pdf) (TN1641).

## Serial terminal settings

The map is redrawn in place with ANSI escape codes. Use a serial terminal such as Tera Term, configured as follows:

* Speed: 921600 baud
* Data: 8 bits, no parity, 1 stop bit
* New-line, Receive: CR

The Arduino IDE Serial Monitor does not support ANSI escape codes. To use it, set `VL53L9_ANSI_TERMINAL` to `0` at the top of the sketch to get a plain scrolling output.

## Dependencies

This package requires the following Arduino library:

* STM32duino VL53L9CX: https://github.com/stm32duino/VL53L9CX

## Documentation

You can find the source files at
https://github.com/stm32duino/X-NUCLEO-53L9A1

The X-NUCLEO-53L9A1 user manual (UM3657) is available at
https://www.st.com/resource/en/user_manual/um3657-getting-started-with-the-xnucleo53l9a1-timeofflight-expansion-board-based-on-the-vl53l9cx-for-stm32-nucleo-stmicroelectronics.pdf

The VL53L9CX datasheet is available at
https://www.st.com/resource/en/datasheet/vl53l9cx.pdf
