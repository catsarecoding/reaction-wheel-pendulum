# MT6816 encoder note: the HVPP trap

This build uses an MT6816 magnetic encoder over SPI with SimpleFOCDrivers.

The painful failure mode: SPI reads looked like garbage / rail-to-rail values. A hand-written driver and the upstream SimpleFOCDrivers path both produced the same wrong result, which made it look like the sensor was dead or the code was broken.

The actual issue on this build was hardware strapping: `HVPP` was treated like a harmless pin to tie low, but that put the encoder into the wrong output/programming mode for the way the board was trying to use SPI. The SPI pins then did not behave like useful SPI pins.

Practical checklist before blaming the driver:

- Do not copy a random “tie unused pins low” habit onto `HVPP`.
- Check the MT6816 datasheet/reference circuit for the exact output mode you want.
- Verify `CS`, `SCK`, `MISO`, `MOSI`, power, ground, and magnet alignment.
- If two independent drivers return the same impossible readings, suspect mode straps and wiring before rewriting the driver again.
- Before sending a PCB to fab, review encoder mode pins as carefully as power pins.

The current firmware uses:

- `PIN_ENC_CLK = 18`
- `PIN_ENC_MISO = 19`
- `PIN_ENC_MOSI = 23`
- `PIN_ENC_CS = 5`
- `MagneticSensorMT6816` from SimpleFOCDrivers

This note is included because this specific MT6816/HVPP integration mistake is easy to miss and not especially well-covered in public hobby robotics examples.
