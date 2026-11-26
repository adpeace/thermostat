# Danfoss Thermostat Emulation

The Arduino sketch provided here programs an RF69 receiver to transmit, and
receive and decode, RF packets to/from Danfoss RF thermostats similar to the
TP7000.

The sketch by default uses a baud-rate of 57600bps.  The interface is simple:
for each received RF packet a line will be printed like `RECV TTTT CMD` where
`TTTT` is the thermostat ID and `CMD` is either `ON`, `OFF`, or `LEARN`.

You can transmit packets by sending `CTTTT\n`, where `C` is `O` for On, `X` for
Off, or `L` for Learn, and `TTTT` is the thermostat ID.

See https://andyhacks.com for more info.

## Flashing
I run this sketch on a [JeeLink
v3c](https://www.digitalsmarties.net/products/jeelink).

It is a plain Arduino sketch, so you can build and upload it with any Arduino
toolchain. These steps use
[`arduino-cli`](https://arduino.github.io/arduino-cli/), on the Pi or on another
computer.

Plug the JeeLink in and find its stable device path. Use this path from now
on, rather than `/dev/ttyUSB0`, which can change between boots:

```bash
ls -l /dev/serial/by-id/
```

Install `arduino-cli` (see its
[installation instructions](https://arduino.github.io/arduino-cli/latest/installation/);
its install script needs the target directory to exist) and the AVR board
support:

```bash
mkdir -p ~/bin
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/bin sh
export PATH="$HOME/bin:$PATH"
arduino-cli core update-index
arduino-cli core install arduino:avr
```

Then build the firmware and upload it, using your device path:

```bash
git clone https://github.com/adpeace/thermostat.git
arduino-cli compile --fqbn arduino:avr:uno thermostat
arduino-cli upload --fqbn arduino:avr:uno \
  --port /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_XXXXXXXX-if00-port0 thermostat
```

Alternatively, build a `.hex` file and upload it with `avrdude` directly
(`sudo apt install avrdude`), for example from the Pi:

```bash
arduino-cli compile --fqbn arduino:avr:uno --output-dir build thermostat
avrdude -p atmega328p -c arduino -b 115200 \
  -P /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_XXXXXXXX-if00-port0 \
  -U flash:w:build/thermostat.ino.hex:i
```

Nothing else may have the serial port open while you upload. If BoilerIO is
already running, stop the Danfoss bridge first with `docker compose stop danfoss-bridge`.

### Validation

You'll need to use `picocom` for serial consoles and the Mosquitto command-line clients for MQTT:

```bash
sudo apt install picocom mosquitto-clients
```

Serial devices belong to the `dialout` group. Raspberry Pi OS adds the default
user to it; on other systems, run `sudo usermod -aG dialout $USER` and log out
and back in, or `picocom` fails with `Permission denied`.

Open a serial console at 57600 baud:

```bash
picocom -b 57600 /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_XXXXXXXX-if00-port0
```

When the device resets, it prints:

```text
Danfoss thermostat transceiver
```

If your existing thermostat is nearby, you will also see its transmissions as
lines like `RECV 0x1234 ON`. Note its ID: it is useful for comparison, but
BoilerIO will use an ID of its own. Exit picocom with Ctrl-A Ctrl-X.

## Example serial output

```
Danfoss thermostat transceiver
RECV 0x77B4 OFF
RECV 0x77B4 OFF
RECV 0x77B4 OFF
ISSUE 0x77B4 ON
RECV 0x77B4 OFF
RECV 0x53C0 OFF
RECV 0x53C0 OFF
RECV 0x77B4 OFF
RECV 0x77B4 OFF
RECV 0x53C0 OFF
RECV 0x77B4 OFF
RECV 0x53C0 OFF
RECV 0x77B4 OFF
```

