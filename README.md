# Solar Battery

## Programming Setup

### Hardware setup

- Raspberry Pi3
- Programmer cable

### Software Setup

- Get a Raspberry Pi 3 setup with a clean image
- Run `sudo apt install pipx`
- Run `pipx install pymcuprog`
- Run `pipx ensurepath`
- Run `sudo ln -s /home/$USER/.local/bin/pymcuprog /usr/local/bin/`
- Disable terminal over UART using `sudo raspi-config`
- At the end of `/boot/firmware/config.txt` add

``` txt
# Disable Bluetooth to free up a UART to program the attiny1616
dtoverlay=disable-bt
dtoverlay=pi3-disable-bt
enable_uart=1
```

- Reboot Raspberry Pi

## Programming

- Power up the board. The programmer doesn't supply power to the attiny so you need to power it up from the main power in.
- Plug in the programmer and run `pymcuprog -d attiny1616 -t uart -u /dev/serial0 ping` to ensure you can connect to the device.
- Run `pymcuprog -d attiny1616 -t uart -u /dev/serial0 erase` Before programming it should get erased.
- Run `pymcuprog -d attiny1616 -t uart -u /dev/serial0 write -f <firmware-file>`
- Run `pymcuprog -d attiny1616 -t uart -u /dev/serial0 write -m fuses -o 0 -l 0x09 0x46 --verify` to set the fuses. Fuses aren't in the firmware file and erase doesn't change them; the chip ships with both of these off.
  - WDTCFG `0x09`: watchdog on from reset (2 s, the same period the firmware uses), so a hang before `setup()` still resets the chip.
  - BODCFG `0x46`: brown-out detector at 2.6 V (enabled while running, sampled while asleep), so the ATtiny is held in reset instead of locking up when its supply drops slowly and recovers.
  - Check with `pymcuprog -d attiny1616 -t uart -u /dev/serial0 read -m fuses`: the first two bytes should be `09 46`.

## TODO

- [ ] Better voltage recovery from low cell/pack voltage. Currently it will turn off and wait until the cells reach a set voltage but we could be a bit smarter about this having different recover voltage set points for charging/stable states.
- [ ] Some way of knowing the version of the PCB. Newer firmware might not support all old versions of the PCB so we need to make sure we know what version of the PCB we are programming. Could have a similar setup to what we have on the thermal camera.
- [ ] When first powered on we can try to figure out how much capacity the cells have and if they are balanced.

## Testing

Basic:

- [x] Initial boot up from no cells, following instructions for putting together camera.
- [x] Charge from range of voltages, 6V to 20V.
- [x] Can charge from solar panel. Can use a solar panel under an incandescent light bulb for some sort of controlled method.

Sleep Mode:

- [x] Starting sleep mode with no power source.
- [x] Starting low power mode while there is a poor power source. Use a 1K resistor in series with a 12V supply to mimic a poor power source
- [x] Battery discharge rate with no power source in sleep mode.
- [x] Battery discharge rate with poor power source in sleep mode.
- [x] Waking up from sleep mode with a good power source.
- [x] Cell balancing in sleep mode and normal mode.

Faults and recovery:

- [x] Disable power out with low cell voltage. Can test by attaching a high load to a battery pack that is at a low charge state
- [x] Recover from low cell voltage.
- [x] Disable charge with high cell voltage. Set `TEST_MAXIMUM_CELL_VOLTAGE` in `bq76920.h` to help test this. Should still be able to discharge but will not charge.
- [x] Recover from high cell voltage.
- [x] Disable with high and low temperature.
- [x] Recover from high and low temperature.
- [x] Hysteresis for low voltage cell recovery.
- [x] Disable with short circuit.
- [x] Recover from short circuit.
- [x] Disable with over current.
- [x] Recover from over current
- [x] Disable from high humidity.

## Set input source

If we disable input source
Remove automatic source detection
Need to enable MPPT

## Protection

This table shows the different states, starting with the default (healthy), and then the different states that we need to add protection for (over/under voltage/temp...) and it shows what type of protection is needed for each state.

| State                 | CHG       | DSG       | Charging Limit (mA)| Balancing|
|---------------        |-----------|-----------|--------------------|-----     |
| Default (healthy)     | ENABLE    | ENABLE    | 2000               | ENABLE   |
| Cell Over Voltage     | DISABLE   |           |                    |          |
| Cell Under Voltage    |           | DISABLE   |                    |          |
| Pack Over Voltage     | DISABLE   |           |                    |          |
| Pack Warm             |           |           | 500                |          |
| Pack Cool             |           |           | 500                |          |
| Pack Too Cold         | DISABLE   | DISABLE   |                    | DISABLE  |
| Pack Too Hot          | DISABLE   | DISABLE   |                    | DISABLE  |

Other states that we will want to test we can protect against and recover from.

- Input over voltage: At some point this will just break the battery but would be good to protect up to around 50V.
- Over current discharge: We have a 4A fuse on the output. This is fine for now but maybe in the future we can find something that we can recover from. Maybe we can monitor the discharge through the BQ25798 and disable the output if current is too high. Will still always want the fuse though.
- Output short: Similar to over current discharge but will need to be handled slightly differently. Might be that the cell protection chips would trigger from from this and save the fuse from blowing though I expect that we need to have something else to protect/recover from this. Could be that we add an extra external circuit that will detect a voltage spike on the  shunt resistor from the BQ25798 and can this disable the DSG MOSFET.

## Minimum turn on charge

If the battery pack has turned off due to under voltage it will wait until it reaches a set voltage so when a camera is powered back on it has at least a minimum amount of energy to turn on for a desired amount of time.
This was added as sometimes a battery would turn on after charging for a tiny bit and the camera would quickly discharge the battery before it could report events/upload recordings.

## Cell Balancing

The cells get monitored and the maximum and minimum voltage are compared and if the difference is found to be above a set amount then the higher voltage cell will be discharged.
We need to add logic to check if we are doing more cell balancing than we should be if the cells are properly balanced and if so report that to the user in some way. This can happen if cells were not properly placed in the battery pack or if cells are mismatched.

## Safety Testing

These are just the tests for testing that the battery acts in a safe manner.
It does not cover tests that the battery will charge properly using MPPT and such.

### Cell Under Voltage Protection (BQ76920)

Put a cell that is below the minimum voltage and check that it can no longer discharge.
This should also stop the cell balancing from triggering on that cell.
Under voltage protection can also get triggered from the BQ29700 but this is not controlled through software.
You can also set the minim voltage to the maximum value by setting TEST_MINIMUM_CELL_VOLTAGE in bq25798.h

### Cell Over Voltage protection (BQ76920)

Cell Over Voltage Protection should protect the cells from getting charged above a specific voltage.
Need to test charging from the MPPT charger (BQ25798) and getting back powered through the battery output.
Over voltage protection can also get triggered from the BQ29700 but this is not controlled through software.
To help testing this you can use TEST_MAXIMUM_CELL_VOLTAGE in bq25798.h

### Pack over voltage protection

Pack over voltage protection should stop the pack from charging.
Both through the power in and through getting back powered through the battery output.

### Pack under voltage protection

Pack under voltage protection should stop the pack from discharging and put the battery in sleep state to reduce quiescent current.

### Temperature protection

We have two temperature sensors with the cells, one connected to the BQ76920 and one connected to the BQ76920.
These need to be checked every so often (1 second at the moment) and then if below or above a set value we need to stop charging.
Improvements can be made here for reducing the charge/discharge before we get to the upper and lower temperature limits (follow the JEITA recommendations)

### BQ29700 UVP, OVP, OCC, OCD, and SCD

TODO: Figure out a method for testing each [BQ29700](https://www.ti.com/lit/ds/symlink/bq2971.pdf)
This will probably require a bed of nails test fixture to be practical.

## Recovery from battery vault/ protection mode

- Cell under voltage protection (BQ76920): Charging is still allowed
