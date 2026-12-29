# Reports from real adapters

What `can hwtest` found on real adapters, one file for each test. The table of backends in the
[README](../../README.md#backends) says "tested on" for the adapters whose latest report here
passed. There are none yet.

## Adding one

1. Connect two adapters, or two channels of one, to a cable with a 120 Ω resistor at each end.
   Nothing else may be on it.
2. Run this, with the bitrates that both can do, and `/2M` only for CAN FD:

   ```sh
   can hwtest pcan:PCAN_USBBUS1@500k/2M socketcan:can0@500k/2M --report report.json
   ```

   With `--disruptive`, it also causes errors on the bus.
3. Read the file. It has the date, the operating system, the kinds of the adapters, the versions
   of their firmware and drivers, and the result of each check. Channels, serial numbers and the
   names of the computer and the user are left out.
4. Open a pull request that adds it here as `ADAPTER-ADAPTER-DATE.json`, such as
   `pcan-usb-fd-canable-2027-01-31.json`.

Reports with failures are welcome too: they say what doesn't work.
