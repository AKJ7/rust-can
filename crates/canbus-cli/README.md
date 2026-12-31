# rust-can-cli

`can`: python-can's command-line tools as one program, for every adapter that `rust-can`
supports. It needs no Python.

```sh
can detect                                         # which channels are there?
can check                                          # which interfaces work here?
can logger -i socketcan -c can0 -f drive.blf       # record until Ctrl+C
can logger -i socketcan -c can0                    # print
can player -i pcan -c PCAN_USBBUS1 drive.blf       # replay with the recorded times
can viewer -i kvaser -c 0 -b 500k                  # a live table
can bridge -i socketcan -c can0 --to -i virtual -c test
can send -i socketcan -c can0 123#DEADBEEF
can logconvert in.trc out.blf
can logconvert in.blf out.csv --database car.dbc   # a row for each value
can decode car.dbc drive.blf                       # what the messages mean
can decode car.dbc -i socketcan -c can0 --only EngineData.EngineSpeed
can obd -i elm327 -c /dev/ttyUSB0                  # a car's fault codes, values and tests
can viewer -i pcan -c PCAN_USBBUS1 --decode uds    # what messages mean in a protocol
can logconvert in.blf out.csv --decode j1939       # a row for each message
can hwtest pcan:PCAN_USBBUS1@500k socketcan:can0@500k --report report.json
can completions bash > /etc/bash_completion.d/can
```

- **The bus** is chosen with python-can's options (`-i`, `-c`, `-b`, `--fd`,
  `--data-bitrate`, `--filter 100:7FF`, `--bus-kwargs name=value`), its environment
  variables and its configuration files, of which `--config` picks a section.
- **Several values** can follow `--filter`, `--timing` and `--bus-kwargs`. Put `--` before
  what comes after them: `can send -i slcan -c COM5 -o rtscts=true -- 123#01`.
- **`can detect`** prints the options that open each channel. A can-server has to be named:
  `--server raspberrypi`. Name interfaces to see why one finds nothing, and add `--json` for
  other programs. Vendors' libraries are loaded in processes of their own, so one that
  crashes does no harm.
- **Log files** have the format that their extension says: `.blf`, `.asc`, `.log`
  (candump), `.trc`, `.csv`, `.mf4`, `.db` (SQLite), `.pcap`, `.pcapng` (Wireshark) or `.txt`. The text
  formats can be compressed with `.gz`. `--trc-version` picks the version of TRC files.
- **`can logger`** starts a new file by size (`--file-size`) or time (`--file-time`). With
  `--trigger 7E8`, it only writes what surrounds each message with that identifier, by default 10 seconds
  before it and after it (`--before`, `--after`). `--trigger error` does so for error frames.
- **`can player`** can go faster (`--speed 10`), repeat (`--loop`), shorten long pauses
  (`--skip 5`), and start later (`--from 60`).
- **`can viewer`** shows a row per identifier. `t` switches to a list of all messages,
  `space` pauses, and `q` quits. With `--database`, it shows values, and `d` switches back to
  bytes.
- **Databases** can be `.dbc`, `.arxml`, `.kcd`, `.sym`, `.dbf` or `.ldf` files. `--lenient` leaves out what
  is wrong in them, `--bus-name` picks one of several buses, and `--j1939` finds messages by their
  parameter group even if the file doesn't say that it is for J1939.
- **`--decode`** in `can viewer`, `can logger` (when it prints) and `can logconvert` (to CSV) says
  what messages mean in a protocol: `isotp`, `uds`, `kwp`, `obd`, `tp20`, `kw1281`, `kline`, `gmlan`,
  `j1939` or `canopen`. It can be given several times. A protocol can look like another, so name the
  identifiers if you know them: `--decode uds:7E0,7E8`.
- **`can obd`** asks a car what every car has to answer, on CAN, or with `-i elm327_vpw`,
  `elm327_kline` or `kline_raw` on the buses before it. `--clear` clears the fault codes.
- **`can hwtest`** tests two adapters on one terminated cable with nothing else on it: frames of
  every kind and length both ways, loss at 50 % and 90 % load, timestamps, own messages,
  listen-only, filters and periodic sending. What an adapter can't do is skipped, and it says
  so. `--disruptive` adds errors on the bus and bus-off. The report names the kinds of the
  adapters and the versions of their drivers, but not whose they are. Only for CAN, not LIN or
  K-Line.

The exit code is 0 if all went well, 1 for an error, and 2 for wrong arguments.

## Installing

`cargo install rust-can-cli`, or one of the binaries
that are built for each release. Of the two for Linux, `musl` runs everywhere, but can't
load vendors' libraries, which `pcan`, `kvaser` and others need. `gnu` can, and needs the glibc of a
system that isn't older than the one it was built on. Keep `rust-can-bridge32.exe` next to
`can.exe` on Windows: it runs 32-bit J2534 and RP1210 drivers.

Bluetooth Low Energy, for `-i elm327 -c "ble://OBDLink CX"`, isn't in the binaries. Install with
`--features ble`, which needs libdbus's development files on Linux, or `--features ble_vendored`.
