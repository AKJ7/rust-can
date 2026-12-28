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
  (candump), `.trc`, `.csv`, `.mf4`, `.db` (SQLite) or `.txt`. The text formats can be compressed with `.gz`.
- **`can logger`** starts a new file by size (`--file-size`) or time (`--file-time`).
- **`can player`** can go faster (`--speed 10`), repeat (`--loop`), and shorten long pauses
  (`--skip 5`).
- **`can viewer`** shows a row per identifier. `t` switches to a list of all messages,
  `space` pauses, and `q` quits.

The exit code is 0 if all went well, 1 for an error, and 2 for wrong arguments.

## Installing

`cargo install --git https://github.com/AKJ7/rust-can rust-can-cli`, or one of the binaries
that are built for each release. Of the two for Linux, `musl` runs everywhere, but can't
load vendors' libraries, which `pcan`, `kvaser` and others need. `gnu` can, and needs the glibc of a
system that isn't older than the one it was built on. Keep `rust-can-bridge32.exe` next to
`can.exe` on Windows: it runs 32-bit J2534 and RP1210 drivers.
