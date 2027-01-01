# vrx618d

An open control daemon for the MaxLinear (formerly Intel/Lantiq) VRX618 and
VRX619 DSL chips under Linux, written for OpenWrt.

The kernel drivers of these chips only transport messages to the firmware of
the chip. Somebody has to configure the firmware, activate the line and tell
the datapath when the line is in showtime. So far that was the job of the
vendors' proprietary daemons. `vrx618d` does it with nothing but the ioctl
interface of the open PMI driver.

## What is in here

- **`vrx618d`** lets the driver load the firmware, sends the configuration,
  activates the line and follows the state of the firmware. It switches the
  datapath on and off with showtime, activates the line again after it was
  lost, writes the state of the line into a JSON file and drives an LED. When
  the datapath stops moving packets although the line is in showtime, it
  restarts the datapath first and everything after that.
- **`vrx618stat`** reads what is too big or too rarely needed for the status
  file: bits, SNR, QLN and HLOG per subcarrier, and the inventory of the
  other end.
- **`files/`** is the OpenWrt service: an init script for procd, and an rpcd
  script that offers both programs as the ubus object `dsl` in the shape of
  the one the Lantiq DSL daemons register. `luci-mod-dsl` works with it
  unchanged.

## Status

This runs on one kind of device and has seen one line:

- DrayTek Vigor166 (GRX350 with a VRX618), Linux 6.18, OpenWrt target
  `intel-mips/xrx500`
- firmware 12.9.1.2.1.8, and 12.9.1.2.1.6 before it
- VDSL2 profile 35b with vectoring

Not tested: the VRX619 (FRITZ!Box 7590 AX, for example), other versions of
the firmware, other VDSL2 profiles, lines without vectoring, and ADSL. The
datapath of the kernel drivers is PTM only, so ADSL with ATM cannot carry
data whatever this daemon does.

QLN and HLOG of the upstream direction are measured by the other end, and the
firmware fetches them only right after the line came up. This takes about
11 s, and the daemon sends nothing to the firmware until they are there, for
20 s at most. The status file says that the line is up only after that; data
passes before.

A limit of the firmware, not of this daemon: there is no orderly L3 request
before a line is taken down. The message the VRX518 has for it is in the
message table of none of the eleven versions of the firmware that were
looked at, 12.3 to 12.9.1.2.1.8, and AVM's daemon answers its own command
for it with an error on this chip. So to the other end a line that is taken
down looks like a line that was lost, whichever daemon does it.

## What it needs

- **The kernel drivers** from
  [RolandoMagico/vrx619-dsl](https://github.com/RolandoMagico/vrx619-dsl):
  `dsl_gfast_drv_vrx618_ep`, `dsl_gfast_drv_pmi` and `dsl_gfast_drv_dp`,
  with `drv_ifxos`.
- **The firmware of the chip**, `xcpe_fw.bin` and `aca_fw.bin`, in
  `/lib/firmware/09AA/`. It is proprietary, not redistributable and not part
  of this repository. It has to be taken out of a vendor's firmware image.
  The service does not start without it and says so in the log.
- For the ubus object: `rpcd` and `jsonfilter`, as OpenWrt has them.

## Building

The two programs need the header of the PMI driver and nothing else:

```
make PMI_INCLUDE=/path/to/vrx619-dsl/dsl_gfast_drv_pmi/src/include
```

For a cross build set `CC`, `CFLAGS` and `LDFLAGS` as usual. `make install
DESTDIR=...` puts the programs and the files of the service where OpenWrt
expects them.

An OpenWrt package that builds these sources is in the tree of the Vigor166
port:
[package/network/config/vrx618-dsl-control](https://github.com/tcharp/openwrt/tree/vigor166/package/network/config/vrx618-dsl-control).

## Using it on OpenWrt

| Command | What it does to the line |
|---|---|
| `service vrx618-dsl start` | loads the drivers and the firmware, brings the line up |
| `service vrx618-dsl stop` | takes the line down and unloads the drivers |
| `service vrx618-dsl restart` | everything anew; needed for new settings, new firmware, new drivers |
| `service vrx618-dsl reload` | the line goes down and up again, the firmware runs on |
| `service vrx618-dsl takeover` | starts only the daemon anew; the firmware keeps the line up meanwhile |

The state of the line:

```
ubus call dsl metrics
ubus call dsl statistics
cat /var/run/vrx618/status.json
```

Settings are read from the section `dsl` of `/etc/config/network` when the
service starts, with the names the other DSL drivers of OpenWrt use:
`annex`, `tone`, `line_mode`, `xfer_mode` and `ds_snr_offset`. An option
that is not set leaves what is built in: VDSL2 with all profiles, and ADSL
Annex B and J.

## Where the messages come from

The names and the layout of the fields are those of
`lib_dsl_orion_msg_hmh_host_messages.h`, which is part of the datapath
driver, and of the headers of the VRX518 driver, which describe the same
family of messages. Which standards and tones belong to a setting is taken
from OpenWrt's
[dsl_control](https://github.com/openwrt/openwrt/blob/main/package/network/config/ltq-vdsl-vr11-app/files/dsl_control)
for the VRX518.

The values of the configuration in `src/vrx618_tables.h` are the ones a line
was seen to come up with: recorded with a message trace in the PMI driver
while a vendor's daemon was running. The table was generated from that
trace; the generator is not part of this repository. No code of a vendor's
daemon is part of this.

## Thanks

To [RolandoMagico](https://github.com/RolandoMagico) for the port of the
kernel drivers from AVM's GPL release, and to
[grische](https://github.com/grische/openwrt) for the OpenWrt target for the
GRX350 and GRX550.

## Licence

Copyright (C) 2026 Marc Torlo <github@torlo.de>

GPL-2.0-only, see `COPYING`.
