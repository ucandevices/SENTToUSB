# SENT decoder for Saleae Logic 2: reference

This page covers the Python extension **SENT Protocol (SAE J2716)** from the
Logic 2 Marketplace. The extension's files are `extension.json` and
`SENT.py` in the root of this repository. Setup and screenshots are in the
[main README](../../README.md#saleae-logic-2-sent-decoders).

## Settings

| Setting | Meaning |
|---|---|
| CRC covers | **Status and data nibbles** (default) or **Data nibbles only**. If every message shows `CRC ERR`, try the other one. The SENTToUSB converter's default format is Data nibbles only. |
| Data nibbles | Data nibbles per message, 1–8. Status and CRC nibbles are not counted. |
| CRC type | **0x03 (J2716 APR2016)**: the CRC SAE J2716 recommends. **0x05 (field variant)**: seed 5, used by some sensors. **J2716 legacy (FEB2008)**: the CRC of older J2716 revisions. |
| Tick period [us] | The sensor's nominal tick, 0.5–100 µs. A sync pulse up to ±35 % away from it is accepted, and the measured tick is used for that message. |
| Show | **Messages**: one row per message (fast). **Messages and nibbles**: sync, status, each data nibble, CRC and pause as separate rows, about ten times as many rows. |

## Data table and export

| Row type | When | Columns |
|---|---|---|
| `sent` | Message with a correct CRC | `status`, `data` (hex, first nibble first), `crc`, `tick_us` |
| `crc_error` | Message with a wrong CRC | Same, plus `crc_calc` (the CRC the data should have had) |
| `error` | A pulse that fits no SENT interval, or a message cut short | `reason` |
| `sync`, `nibble`, `bad_crc`, `pause` | Nibble view only | The whole message is on the `sync` row; `nibble` rows have `field` and `value`, and `pause` rows have the pause length in `ticks`. When a message is cut short, its last pulse gets an `error` column. |

## Troubleshooting

| What you see | Cause and fix |
|---|---|
| Every row is `ERR` | The Async Serial bit rate is too low and it misses SENT edges. Use 1000000. A frame (10 bit times) has to fit into 12 ticks, so 1 Mbit/s works for ticks of 1 µs and up. |
| Every message is `CRC ERR` | Change **CRC covers**. If that doesn't help, try the other **CRC type**. |
| Wrong values, or `ERR` every few messages | Check **Tick period** and **Data nibbles**, and capture at 10 MS/s or more. |
| No rows at all | The Input Analyzer must be on the SENT channel, and the line must idle high with falling-edge pulses. |

You can use **Simple Parallel** instead of Async Serial as the input: set
Clock to the SENT channel and Clock State to falling edge, and set D0 to
any other channel.

## Limits

- A message is shown once its CRC nibble has arrived. A message cut off
  at the end of a capture is not shown.
- The status nibble is shown as it is. Slow-channel (short and enhanced
  serial) messages that are spread over the status bits of many messages
  are not put together. The SENTToUSB converter decodes them.
- The C++ analyzer (see the main README) finds the tick and the nibble
  count by itself and doesn't need Async Serial.

## Development

`SENT.py` is the whole decoder. `tests/test_sent_hla.py` runs it without
Logic 2 against generated SENT signals: every nibble count and CRC type,
pause pulses, jitter, tick drift, extra Async Serial frames and noise. It
also checks that frames never overlap, because overlapping frames can
stall Logic 2.

```
python -m pytest tests/test_sent_hla.py   # tests
python tests/test_sent_hla.py             # tests and a speed benchmark
```

Logic 2 runs extensions with Python 3.14. The decoder uses only the
standard library. To try a change, load `extension.json` from your clone
with Logic 2 → Extensions → **⋮ → Load Existing Extension…**, and click
**Reload** after each edit.

For a Marketplace update, raise `version` in `extension.json` and make a
new GitHub release.
