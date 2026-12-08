# `test/data/` — H4 authored fixtures (`xbot_driver_gps`)

Scenario byte streams for the package's own tests. **Authored, never recorded**: the owner
refused the robot-harvest decision (D1, `team/epic/epic-1-ros2/hardware-ladder-2026-12-07.md` §2),
so `team/epic/epic-1-ros2/synthetic-fixtures-2026-12-08.md` §0 settles on authored fixtures and
states the fidelity caveat there. Recorded twins of the same scenario id drop in later with no
conversion — the provenance token in the name is the only thing that changes (`__auth` →
`__rec-<session>`).

Format: the one `uartlog/v1` record format of fixtures-doc §2 — header line plus
tab-separated `<epoch_ns>\t<FROM|TO>\t<hex>` records. `FROM` = bytes the node under test reads
(injected at replay); `TO` = bytes the node writes (captured, asserted, never re-injected).
Replay (`hwcomm_proxy::ReplayPort`, `src/lib/hwcomm_proxy/include/hwcomm_proxy/replay_port.h`)
refuses a file with no parseable `# uartlog/v1` header and refuses undeclared loss — that is why
the header is part of the data, not a comment.

Naming (`fixtures-doc` §3): `<iface>__<scenario>__<prov>.uartlog`, `prov ∈ {auth, rec-<session>}`.
Scenario ids are the test names and stay stable.

## Generator

`team/tools/fixtures/gps_radio_author.py` — outside the product build graph (fixtures §3 home
rule; `TEAM.md` §5 rule 19: authoring helpers are not product targets). `--out` is mandatory:
the output tree is an argument, never a guess, because this package is tested from linked
worktrees. Invocation that produced exactly these bytes (run from `striga/`):

```
python3 team/tools/fixtures/gps_radio_author.py \
    --out wt-h4/src/lib/xbot_driver_gps/test/data \
    --rtcmparser-cpp wt-h4/src/lib/xbot_driver_gps/src/radio/rtcmparser.cpp
```

`--rtcmparser-cpp` is not decoration: it regenerates the CRC-24Q table from the polynomial and
compares all 256 entries with `RTCMParser::CRC_LOOKUP` in the product source, aborting (exit 2)
on any disagreement. Every frame the generator writes is additionally built by two independent
implementations in the helper (`crc24q` bit loop, `crc24q_table`) which must agree.

Codec labels, named exactly as the code that reads them names them (the C12 lesson):

| stream | codec | where that was measured |
|---|---|---|
| RTCM3 (`0xD3`) and E3 (`0xE3`) framing | **CRC-24Q / RTA**, poly 0x1864CFB reduced, init 0, MSB-first, no reflection, no final xor, 3 bytes big-endian trailer | `src/lib/e3_lib/include/e3_lib/e3parser.h:25-36` (`e3::crc24q`) and `src/radio/rtcmparser.cpp` `CRC_LOOKUP` (cross-checked at generation time, above) |
| NMEA sentences | **rolling XOR** of the characters between `$` and `*`, hex, after `*` | NemaTode `src/NMEAParser.cpp:310-324` `calculateChecksum`, fetched at the G2 pin `66cc95850cda` into the build tree |
| NMEA sentence **name** | the five-character `<talker><type>` code, and that is also the dispatch key | NemaTode `GPSService.h:22` (`talkerIds = {GA,GB,GL,GN,GP,GQ}`), `GPSService.cpp:82ff` (`attachToParser` registers per talker), `NMEAParser.cpp:287` (`eventTable[nmea.name]`) — a bare `$GGA` matches nothing and warns `Null event handler for type` |
| NMEA `$GxGSA` field count | **17 parameters**, with PDOP/HDOP/VDOP at [14]/[15]/[16] — a sentence with stray empty fields puts them at [18..20] and the reader throws `GPS data is missing parameters.` / bad-format | NemaTode `GPSService.cpp read_GxGSA` (`parameters.size() < 17` guard, then `[14]`,`[15]`,`[16]`); the same file's splitter keeps empty fields, it does not collapse them |
| NMEA `$GxGST` / `$GxGGA` field count | GST **>= 8 parameters**, GGA read through [13] (age, refID included) | NemaTode `GPSService.cpp read_GxGST` (`< 8` guard), `read_GxGGA` |
| RTCM 1005 payload | 12-bit type, 12-bit station, 6-bit epoch, 4 reserved, then 3 × (38-bit signed 0.0001 m + 2 reserved) | `src/driver_gps_node.cpp` `parse_rtcm1005` bit reader, read at this tip |

> The H4 brief §4 names the NMEA codec "additive-mod-256". Measured at this tip that is **not**
> what the parser computes (it XORs), and NemaTode does not gate dispatch on `checksumOK()`, so an
> additive checksum would parse while being bytes no real receiver produces. These fixtures carry
> the parser's codec and say so — see the deviation note in `team/epic/epic-1-ros2/acceptance/H4/run.md`.

## Manifest (sha256 of the exact committed bytes)

| file | bytes | sha256 | what it is for |
|---|---:|---|---|
| `gps__nmea_absolute__auth.uartlog` | 947 | `eaca09452c95f01418fe0ba7c171a93a06d7af9128d29527760bc9c48895ee51` | RTK-fixed NMEA block (GGA q=4, GSA 3D, RMC A, GST, one epoch) at 61.23011016 N / 29.60979847 E — the parse path of `driver_parse_test` |
| `gps__short_no_fix__auth.uartlog` | 573 | `c604802635fe1f8aa4471dc4c5716b8875ab094ad36e594a117273226798a6dd` | no-fix block (GGA q=0, RMC status `V`): a valid state must never come from this stream |
| `gps__datum_needs_set__auth.uartlog` | 919 | `fd0af57863b2f78ab3d13df7125d65c56b57fdf544dc0791e45b5eb42cf304c8` | valid stream for the C11 datum refusal (`mode=absolute` with no datum params → named error, rc 2) |
| `radio__rtcm_in__auth.uartlog` | 438 | `ab7e4277b6c7bfa6027e54f925e9b16698d01a7efc2b907331f6f6c23ddcb180` | two CRC-valid RTCM3 frames (1005 ARP station 1234, then a 1077 filler) — scanner callback count and byte-exact frame |
| `radio__tx_e3_roundtrip__auth.uartlog` | 383 | `96162459ebcd907bddd86ac8c4a5959f47dd50372874530d8e72c4a794034570` | E3 frame, sender 0x0001, length field counts payload only, first KV key 0x0900 — the E3 states of the scanner |
| `radio__crc_corrupt__auth.uartlog` | 447 | `399440fbe2c7070654c97816c1423d12ec783aff62f4b02a1863e5a65474510c` | valid 1005 then the same frame with one payload bit flipped → exactly one valid callback, one `invalid_count` |
| `radio__silence__auth.uartlog` | 315 | `ee84523f51b49a1146b73102bac97954059006ad956f02fece6d8b7e0ca625ee` | zero records: `read(size)` blocks for the timeout then returns empty, the driver loop survives, `isOpen` stays true |

**Revision note, kept rather than hidden.** The first generation of the three GPS fixtures was
malformed in two ways and the parse tests caught it: the sentences carried **no talker id** (`$GGA`
instead of `$GNGGA`, which NemaTode dispatches on — so the whole stream parsed to nothing), and the
coordinate fields were left as **unsubstituted `%s` placeholders** whose checksum was then computed
over the placeholder text. Both are fixed in the generator; the radio fixtures' bytes are unchanged
(their sha256s above are identical across the two generations, which is the check that the fix
touched only what it claimed to). The failing runs are kept under
`team/epic/epic-1-ros2/acceptance/H4/raw/`, not deleted.

Provenance header of every file names `provenance=authored@8f7c1bb41730ae70a39014dadeb6b9f212850a57`
— the tree whose headers (`rtcmparser.cpp`, `e3parser.h`, the NemaTode pin, `driver_gps_node.cpp`)
define the bytes. If those headers change, re-run the generator and re-check this table: a fixture
whose bytes no longer match the codec that reads it is a fixture that lies.

## Reading these files in tests

`hwcomm_proxy::ReplayPort` (in the package's own test graph) parses the header, refuses a bad one,
serves only `FROM` records, and captures `write()` calls for the TX assertions — so a unit test runs
`fixture → ReplayPort → the real driver class` with no pty and no emitter. The pty line
(`team/epic/epic-1-ros2/acceptance/H4/`) is the full-stack check, not this one.

**File-mode note (F-4).** The driver's own `device_type=file` path (`gps_interface.cpp`
`rx_thread_file`) reads a **raw byte stream**, not a `.uartlog`, and it stops at EOF; it is bound by
contract, not exercised as a product behaviour here — see `acceptance/H4/run.md` for what was
measured about it at this tip.
