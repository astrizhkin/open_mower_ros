# mower_comms test data — authored scenario fixtures

Authored, never recorded (owner decision D1; `team/epic/epic-1-ros2/synthetic-fixtures-2026-12-08.md`
§0/§4). Produced by `team/tools/fixtures/mower_ll_author.py` (home rule: helpers live outside the
product build graph) against `98193f02ae03082738333db74d56f64e279184b3`, and committed as data.
Regenerating with the same helper reproduces these bytes exactly (the generator is deterministic).

Format: `uartlog/v1` (header line + `<t_ns>\t<FROM|TO>\t<hex>` records), one record per whole
COBS-framed LL packet including the `0x00` terminator (fixtures-doc §2 rule 4). All scenario ids
are the h5-brief §0.8 matrix plus the two H5 additions (uptime_drop, blade_on_nominal).

| file | sha256 | scenario | what the suite asserts with it |
|---|---|---|---|
| `mower__nominal__auth.uartlog` | `b4c5dc8b154d48942606a77c8ebe591dd92e7b13545a2315c1666ec967f1e816` | healthy baseline | status `ll_timeout=false`, uss + imu publish, TO side heartbeat 0x42 / motor-state 0x44 |
| `mower__emergency_bits__auth.uartlog` | `cc3dea0a9196645effd7ef8f5ab4785027e2afed1c4c21ffbe61269ba1b7aaa0` | LL emergency at t=4 s | `/cmd_vel_safe` zeroes despite a current `/cmd_vel`; status `emergency=true`, `emergency_low_level=0x02` |
| `mower__cmd_timeout__auth.uartlog` | `e492a8df609e163fe37ea18c87338460698098ca8ad6d6087eed100438e7fe34` | healthy stream; test drives `/cmd_vel` cadence | passthrough while fresh, zeroing after `cmd_vel_timout` (2.0 s as deployed) |
| `mower__board_silence__auth.uartlog` | `3e36498f0f3b50153fea9cdcd02cedee3c4bd10cf9695102d14811d90244cdde` | zero FROM records | status keeps publishing at 0.02 s cadence with `ll_timeout=true` |
| `mower__config_boot__auth.uartlog` | `b622e62a0c49354e90c6884d980f3c845ee800aa81504f785ae825ab5bc2677a` | GET answers 192–195, battery GETs 30/31 (dirty→write-back), SET ack addr=1 | the four MEAS log lines, `CONFIGURATION_SAVE executed`, write-back named refusal, uptime baseline set |
| `mower__uptime_drop__auth.uartlog` | `ea570b97067d8744d7244912c82f6397265b63a795880959d80a9bede4e695ab` | uptime 1 000 000 → 12 345 ms | restart-detect WARN + RESTART_REASON re-schedule (sensorboardUptimeMonitorTask) |
| `mower__blade_on_nominal__auth.uartlog` | `41190100e3b30108eae4d0184d7267b6c715858f2bfd0e7713626a7f77e10192` | composite: nominal stream + blade pairing driven by the test | blade path active (`mower_xesc` params), H2 tap stays on its own port (§2.5 pairing) |

Provenance honesty: bytes are authored from `src/mower_comms/src/ll_datatypes.h`, `src/mower_comms/src/COBS.h`
and the pre-port `mower_comms.cpp` receive loop — no robot was involved; fidelity caveats are the
synthetic-fixtures doc's, not restated here.
