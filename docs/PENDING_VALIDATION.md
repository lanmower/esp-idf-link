Phase A / link-peer-mep-relearn:

- main/link_peer_endpoint_guard.h | pure endpoint-change guard | witness: bash tools/link-peer-endpoint-relearn-witness.sh
- main/wifi_config.cpp | incoming mep4 relearn and Link session bounce | witness: bash tools/link-peer-endpoint-relearn-witness.sh
- tools/link-peer-endpoint-relearn-witness.cpp | host scenario witness | witness: bash tools/link-peer-endpoint-relearn-witness.sh
- tools/link-peer-endpoint-parity.py | parity guard that fails on the old source | witness: bash tools/link-peer-endpoint-relearn-witness.sh
- tools/link-peer-endpoint-relearn-witness.sh | host witness runner | witness: bash tools/link-peer-endpoint-relearn-witness.sh
- .github/workflows/build.yml | host-witness step | witness: gh run list --commit <pushed-sha>
- build/link-idf-example.bin | CI build from the pushed SHA | witness: gh run view <build-run-id>
- /dev/ttyUSB0 | one flash and join verification | witness: esptool Hash of data verified, console peers=1, Pi telemetry synced=true

Superseded by Link 5.0b4 (85aa186): the link-measurement-timer-pacing, link-measurement-esp-timer,
link-measurement-pacing-250ms and link-measurement-pacing-regression-revert rows changed Link 3.x
files that the upgrade replaced. 5.0b4 runs asio::steady_timer with 12 x 250 ms retries (Kconfig
LINK_ESP_MEASUREMENT_RETRIES / _RETRY_MS); tools/link-measurement-timer-witness.sh still runs in CI.
Ping pacing on a device is not re-measured.

Phase A / live-pot-status:

- main/live_pot_status.h | pure status suffix formatter | witness: bash tools/live-pot-status-witness.sh
- main/io_helpers.h | live pot declaration | witness: bash tools/live-pot-status-witness.sh
- main/io_helpers.cpp | runtime live pot publish | witness: bash tools/live-pot-status-witness.sh
- main/input_handler.cpp | boot live pot publish | witness: bash tools/live-pot-status-witness.sh
- main/link_sync.cpp | UDP 20813 JSON with pot0/pot1 | witness: bash tools/live-pot-status-witness.sh
- tools/live-pot-status-witness.cpp | host formatting witness | witness: bash tools/live-pot-status-witness.sh
- tools/live-pot-status-parity.py | parity guard that fails on the old source | witness: bash tools/live-pot-status-witness.sh
- tools/live-pot-status-witness.sh | host witness runner | witness: bash tools/live-pot-status-witness.sh
- readme.md | Network ports table updated | witness: bash tools/live-pot-status-witness.sh
- AGENTS.md | status table updated | witness: bash tools/live-pot-status-witness.sh
- .github/workflows/build.yml | host-witness step | witness: gh run list --commit <pushed-sha>
- /dev/ttyUSB0 | one flash and UDP 20813 status verification | witness: esptool Hash of data verified, status JSON pot0/pot1

Phase A / sidechain-pot-adc-top-clamp:

- main/pot_adc_scale.h | pure ADC-to-MIDI top clamp and rounded scaling | witness: bash tools/pot-adc-max-witness.sh
- main/io_helpers.cpp | steady-state pot mapping uses the shared scale, both pots reach 127 | witness: bash tools/pot-adc-max-witness.sh
- tools/pot-adc-max-witness.cpp | host witness: physical maximum reports 127 and 127 yields zero gate note-ons | witness: bash tools/pot-adc-max-witness.sh
- tools/pot-adc-max-parity.py | parity guard that fails on the old truncating source | witness: bash tools/pot-adc-max-witness.sh
- tools/pot-adc-max-witness.sh | host witness runner | witness: bash tools/pot-adc-max-witness.sh
- .github/workflows/build.yml | host-witness step | witness: gh run list --commit <pushed-sha>
- build/link-idf-example.bin | CI build from the pushed SHA | witness: gh run view <build-run-id>
- /dev/ttyUSB0 | one flash and Pi-side UDP 20813 pot0=127 verification | witness: esptool Hash of data verified, status JSON pot0=127, peers=1

Phase A / ticker-bssid-pin-join:

- main/ticker_join.h | pure lowest-BSSID election and STA join pin | witness: bash tools/ticker-bssid-pin-witness.sh
- main/wifi_config.cpp | scan elects through ticker_elect_lowest; wifi_connect_sta pins the elected BSSID; AP-yield join passes its BSSID | witness: bash tools/ticker-bssid-pin-witness.sh
- main/wifi_config.h | wifi_connect_sta takes the elected BSSID | witness: bash tools/ticker-bssid-pin-witness.sh
- main/main.cpp | boot join and hold join pass their elected BSSID | witness: bash tools/ticker-bssid-pin-witness.sh
- tools/ticker-bssid-pin-witness.cpp | host witness: two visible hosts elect the lowest, not the strongest; own AP never elected; join pinned | witness: bash tools/ticker-bssid-pin-witness.sh
- tools/ticker-bssid-pin-parity.py | parity guard that fails on the unpinned source | witness: bash tools/ticker-bssid-pin-witness.sh
- tools/ticker-bssid-pin-witness.sh | host witness runner | witness: bash tools/ticker-bssid-pin-witness.sh
- .github/workflows/build.yml | host-witness step | witness: gh run list --commit <pushed-sha>
- build/link-idf-example.bin | CI build from the pushed SHA | witness: gh run view <build-run-id>
- two boards on one mesh | shared Link peer, serial lines show the joined or hosted BSSID | witness: console Link diag peers=1 on both boards with BSSID lines

## Default-off options that only a device can prove

Each is a Kconfig option in `main/Kconfig.projbuild`, off in the committed images. CI builds each one alone
and uploads it as `ticker-firmware-<sha>-<OPTION>`.

- `TICKER_NO_TEARDOWN_ROLE_SWITCH`: the plan and pass criteria are in `docs/netif-redesign-plan.md`.
- `TICKER_LOG_TASKS_BELOW_LINK`: `log_drain` and `link_diag` run at priority 1 instead of 2, below the Link
  task. Decide it with `tools/midi-f8-capture.py` and `tools/link-phase-probe.py --no-midi` over the same
  60 s at 174 BPM, analysed by `tools/link-phase-analyse.py`, at least 8 runs per image. Keep it only if the
  option image locks in clearly more runs than the committed image measured in the same window.
