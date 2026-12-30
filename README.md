# fluke43b

Standalone Linux driver, CLI, and continuous data logger for the **Fluke 43B Power Quality Analyzer** over its optical IR serial link — no FlukeView, no Windows.

Decodes live display readings (`QM`), 1/2/3-byte binary waveform and 24-bit `RECORD` traces (`QW`), harmonic amplitude/phase spectra (`QH`), saved instrument setup registers (`QS`/`PS`), and PostScript screen dumps (`QP`), with SQLite and InfluxDB v1 logging.

## Verified Hardware Results

Tested against a physical **`FLUKE 43B` (firmware `V03.00`, build `2009-01-07`)** over a generic FTDI FT232R optical-to-USB adapter on Linux:

| Check | Measured result | Engineering note |
|---|---|---|
| Waveform voltage RMS (`QW 10`) | **230.8 V** decoded vs **231.8 V** on-screen (0.4%) | Applying `y_zero` fixed a ~2x scaling error present in Fluke's reference QBASIC |
| Harmonic spectrum binary read (`QH`) | **303 / 303 bytes**, 100% checksum pass | Disabling kernel XON/XOFF stopped silent drops of `0x11`/`0x13` payload bytes (previously 288–299 B) |
| Post-binary ASCII command recovery | **0 syntax errors** after `QS`/`QW` | Driver sends `ESC` + drain (`_block_pending`) to clear post-block `ack 1` state |
| Baud rate recovery (`ID` probe) | Auto-detects **1200–19200 baud** | Recovers cleanly if a 19200-baud screen dump is interrupted before restoring 1200 |
| Saved setup register dump (`QS 0..10`) | **315 B / 32 nodes** per populated register, checksums verified | Diffs saved registers against live register `0` offline |

## Architecture

```text
Fluke 43B Optical Port ──(IR, 8N1)──> FTDI Optical Adapter ──(USB)──> /dev/fluke43b
                                                                           │
                                                                      fluke43b.py
                                               ┌───────────────────────────┼───────────────────────────┐
                                               ▼                           ▼                           ▼
                                     Waveforms & Harmonics         Continuous Logger          Saved Registers & Screen
                                      CSV / JSON / PNG         SQLite (WAL) + InfluxDB v1     setup-N.bin / PS / PNG / MD
```

### Design highlights
- **Zero-dependency core protocol & storage:** only `pyserial` is required for instrument communication and logging. SQLite and the InfluxDB v1 line-protocol writer use Python's standard library; `matplotlib`, `Pillow`, and Ghostscript (`gs`) are optional for plots and screen PNGs.
- **Resilient long-running logging:** logs in long format (`snapshots`, `readings`, `events`) so instrument mode changes never require schema migrations; stores both PC clock and instrument `RD`/`RT` to expose clock drift; filters known transient negative-value glitches (e.g. negative K-factor across a display refresh); automatically reconnects and re-detects baud on link drops.
- **Offline report generation:** `fluke43b.py report <folder>` inspects saved register dumps, diffs binary setup nodes against register `0`, flags clock offset and `calibration necessary` status bits, and rolls up captured screens and CSVs without needing the meter connected.

## Quick Start

Requires Python 3.10+ and `pyserial` (add your user to the `dialout` group on Linux):

```sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt

.venv/bin/python fluke43b.py id                                     # model + firmware
.venv/bin/python fluke43b.py status                                 # decoded status word
.venv/bin/python fluke43b.py qm                                     # live readings with units
.venv/bin/python fluke43b.py traces                                 # list available trace IDs
.venv/bin/python fluke43b.py wave 10 --csv wave.csv --plot wave.png # voltage waveform
.venv/bin/python fluke43b.py harm --csv harm.csv --plot harm.png    # harmonics (in HARMONICS mode)
.venv/bin/python fluke43b.py screen --out captures/screen           # PostScript + trimmed PNG
.venv/bin/python fluke43b.py capture                                # full timestamped snapshot
.venv/bin/python fluke43b.py saved                                  # dump setup registers 0..10
.venv/bin/python fluke43b.py report captures/saved-reports/<stamp>  # offline Markdown report
```

### Continuous logging (SQLite + optional InfluxDB v1)

```sh
.venv/bin/python fluke43b.py log --db fluke.db --every 5
.venv/bin/python fluke43b.py log --db fluke.db --every 10 --seconds 3600

INFLUX_URL='http://user:pass@example.com:8086' \
  .venv/bin/python fluke43b.py log --every 10 --influx-db power
```

Credentials are read from `--influx` or `$INFLUX_URL` and are never written to disk.

### Optional udev symlink (`/dev/fluke43b`)

```sh
udevadm info -a -n /dev/ttyUSB0 | grep -m1 'ATTRS{serial}'
# Edit udev/99-fluke43b.rules to insert your adapter's serial, then:
sudo cp udev/99-fluke43b.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=tty
```

The CLI defaults to `/dev/fluke43b` when present and falls back to `/dev/ttyUSB0`.

## Protocol Findings (Hardware Quirks)

Details verified against the physical instrument that are undocumented or incorrect in the Fluke 43-family programming reference:

1. **Keep XON/XOFF flow control OFF (`xonxoff=False`):** The manual specifies XON/XOFF, but binary blocks (`QH`, `QP`, `QW`) contain literal `0x11` and `0x13` payload bytes. With software flow control enabled, the Linux serial driver consumes them mid-frame, causing variable-length truncation and checksum failures.
2. **Always apply `y_zero` to waveform samples:** Decoded sample value is `raw * y_resolution + y_zero`. The reference QBASIC snippet in the manual omits `y_zero`, producing amplitudes roughly 2x too high.
3. **Send `ESC` (`0x1B`) after binary block queries:** After `QS` or `QW` completes cleanly, the instrument answers the next ASCII command with `ack 1` (syntax error) regardless of delay until cancelled with `ESC`.
4. **Two-phase `PS` setup restore:** Send `PS`, read its acknowledge, then send the raw `QS` blob followed by `CR`. Sending the blob without waiting for the `PS` acknowledge returns a syntax error and malformed payloads can lock up the unit until a power cycle.
5. **Mode-dependent `QM` reading numbers:** Reading IDs are reused across modes (e.g. `11` is voltage RMS in V/A/Hz, real power in POWER, and THD in HARMONICS). The driver labels readings by their mode-independent `<type>` field and overrides two `HARMONICS` exceptions (`51` reports type `0`, `61` reports type `2`).
6. **1-, 2-, and 3-byte sample widths:** Sample byte width is `sample_format & 0x07`; 24-bit `RECORD` trend traces (`QW 11`/`21`) use 3 bytes per sample.
7. **PostScript `QP` framing:** Screen dumps are wrapped in leading and trailing `0x04` (EOT) bytes that must be stripped before feeding Ghostscript.
8. **Post-reset clock drift:** After a power cycle or reset, the instrument's internal clock (`RD`/`RT`) can drift by hours. Always compare against the host clock before trusting saved-screen timestamps.

## Remote Control Scope & Known Limits

- **Supported remotely:** queries (`ID`, `IS`, `ST`, `QM`, `QW`, `QH`, `QP`, `QS`, `RD`, `RT`), auto-setup (`AS`), `HOLD` (`HO`), single-shot trigger (`AT`/`TA`), power (`SO`/`GD`), reset (`RI`), clock set (`WT`/`WD`), and setup save/recall/program (`SS`/`RS`/`PS`).
- **Keypad-only modes:** There is no optical command to start/stop a `RECORD` session or arm `SAGS & SWELLS`, `TRANSIENTS`, or `INRUSH`. Start those on the front panel, poll `IS` bit 2 (`recording`), and retrieve the 24-bit trend via `QW 11`/`21` once complete.
- **Polling rate vs internal capture:** One `QW 10` waveform transfer captures ~80 ms every ~2.5 s over the optical link; use onboard `RECORD` (~250 ms min/max/avg intervals) or `SAGS & SWELLS` (line-cycle resolution) for fast events.
- **Setup node schema:** `QS` register nodes are framed and checksum-verified, but individual node meanings are undocumented by Fluke and are therefore reported as hex diffs.
- **Reference manual:** Based on Fluke's *Remote Control and Programming Reference for the FLUKE 43 family* (not included in this repository).

## Verification

Run the offline parser, protocol, logging, and report test suite (requires no hardware):

```sh
python3 -m unittest discover -s tests -v
```

## License

MIT — see [LICENSE](LICENSE).
