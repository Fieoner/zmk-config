# Charybdis crash investigation — test binaries

**Symptom:** Left half (central) freezes randomly, several times/hour. Logs just
stop, no reboot, manual reset fixes it for a while. Right rarely does the same.

**Started after:** commit `7a46a1d` — update to mainline ZMK/Zephyr 4.1 + moved
central from right → left. Two things changed that matter:

1. The old (working) fork config set `CONFIG_BT_BUF_ACL_TX_COUNT=32` and
   `CONFIG_BT_L2CAP_TX_BUF_COUNT=32`. The update **dropped these**, so they
   fell back to the mainline default of **3**.
2. The trackball is now on the **peripheral (right)** and streams over the BLE
   split link to the left. The left is doing double BLE duty (split-central to
   the right **and** BLE-peripheral to the dongle). With only 3 TX buffers and a
   high trackball rate (`REPORT_INTERVAL_MIN=0`), BLE TX buffer exhaustion can
   stall the system workqueue → silent freeze, which matches "logs just stop,
   no reboot."

A frozen-with-no-reboot symptom = either a hard fault that halts, a deadlock, or
a stack overflow. The diagnostic build tells us which; the other two test the
two most likely root causes.

---

## Binaries

### `01_charybdis_left_DIAGNOSTIC.uf2`  — flash to LEFT, FIRST
Built with USB logging in **immediate** mode + stack sentinel + HW stack
protection + asserts + thread analyzer (prints every 15s). Purpose: capture
what actually happens at the freeze.

**How to read logs:** plug the LEFT half into the computer via USB, then:
```bash
ls /dev/tty.usbmodem*
screen /dev/tty.usbmodemXXXX 115200
```
Use the keyboard/trackball until it freezes, and note the LAST output:
- A `>>> ZEPHYR FATAL ERROR` / `USAGE FAULT` / `MPU FAULT` dump + thread name
  → hard fault or **stack overflow** (sentinel/MPU caught it). Capture the whole dump.
- Thread-analyzer lines (every 15s) **stop** but no fault printed
  → **deadlock/hang** (very likely the BLE TX buffer theory). Note which thread
  had the smallest "unused stack" in the last analyzer print.

This build is bigger and chattier — it's a diagnostic tool, not for daily use.

### `02_charybdis_left_BTBUFFERS.uf2`  — flash to LEFT (candidate fix #1)
Restores the dropped BLE TX buffers (`ACL_TX_COUNT=32`, `L2CAP_TX_BUF_COUNT=32`,
`CONN_TX_MAX=32`, `ATT_TX_COUNT=32`, `EVT_RX_COUNT=33`) and gives the system
workqueue + split-run thread more stack. No logging — normal daily-use build.
This is the most likely fix.

### `03_charybdis_right_THROTTLED.uf2`  — flash to RIGHT (candidate fix #2)
Sets trackball `REPORT_INTERVAL_MIN=8` (was `0`), reducing how hard the trackball
floods the split link. Reduces load at the source. Safe to combine with #2.

---

## Suggested test order

1. Flash **01 (diagnostic)** to the left, run `screen`, use it until it freezes,
   and capture the last lines. This confirms the failure mode. (If you'd rather
   just try a fix, skip to step 2.)
2. Flash **02 (btbuffers)** to the left for daily use. If it stops crashing,
   the buffer exhaustion theory was right.
3. If it still crashes occasionally, also flash **03 (throttled)** to the right.
   02 + 03 together is the recommended steady-state config.

Known-good originals are backed up in `../builds_baseline/` if you need to revert.

## Reproducing these builds
The configs were edited then restored, so the working tree is clean. The exact
config deltas for each binary are documented in
`memory/charybdis-crash-investigation.md`. The Docker build container
`vsc-zmk-build` was left running; `bash build.sh left|right` rebuilds from the
current tree.
