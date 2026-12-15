# Charybdis BLE-to-USB HID Dongle

Standalone Zephyr app (not a ZMK app) for a Seeed XIAO BLE (nRF52840). Connects to a ZMK Charybdis keyboard over BLE and forwards HID reports over USB.

## How it works

```
Keyboard (ZMK, BLE peripheral)
    │  BLE GATT notifications
    ▼
Dongle (this app, BLE central)
    │  USB HID reports
    ▼
Computer
```

### Connection lifecycle

```
Boot → Scan → Connect → Encrypt → Discover HID → Subscribe → Working
                                                                 │
                                                          keyboard off
                                                                 │
                                                       Disconnect → Reboot
```

1. **Scan** — Active BLE scan with duplicate filtering. Matches by advertised name (`"Charybdis"`) or by bonded address. Restarts every 3 s.
2. **Connect** — Creates a BLE connection with fast params (7.5 ms interval). Requests 2M PHY.
3. **Encrypt** — Requests BLE security level 2 (encryption). First time: fresh pairing. After: uses stored bond.
4. **Discover** — Finds HID service (0x1812) → Report characteristics (0x2A4D) → reads Report Reference descriptors to learn report IDs and types.
5. **Subscribe** — Subscribes to GATT notifications for keyboard (ID 1), consumer (ID 2), and mouse (ID 3) input reports.
6. **Forward** — Notification data is queued and sent over USB HID. Mouse deltas are accumulated between USB transfers.

### Disconnect handling

The nRF52840 BLE stack corrupts internal state after a connection cycle and can't reconnect reliably. On disconnect **after a successful session**, the dongle reboots (warm reset, 500 ms delay to flush USB).

If security **never succeeded** (stale bond), it stays alive, unpairs immediately, and retries — avoiding a bootloop.

### Threading model

All BLE callbacks (scan, connected, disconnected, security, GATT) run on the **BLE RX thread**. Calling blocking HCI functions from that thread deadlocks because the RX thread also needs to process the HCI response.

Two operations are deferred to the **system workqueue** to avoid this:
- `connect_work` — `bt_le_scan_stop()` + `bt_conn_le_create()`
- `request_security_work` — `bt_conn_set_security()` (100 ms delay)

### USB HID report accumulation

BLE notifications arrive faster than USB can send. Reports are buffered:
- **Keyboard/Consumer**: latest state overwrites the buffer.
- **Mouse**: deltas (x, y, scroll) are summed; buttons are overwritten.

One report is sent per USB `int_in_ready` callback, with priority: keyboard > consumer > mouse. On disconnect, empty reports are sent to release all keys.

## Building

```sh
bash build.sh dongle
```

Output: `zmk-config/dongle/build/zephyr/zephyr.uf2`

## Configuration

| Config | Value | Purpose |
|---|---|---|
| `DONGLE_TARGET_NAME` | `"Charybdis"` | BLE name to scan for (override with `-DDONGLE_TARGET_NAME=...`) |
| Board | `xiao_ble` | Seeed XIAO BLE (nRF52840) |
| `CONFIG_BT_MAX_CONN` | 1 | Single keyboard connection |
| `CONFIG_BT_MAX_PAIRED` | 1 | Single bond slot |

## File structure

```
dongle/
├── src/main.c          # All dongle logic (single file)
├── prj.conf            # Zephyr/BLE/USB Kconfig
├── boards/
│   └── xiao_ble.overlay # Devicetree overlay (USB HID)
├── CMakeLists.txt
└── README.md           # This file
```
