# Dongle

Plain Zephyr app (not ZMK) that connects to a ZMK keyboard over BLE and passes
its keyboard, consumer and mouse reports through as a USB HID device. Made for
the Charybdis.

Boards: `xiao_ble` (default) or `nice_nano`.

## Build

```sh
./build.sh dongle                                     # -> firmware/dongle.uf2
DONGLE_TARGET=FLKB DONGLE_BOARD=nice_nano ./build.sh dongle
```

`DONGLE_TARGET` is the BLE name it looks for (default `Charybdis`).

## Notes

- Pairs with one keyboard. If the stored bond goes stale (keyboard was
  reflashed/unpaired) it drops it and pairs again.
- On disconnect it releases all held keys and keeps trying to reconnect.
- USB serial console (CDC ACM) is enabled for logs.
