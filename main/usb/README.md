# USB CDC ACM for LispBM

On ESP32-S31 and ESP32-P4, a LispBM script can use the USB OTG HS port as a
binary serial port.

## Quick start

Define `HW_USE_USB_CDC` in the hardware header if the board has a USB OTG HS
device connector.

If the board stays powered when OTG is unplugged, set `HW_USB_CDC_VBUS_GPIO`
to the output of a VBUS detector. Without it, unplugging can look like suspend.

## LispBM

```clj
(usb-cdc-start vid pid manufacturer product serial)
(usb-cdc-read buffer length [offset])
(usb-cdc-write buffer length [offset])
(usb-cdc-state)
(usb-cdc-stop)
```

Use a VID of 1–65534, a PID of 0–65535 and 1–31 printable ASCII characters
per string. Start returns `nil` if already running or if startup fails.
Stop before changing the USB identity. Pausing LispBM keeps the port open.
Restarting LispBM closes it.

Read and write return the number of bytes read or queued. Advance `offset`
by that count and retry any remaining bytes. Zero means no data, no space
or an inactive connection. Invalid arguments raise a LispBM error.

After registering a handler, use `(event-enable 'event-usb-cdc-rx)`.
The handler receives the symbol `event-usb-cdc-rx`. Call `usb-cdc-read`
to read the bytes and rearm the event. If data remains, another event
follows. Stop disables notifications.

`usb-cdc-state` returns
`(running configured mbps dtr rts baud stop-bits parity data-bits suspended)`.
`mbps` is 0 before configuration, 12 for FS or 480 for HS. The host sets
`baud` independently of the USB speed.
