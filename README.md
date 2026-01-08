# TapTransit Serial Bridge

Simple serial forwarder for Gateway <-> Reader testing on a desktop machine.

## Build
```bash
cargo build
```

## Run
```bash
cargo run -- --port-a /dev/tty.usbserial-11440 --port-b /dev/tty.usbserial-A603JGMB --baud 115200
```

Defaults (no args) match the two device paths above.

## Notes
- The program prints each chunk in hex and ASCII with direction tags.
- It also decodes AA55 frames by default (prints CARD_DETECTED/CARD_WRITE_REQ summaries and tries to parse TT card balance).
- Disable decoding with `--decode 0` if you only want raw forwarding.
- Use Ctrl+C to stop.
