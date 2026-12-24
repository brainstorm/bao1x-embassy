# bao1x-embassy

[Embassy](https://embassy.dev) drivers for the Baochip-1x, on top of
[`bao1x-bm-hal`](https://crates.io/crates/bao1x-bm-hal):

| Module | What | Checked on a Dabao |
|---|---|---|
| `usb` | `embassy-usb` driver, full speed | CDC-ACM and CDC-NCM |
| `trng` | TRNG, hashed and expanded with ChaCha20 | yes |
| `rram` | `embedded-storage` over the storage area | erase, write, read back |
| `uart` | UART receiving into a DMA ring | sending starts; **receiving is untested** |
| `spi` | SPI master on PC0–PC2 | not yet |
| `gpio` | Waiting for a pin's level by interrupt | not yet |

All `unsafe` is in here; the public API is safe.

## Use

Link with `-Tbao1x.x -Tlink.x`, in that order. Never use `flip-link` on this
chip: it can end in writes to security-related memory.

`examples/selftest.rs` runs every driver and reports over USB:

```sh
cargo build --release --example selftest
baoflash flash -p /dev/ttyACM0 target/riscv32imac-unknown-none-elf/release/examples/selftest
```

**The first image signed with the developer key, which is what `baoflash` does,
puts a chip in developer mode and erases its factory secrets, for good.**

## License

[MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option. The USB
driver has parts that come from other projects, see
[THIRD-PARTY.md](THIRD-PARTY.md).
