# Third-party material

`src/usb.rs` takes the bring-up sequence, the PHY table and several workarounds
from two other drivers for the same USB controller.

## TinyUSB port in dabao-sdk

[`dcd_corigine_udc.c`](https://github.com/ArmstrongSubero/dabao-sdk/tree/main/third_party/tinyusb/src/portable/corigine/udc),
under this license:

```text
The MIT License (MIT)

Copyright (c) 2026 MicroPython contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
```

## Xous

[`bao1x-hal`](https://github.com/betrusted-io/xous-core/tree/dev/libs/bao1x-hal)
from betrusted-io/xous-core, under the Apache License 2.0. Its text is in
[LICENSE-APACHE](LICENSE-APACHE). What was taken from it was rewritten for
`embassy-usb`.
