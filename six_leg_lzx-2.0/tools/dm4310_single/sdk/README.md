# Official DM Device SDK 1.1.0 runtime

Retrieved 2026-11-09 from the vendor's public repository, historical v1.1.0 distribution:

- Repository: <https://gitee.com/kit-miao/dm-device-sdk>
- Header: <https://gitee.com/kit-miao/dm-device-sdk/raw/master/C%26C%2B%2B/lib/v1.1.0/dmcan.h>
- Linux x86_64 runtime: <https://gitee.com/kit-miao/dm-device-sdk/raw/master/C%26C%2B%2B/lib/v1.1.0/linux/x86_64/libdm_device.so>
- Upstream documentation: <https://gitee.com/kit-miao/dm-device-sdk/blob/master/C%26C%2B%2B/README.md>

Unmodified vendor files: `dmcan.h` (5338 bytes), `linux_x86_64/libdm_device.so` (132032 bytes).
Vendor ownership and upstream usage terms apply; this project does not relicense these files.

SHA-256 of `linux_x86_64/libdm_device.so`:

```text
bec4ca4421f5366c90fa11cc34f2f683ed71a6372e15c265e7e4b17e720607dd
```

The Python wrapper uses the 1.1.0 C ABI and packed structures in this header.
The 18-byte channel-info structure is only passed **by pointer**. Adapter bitrate is read back;
the wrapper does not call its packed-structure-by-value setter, which ctypes/libffi cannot
reliably marshal on x86_64. Configure 1 Mbps with the vendor tool first.

Current upstream 2.x uses a different ABI and requires newer adapter firmware. Do not substitute
`libdmcan.so` or a 2.x header for this library. No firmware was changed during implementation.
Library loading/dependency checks and read-only adapter/motor communication passed on the current
Ubuntu x86_64 host with adapter firmware app v1.0.0.5. No live motor enable/motion tests were performed.

## Linux teardown regression (2026-11-09)

With this exact binary, `device_close` followed by `context_destroy` reproduced SIGABRT:
`dmcan_context_destroy -> device_finder::~device_finder -> device_base::~device_base
-> release_all_interfaces -> libusb_release_interface -> pthread_mutex_lock assertion`.
The context destructor owns device cleanup. The wrapper now unhooks the callback, disables the
adapter channel, and destroys the context once, without a preceding `device_close`.
It retains the callback object until destruction finishes and makes close idempotent.

Five consecutive read-only probe subprocesses exited with code 0 and disabled motor status.
The library still prints `libusb_transfer_cancelled or error` on stderr during transfer cancellation;
those messages alone did not cause failure in these runs. No output was suppressed or redirected
in the driver. An assertion, abort, timeout, or nonzero exit remains a failure.

## 本地通知延迟实验副本（2026-11-10）

`experimental/linux_x86_64/libdm_device_notify1ms.so` 是本地修改副本，不是原厂发布。
仅把已定位的 SDK 通知线程空队列休眠从 100 ms 改为 1 ms，原始 `linux_x86_64/libdm_device.so` 保持不变。
重现脚本 `../checks/build_notify1ms_sdk.py` 校验准确来源 SHA、指令字节与常量；来源不符会拒绝，不能套用于其他版本。
改动偏移、前后 SHA 及字节数见实验库旁 `.manifest.json`。无需刷写适配器或电机固件。
验收、限制与回退方式见 [前置环境报告](../ENVIRONMENT_TEST_20261110.md)。此实验未证明官方兼容性、长期稳定性或硬实时能力。
