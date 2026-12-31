# TASK-01 PROGRESS · USB HID

## M1（描述符枚举 + 日志）— 已完成代码改动，等真机日志

### 本轮改动
- `package/yoga-usb/xhci.c` / `xhci.h`：新增 `xhci_port_connected()`（读 PORTSC CCS）与
  `xhci_reset_port()`（对调用者指定的端口做与 `xhci_wait_port()` 完全相同的 reset 序列）。
  未改任何既有函数、未改 xHCI 基址、未改 slot/上下文结构。
- `package/yoga-usb/YogaUsbHid.cpp`（新增）：`yoga_usb_hid_probe(x, root_port)` 对除 root 盘端口
  外的每个已连接端口 reset → `xhci_address_device()` → 读 device/config 描述符并打印。
  不调用 `SET_CONFIGURATION`，不碰中断端点，因此不产生任何输入行为。
- `package/yoga-usb/YogaUsbTransport.cpp`：`probeHid()` 在 `ioLock` + `claimBus` 下调用探测；
  在 `yogaSampleReport()` 的 `current >= 3` 且无 critical 时每个 pass 探测一次。
  探测函数用弱符号声明，`tests/yoga-worker.py` 的主机测试不受影响。
- `scripts/build-yoga-usb-storage.py`：`sources` 加入 `yoga / 'YogaUsbHid.cpp'`。

### 新日志格式（都带 `Yoga HID: ` 前缀，便于 grep）
```
Yoga HID: scan ports=%u slots=%u root=%u                       # 每个 boot 一次
Yoga HID: port=%u speed=%u vid=%04x pid=%04x class=%u          # 验收行
Yoga HID: port=%u usb=%x.%02x ep0=%u slot_packet=%u configurations=%u
Yoga HID: port=%u ep0 mismatch descriptor=%u slot_context=%u   # 仅当不一致
Yoga HID: port=%u config=%u interfaces=%u attributes=%#x maxpower=%u
Yoga HID: port=%u if=%u alt=%u class=%u subclass=%u protocol=%u endpoints=%u
Yoga HID: port=%u if=%u ep=%#02x dir=%u type=%u maxpacket=%u interval=%u
Yoga HID: port=%u hub ports=%u                                  # 仅当 bDeviceClass=9
Yoga HID: port=%u reset failed / address device failed / ... unavailable
```

### 未验证的假设
- **`max_ports` 很可能等于 1**（X1E 每个 xHCI 单端口）。若真机只有 `scan ports=1 slots=..`
  一行、没有任何 `port=` 行，说明第二个设备（鼠标）根本不在这个控制器上，需要下一轮映射另一个
  xHCI 控制器（`usb@a600000`/`usb@a800000` 一类，地址待真机 dmesg/ADT 证据确认）。
- 每个端口只尝试一次（`attempted` 位图），失败不重试；**拔插复用暂不支持**（热插拔后新端口仍会被
  发现，但同一端口重新插拔不会重新枚举）。
- 探测耗时最多约 1.5 s（reset 超时）+ 若干 1 s 控制传输超时，期间 root 盘 I/O 会等待 `ioLock`；
  正常设备（十几毫秒内应答）影响可忽略，坏设备也不会重复阻塞（只试一次）。
- 描述符里的 EP0 max packet 与 slot context 里的假设值不一致时只打印、不纠正（FS 设备一般是 8）。

### 下一轮建议
- 先看真机 `Yoga HID: scan ports=...` 的数字再定 M2 路径：
  - `ports>=2` 且有 `port=` 行 → 直接做 M2（`SET_CONFIGURATION` + `SET_IDLE` + 中断端点轮询）。
  - 只有 `ports=1` → 先解决「第二个控制器」问题，否则 M2 无处可做。
