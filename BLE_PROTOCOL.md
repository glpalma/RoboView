# RoboView BLE Protocol (v1)

Binary Bluetooth Low Energy (GATT) interface between the **RoboView** client app and an **ESP32-S3** robot (autonomous sumo, line follower, etc.) running **ESP-IDF (NimBLE)**.

## Design Summary

- **Peripheral (GATT Server):** ESP32-S3 robot (single active connection)
- **Central (GATT Client):** RoboView app
- **Capability discovery:** Every telemetry/control feature inside the RoboView Service is an **optional characteristic**—the app discovers what a robot supports via `discoverServices()` and shows only matching controls/widgets
- **Byte order:** Little-endian for all multi-byte numeric fields
- **Payload budget:** Binary packets are at most 9 bytes and string notifications (`Current State`) are capped at 20 bytes, fitting inside the default 20-byte BLE ATT payload — **no MTU negotiation required**
- **Match behavior:** BLE may remain connected during an autonomous match; BLE activity must never block the real-time robot control loop

---

## 1. GATT Table

Custom UUIDs share one RFC 4122 v4 base: `a8c7XXXX-6f3e-4b9a-9c41-7e5d2a1b4c00`.

| Service | Characteristic | UUID | Presence | Properties | Payload |
|---|---|---|---|---|---|
| **Generic Access** *(standard, built into NimBLE)* | **Device Name** | `0x1800` / `0x2A00` (`00002a00-0000-1000-8000-00805f9b34fb`) | Required | `Read` | UTF-8 string (up to 31 B default) |
| **RoboView Service** | — | `a8c70001-6f3e-4b9a-9c41-7e5d2a1b4c00` | Required | Primary Service | — |
| | **Protocol Version** | `a8c70002-6f3e-4b9a-9c41-7e5d2a1b4c00` | Required | `Read` | 2 bytes |
| | **Digital Sensors** | `a8c70003-6f3e-4b9a-9c41-7e5d2a1b4c00` | Optional | `Read`, `Notify` | 7 bytes (LE) |
| | **Line Sensors** | `a8c70004-6f3e-4b9a-9c41-7e5d2a1b4c00` | Optional | `Read`, `Notify` | 9 bytes (LE) |
| | **Failsafe** | `a8c70005-6f3e-4b9a-9c41-7e5d2a1b4c00` | Optional | `Read`, `Write`, `Notify` | 1 byte |
| | **Current State** | `a8c70006-6f3e-4b9a-9c41-7e5d2a1b4c00` | Optional | `Read`, `Notify` | UTF-8 string (≤ 20 B) |

*(Logs are postponed for a future revision; `a8c70007-6f3e-4b9a-9c41-7e5d2a1b4c00` is reserved if added later.)*

### ESP-IDF NimBLE UUID Helper

NimBLE's `BLE_UUID128_INIT(...)` expects bytes in **reverse (little-endian)** order relative to the standard string UUID:

```c
#define ROBOVIEW_UUID128(id_lo) BLE_UUID128_INIT( \
    0x00, 0x4c, 0x1b, 0x2a, 0x5d, 0x7e, 0x41, 0x9c, \
    0x9a, 0x4b, 0x3e, 0x6f, (id_lo), 0x00, 0xc7, 0xa8)

// Service:          ROBOVIEW_UUID128(0x01)
// Protocol Version: ROBOVIEW_UUID128(0x02)
// Digital Sensors:  ROBOVIEW_UUID128(0x03)
// Line Sensors:     ROBOVIEW_UUID128(0x04)
// Failsafe:         ROBOVIEW_UUID128(0x05)
// Current State:    ROBOVIEW_UUID128(0x06)
```

---

## 2. Characteristics

### 2.1 Device Name (`0x1800` / `0x2A00`) — `Read` *(Required)*

- **Payload:** Raw UTF-8 bytes of the robot's name (no null terminator; length comes from the GATT attribute).
- **ESP-IDF (NimBLE):** Provided automatically by `ble_svc_gap_init()` and configured with `ble_svc_gap_device_name_set("MySumoBot")` (max length controlled by `MYNEWT_VAL_BLE_SVC_GAP_DEVICE_NAME_MAX_LEN`, default 31 bytes).
- **Client note (Android):** Read `0x2A00` over GATT after service discovery rather than relying solely on `BluetoothDevice.name`, which Android caches by MAC address and can become stale if the robot is reflashed with a new name.

---

### 2.2 Protocol Version (`a8c70002-6f3e-4b9a-9c41-7e5d2a1b4c00`) — `Read` *(Required)*

Fixed **2-byte** protocol compatibility version.

| Offset | Size | Type | Field | Description |
|---|---|---|---|---|
| `0` | 1 B | `uint8_t` | `major` | Breaking wire-format version (`1` for v1) |
| `1` | 1 B | `uint8_t` | `minor` | Backward-compatible additions (`0` for v1.0) |

```c
typedef struct __attribute__((packed)) {
    uint8_t major;
    uint8_t minor;
} roboview_version_t;

_Static_assert(sizeof(roboview_version_t) == 2, "Expected 2-byte version packet");
```

#### Versioning Rules

- **Optional features:** Use GATT characteristic presence—do not branch on `minor` to guess whether a characteristic exists.
- **Backward-compatible changes** (adding a new optional characteristic): bump `minor`.
- **Breaking wire-format changes** (changing an existing characteristic's layout): bump `major` (or introduce a new characteristic UUID). If the client sees an unsupported `major` version, it should warn the user to update the app or robot firmware rather than mis-parsing packets.

---

### 2.3 Digital Sensors (`a8c70003-6f3e-4b9a-9c41-7e5d2a1b4c00`) — `Read`, `Notify` *(Optional)*

Fixed **7-byte** little-endian snapshot of digital opponent/proximity sensors. Omit this characteristic on robots without digital sensors (e.g. a pure line follower).

| Offset | Size | Type | Field | Description |
|---|---|---|---|---|
| `0..3` | 4 B | `uint32_t` | `timestamp_ms` | Monotonic robot uptime (`esp_timer_get_time() / 1000`) |
| `4..5` | 2 B | `uint16_t` | `mask` | Bit `i` = digital sensor `i` (`1` = detected, `0` = clear); valid bits `0..count-1` (up to 16) |
| `6` | 1 B | `uint8_t` | `count` | Number of installed digital sensors (`1..16`) |

```c
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    uint16_t mask;
    uint8_t  count;
} roboview_digital_sensors_t;

_Static_assert(sizeof(roboview_digital_sensors_t) == 7, "Expected 7-byte digital sensors packet");
```

#### Rules & Notes

- **Bit mapping:** Firmware and client agree on a fixed bit-index order (e.g. bits `0..count-1` left-to-right). Unused upper bits (`>= count`) must be `0` on firmware and ignored by the client.
- **Cadence:** Notify from a Core 0 FreeRTOS timer/task at **20–50 Hz** (or on change, capped at 50 Hz).
- **Client validation:** Ignore or flag any packet whose length is not `7` or where `count > 16`.

---

### 2.4 Line Sensors (`a8c70004-6f3e-4b9a-9c41-7e5d2a1b4c00`) — `Read`, `Notify` *(Optional)*

Fixed **9-byte** little-endian snapshot of digital line sensors (sumo ring-edge sensors or line-follower sensor arrays). Omit this characteristic on robots without line sensors.

| Offset | Size | Type | Field | Description |
|---|---|---|---|---|
| `0..3` | 4 B | `uint32_t` | `timestamp_ms` | Monotonic robot uptime (`esp_timer_get_time() / 1000`) |
| `4..7` | 4 B | `uint32_t` | `mask` | Bit `i` = line sensor `i` (`1` = line detected, `0` = clear); valid bits `0..count-1` (up to 32) |
| `8` | 1 B | `uint8_t` | `count` | Number of installed line sensors (`1..32`) |

```c
typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    uint32_t mask;
    uint8_t  count;
} roboview_line_sensors_t;

_Static_assert(sizeof(roboview_line_sensors_t) == 9, "Expected 9-byte line sensors packet");
```

#### Rules & Notes

- **Bit mapping:** Firmware and client agree on a fixed bit-index order (e.g. bits `0..count-1` left-to-right on a line-follower bar, or consistently around a sumo chassis). Unused upper bits (`>= count`) must be `0` on firmware and ignored by the client.
- **Cadence:** Notify from a Core 0 FreeRTOS timer/task at **20–50 Hz** (or on change, capped at 50 Hz).
- **Client validation:** Ignore or flag any packet whose length is not `9` or where `count > 32`.

---

### 2.5 Failsafe (`a8c70005-6f3e-4b9a-9c41-7e5d2a1b4c00`) — `Read`, `Write`, `Notify` *(Optional)*

Single **1-byte** boolean switch controlling the software failsafe. Omit this characteristic if a robot does not expose software failsafe over BLE.

| Value | Meaning |
|---|---|
| `0x00` | Normal run (failsafe disengaged) |
| `0x01` | Failsafe engaged (motors stopped / inhibited) |

#### Rules & Validation

- **Write type:** `Write` (with ATT response) so the client receives confirmation that the robot accepted the command.
- **Input validation (ESP32-S3):**
  - Reject writes where `len != 1` with `BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN`.
  - Reject writes where `value > 1` with `BLE_ATT_ERR_UNLIKELY`.
- **State sync:**
  - When a valid write changes the state, or when the robot changes failsafe locally (e.g. physical switch or boot state), firmware sends a `Failsafe` notification to the subscribed client.
- **Disconnect behavior:** Keep the current failsafe state unchanged if BLE disconnects unexpectedly, so an RF dropout during an autonomous match does not abruptly stop or start the robot.

---

### 2.6 Current State (`a8c70006-6f3e-4b9a-9c41-7e5d2a1b4c00`) — `Read`, `Notify` *(Optional)*

UTF-8 string name of the robot's current state machine state (e.g. `"IDLE"`, `"SEARCHING"`, `"ATTACK"`, `"EDGE_AVOID"`, `"FAILSAFE"`). Omit this characteristic if a robot does not report state machine transitions.

- **Payload:** Raw UTF-8 bytes, **no null terminator** (length comes from the GATT attribute).
- **Length limit:** Keep state names **≤ 20 bytes** so notifications never truncate at the default 23-byte ATT MTU (`MTU - 3 = 20 B`).
- **Cadence:** Notify **on state transition** from Core 0 (avoid spamming unchanged state names on every control tick).
- **Client handling:** Decode with UTF-8 (`bytes.decodeToString()`); read once on connect before/after subscribing so the UI displays the current state immediately without waiting for the next transition.

---

## 3. Advertising, Connection & Sync Flow

### Advertising

- **Primary Advertising Packet (21 / 31 bytes):**
  - Flags (`0x01`): `0x06` (LE General Discoverable, BR/EDR Not Supported) — 3 bytes
  - Complete 128-bit Service UUID (`0x07`): `a8c70001-6f3e-4b9a-9c41-7e5d2a1b4c00` — 18 bytes
  - Allows Android `ScanFilter.Builder().setServiceUuid(...)` to filter in hardware.
- **Scan Response Packet:**
  - Complete Local Name (`0x09`): matches the GAP Device Name (`0x2A00`).
- **Single-client lifecycle:** Stop advertising when a client connects; automatically restart advertising on `BLE_GAP_EVENT_DISCONNECT`.

### Recommended Link Parameters

- **NimBLE peripheral update:** `itvl_min = 12` (15 ms), `itvl_max = 24` (30 ms), `latency = 0`, `supervision_timeout = 400` (4 s).
- **Android client:** Request `BluetoothGatt.CONNECTION_PRIORITY_HIGH` after connecting to keep failsafe toggle latency under ~30 ms.

### Client Connect Sequence

1. Connect and discover services.
2. Read `Device Name` (`0x1800` / `0x2A00`).
3. Read `Protocol Version` (`a8c70002-...`) and verify `major == 1`.
4. Inspect which optional characteristics exist in `RoboView Service` (`a8c70001-...`) and enable matching UI features:
   - If `Failsafe` (`a8c70005-...`) exists: read its current value, then enable notifications (write `0x0001` to CCCD `0x2902`).
   - If `Current State` (`a8c70006-...`) exists: read its current value, then enable notifications (write `0x0001` to CCCD `0x2902`).
   - If `Digital Sensors` (`a8c70003-...`) exists: enable notifications (and optionally read once for an immediate snapshot).
   - If `Line Sensors` (`a8c70004-...`) exists: enable notifications (and optionally read once for an immediate snapshot).

---

## 4. ESP32-S3 Implementation & Security Notes

- **Dual-core isolation:** Keep NimBLE on Core 0 (ESP-IDF default) and the robot control loop on Core 1. The control loop writes the latest sensor snapshots to small lock-free/spinlock-guarded structs; a Core 0 timer task reads those snapshots and calls `ble_gatts_notify_custom()`. Never call NimBLE notify APIs from an ISR or inside the control loop.
- **Security (v1 shortcut):** Pairing and encryption are disabled in v1 for fast bring-up (`open_no_pairing`), meaning any nearby BLE central can write `Failsafe`. For competition environments, upgrade without changing any UUIDs or packet formats by adding `BLE_GATT_CHR_F_WRITE_AUTHEN` on `Failsafe` and enabling NimBLE static passkey bonding.
