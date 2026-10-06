# Firmware Testing Plan & Verification Architecture

**Validation Lead:** Abdelwadoud  
**Target Repository:** `EmbeddedSensingNode`  
**Framework:** Unity C Test Framework  
**Scope:** Automated Unit & Mock Integration Tests (CI Pipeline) vs. Physical Hardware Bench Checks  

---

## 1. Testing Philosophy & Automated CI vs. Hardware Division

To maintain continuous delivery without relying on physical hardware availability in CI runners, our testing architecture strictly divides responsibilities between **Automated CI Tests** (owned by **Abdelwadoud** & executed by **Eyad's CI**) and **Physical Hardware Bench Checks** (owned by **Mostafa**).

| Component / Subsystem | Automated CI Test Scope (Abdelwadoud) | Physical Hardware Scope (Mostafa) |
| :--- | :--- | :--- |
| **GPS Neo-6M** (`gps_neo6m.c`) | Pure string parser verification (`GPS_ParseNMEA`), valid GGA/RMC tokens, latitude/longitude decimal degrees math, satellite counts, and corrupted string rejection. | Real UART reception from satellite signals near windows/outdoors, lock time under 3s, antenna sanity. |
| **IMU Filtering** (`imu_filter.c`) | Pure math verification (`IMU_FilterData`), moving average calculations over 6 degrees of freedom (accel/gyro), empty arrays, and division-by-zero protection. | Bench validation on live sensor data stream; validating signal noise reduction. |
| **BMI160 Driver** (`bmi160.c`) | I2C transaction logic, `WHO_AM_I` register evaluation (`0xD8`), error status propagation (`HAL_ERROR` on NACK or wrong chip ID). | Physical I2C bus lines with pull-up resistors, electrical oscilloscope / logic analyzer checks. |
| **UART Relay** (`uart_relay.c`) | Frame protocol synchronization (`0xAA`), length byte checks, XOR checksum validation, corrupted frame rejection, payload extraction. | Physical UART wire connection between STM32 TX and ESP32 RX with shared ground. |
| **MQTT Telemetry** (`mqtt_publish.c`) | JSON payload serialization format, required field validation (`accel`, `gyro`, `lat`, `lon`, `has_fix`, `timestamp`), broker ACK logic. | WiFi connectivity to HiveMQ Cloud cluster, live message reception in web client / MQTT Explorer. |
| **Integrated Node** (`telemetry_stm32`, `telemetry_esp32`) | End-to-end data pipeline mock tests: sensor data $\rightarrow$ `TelemetryPacket` $\rightarrow$ UART frame $\rightarrow$ MQTT dispatch. | Physical ST-Link flashing, boot-time multimeter voltage checks ($3.3\text{V} \pm 0.1\text{V}$), and `SystemSelfTest_Run()`. |

---

## 2. Test Execution Architecture & Data Flow

All functions across the codebase adhere to a strict **pass-by-reference contract**. Functions return a status indicator (`bool`, `HAL_StatusTypeDef`, or `esp_err_t`) while writing results directly into caller-allocated memory structures through pointers.

```mermaid
sequenceDiagram
    autonumber
    participant CI as Eyad's GitHub Actions CI
    participant Runner as Unity Test Runner (test_runner)
    participant DevCode as Developer Contract Function
    participant Struct as Caller-Allocated Struct (out_data)

    CI->>Runner: Execute test suite (run_tests)
    Runner->>Runner: setUp(): Reset mocks & inject test vectors
    Runner->>DevCode: Call function with pointer &in_data, &out_data
    Note over DevCode,Struct: Pure logic / Mocked hardware access
    DevCode->>Struct: Populate fields by reference
    DevCode-->>Runner: Return status (bool / HAL_Status)
    Runner->>Runner: Assert return status == Expected
    Runner->>Struct: Assert dereferenced fields match expected tolerance
    Runner-->>CI: Exit code (0 = PASS, 1 = FAIL)
```

---

## 3. Test Case Catalog (`UT-xxx`)

The following test suites are implemented in `/test` and mapped to `CUERT_Verification_Plan.xlsx`:

| Test ID | Module | Target Function | Test Description & Conditions | Expected Outcome |
| :--- | :--- | :--- | :--- | :--- |
| **UT-001** | GPS | `GPS_ParseNMEA` | Feed valid `$GPGGA` sentence with known coordinates (Cairo University reference). | Returns `true`; `has_fix == true`; `satellites == 8`; decimal latitude and longitude correctly computed within 0.001°. |
| **UT-002** | GPS | `GPS_ParseNMEA` | Feed corrupted / malformed NMEA sentence (`$GPGGA,INVALID...`). | Returns `false`; `has_fix == false`; output struct protected. |
| **UT-003** | IMU Filter | `IMU_FilterData` | Feed 3 sample readings of known accel/gyro vectors. | `out_filtered` contains exact arithmetic means of all 6 axes within 0.001 tolerance. |
| **UT-004** | IMU Filter | `IMU_FilterData` | Feed empty array (`sample_count == 0`) or negative count. | Function handles edge case safely without division-by-zero or memory faults; outputs zeroed struct. |
| **UT-005** | BMI160 | `BMI160_ReadData` | Mock I2C transaction with `WHO_AM_I == 0xD8`. | Returns `HAL_OK`; populates `out_data`. If chip ID mismatches or bus fails, returns `HAL_ERROR`. |
| **UT-006** | UART Relay | `UART_ReceiveTelemetryPacket` | Feed complete byte frame: `0xAA` + `length` + `payload` + XOR checksum. | Returns `true` and extracts `TelemetryPacket`. When checksum is altered or `0xAA` missing, returns `false` and leaves struct untouched. |
| **UT-007** | MQTT | `MQTT_PublishTelemetry` | Pass `TelemetryPacket` with broker connected. | Returns `true`; serializes valid JSON containing `accel`, `gyro`, `lat`, `lon`, `has_fix`, `timestamp` to `cuert/sensing_node/telemetry`. Returns `false` if broker disconnected. |
| **UT-008** | Integration | `Telemetry_ReadStm32` & `Telemetry_RelayEsp32` | End-to-end simulated flow: STM32 sensor reading and framing into ESP32 UART reception and MQTT publish. | Returns `HAL_OK` / `ESP_OK`; transmitted packet content matches MQTT payload identically without data corruption. |

---

## 4. How to Run Tests Locally

Developers can run the test suite locally on their PC before opening a pull request:

### Using GCC / Make:
```bash
cd test
make
```

### Direct GCC Compilation:
```bash
cd test
gcc -Wall -Wextra -std=c99 -Iunity -Iinclude unity/unity.c src/mock_implementations.c test_gps_neo6m.c test_imu_filter.c test_bmi160.c test_uart_relay.c test_mqtt_publish.c test_telemetry_integration.c test_runner.c -o run_tests -lm
./run_tests
```

### Expected Output:
```text
=======================================================
   CUERT Sensing Node - Automated Test Suite (Unity)
   Validation Lead: Abdelwadoud
=======================================================

--- [UT-001, UT-002] Rodaina: GPS NMEA Parser ---
test_runner.c:61:test_GPS_ParseNMEA_ValidGGA_FillsStructCorrectly:PASS
test_runner.c:62:test_GPS_ParseNMEA_GarbledSentence_ReturnsFalse:PASS
test_runner.c:63:test_GPS_ParseNMEA_NullPointer_HandlesGracefully:PASS

--- [UT-003, UT-004] Rabe3: IMU Filter Moving Average ---
test_runner.c:67:test_IMU_FilterData_NormalAveraging_CalculatesAccurateMeans:PASS
test_runner.c:68:test_IMU_FilterData_EmptyOrZeroSamples_HandlesGracefully:PASS
test_runner.c:69:test_IMU_FilterData_SingleSample_PassesThrough:PASS

--- [UT-005] Boody: BMI160 Driver & Register Read (Mock I2C) ---
test_runner.c:73:test_BMI160_ReadData_ValidChipId_ReturnsOkAndPopulatesStruct:PASS
test_runner.c:74:test_BMI160_ReadData_InvalidChipId_ReturnsError:PASS
test_runner.c:75:test_BMI160_ReadData_BusFailure_ReturnsError:PASS
test_runner.c:76:test_BMI160_ReadData_NullPointer_ReturnsError:PASS

--- [UT-006] Boda: UART Packet Reception & XOR Checksum ---
test_runner.c:80:test_UART_Receive_ValidFrame_ExtractsPacketAndMatchesChecksum:PASS
test_runner.c:81:test_UART_Receive_CorruptedChecksum_RejectsFrameAndLeavesPacketUntouched:PASS
test_runner.c:82:test_UART_Receive_MissingStartByte_RejectsFrame:PASS

--- [UT-007] Ahmed: MQTT Telemetry Publish & JSON Serialization ---
test_runner.c:86:test_MQTT_Publish_ConnectedBroker_SerializesJsonAndSucceeds:PASS
test_runner.c:87:test_MQTT_Publish_DisconnectedBroker_ReturnsFalse:PASS
test_runner.c:88:test_MQTT_Publish_NullPointer_ReturnsFalse:PASS

--- [UT-008] Maintainer Integration (Farah & Ali) ---
test_runner.c:92:test_Integration_STM32_ReadsSensorsAndPacksTelemetryPacket:PASS
test_runner.c:93:test_Integration_ESP32_RelaysPacketFromUARTToMQTT:PASS
test_runner.c:94:test_Integration_ESP32_IdleLoop_ReturnsOkWithoutPublish:PASS

=======================================================
-----------------------
19 Tests 0 Failures 0 Ignored 
OK
```

---

## 5. Instructions for Developers Upon CI Failure

If your Pull Request shows a **Red X** on GitHub:
1. Click the **Actions** tab on the repository.
2. Click your specific commit/run.
3. Open the **"Run Unity Unit Tests"** step to read the exact test assertion that failed.
4. Verify your function's parameters and return values against the contract headers in `/test/include/`.
5. Fix the bug on your feature branch and push again.


---

## 6. CI Pipeline Gates (Owned by Eyad)

The GitHub Actions workflow at `.github/workflows/ci.yml` runs automatically at **two points** in our branch flow:

1. **On every pull request targeting `Maintaining`** — catches a broken developer function before a Maintainer reviews or merges it.
2. **On every pull request targeting `Testing`** — re-runs against the integrated combined functions before the Testers approve the move into SoP.

The same workflow also runs on **pushes** to both branches, so a merge that lands without a PR still gets checked.

### What the build check covers
- **Host unit & integration tests** — Abd El Wadod's Unity suite is compiled with `gcc` and executed via `test/Makefile`. Non-zero exit fails the job.
- **Static analysis** — `cppcheck --error-exitcode=1` over `SensingNode/Core/Src` and `test/src`. Any finding fails the job.
- **STM32 firmware cross-build** — CMake with `SensingNode/cmake/gcc-arm-none-eabi.cmake` using the `arm-none-eabi` toolchain.

A red ❌ on a pull request blocks the Merge Pull Request button until it's green.

### If your PR shows a red X
1. Click the **Actions** tab on the repository.
2. Click your commit/run.
3. Open the failing step and read the last ~30 lines.
4. Fix, push to your feature branch, and CI reruns automatically.