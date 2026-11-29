# Nanosecond-Framework: Ultra-Low Latency Projectile Detection System
### Asymmetric Multiprocessing (AMP) Ballistics Trigger & Timestamping Architecture on STM32MP157

[![Hardware](https://img.shields.io/badge/Hardware-STM32MP157F--DK2-blue.svg)](https://www.st.com/en/evaluation-tools/stm32mp157f-dk2.html)
[![Core-M4](https://img.shields.io/badge/Co--Processor-ARM%20Cortex--M4%20%40%20209MHz-orange.svg)]()
[![Core-A7](https://img.shields.io/badge/Host-Dual%20ARM%20Cortex--A7%20%40%20800MHz-green.svg)]()
[![OS](https://img.shields.io/badge/Host%20OS-OpenSTLinux%206.6%20(Yocto)-lightgrey.svg)]()
[![Latency](https://img.shields.io/badge/Fast--Path%20Latency-%3C%20100%20ns-brightgreen.svg)]()
[![Resolution](https://img.shields.io/badge/Timer%20Tick%20Resolution-4.787%20ns-purple.svg)]()
[![Academic](https://img.shields.io/badge/Institution-Vasavi%20College%20of%20Engineering%20(ECE)-red.svg)]()

---

## 📌 Executive Summary

Modern high-velocity projectile characterization (ballistics velocity traps, shadowgraphy, flight-path tracking) requires nanosecond-precision event timestamping and deterministic sub-microsecond triggering of ultra-fast Xenon flash units and high-speed framing cameras.

Standard operating systems (including RT-Linux) running on single-board computers introduce non-deterministic interrupt latency, scheduler jitter, and cache invalidation delays ranging from **15 µs to over 2 ms**. For a projectile traversing at $1{,}000\text{ m/s}$ ($1\text{ mm/\mu s}$), an unpredictable delay of even $50\ \mu\text{s}$ translates into a $50\text{ mm}$ displacement—causing high-speed cameras to completely miss the target.

This project delivers a **heterogeneous Asymmetric Multiprocessing (AMP)** solution implemented on the **STMicroelectronics STM32MP157F-DK2**:
1. **Real-Time Subsystem (ARM Cortex-M4 @ 208.88 MHz)**: Executes bare-metal deterministic input capture, enforcing an ultra-low latency fast path of **$<100\text{ ns}$** from optical beam interrupt to atomic flash trigger activation, backed by a **4.787 ns** timer resolution.
2. **Application Subsystem (Dual ARM Cortex-A7 @ 800 MHz)**: Runs OpenSTLinux to handle orchestration, lifecycle management via `remoteproc`, velocity trajectory analytics, multi-station telemetry, and data logging.
3. **Lockless Zero-Copy Shared SRAM IPC**: Eliminates RPMsg/virtio protocol overhead by utilizing a custom circular ring buffer located in a safe, unreserved 8 KB window of **SRAM3 (`0x10046000`)**.

Developed in the **Department of Electronics and Communication Engineering (ECE), Vasavi College of Engineering**.

---

## 🎯 Key Performance Specifications

| Parameter | Specification | Implementation Detail |
|---|---|---|
| **Trigger Response Latency** | **$< 100\text{ ns}$** | Direct `BSRR` register strobe at top of `TIM5_IRQHandler` before HAL dispatch |
| **Timer Clock Frequency** | **$208.878\text{ MHz}$** | PLL3 fractional synthesis (`PLL3P`), APB1 timer bus prescaler = 1 |
| **Capture Resolution** | **$4.787\text{ ns}$ / tick** | Full 32-bit hardware counter (`TIM5`), prescaler = 0 |
| **Flash Trigger Output Pulse** | **$70\ \mu\text{s}$** | Non-blocking hardware Output Compare (`TIM5_CH3`), zero delay loops |
| **Hold-Out Inter-Station Pulse**| **$1{,}000\ \mu\text{s}$ ($1\text{ ms}$)** | Hardware Output Compare (`TIM5_CH4`) for downstream station gating |
| **Dead-Time Glitch Filter** | **$1{,}000\ \mu\text{s}$ ($1\text{ ms}$)** | 32-bit modular timer arithmetic rejection window |
| **Inter-Processor IPC Bandwidth**| **Zero-Copy / Lockless** | Direct dual-port access to SRAM3 (`0x10046000`), cache-coherent `__DMB()` |
| **External Time Reference** | **1 Hz GNSS PPS** | Hardware capture (`TIM5_CH2`) supporting sub-nanosecond linear interpolation |

---

## 🏗️ System Architecture

### 1. High-Level Hardware & Signal Flow

```mermaid
flowchart TD
    subgraph Ballistics_Range ["Physical Ballistics Range"]
        IR_Screen["IR Optical Screen / Photodetector\n(Active-Low Beam Break)"]
        Flash["High-Speed Xenon Strobe /\nFraming Camera Shutter"]
        Upstream["Upstream Station\n(Hold-In Sync)"]
        Downstream["Downstream Station\n(Hold-Out Gate)"]
        GPS_PPS["GPS / GNSS Module\n(1 Hz PPS Pulse)"]
    end

    subgraph STM32MP157 ["STM32MP157F Heterogeneous SoC"]
        subgraph CM4 ["Cortex-M4 @ 208.878 MHz (Deterministic Bare-Metal)"]
            FastPath["Ultra-Low Latency Fast-Path\n(<100 ns Direct BSRR Strobe)"]
            TIM5["32-Bit TIM5 Timer Engine\n(4.787 ns / Tick)"]
            DeadTime["Hardware Dead-Time Filter\n(1 ms Glitch & Shockwave Gate)"]
            RingPush["Lockless Ring Buffer Producer\n(SRAM3 Window)"]
        end

        subgraph Shared_SRAM3 ["Internal SRAM3 Safe Window (0x10046000 - 8 KB)"]
            RingBuf["64-Slot Circular Ring Buffer\nMagic: 0x53544D33 ('STM3')\n32-Byte Aligned Timestamp Records"]
        end

        subgraph CA7 ["Dual Cortex-A7 (OpenSTLinux Kernel 6.6)"]
            RemoteProc["RemoteProc Subsystem\n(/sys/class/remoteproc0)"]
            LinuxDaemon["Ballistics Telemetry & Velocity Engine\n(Zero-Copy /dev/mem or UIO)"]
            Dashboard["Network & Web Telemetry / Log File"]
        end
    end

    IR_Screen -->|"PA0 (TIM5_CH1)"| TIM5
    TIM5 --> FastPath
    FastPath -->|"PE2 (FLASH_OUT)"| Flash
    TIM5 --> DeadTime
    DeadTime --> RingPush
    GPS_PPS -->|"PH11 (TIM5_CH2)"| TIM5
    Upstream -->|"PG15 (PC817 Opto)"| CM4
    CM4 -->|"PD13 (CN7 Pin 32)"| Downstream

    RingPush -->|"Direct Memory Write + DMB"| RingBuf
    RingBuf -->|"Direct Memory Read"| LinuxDaemon
    RemoteProc -.->|"Firmware Lifecycle"| CM4
    LinuxDaemon --> Dashboard
```

---

## ⚡ Real-Time Co-Processor Implementation (Cortex-M4)

### 1. Ultra-Low Latency Fast-Path (< 100 ns)
Standard HAL interrupt handlers (`HAL_TIM_IRQHandler`) execute dozens of instructions (state validations, flag evaluations, callback lookups) which accumulate **$300\text{ ns}$ to $1.2\ \mu\text{s}$** of latency. 

To eliminate this overhead, `TIM5_IRQHandler` implements an instantaneous hardware fast path directly in assembly/low-level C:

```c
void TIM5_IRQHandler(void)
{
    /* Ultra-low latency fast path (< 100 ns):
     * If interrupt was caused by the IR trigger channel, raise the flash trigger 
     * pin IMMEDIATELY via atomic BSRR write before entering the HAL cascade. */
#if (TRIG_CH == 1)
    if (TIM5->SR & TIM_SR_CC1IF)
#else
    if (TIM5->SR & TIM_SR_CC2IF)
#endif
    {
        FLASH_OUT_GPIO_Port->BSRR = (uint32_t)FLASH_OUT_Pin;
    }

    HAL_TIM_IRQHandler(&htim5);
}
```

### 2. Non-Blocking Pulse Synthesis via Output Compare
Software delay loops (`delay_us`) stall CPU pipelines and degrade timestamp fidelity. Instead, this system arms timer compare channels on the fly:
* **70 µs Flash Pulse**: `TIM5->CCR3 = now + US_TO_TICKS(70);`
* **1 ms Hold-Out Pulse**: `TIM5->CCR4 = now + US_TO_TICKS(1000);`
* Both pins are pulled low automatically inside `HAL_TIM_OC_DelayElapsedCallback()` when compare match interrupts trigger.

### 3. Acoustic & Shockwave Dead-Time Discrimination
High-speed ballistic projectiles create acoustic bow shocks and eject muzzle flash debris. The firmware implements a 32-bit hardware dead-time gate using unsigned modulo arithmetic, seamlessly handling 32-bit timer overflows:

$$\Delta t = (t_{\text{event}} - t_{\text{last\_accept}}) \pmod{2^{32}}$$

If $\Delta t < \text{DEADTIME\_TICKS}$ ($1{,}000\ \mu\text{s}$), the pulse is suppressed, and `dropped_count` increments.

---

## 🧠 Memory Map & Zero-Copy Lockless Ring Buffer

### 1. The SRAM3 Gap Strategy
In standard Linux remoteproc configurations for STM32MP1, shared memory is negotiated via OpenAMP/RPMsg buffers (`vring0`, `vring1`, `vdev0buffer`). RPMsg incurs significant serialization, interrupt signaling, and context-switch latency.

By analyzing the Linux Device Tree (`CA7/DeviceTree/M4_Flash_Trigger/kernel/stm32mp157f-m4_flash_trigger-mx.dts`):
* `vdev0buffer` ends at `0x10046000` (`0x10042000 + 0x4000`)
* `mcu_rsc_table` begins at `0x10048000`
* **`0x10046000 - 0x10047FFF` (8 KB)** represents an **unreserved safe window in SRAM3**!

```
SRAM3 Memory Layout (64 KB total: 0x10040000 - 0x1004FFFF)
+-----------------------+----------------------+------------------------------------------+
| Physical Address Range| Size                 | Assigned Subsystem                       |
+-----------------------+----------------------+------------------------------------------+
| 0x10040000-0x10040FFF | 4 KB                 | vdev0vring0 (Linux RemoteProc DMA Pool)  |
| 0x10041000-0x10041FFF | 4 KB                 | vdev0vring1 (Linux RemoteProc DMA Pool)  |
| 0x10042000-0x10045FFF | 16 KB                | vdev0buffer (OpenAMP Packet Buffers)     |
| 0x10046000-0x10047FFF | 8 KB (Safe Window)   | >>> CUSTOM SHARED RING BUFFER (IPC) <<<  |
| 0x10048000-0x1004FFFF | 32 KB                | mcu_rsc_table & Reserved MCU SRAM Pool   |
+-----------------------+----------------------+------------------------------------------+
```

Because this 8 KB gap is omitted from the Linux `reserved-memory` node, Linux user-space daemons can map it directly (e.g. via `/dev/mem` or custom char driver) for **true zero-copy, zero-overhead telemetry acquisition**.

### 2. Circular Ring Buffer Layout (`shared_ringbuffer.h`)

Each record is aligned to **32 bytes** to prevent false sharing and ensure single-cycle cache-line coherency:

```c
typedef struct {
    uint32_t trigger_id;      /* Monotonic trigger/shot counter */
    uint32_t event_type;      /* 0: Test, 1: IR Trigger, 2: Hold-In, 3: PPS */
    uint32_t t_event_ticks;   /* 32-bit TIM5 count at trigger edge */
    uint32_t t_k_ticks;       /* 32-bit TIM5 count at k-th PPS edge */
    uint32_t t_k1_ticks;      /* 32-bit TIM5 count at (k+1)-th PPS edge */
    uint32_t pps_sequence;    /* Monotonic PPS epoch counter */
    uint32_t flags;           /* VALID | OVERFLOW | TIMER_WRAP */
    uint32_t reserved;        /* Alignment padding (32-byte total) */
} timestamp_record_t;

typedef struct {
    volatile uint32_t magic;          /* Integrity magic: 0x53544D33 ("STM3") */
    volatile uint32_t write_idx;      /* Written by Cortex-M4 (Producer) */
    volatile uint32_t read_idx;       /* Read/Updated by Cortex-A7 (Consumer) */
    volatile uint32_t overflow_count; /* Buffer overrun counter */
    timestamp_record_t records[64];   /* 64-entry capture record ring */
} shared_ringbuffer_t;
```

### 3. Absolute Sub-Nanosecond PPS Interpolation
When synchronizing multiple physical sensor stations distributed along a ballistics trajectory, local clock drift between stations can introduce measurement errors. Using an external 1 Hz GNSS PPS signal on `TIM5_CH2`, the system computes the exact fractional second of the event:

$$\tau = \frac{t_{\text{event}} - t_k}{t_{k+1} - t_k} \times 1.000000000\text{ s}$$

$$T_{\text{absolute}} = \text{pps\_sequence} + \tau$$

---

## 🔌 Hardware Pinout & Wiring Specifications

All pins are mapped to the expansion headers of the **STM32MP157F-DK2**:

| Signal Name | MCU Pin | Board Header / Pin | Direction | Signal Type | Electrical Specification |
|---|---|---|---|---|---|
| **IR_TRIG_IN (Default)** | `PA0` | **CN17 Pin 1** (Arduino A0) | Input | TIM5_CH1 Capture | Active-Low falling edge, 3.3V LVCMOS |
| **IR_TRIG_IN (Alt)** | `PH11` | **CN7 Pin 31** | Input | TIM5_CH2 Capture | Active-Low falling edge |
| **PPS_REF_IN** | `PH11` / `PA0`| **CN7 Pin 31** / **CN17 Pin 1**| Input | TIM5 IC (Rising) | 1 Hz 3.3V square pulse |
| **FLASH_OUT** | `PE2` | High-Speed Test Pad / Header| Output | GPIO Push-Pull | 3.3V CMOS, 70 µs active-high pulse |
| **HOLD_OUT** | `PD13`| **CN7 Pin 32** | Output | GPIO Push-Pull | 3.3V CMOS, 1 ms active-high gate |
| **HOLD_IN** | `PG15`| **CN7 Pin 15** | Input | GPIO Internal Pullup | Active-Low via PC817 optocoupler |
| **GND** | `GND` | **CN17 Pin 7** / **CN7 Pin 20** | Ground | Common Ground | System Ground Reference |

### Electrical Interfacing Recommendations
* **Photodetector Screen**: Connect phototransistor collector to `PA0` with a $1\text{ k}\Omega - 4.7\text{ k}\Omega$ pull-up to $3.3\text{ V}$. An optical beam break causes a sharp falling edge.
* **Flash Unit / Strobe**: Connect `PE2` through a high-speed MOSFET driver or optocoupler to gate the Xenon high-voltage trigger circuit.
* **Hold-In Line**: Isolate using a PC817 or 6N137 high-speed optocoupler to avoid ground loops across long distance cables between ballistic detection stations.

---

## 📂 Repository Structure

```
STM32MP157-Projectile-Detection/
├── CA7/                                     # Cortex-A7 Linux Subsystem Resources
│   ├── DeviceTree/
│   │   └── M4_Flash_Trigger/                # Custom Device Trees for AMP configuration
│   │       ├── kernel/                      # Linux Kernel device tree (.dts/.Makefile)
│   │       ├── optee-os/                    # OP-TEE secure OS device tree
│   │       ├── tf-a/                        # Trusted Firmware-A device tree
│   │       └── u-boot/                      # U-Boot bootloader device tree
│   ├── manifest.prop
│   └── .project
├── CM4/                                     # Cortex-M4 Real-Time Firmware (Bare-Metal)
│   ├── Core/
│   │   ├── Inc/
│   │   │   ├── main.h                       # Pin assignments & user configurations
│   │   │   ├── shared_ringbuffer.h          # Shared SRAM3 ring buffer IPC definition
│   │   │   ├── stm32mp1xx_hal_conf.h        # HAL module enablement
│   │   │   └── stm32mp1xx_it.h              # ISR declarations
│   │   ├── Src/
│   │   │   ├── main.c                       # System clock, TIM5 init, fast-path & ringbuffer
│   │   │   ├── stm32mp1xx_hal_msp.c         # Clock & peripheral MSP initialization
│   │   │   ├── stm32mp1xx_it.c              # <100ns fast-path TIM5_IRQHandler
│   │   │   ├── syscalls.c                   # Minimal libc stubs
│   │   │   └── sysmem.c                     # Heap memory allocator
│   │   └── Startup/
│   │       └── startup_stm32mp157facx.s     # Vector table & reset handler
│   ├── RemoteProc/
│   │   ├── fw_cortex_m4.sh                  # Linux sysfs remote processor loader script
│   │   └── README                           # RemoteProc instructions
│   ├── STM32MP157FACX_RAM.ld                # Linker script with SRAM3 safe-window symbol
│   ├── .cproject
│   └── .project
├── Common/
│   └── System/
│       └── system_stm32mp1xx.c              # Core system clock configuration
├── Drivers/
│   ├── CMSIS/                               # ARM Cortex-M4 CMSIS core headers
│   └── STM32MP1xx_HAL_Driver/               # ST Microelectronics HAL drivers
├── M4_Flash_Trigger.ioc                     # STM32CubeMX graphical configuration project
└── README.md                                # Comprehensive system documentation
```

---

## 🚀 Build, Flash & Deployment Guide

### Prerequisites
1. **STM32CubeIDE** (v1.15.0 or later) or standalone **`arm-none-eabi-gcc`** toolchain.
2. Target board: **STM32MP157F-DK2** running an official ST OpenSTLinux image (Yocto Scarthgap / Dunfell).
3. Host system: Linux or Windows with SSH / SCP access to the target board over Ethernet or USB CDC-ECM.

---

### Step 1: Building the Cortex-M4 Firmware

#### Option A: Using STM32CubeIDE
1. Launch STM32CubeIDE and open this workspace.
2. Select the `CM4` project.
3. Set the active build configuration to **Release** or **Debug**.
4. Click **Project -> Build Project**.
5. The compiled ELF binary will be produced at:
   `CM4/Debug/M4_Flash_Trigger_CM4.elf`

#### Option B: Headless Command-Line Build
```bash
cd CM4/Debug
make clean
make -j$(nproc) all
```

Binary footprint:
* **Text**: ~15.9 KB (Code + Vector Table in SRAM1)
* **Data**: 16 Bytes
* **BSS**: ~1.6 KB (Runtime buffers in SRAM2)
* **Shared Memory**: Mapped statically at fixed physical address `0x10046000` in SRAM3.

---

### Step 2: Deploying to STM32MP157F via RemoteProc

1. **Transfer the ELF binary to the STM32MP157 target**:
   ```bash
   scp CM4/Debug/M4_Flash_Trigger_CM4.elf root@<STM32MP1_IP_ADDRESS>:/lib/firmware/
   scp CM4/RemoteProc/fw_cortex_m4.sh root@<STM32MP1_IP_ADDRESS>:/usr/local/bin/
   ```

2. **Load and run the firmware from the Cortex-A7 Linux prompt**:
   ```bash
   # Connect to target board
   ssh root@<STM32MP1_IP_ADDRESS>

   # Ensure execute permissions
   chmod +x /usr/local/bin/fw_cortex_m4.sh

   # Start the Cortex-M4 Co-Processor
   /usr/local/bin/fw_cortex_m4.sh start
   ```

3. **Verify running status**:
   ```bash
   cat /sys/class/remoteproc/remoteproc0/state
   # Expected output: running

   # Inspect kernel dmesg
   dmesg | grep remoteproc
   ```

4. **To stop the co-processor**:
   ```bash
   /usr/local/bin/fw_cortex_m4.sh stop
   ```

---

### Step 3: Reading Capture Telemetry on Cortex-A7 (Linux)

Because the ring buffer resides in unreserved SRAM3 (`0x10046000`), a lightweight Linux user-space consumer can read events using `/dev/mem` or a Python script:

```python
#!/usr/bin/env python3
"""
Python SRAM3 Telemetry Reader for STM32MP157 Projectile Detection
"""
import mmap
import struct
import time

SRAM3_BASE = 0x10046000
RECORD_SIZE = 32
RING_CAPACITY = 64
MAGIC_EXPECTED = 0x53544D33  # "STM3"
TIMER_FREQ_HZ = 208878000.0   # 208.878 MHz

with open("/dev/mem", "r+b") as f:
    # Map 8 KB safe window
    mm = mmap.mmap(f.fileno(), 0x2000, offset=SRAM3_BASE)
    
    # Read ring buffer header: magic, write_idx, read_idx, overflow_count
    magic, write_idx, read_idx, overflow = struct.unpack_from("<IIII", mm, 0)
    
    if magic != MAGIC_EXPECTED:
        print(f"Error: Invalid magic 0x{magic:08X} (expected 0x{MAGIC_EXPECTED:08X})")
        exit(1)
        
    print(f"[OK] Connected to M4 IPC. Write Index: {write_idx}, Read Index: {read_idx}, Overflows: {overflow}")
    
    last_read = read_idx
    while True:
        magic, write_idx, read_idx, overflow = struct.unpack_from("<IIII", mm, 0)
        
        while last_read != write_idx:
            offset = 16 + (last_read * RECORD_SIZE)
            rec = struct.unpack_from("<IIIIIIII", mm, offset)
            
            trig_id, ev_type, t_event, t_k, t_k1, pps_seq, flags, _ = rec
            event_names = ["TEST", "IR_TRIGGER", "HOLD_IN", "PPS_TICK"]
            ev_str = event_names[ev_type] if ev_type < len(event_names) else f"UNKNOWN({ev_type})"
            
            print(f"Shot #{trig_id:04d} | Type: {ev_str:<10} | TIM5 Ticks: {t_event} ({t_event / TIMER_FREQ_HZ:.6f}s) | Flags: 0x{flags:02X}")
            
            last_read = (last_read + 1) % RING_CAPACITY
            # Update read_idx in shared SRAM
            struct.pack_into("<I", mm, 8, last_read)
            
        time.sleep(0.01)
```

---

## 🧪 Testing & Verification Workflows

The firmware includes built-in verification modes configurable in `CM4/Core/Inc/main.h` and `CM4/Core/Src/main.c`:

### 1. Software Test Injection (No Physical Signals Needed)
To test the pipeline without an optical gun range, call:
```c
Trigger_Software_Test_Event();
```
This sets `TIM5->EGR |= TRIG_EGR`, generating a synthetic hardware capture event with identical interrupt servicing and shared memory publishing.

### 2. Standalone Bench Mode (`PPS_REQUIRED 0`)
* When set to `0` (default for bench testing), records are published to the shared ring buffer immediately upon optical trigger detection, without waiting for an external GNSS 1 Hz PPS edge.
* When set to `1` (production ballistic field mode), records are published only after the trailing $T_{k+1}$ PPS capture edge arrives, enabling nanosecond linear interpolation on the A7 host.

### 3. Automated Self-Test Pulse Generator
Configure `SELFTEST_PERIOD_MS` in `CM4/Core/Src/main.c`:
```c
#define SELFTEST_PERIOD_MS  1000U  /* Automatically triggers a test capture every 1s */
```
Set to `0U` for production deployment.

---

## 🎓 Academic Attribution & Credits

This project was developed at:
* **Institution**: Vasavi College of Engineering (Autonomous), affiliated to Osmania University.
* **Department**: Department of Electronics and Communication Engineering (ECE).
* **Project**: *Projectile Detection with IR Sensor using STM32 (Nanosecond Framework)*.
* **Author / Maintainer**: [Vishal-88-8](https://github.com/Vishal-88-8) (`saivishalreddy80@gmail.com`).

---

## 📄 License & Distribution

This project incorporates:
* Core application firmware and device trees released under the **MIT License**.
* Hardware Abstraction Layer (HAL) and CMSIS components licensed by **STMicroelectronics** under Apache-2.0 and BSD-3-Clause terms.
See individual source headers and `Drivers/CMSIS/LICENSE.txt` for details.
