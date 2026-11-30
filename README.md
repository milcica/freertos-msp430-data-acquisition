# FreeRTOS-Based Data Acquisition and Control System

## Overview

An interrupt-driven embedded application developed in C
for the MSP430F5529 microcontroller using FreeRTOS.

The system performs periodic dual-channel ADC sampling,
moving average filtering, configurable threshold processing,
UART communication, and GPIO-based LED control.

## Key Features

- Four concurrent FreeRTOS tasks with different priorities
- Three hardware interrupt service routines (ADC, UART, GPIO)
- Periodic 12-bit ADC sampling on two analog channels
- Four-sample moving average filtering
- Inter-task communication using message queues
- Event synchronization using binary semaphores
- Mutex-protected shared data
- Direct-to-task notifications for LED control
- Software timer-based ADC triggering
- UART command parsing and telemetry
- GPIO button debouncing
- Direct hardware register configuration

## System Architecture

```mermaid
flowchart TD
    Timer[FreeRTOS Software Timer] --> ADC[ADC12]
    ADC --> ADCISR[ADC ISR]
    ADCISR --> Q1[ADC Queue + Semaphore]
    Q1 --> T1[ADC Processing Task]
    T1 --> Shared[Mutex-Protected Moving Averages]

    UART[UART RX ISR] --> Q2[Command Queue]
    GPIO[GPIO ISR] --> Sem[Binary Semaphore]
    Sem --> T3[Button Processing Task]
    T3 --> Q2

    Q2 --> T2[Threshold and UART Task]
    Shared --> T2

    T2 --> Notify[Direct Task Notification]
    Notify --> T4[LED Control Task]
    T4 --> LEDs[GPIO LEDs]
    T2 --> TX[UART Telemetry]
```

## Task Configuration

| Task | Priority | Responsibility |
|---|---:|---|
| ADC Processing | 3 | ADC sample processing and moving average filtering |
| Threshold and UART | 2 | Threshold updates, comparisons and telemetry |
| Button Processing | 4 | Button debouncing and threshold adjustment |
| LED Control | 2 | LED state updates through task notifications |

## Hardware Configuration

| Peripheral | Configuration |
|---|---|
| Microcontroller | MSP430F5529 |
| ADC | ADC12, channels A0 and A1 |
| ADC Resolution | 12-bit |
| Sampling Period | 1500 ms |
| Moving Average | 4 samples per channel |
| UART | 9600 baud, 8N1 |
| Buttons | P1.4 and P1.5 |
| UART Pins | P4.4 and P4.5 |
| Initial Threshold | 2048 |
| Threshold Range | 0–4095 |

## Synchronization Mechanisms

| Mechanism | Purpose |
|---|---|
| ADC Queue | Transfers ADC samples from ISR to task |
| Command Queue | Transfers UART and button events |
| Binary Semaphores | Signals ADC and button events |
| Mutex | Protects shared ADC average values |
| Task Notifications | Transfers LED states |
| Software Timer | Periodically triggers ADC conversion |

## UART Interface

The threshold can be configured by sending a decimal
value followed by a newline character.

Example input:

```text
1500
```

Example telemetry output:

```text
L:1500 A0:2048(ON) A1:1024(OFF)
```

The buttons increment or decrement the threshold.
LED states and UART telemetry are updated when
the threshold-processing task receives a command.

## Technologies

- Embedded C
- FreeRTOS
- MSP430F5529
- GCC toolchain
- ADC, UART and GPIO
- Interrupt-driven programming
- Concurrent programming
- Real-time operating systems

## Build Requirements

- MSP430-compatible development toolchain
- FreeRTOS kernel and MSP430 port
- FreeRTOSConfig.h
- ETF5529 hardware abstraction layer
- Compatible MSP430F5529 hardware

The application source depends on the original
FreeRTOS and board-support configuration.

## Academic Context

Developed as an academic project at the School of
Electrical Engineering, University of Belgrade.
