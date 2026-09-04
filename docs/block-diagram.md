# Wiring / Block Diagram

> Signal-level diagram only. It shows how the blocks connect, not a
> schematic. Component values, gate-driver choice, protection, and layout
> are out of scope and must be designed for your power level.

## System

```mermaid
flowchart LR
    subgraph HOST[Host PC]
        LOG[Serial logger / CSV capture]
    end

    subgraph PICO[Raspberry Pi Pico - RP2040]
        UARTMOD[uart_log.c\ncommands + CSV telemetry]
        MAIN[main.c\nstate machine + 1 kHz control_tick]
        PID[pid.c]
        COMM[commutation.c]
        PWM[pwm_drive.c\n25 kHz complementary PWM]
        HALL[hall.c\n20 kHz sampler + speed est.]
        SAFE[safety.c\nlatching faults]
    end

    subgraph POWER[Power stage]
        GD[3x half-bridge gate drivers\n(with dead-time)]
        INV[3-phase MOSFET inverter]
        MOT[BLDC motor + Hall sensors]
        BUS[DC bus\nfuse + current limit]
    end

    LOG -- "S<rpm>, R, X, C, ?" --> UARTMOD
    UARTMOD -- "t_ms,setpoint,speed,duty,..." --> LOG
    UARTMOD <--> MAIN
    MAIN --> PID --> MAIN
    MAIN --> COMM --> MAIN
    MAIN --> PWM
    HALL --> MAIN
    MAIN --> SAFE --> MAIN
    PWM -- "6x gate signals (3.3 V)" --> GD
    GD --> INV
    BUS --> INV
    INV -- "3 phases" --> MOT
    MOT -- "Hall A/B/C (3.3 V, pulled up)" --> HALL
    INV -. "optional Vbus / Ibus sense" .-> PICO
```

## Half-bridge detail (one of three)

```
  RP2040 GPIO 2n  (PWM slice n, chan A) ──► gate driver HIN ──► HS MOSFET gate
  RP2040 GPIO 2n+1(PWM slice n, chan B, ──► gate driver LIN ──► LS MOSFET gate
                   inverted polarity)
                                              │
   Phase output ◄──────────────────────────────┴──────► to motor phase
```

* Channel B is the polarity-inverted complement of channel A.
* Dead-time is inserted by the gate driver (preferred) and, as a fallback,
  by shortening the channel-A pulse in `pwm_drive.c`
  (`PWM_DEADTIME_NS`, default 1 µs).
* `PIN_GATE_ENABLE` (GPIO 6) gates all three drivers; de-asserted on any
  fault and at boot.

## Grounding

Single-point ground between Pico GND, gate-driver logic GND, and Hall-sensor
supply return. Keep the inverter power ground separate up to that point.
