# STM32 Temperature Cooling Controller

Nucleo-F103RB에서 **내장 온도센서** 또는 **Analog Discovery 2(AD2) 파형** 중 하나를 입력으로 받아, 온도 상승분에 따라 **LD2 점멸 주기**와 **PWM 듀티**를 제어하는 임베디드시스템 텀프로젝트입니다. 같은 온도를 PWM 듀티로 한 번 더 내보내 AD2로 계측하고, 상태는 UART로 출력합니다.

## 시연 동영상

- YouTube: https://youtu.be/HHjyvcFnGUc
- 공개 방식: 전체 공개
- 내용: 실보드 동작(센서 모드, AD2 입력 모드, IWDG 시험), Proteus 시뮬레이션, 설계와 계산 해설

## 스펙

| 항목 | 설정 |
|---|---|
| 보드 / MCU | Nucleo-F103RB (STM32F103RBT6), HAL, PlatformIO |
| 클럭 | HSE 8 MHz (ST-LINK MCO, BYPASS) → PLL ×9 = 72 MHz, APB1 36 MHz, APB2 72 MHz |
| ADC 샘플링 | ADC1 스캔 2채널 (IN0 = PA0, IN16 = 내장 센서), 채널당 **1 kHz** |
| ADC 트리거 | TIM3 TRGO (PSC 71, ARR 999 → 1 kHz), 연속 변환 OFF |
| ADC 타이밍 | ADCCLK 12 MHz, 샘플링 239.5 cycle, 변환 21 µs/채널 |
| PWM | TIM1 CH1 = PA8 (제어 듀티), CH2 = PA9 (온도 표시), PSC 0, ARR 3599 → **20 kHz** |
| UART | USART2 (PA2/PA3), **115200 8N1**, ST-LINK 가상 COM |
| 후보 장치 | **GPIO**, **DMA**, **IWDG** |
| DMA | DMA1 Ch1, ADC1 → `adc_buf[100]` (2채널 × 50샘플), 원형, Half-Word |
| IWDG | LSI 분주 /32, RLR 1249 (공칭 1.0 s) |
| 측정 마커 | PB1 = TIM3 1 ms 토글 (500 Hz), PB0 = DMA 반/완료 토글 (20 Hz), IWDG 시험 시 High |

## 동작 요약

1. **입력 선택**: B1(PC13) 짧게 누르면 `센서 모드 ↔ AD2 모드`가 바뀝니다. 선택되지 않은 채널 값은 제어에 쓰지 않습니다.
   - 센서 모드: 내장 센서(IN16). 모드 진입 1.5 s 뒤의 칩 온도를 기준으로 삼습니다.
   - AD2 모드: AD2 W1 → PA0(IN0). 0~3.3 V ↔ 0~100 °C로 환산하고 기준은 30.0 °C 고정입니다.
2. TIM3가 1 kHz로 ADC를 트리거하고 DMA가 버퍼에 저장합니다. CPU는 **100 ms마다** 채널당 50샘플을 평균해 온도와 기준 대비 상승분(RISE)을 계산합니다.
3. **히스테리시스**: 상승분이 +2.0 °C 이상이면 동작(ON), +1.0 °C 이하이면 정지(OFF), 그 사이는 이전 상태를 유지합니다.
4. 동작 중에는 상승분(+2.0 ~ +10.0 °C)에 비례해 **PA8 듀티 20 → 100 %**, **LD2 주기 1000 → 100 ms**로 바뀝니다. 정지 중에는 듀티 0 %, LD2 2000 ms입니다. PA9 듀티(%)는 온도(°C)와 같습니다.
5. **IWDG 시험**: B1을 3초 이상 길게 누르면 `freeze()`가 인터럽트를 끄고 멈춰 워치독 리프레시가 끊기고, 약 1 s 뒤 MCU가 리셋됩니다. 부팅 시 리셋 원인(`IWDG RESET`, `POWER-ON`, `PIN RESET`)을 UART로 출력합니다. B2(검은 버튼)는 NRST 리셋입니다.

```
[PA0 IN0 (AD2 W1)]    ┐
[내장 센서 IN16]      ┴→ ADC1 (스캔) ←TRGO─ TIM3 1 kHz
                          └→ DMA1 Ch1 (원형) → adc_buf[100] → 100 ms마다 평균
                               └→ 온도 환산 → 상승분 → 히스테리시스
                                    ├→ PA8 PWM 20 kHz (제어 듀티 0 / 20~100 %)
                                    ├→ PA9 PWM 20 kHz (듀티 % = 온도 °C)
                                    ├→ LD2 점멸 (2000 → 1000 ~ 100 ms)
                                    └→ USART2 상태 출력
IWDG: 제어 주기(100 ms) 끝에서만 리프레시 → 정지하면 약 1 s 뒤 리셋
```

핵심 계산식 (코드의 정수 연산과 같습니다):

```
AD2 모드  : temp_x10 = raw × 1000 / 4095,  RISE = temp_x10 − 300
센서 모드 : temp_x10 = (1430 − mV) × 100 / 43 + 250,  RISE = temp_x10 − BASE
듀티      : 20 + 80 × (r − 20) / 80  [%]   (r = clamp(RISE, 20, 100), 0.1 °C 단위)
LD2 주기  : 1000 − 900 × (r − 20) / 80  [ms]
CCR1      : 듀티 × 36,   CCR2 : temp_x10 × 3600 / 1000
```

## 저장소 구성

| 폴더 | 내용 |
|---|---|
| `firmware/` | PlatformIO 프로젝트 (Nucleo-F103RB, STM32Cube HAL). 실보드용 코드 |
| `docs/` | 블록도, 동작 원리와 계산식 요약 (`operation_and_formulas.html`), AD2 측정 캡처 |
| `schematic/` | 배선도 (Nucleo-F103RB ↔ AD2 ↔ PC), Proteus 회로 이미지 |
| `proteus/` | Proteus 프로젝트(STM32F103C8)와 시뮬레이션용 펌웨어 |

## 빌드와 실행

AD2 모드로 시험하려면 AD2 W1(Wavegen)을 PA0(Morpho CN7)에, AD2 GND를 보드 GND에 연결하고, W1 출력은 **0~3.3 V 범위 안**으로 설정한 뒤 B1을 짧게 누릅니다. 연결 상세는 `schematic/`의 배선도를 참고하세요.

## 실측으로 확인한 값 (AD2 WaveForms)

| 항목 | 계산값 | 측정값 |
|---|---|---|
| 샘플링 마커 PB1 | 500 Hz (1 ms 토글) | 500.00 Hz |
| DMA 마커 PB0 | 20 Hz (25 ms 토글) | 20.000 Hz |
| IWDG 리셋 시간 | 약 1.0 s (LSI 40 kHz 가정) | 0.947 s |
| PWM 주파수 (PA8) | 20 kHz | 20.000 kHz |
| PWM 듀티 (PA8, 입력 1.10 V) | 약 34 % | 33.999 % |
| PA9 평균 전압 (입력 1.10 V) | 약 1.10 V (= 3.3 V × 온도 %) | 1.1042 V |

IWDG 시간이 계산과 약 5 % 다른 것은 LSI의 개체 편차(공칭 40 kHz, 허용 30~60 kHz) 때문입니다. 측정 캡처는 `docs/ad2_captures/`에 있습니다.

## Proteus 시뮬레이션 (STM32F103C8)

Proteus에는 F103RB 모델이 없어 **STM32F103C8**(48핀)로 대체했고, 클럭과 분주 값이 실보드와 다릅니다. 사용하는 핀(PA0, PA2/PA3, PA5, PA8, PA9, PB0, PB1, PC13)은 모두 C8에 있어 핀 재배치는 없었습니다.

| 항목 | 실보드 (RB) | Proteus (C8) |
|---|---|---|
| 클럭 | HSE ×9 = 72 MHz | HSI 8 MHz, PLL 없음 |
| ADC 클럭 / 변환 | 12 MHz / 21 µs | 4 MHz / 63 µs |
| TIM3 (1 kHz) | PSC 71, ARR 999 | PSC 7, ARR 999 |
| TIM1 (20 kHz) | ARR 3599 (CCR = 듀티 × 36) | ARR 399 (CCR = 듀티 × 4) |
| USART2 BRR | 0x0138 (+0.16 %) | 0x0045 (+0.64 %) |

PLL 없이 8 MHz로 구성한 이유는 시뮬레이션 속도입니다. Proteus는 실시간의 약 1/11로 동작하므로 72 MHz로 돌리면 더 느려져 시험이 어렵습니다. 그래서 8 MHz 직결로 구성하고 TIM1 ARR을 399로 바꿔 PWM 20 kHz를 유지했습니다.

시뮬레이션에서 되지 않는 부분과 대체 방법:

- **B1 입력**: 핀 전압은 바뀌지만 펌웨어의 입력 값에 반영되지 않았습니다. 시뮬레이션용 코드는 `SIM_VIRTUAL`로 **자동 이벤트**(일정 시간 후 AD2 모드 전환, 일정 시간 후 `freeze()` 호출)를 일으킵니다. 실보드의 B1 동작은 실보드 영상으로 확인합니다.
- **내장 온도센서**: 센서 모드에서 터무니없는 값이 나와 모델이 지원하지 않는 것으로 판단했습니다. AD2 모드는 외부 사인 소스를 PA0에 넣어 ADC → DMA → 제어 경로를 확인했습니다.
- **IWDG**: 정지 후 리셋은 일어나지만 부팅 원인이 `POWER-ON`으로 표시됩니다 (리셋 플래그를 모델이 반영하지 않는 것으로 보입니다).
- **PWM 듀티 확인**: 가상 오실로스코프의 고전위 폭이 터미널 듀티와 반대로 보입니다. 같은 코드로 측정한 실보드 듀티는 터미널 값과 일치하므로 모델의 표시 차이로 판단하고, 시뮬레이션에서는 PWM 주파수(약 49 µs ≈ 20 kHz)만 검증했습니다. 듀티는 실보드 AD2 측정으로 확인합니다.
- **시뮬레이션 속도**: 실시간보다 훨씬 느리게 동작하므로 시간 값은 시뮬레이션 시간 기준입니다.

## 개발 환경

- STM32CubeMX (HAL), PlatformIO, Proteus 8 Professional
- Digilent WaveForms (Analog Discovery 2)
