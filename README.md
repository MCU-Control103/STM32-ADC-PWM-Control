# STM32-ADC-PWM-Control

> NUCLEO-F103RB에서 TIM3 1 kHz 트리거로 ADC를 DMA 원형 버퍼에 샘플링하고, 그 평균으로 TIM1 20 kHz PWM 듀티와 경고 LED를 제어하며, USART2(115200 8N1) 명령으로 모드·듀티·임계값을 바꾸는 연계 제어 시스템

![데이터 흐름 블록도](docs/images/block_diagram.png)

## 1. 사양 (필수 3종 + 후보 2종)

| 구분 | 주변장치 | 핀 (Nucleo) | 핵심 설정 |
|---|---|---|---|
| 필수 | **ADC1** IN0 | PA0 (A0) | 12-bit, 55.5 cycles, ADCCLK 72/6 = 12 MHz, 외부 트리거 TIM3_TRGO → **1 kHz** 샘플링, 시작 시 보정 |
| 필수 | **TIM1** CH1 PWM | PA8 (D7) | PSC 0, ARR 3599 → 72 MHz / 3600 = **20 kHz**, PWM1, 극성 High, MOE = 1, 듀티 분해능 1/3600 (≈ 11.8 bit) |
| 필수 | **USART2** | PA2 / PA3 (ST-LINK VCP) | **115200 bps 8N1**, 1바이트 수신 인터럽트 + 128 B 링버퍼, 1 s 상태 보고 |
| 후보 ① | **DMA1** Channel1 | — | ADC1 DR → `adc_buf[64]`, Half-word, Circular, HT/TC 인터럽트 (32 ms마다 32개 평균) |
| 후보 ② | **GPIO** | PB0 (A3), PA5 (D13 / LD2) | PB0: TIM3 Update마다 토글 → 500 Hz (샘플링 시점 확인), PA5: 측정 전압 ≥ LIMIT이면 LD2 ON |
| 공통 | TIM3 / RCC | — | HSE 8 MHz BYPASS × 9 = 72 MHz, APB1 36 MHz, TIM3 PSC 71, ARR 999 → 1 kHz, TRGO = Update |

## 2. 동작 요약

1. TIM3 Update(1 ms) → TRGO → ADC1 변환 → DMA가 `adc_buf[64]`에 원형 저장 (CPU 개입 없음)
2. 버퍼 절반(HT)·끝(TC) 인터럽트마다 32개 평균 → `mV = ADC × 3300 / 4095`
3. **AUTO 모드**: `CCR1 = ADC × 3600 / 4095` (입력 전압에 비례한 듀티) / **수동 모드**: `CCR1 = 듀티 × 3600 / 100`
4. `mV ≥ LIMIT`(기본 2500 mV)이면 LD2 ON + `Warning=ON`
5. USART2 명령 (Enter로 끝냄, 펌웨어가 받은 줄을 먼저 echo). 전체 흐름은 [소프트웨어 흐름도](docs/images/software_flow.png) 참고

| 명령 | 동작 | 응답 |
|---|---|---|
| `AUTO` | ADC 비례 듀티 | `OK: AUTO MODE` |
| `PWM n` (0~100) | 수동 듀티 n % | `OK: MANUAL PWM` / `ERROR: PWM 0~100` |
| `LIMIT n` (0~3300) | 경고 임계값 n mV | `OK: LIMIT UPDATED` / `ERROR: LIMIT 0~3300` |
| `STATUS` | 현재 상태 | `Mode=AUTO Voltage=2824 mV Duty=85% Limit=2500 mV Warning=ON` |
| `HELP` | 명령 목록 | `AUTO \| PWM 0~100 \| LIMIT 0~3300 \| STATUS \| HELP` |

1초 보고 예: `ADC=1489 Voltage=1199 mV Duty=36% Warning=OFF DMA=31`

## 3. 시연 영상

- YouTube: https://www.youtube.com/watch?v=7VKVmobAhxU (3분 54초)
- 공개 방식: **전체 공개**
- 구성: 설계 해설 → Proteus 시뮬레이션 → NUCLEO-F103RB + Analog Discovery 2 실측 → 디버깅 → 결과 비교

## 4. 검증 결과 (Analog Discovery 2 실측)

| 항목 | 계산 | 실측 |
|---|---|---|
| PWM 주파수 | 20.000 kHz (50.000 µs) | 20.000 kHz, 50.000 ~ 50.001 µs |
| AUTO 듀티 (입력 DC 1.2 V) | 36.36 % (CCR 1309) | 36.358 ~ 36.389 % (CCR 1309/1310에 해당, 한 번 36.442 %) |
| 수동 PWM 75 / 25 | 75.000 % / 25.000 % | 74.997 ~ 74.999 % / 24.996 ~ 24.999 % |
| 샘플링 표시 PB0 | 500 Hz, High 1 ms | 499.98 ~ 500.01 Hz, High 0.99994 ~ 1.0001 ms |
| ADC (1.2 V) | 1489.1 | 1489 ~ 1492 |
| ADC (2.8 V) | 3474.5 | 3485 ~ 3505 (0.30 ~ 0.88 % 높음, 원인 미확인) |

![AD2 PWM 측정](docs/images/ad2_pwm_auto_1v2.png)
![AD2 PB0 측정](docs/images/ad2_pb0_500hz.png)

## 5. 저장소 구조

```
README.md
docs/            계산 근거, 디버깅 요약, 그림
firmware/        PlatformIO + STM32Cube HAL 프로젝트 (CubeMX: ADC_DMA_TimTrigger.ioc)
  Core/Src/main.c   사용자 코드는 USER CODE BEGIN/END 영역
simulation/      Proteus 8.17 프로젝트 (ADC_PWM_Control.pdsprj, STM32F103C8 모델)
schematic/       Proteus 회로 그림, 실보드 배선도
```

- [계산 근거](docs/calculations.md): 식 → 대입 → 결과 → 레지스터·설정값
- [디버깅 요약](docs/debugging.md): 증상, 확인 방법, 원인, 조치, 커밋

## 6. 빌드와 실행

```
cd firmware
pio run                      # 빌드
pio run -t upload            # ST-LINK 업로드
pio device monitor           # 115200 bps (platformio.ini의 monitor_port를 자기 PC 포트로 변경)
```

- Proteus: 먼저 `firmware`를 빌드해야 `simulation/ADC_PWM_Control.pdsprj`가 상대 경로 `..\firmware\.pio\build\nucleo_f103rb\firmware.elf`를 불러올 수 있다 (ELF는 저장소에 포함하지 않음).
- Proteus U2 속성: OSC Frequency = 72000000 (0이나 8 MHz로 두면 타이밍이 약 8~9배 느려짐).

## 7. 회로도와 배선 (Analog Discovery 2)

| AD2 | Nucleo | 신호 |
|---|---|---|
| W1 | A0 (PA0) | 입력 DC 0~3.3 V |
| 1+ / 1− | D7 (PA8) / GND | PWM |
| 2+ / 2− | A3 (PB0) / GND | 샘플링 토글 |
| GND | GND | 공통 접지 |

![실보드 배선도](schematic/real_board_wiring.png)

Proteus 회로 (STM32F103C8 모델):

![Proteus 회로도](schematic/proteus_schematic.png)

## 8. 알려진 제한

- Proteus F103C8 모델의 가상 오실로스코프에서 PWM High 구간이 `100 − 듀티`로 보임 (실보드 AD2 측정은 정상, 원인 미확정)
- UART 프레임을 AD2 Logic으로 D1에서 캡처하지 못함 (NUCLEO 기본 솔더 브리지 설정에서 PA2는 D1과 분리된 것으로 추정) → PC 터미널로 검증
- 1초 보고가 입력 중인 줄 사이에 출력되어 Enter 없이 다시 입력하면 명령이 이어 붙음 (개선 예정)
