# 계산 근거 (식 → 대입 → 결과 → 레지스터·설정값)

| # | 항목 | ① 식 | ② 대입 | ③ 결과 | ④ 레지스터·설정값 |
|---|---|---|---|---|---|
| C1 | SYSCLK | f_HSE × PLLMUL | 8 MHz × 9 | **72 MHz** | RCC_HSE_BYPASS, PLLMUL = ×9, FLASH_LATENCY_2 |
| C2 | 버스·타이머 클럭 | PCLKx = HCLK / PPREx, APB 분주 ≠ 1이면 f_TIM = 2 × PCLK | 72/1, 72/2, 2 × 36 | PCLK2 72 MHz, PCLK1 36 MHz, f_TIM1 = f_TIM3 = 72 MHz | APB1 = RCC_HCLK_DIV2, APB2 = RCC_HCLK_DIV1 |
| C3 | ADC 클럭 | PCLK2 / ADCPRE | 72 MHz / 6 | **12 MHz** (≤ 14 MHz) | RCC_ADCPCLK2_DIV6 |
| C4 | 변환 시간 | (Ts + 12.5) / f_ADC | (55.5 + 12.5) / 12 MHz | **5.667 µs** | ADC_SAMPLETIME_55CYCLES_5 |
| C5 | 샘플링 주파수 (채널당) | f_s = f_TRGO (트리거 1회에 모든 채널을 1번씩 변환하므로 채널 수로 나누지 않음) | f_TRGO = 1000 Hz (C7) | **1 kHz** (1채널, 요구 ≥ 1 kHz) | EXTSEL = TIM3_TRGO, SCAN off, CONT off |
| C6 | 전압 환산 | mV = ADC × 3300 / 4095 | 1.2 V → 1.2 / 3.3 × 4095 | ADC 1489.1, LSB 0.806 mV | 12-bit 오른쪽 정렬 |
| C7 | TIM3 Update | f_TIM3 / ((PSC+1)(ARR+1)) | 72 MHz / (72 × 1000) | **1000 Hz** | PSC = 71, ARR = 999, MMS = Update |
| C8 | PB0 토글 | f_UEV / 2 | 1000 / 2 | **500 Hz**, High 1 ms | GPIO 출력 PP, Update 인터럽트에서 토글 |
| C9 | PWM 주파수 | f_TIM1 / ((PSC+1)(ARR+1)) | 72 MHz / (1 × 3600) | **20 kHz** (50 µs) | PSC = 0, ARR = 3599, PWM1, BDTR.MOE = 1 |
| C10 | 듀티 분해능 | 1 / (ARR+1), log2(ARR+1) | 1 / 3600, log2 3600 | 0.0278 %, ≈ 11.8 bit | CCR1 = 0 ~ 3600 |
| C11 | 수동 CCR | D × (ARR+1) / 100 | 75 × 3600 / 100 | **CCR 2700** (25 % → 900) | `__HAL_TIM_SET_COMPARE` |
| C12 | AUTO CCR | ADC × (ARR+1) / 4095 | 1489 × 3600 / 4095 | **CCR 1309 → 36.36 %** | 32 ms마다 갱신 |
| C13 | DMA 주기 | N_SCAN / f_s | 32 / 1000 Hz | 32 ms, **31.25 회/s** | BUF_LEN 64, Circular, HT/TC |
| C14 | UART BRR | PCLK1 / (16 × baud) | 36 MHz / (16 × 115200) = 19.531 | 가수 19, 소수 8/16 → **BRR 0x138**, 실제 115384.6 bps (+0.16 %) | 115200 8N1, OVER16 |
| C15 | 문자 시간 | 10 bit / baud | 10 / 115200 | 86.8 µs/문자, 보고 1줄(54자) ≈ 4.7 ms | 링버퍼 128 B ≈ 11.1 ms |

![타이밍도](images/timing.png)
