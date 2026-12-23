# I2C Master Core IP (Verilog-2001)

I2C 기반 센서(MPU6050 IMU, BMP280, OLED, EEPROM 등) 제어에 바로 재사용할 수 있도록 설계한 **범용 I2C Master 핵심 IP 코어**입니다.  
**Digilent Zybo Z7-10 (125 MHz)** 환경을 기본 파라미터로 작성되었으며, `CLK_FREQ`와 `I2C_FREQ` 파라미터만 변경하여 Standard Mode(100 kHz) / Fast Mode(400 kHz) 등에 그대로 적용할 수 있습니다.

---

## 주요 스펙 (Specifications)

| 항목 | 사양 |
| :--- | :--- |
| **HDL** | Verilog-2001 |
| **지원 트랜잭션** | 레지스터 기반 Single-Byte Write / Read (**Repeated START** 지원) |
| **기본 클럭 / I2C 속도** | 125 MHz / 100 kHz (파라미터화, 올림 분주 적용 → 실제 99.84 kHz, 오차 -0.16%) |
| **타이밍 구조** | 4-Phase Quarter-Tick (100 kHz Standard Mode `t_LOW`, `t_HIGH`, `t_HD;STA`, `t_SU;STA`, `t_SU;STO`, `t_BUF` 규격 충족) |
| **버스 인터페이스** | `io_scl`, `io_sda` 모두 **Open-Drain** (`1'b0` / `1'bz`), 외부 `i_sda_in` **2-FF Synchronizer** 적용 |
| **에러 처리** | 어느 단계에서든 Slave NACK 감지 시 즉시 `o_ack_error = 1` 및 자동 `STOP` 후 버스 해제 |
| **합성 결과 (Zybo Z7-10)** | **93 LUTs / 93 FFs** (`IOBUF` 1, `OBUFT` 1), 0 Errors / 0 Critical Warnings |
| **검증 환경** | Vivado Simulator (`xsim` 2022.1) — 모듈별 단위 테스트벤치 + 가상 센서 Slave 통합 검증 |

---

## 디렉터리 및 모듈 구조

```text
i2c/
├── rtl/
│   ├── i2c_clk_gen.v      # 4-Phase Quarter-Tick 생성기 (올림 분주, i_en 위상 정렬)
│   ├── i2c_byte_ctrl.v    # 저수준 버스 엔진 (START/RESTART/WRITE/READ/STOP + 2-FF Sync)
│   └── i2c_master.v       # 최상위 Top 모듈 (레지스터 Read/Write 9-State FSM + Open-Drain)
├── sim/
│   ├── tb_i2c_clk_gen.v   # i2c_clk_gen 단위 검증 Testbench
│   ├── tb_i2c_byte_ctrl.v # i2c_byte_ctrl 단위 검증 Testbench (5개 명령 전수 검증)
│   └── tb_i2c_master.v    # 가상 센서 Slave(0x68) 연동 시스템 통합 검증 Testbench
├── create_project.tcl     # Vivado 프로젝트 초기 생성 스크립트
├── add_step2.tcl          # Step 2 (i2c_byte_ctrl) Vivado 등록 스크립트
├── add_step3.tcl          # Step 3 (i2c_master) Vivado 등록 스크립트
└── .gitignore             # Vivado 빌드/캐시 임시 파일 제외
```

### 아키텍처 개요

```text
                 ┌────────────────────────┐
                 │      i2c_clk_gen       │
                 │  (4x Quarter-Bit Tick) │
                 └───────────┬────────────┘
                             │ w_tick_4x
                             ▼
┌─────────────────┐  cmd   ┌───────────────────┐  scl_oe / sda_oe  ┌──────────────┐
│   i2c_master    ├───────►│   i2c_byte_ctrl   ├──────────────────►│ Open-Drain   │
│ (9-State Trans. │◄───────┤ (START/RESTART/   │◄──────────────────┤ io_scl,      │
│   FSM + Latch)  │  done  │  WRITE/READ/STOP) │      sda_in       │ io_sda       │
└─────────────────┘        └───────────────────┘   (2-FF Sync)     └──────────────┘
```

---

## 포트 인터페이스 (`i2c_master`)

| 포트명 | 방향 | 폭 | 설명 |
| :--- | :---: | :---: | :--- |
| `i_clk` | Input | 1 | 시스템 클럭 (기본 125 MHz) |
| `i_rst_n` | Input | 1 | 비동기 Active-Low 리셋 |
| `i_start` | Input | 1 | 트랜잭션 시작 트리거 (1-clock 펄스, `o_busy == 0`일 때 인가) |
| `i_rw` | Input | 1 | 동작 모드 (`0`: Write, `1`: Read) |
| `i_slave_addr` | Input | 7 | 대상 Slave의 7비트 고유 주소 |
| `i_reg_addr` | Input | 8 | Slave 내부 레지스터 주소 |
| `i_tx_data` | Input | 8 | Write 시 기록할 8비트 데이터 |
| `o_rx_data` | Output | 8 | Read 시 수신한 8비트 데이터 |
| `o_busy` | Output | 1 | 통신 진행 중 플래그 (`1`: Busy, `0`: Idle) |
| `o_done` | Output | 1 | `STOP` 완료 시 발생하는 1-clock 펄스 |
| `o_ack_error` | Output | 1 | Slave NACK 발생 시 `1` 래치 (다음 `i_start` 시 자동 클리어) |
| `io_scl` | Inout | 1 | I2C 직렬 클럭 핀 (Open-Drain, 외부 풀업 저항 필요) |
| `io_sda` | Inout | 1 | I2C 양방향 데이터 핀 (Open-Drain, 외부 풀업 저항 필요) |

---

## 시뮬레이션 검증 결과 (Vivado `xsim` 2022.1)

1. **단위 검증 (`tb_i2c_clk_gen.v`)**: Idle 무출력, `QUARTER_DIV = 313` 정밀 주기(1-clk 펄스), `i_en` 재시작 시 위상 초기화 확인 (`err_cnt = 0`)
2. **단위 검증 (`tb_i2c_byte_ctrl.v`)**: `START`, `WRITE`(ACK/NACK), `RESTART`, `READ`(Master ACK/NACK), `STOP` 7개 항목 전수 검증 (`err_cnt = 0`)
3. **시스템 통합 검증 (`tb_i2c_master.v`)**: 가상 MPU6050형 센서 Slave(`7'h68`) 연동 — `WHO_AM_I(0x75)` Read, 단일/다중 레지스터 Write & Read-Back, 잘못된 주소(`7'h50`) NACK 에러 처리 및 정상 복구 검증 (`err_cnt = 0`)
