# smart-goggles

Arduino UNO Q (STM32U585 MCU + Linux)를 활용한 Smart Goggles 팀 프로젝트입니다.

======
- 이지훈
analysis 와 main.py를 추가 했습니다.<br>
inu_log.csv 파일과 simulate.py 는 테스트용 파일입니다. 실제로 작동되는지는 아두이노에 연결해서 확인해야합니다.<br>
======

---

## 1. 시스템 구조 및 Linux Python 담당 기능

본 프로젝트는 Arduino UNO Q 보드의 STM32U585 MCU(스케치)와 온보드 Linux(Python)가 **Arduino Bridge(RPC)**로 통신하며 동작합니다.

### 주요 담당 기능:
1. **Bridge 통신 데이터 수신**:
   - `Bridge.call("imu_ready")`: IMU(MPU-9250/MPU-6050) I2C 준비 상태 확인
   - `Bridge.call("read_imu")`: 가속도(ax,ay,az), 각속도(gx,gy,gz), 온도(temp) 수신
   - `Bridge.call("read_pitch")`: 앞뒤 기울기(pitch) 수신 (실패 시 -999 → 오류로 기록)
   - `Bridge.call("read_heading")`: MCU가 계산한 진북 기준 시계방향 방위각 (0 이상 360 미만, 기준 없음은 -999)
   - `Bridge.call("set_heading", heading)`: 현재 바라보는 방위각을 MCU에 기준으로 설정 (bool 성공 응답)
   - `Bridge.call("set_waypoint", goal_lat, goal_lon, wp_lat, wp_lon, remaining_m)`: 경로 안내 중 경로 위 안내 목표점과 남은 경로 거리 전달 (0.5초마다, bool 성공 응답, 3.3 참고)
   - `Bridge.call("read_gps")`: 길안내에 쓸 수 있는 GPS 위치 (`"lat,lon"`, 없으면 `""`)
   - `Bridge.call("read_gps_status")`: GPS 링크 상태·품질 (`docs/hardware/wiring_guide.md` 참고)
2. **목표 방위각(Target Bearing) 계산**:
   - 구면 삼각법(Great-Circle Forward Azimuth) 기반으로 현재 GPS 위치에서 목표 위치까지의 방위각(0° ~ 359.9°)을 정밀 계산
3. **MCU 방향 수신(Heading Update)**:
   - MCU가 0.1초마다 자이로 적분, 나침반(보정 시), GPS 진행 방향을 합쳐 heading을 계산하고, Python은 `read_heading`으로 받은 값만 사용합니다. Python에서 자이로를 따로 적분하지 않으므로 CSV의 heading이 실제 화살표·진동 안내에 쓰인 값과 같습니다.
   - MCU에 기준이 없을 때(나침반 미보정이고 아직 걷지 않음)만 `GOGGLES_INITIAL_HEADING`을 `set_heading`으로 한 번 전달합니다.
   - 기준이 없거나 사라지면 `waiting_heading` 상태와 조치 방법을 기록하며, IMU/GPS 수집은 계속합니다. 과거 시작 방향을 자동으로 다시 적용하거나 임의 방위각으로 대체하지 않습니다.
4. **목표 방향과 현재 방향의 차이(Angle Error) 계산**:
   - `target_bearing - current_heading`을 계산하고 `-180° ~ +180°` 범위로 정규화 (양수: 우회전 필요, 음수: 좌회전 필요)
5. **표준 `team.csv` 자동 저장**:
   - 필수 6개 컬럼(`timestamp, latitude, longitude, target_bearing, heading, angle_error`)과 IMU 원시 센서 데이터, 실행 상태를 포함하는 하위 호환 표준 포맷
   - UTF-8 인코딩, 최초 헤더 자동 생성, 기존 파일 데이터 보존
6. **부팅 시 자동 실행(Auto-start)**:
   - Linux 부팅 완료 및 Arduino Router 서비스 준비 후 백그라운드 자동 실행 지원 (`auto_start.sh`, `smart-goggles.service`)

---

## 2. 파일 목록 및 역할

| 파일명 | 역할 |
|---|---|
| `main.py` | 프로그램 진입점 및 권장 함수(`read_sensor`, `read_gps`, `calculate_target_bearing`, `update_heading`, `calculate_angle_error`, `save_csv` 등) 구현 |
| `config.py` | 목표 좌표, 주기, GPS 모드, 자이로 바이어스, CSV 경로 등 전역 설정 관리 |
| `navigation.py` | 방위각, 각도 오차, 자이로 적분, GPS/NMEA 파싱 순수 알고리즘 모듈 |
| `bridge_interface.py` | Arduino Bridge 통신 래퍼 및 PC/테스트용 Mock Bridge 계층 |
| `auto_start.sh` | 보드 부팅 자동 실행, 중복 실행 방지(PID), 프로세스 시작/중지/상태 관리 쉘 스크립트 |
| `smart-goggles.service` | systemd 등록용 서비스 유닛 파일 |
| `install_autostart.sh` | 보드에서 원클릭으로 systemd 서비스를 등록 및 활성화하는 스크립트 |
| `test_smart_goggles.py` | 센서/GPS, MCU 방향 수신, 기준 설정 및 통신 실패에 대한 단위/통합 테스트 |
| `sketch/sketch.ino` | MCU (STM32U585) 펌웨어: IMU, GPS, OLED, 진동모터, 길안내, Bridge RPC 제공 |
| `sketch/gps_nmea.h` | GPS NMEA 해석·품질 판정 (하드웨어 의존 없음, PC에서 단위 테스트) |
| `tests/gps_nmea_test.cpp` | `gps_nmea.h` C++ 단위 테스트 (실측 NMEA 문장 사용) |
| `test_gps.py` | GPS 테스트: C++ 파서 빌드·실행, `read_gps_status` 파싱, GPS 링크 감시 로그 |
| `docs/hardware/wiring_guide.md` | **하드웨어 결선·조립·출하 점검·고장 진단 가이드** |
| `diagnostics/gps/run_selftest.sh` | PC에서 adb로 실행하는 GPS 자가진단 (출하 점검용) |
| `analysis/analyze_csv.py` | 팀 표준 CSV 및 imu_log 분석 도구 |
| `analysis/simulate.py` | 가상 센서 데이터 시뮬레이션 스크립트 |

---

## 3. 설정 (`config.py`) 및 환경 변수

하드웨어나 팀 규격이 확정되지 않은 설정값은 `config.py` 또는 환경 변수로 손쉽게 조정할 수 있습니다.

```bash
# 목표 GPS 위치 (위도, 경도)
export GOGGLES_TARGET_LAT=37.4963
export GOGGLES_TARGET_LON=126.9572

# 실제 현재 바라보는 방위각 (도 단위: 진북 0, 동 90, 남 180, 서 270)
# 나침반을 보정했다면 필요 없음. 아래 예시는 진북을 향한 상태에서 시작할 때만 사용
export GOGGLES_INITIAL_HEADING=0.0

# GPS 수신 방식: "bridge" | "mock" | "serial" | "none"
export GOGGLES_GPS_SOURCE="bridge"

# MPU-6050 Z축 자이로 오프셋 바이어스 (deg/s)
export GOGGLES_GYRO_Z_BIAS=0.0
```

---

### 3.1 기준 방향(heading) 설정

MCU는 아래 중 하나가 있으면 스스로 방향을 잡습니다. 위에서부터 권장 순서입니다.

1. **나침반 보정 (MPU-9250)**: 조립한 고글로 한 번만 하면 이후 켜자마자 진북 방향을 압니다.
   보드의 앱 컨테이너에서 `python compass_calibration.py --declination -9 --forward-axis X`를 실행하고 30초 동안 고글을 세 축으로 돌립니다.
   자기 편각은 한국 기준 약 -9°(서편)이고, 정면 축은 조립 방향에 따라 다릅니다. 보정값은 `compass_calibration.json`에 저장되고 앱이 시작할 때마다 자동으로 적용됩니다.
2. **걷기**: GPS 위치가 잡힌(FIX) 상태로 초속 0.8 m 이상 걸으면 GPS 진행 방향으로 heading을 잡습니다.
3. **직접 지정**: 외부 나침반으로 바라보는 방위각을 확인해 `GOGGLES_INITIAL_HEADING`에 넣고, 그 방향을 유지한 채 프로그램을 시작합니다.
   ```bash
   # 예: 고글을 동쪽(90도)으로 향한 상태에서 실행
   GOGGLES_INITIAL_HEADING=90 python main.py
   ```
   초기 기준 설정은 프로세스 시작 후 한 번만 시도합니다. 설정이 적용된 뒤 응답만 유실됐을 수 있으므로, 통신 오류가 나도 같은 시작 방향을 자동으로 다시 보내지 않습니다.

CSV의 `status`는 정상 항법 시 `ok`, 방향 기준 대기 시 `waiting_heading`, GPS 미수신 등으로 목표 방위각을 계산할 수 없을 때 `waiting_gps`, RPC/데이터 오류 시 `error`입니다.
대기 원인은 기존 `error` 컬럼과 로그에 표시되며 CSV 컬럼 규격은 그대로입니다. IMU의 NaN/무한대, 피치 오류(-999 포함), CSV 저장 실패도 오류로 보고합니다.

Bridge 호출과 `provide_safe`의 실행 방식은 [Arduino 공식 Bridge API](https://docs.arduino.cc/software/app-lab/bridge/bridge-api/)를 기준으로 합니다.

### 3.2 고글 조작 (터치센서 · OLED 메뉴 · 휴대폰 관리 화면)

| 조작 (터치센서 D2) | 메뉴가 닫혀 있을 때 | 메뉴 안에서 |
|---|---|---|
| 탭 | 상태 보기 (Wi-Fi·IP) | 다음 항목 |
| 두 번 톡톡 | 메뉴 열기 | 뒤로 / 닫기 |
| 1초 누르기 | – | 실행 |
| 5초 누르기 | Wi-Fi 설정 모드 켜기/끄기 (비상용) | – |

메뉴: `ADMIN QR`(관리 화면 접속) · `COURSES`(데모 코스로 목적지 바꾸기) · `VIBRATION`(진동 시험) · `SYSTEM INFO` · `WIFI SETUP` · `CLOSE`

- **Wi-Fi 자동 연결·설정 모드** (`wifi/goggles_wifi.py`, 보드 호스트의 systemd user 서비스): 저장된 Wi-Fi(시연용 핫스팟 등)에 자동 연결하고, 없으면 설정용 Wi-Fi `SG-SETUP-xxxx`를 열어 OLED에 접속 QR을 띄웁니다. 휴대폰으로 QR을 찍고 설정 페이지에서 핫스팟 이름·비밀번호를 넣으면 고글이 그 Wi-Fi로 옮겨 갑니다.
- **관리 화면** (`web_admin.py`, `http://<고글 IP>`): 메뉴의 `ADMIN QR`을 휴대폰으로 찍어 접속(일회용 코드 → 12시간 세션). 실시간 지도, GPS·나침반·Wi-Fi 상태, **지도를 탭해 목적지 설정**(재시작 뒤에도 유지), **데모 코스 저장·선택**, Wi-Fi 설정 모드 시작.
- **한글 화면**: 메뉴·안내·QR 화면은 Linux가 갈무리 글꼴(SIL OFL 1.1, `fonts/`)로 그려 바뀐 부분만 MCU로 보내고(`oled_canvas.py`, `oled_screens.py`), 길안내 화면은 Linux 없이도 동작하도록 MCU가 직접 그립니다(`sketch/oled_font_ko.h`). 펌웨어 문구를 바꾸면 `python3 tools/build_mcu_font.py`를 실행하세요.
- **보드 배포**: `deploy/deploy.sh` 한 번으로 펌웨어·Python·Wi-Fi 서비스·`app.yaml`(포트 80)을 보냅니다. 보드의 목적지·코스·나침반 보정·CSV·로그는 건드리지 않습니다.

### 3.3 경로 안내 (TMAP 보행자 경로 API)

`GOGGLES_ROUTE_PROVIDER=none`(기본)이면 지금처럼 목적지까지 **직선 거리·방위**로 안내합니다. `tmap`이면 `route_guidance.py`가 **TMAP 보행자 경로안내 API**(SK open API)로 도보 경로를 받아, 현재 위치를 경로 위에 투영해 **경로를 따라 남은 거리**와 경로 위 15 m 앞의 **안내 목표점**을 계산합니다.

연결 방식 (`main.py`의 `update_route`, 스케치의 `set_waypoint`)
- `main.py`가 0.5초마다 `set_waypoint(목적지, 안내 목표점, 남은 경로 거리)`를 MCU로 보냅니다. MCU는 화살표·진동을 안내 목표점 쪽으로 돌리고, 화면·`read_nav`의 거리는 남은 경로 거리를 보여 줍니다.
- **도착 판정은 최종 목적지(`set_target`)까지의 직선 거리**로만 합니다. 안내 목표점을 `set_target`으로 보내면 목표점에 다가갈 때마다 "도착"이 떠서 쓰면 안 됩니다 (시뮬레이션: L자 340 m 경로에서 가는 도중 46번).
- 관리 화면·코스에서 목적지를 바꾸면(`web_admin.set_target` → 컨트롤러 목적지) 다음 주기에 경로를 새로 받습니다. 목적지가 막 바뀐 직후 옛 경로의 목표점이 도착하면 MCU가 목적지가 다르다며 무시합니다.
- 경로 요청이 실패하거나 앱이 멈춰 `set_waypoint`가 3초(`ROUTE_STALE_MS`) 동안 오지 않으면 MCU는 스스로 목적지 직선 안내로 돌아갑니다.
- `set_waypoint`가 없는 옛 스케치면 경고를 한 번 남기고 직선 안내로 계속합니다 (스케치를 업로드하세요).

| 환경 변수 | 설명 |
| --- | --- |
| `GOGGLES_ROUTE_PROVIDER` | `tmap` / `none`(직선 안내). 설정하지 않으면 appKey가 있을 때 `tmap`, 없으면 `none` |
| `GOGGLES_TMAP_APP_KEY` | SK open API 콘솔에서 발급한 appKey. 대신 **`tmap_app_key` 파일**(키 한 줄)을 레포 폴더에 두면 됨: `.gitignore`에 있어 커밋되지 않고, `deploy/deploy.sh`가 보드 `run/`에 복사함. **키를 코드·저장소·채팅방에 넣지 말 것** |
| `GOGGLES_TMAP_SEARCH_OPTION` | `0` 추천(기본), `4` 추천+대로우선, `10` 최단, `30` 최단거리+계단제외 |

연결 확인 (보드 없이 PC에서도 가능): `python3 tools/route_probe.py [출발위도 출발경도 도착위도 도착경도]` → 경로 거리와 직선 거리를 비교해 출력합니다.

- SK open API 콘솔(openapi.sk.com)에서 앱을 만들고 **TMAP 보행자 경로안내** 상품을 사용 신청해야 합니다. 신청하지 않았거나 키가 틀리면 HTTP 401/403이 납니다.
- 요청은 `POST https://apis.openapi.sk.com/tmap/routes/pedestrian?version=1`, 응답은 GeoJSON입니다. `LineString` 구간 좌표를 순서대로 이어 경로를 만들고, 첫 피처의 `totalDistance`·`totalTime`을 함께 씁니다.
- 경로에서 30 m 넘게 벗어나면 경로를 다시 요청합니다(최소 30초 간격, `config.py`의 `ROUTE_*`). 무료 호출량이 정해져 있으니 재요청 간격을 너무 줄이지 마세요.

---

## 4. 실행 및 테스트 방법

### 4.1 PC 및 테스트 환경에서 단위 테스트 실행
하드웨어 연결 없이 센서/GPS 기능, MCU 방향 수신·초기화·실패/복구 시나리오를 검증할 수 있습니다.

```bash
python3 -m unittest          # test_smart_goggles + test_gps + test_route_guidance + test_route_connect (C++ 컴파일러가 있으면 gps_nmea.h 테스트도 실행)
```

### 4.1.1 보드에서 GPS 자가진단 (USB + adb)
```bash
diagnostics/gps/run_selftest.sh                # 배선·수신 점검 (실내 가능)
diagnostics/gps/run_selftest.sh --require-fix  # 야외: 위치 확정까지 점검
```
결선과 점검 기준은 `docs/hardware/wiring_guide.md`를 따릅니다.

### 4.2 메인 프로그램 직접 실행 (포그라운드)
```bash
python main.py
```

### 4.3 생성된 CSV 분석
```bash
python analysis/analyze_csv.py team.csv
```

---

## 5. Arduino UNO Q 보드 배포 및 자동 실행 등록

### 5.1 스크립트 실행 권한 부여
```bash
chmod +x auto_start.sh install_autostart.sh
```

### 5.2 부팅 시 자동 실행 서비스 등록 (권장: systemd)
Arduino UNO Q 터미널에서 다음 명령을 실행하면 부팅 완료 후 자동으로 백그라운드 실행됩니다.

```bash
sudo ./install_autostart.sh
```

### 5.3 서비스 관리 및 로그 확인
```bash
# 서비스 상태 확인
sudo systemctl status smart-goggles.service

# 실시간 로그 확인
tail -f logs/smart_goggles.log

# 에러 로그 확인
tail -f logs/smart_goggles.err.log

# 서비스 중지 및 재시작
sudo systemctl stop smart-goggles.service
sudo systemctl restart smart-goggles.service
```

### 5.4 수동 백그라운드 관리 (`auto_start.sh` 직접 사용 시)
```bash
./auto_start.sh start    # 백그라운드 실행
./auto_start.sh status   # 상태 확인
./auto_start.sh stop     # 프로세스 종료
```

---

## 6. 하드웨어 연동 시 확인 필요 사항 (Checklist)

1. **GPS 모듈 연결 경로 확인**:
   - MCU에 연결되어 `sketch.ino`의 Bridge(`read_gps`)로 전달되는지,
   - Linux 프로세서의 USB-to-Serial(`/dev/ttyACM0` 등)로 직접 연결되는지 확인 후 `config.py`의 `GPS_SOURCE` 조정 필요.
2. **초기 절대 방위각(Initial Heading) 결정 방식**:
   - 3.1절 참고. MPU-9250은 나침반 보정으로 해결했습니다. 나침반이 없는 MPU-6050이면 걷기(GPS 진행 방향) 또는 `GOGGLES_INITIAL_HEADING`이 필요합니다.
3. **자이로 드리프트 캘리브레이션**:
   - 센서 부착 방향 및 고글 착용 시 Z축이 상방을 향하는지 축 방향 일치 여부 확인 필요.
   - 장시간 주행 시 누적 오차를 줄이기 위해 정지 상태에서 `GYRO_Z_BIAS` 보정값 측정 권장.
