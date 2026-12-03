/*
 * sketch.ino  —  Arduino UNO Q (MCU 쪽, STM32U585)  Smart Goggles 통합 펌웨어
 * MPU-6050/MPU-9250 + GPS + OLED 화살표 + 좌/우 진동모터, 실내 책상 디버깅용 가상 GPS(Mock) 포함
 * 코드 컨벤션: snake_case, 절차지향 (클래스 없이 함수 + 전역 상태)
 * 필요한 라이브러리: Arduino_RouterBridge, Wire, SPI 뿐 (모두 기본 포함, OLED·GPS 라이브러리 설치 불필요)
 *
 * ── 동작 (0.1초마다) ─────────────────────────────────
 *   ① IMU 읽기 → 자이로를 적분해 지금 바라보는 방향(heading) 추정
 *   ② GPS 위치(실제 또는 가상) → 목적지까지 거리와 방위각(bearing) 계산
 *   ③ angle error = bearing − heading (+면 오른쪽, −면 왼쪽으로 돌아야 함) 으로 방향 이탈 판단
 *   ④ OLED: 목적지 쪽을 가리키는 화살표 + 거리 / 진동모터: 돌아야 하는 쪽이 울림
 *
 * ── 배선 (결선도 rev 3.0, UNO Q 핀은 3.3V 로직) ──────
 *   MPU-6050/9250 : VCC→3.3V  GND→GND  SDA→헤더 SDA(D20)  SCL→헤더 SCL(D21)  AD0→GND (주소 0x68, AD0=HIGH면 0x69, A4/A5 아님)
 *   OLED     : Waveshare 1.51인치 투명 OLED (SSD1309), 4선 SPI (출고 기본값)  VCC→3.3V  GND→GND
 *              DIN→D11  CLK→D13  CS→D10  DC→D7  RES(RST)→D8
 *              ※ 뒷면 0Ω 저항을 옮겨 I2C로 바꾼 모듈이면 OLED_USE_SPI를 0으로 하고 SDA/SCL에 연결
 *   GPS      : GND→GND  GPS의 TX→D0(RX, 실크 "RX←0")   VCC→5V 또는 3.3V (GY-GPS6MV2 계열은 레귤레이터 내장)
 *              ※ GPS의 TX를 D1(TX)에 꽂으면 신호가 눌려 아무것도 안 들어옴 (화면: "NO DATA FROM GPS")
 *              ※ GPS의 RX는 연결하지 않음 (스케치는 GPS로 아무것도 보내지 않고, D1은 부팅 로그가 나가는 핀)
 *              자세한 결선·점검 절차: docs/hardware/wiring_guide.md
 *   터치센서 : TTP223  VCC→3.3V(5V 금지: 출력이 VCC 전압이라 3.3V 핀에 5V가 들어감)  GND→GND  I/O→D2
 *              기본 설정(점퍼 A·B 열림) = 손이 닿으면 HIGH, 떼면 LOW (TOUCH_ACTIVE_LOW로 반대 극성 지원)
 *   진동모터 : 왼쪽 D5, 오른쪽 D6 → 트랜지스터(모터 드라이버) 모듈의 신호 입력
 *              ※ 모터를 핀에 직접 연결하면 안 됨 (모터가 핀이 낼 수 있는 전류보다 많이 씀)
 *
 * ── GPS 모드 (GPS_MODE) ─────────────────────────────
 *   0 = 실제 GPS (기본값, 출하용): 위치는 GPS 모듈에서만 받음. 배선이 잘못되면 화면에 원인이 바로 표시됨
 *   1 = 항상 가상 GPS : GPS 모듈 없이 책상에서 테스트할 때
 *   2 = 자동 (개발용): 가상 GPS로 시작했다가 D0로 체크섬이 맞는 NMEA가 들어오면 실제 GPS로 바뀜
 *       ※ 배선이 끊겨 있으면 가상 좌표로 계속 안내하므로 실사용 펌웨어에는 쓰지 말 것
 *   리눅스에서 set_gps_mock(True/False)를 호출하면 그 값으로 고정됨 (자동 전환 끝)
 *   지금 모드는 화면 맨 아래("MOCK GPS" / "S08 H1.2")와 read_nav의 mock 칸에서 확인
 *
 * ── GPS 수신 처리 (gps_nmea.h, PC 단위 테스트: tests/gps_nmea_test.cpp) ──
 *   · 체크섬이 맞는 RMC·GGA·GSV만 씀. 깨진 문장·너무 긴 줄·이상한 글자는 버리고 개수를 셈
 *   · 길안내에 쓰는 위치의 조건: fix 품질 1/2/4/5, 사용 위성 GPS_MIN_SATS개 이상, HDOP GPS_MAX_HDOP 이하,
 *     마지막 위치가 GPS_TIMEOUT_MS 안에 들어옴. 하나라도 어긋나면 WEAK_FIX로 보고 안내를 멈춤
 *   · 1초에 GPS_MAX_SPEED_MPS보다 많이 튀는 위치는 버림 (연속 GPS_MAX_JUMP_REJECTS번이면 받아들임)
 *   · 링크 상태: NO_SIGNAL(바이트 없음) / GARBLED(문장 깨짐) / NO_FIX / WEAK_FIX / FIX → 화면·read_gps_status에 표시
 *   · GPS_AUTOBAUD = 1이면 GARBLED가 이어질 때 9600 → 38400 → 115200 → 57600 → 4800 순서로 바꿔 봄
 *
 * ── 가상 GPS ─────────────────────────────────────────
 *   GPS 모듈 없이 책상에서 테스트하는 모드
 *   · 시작 위치 = MOCK_START_LAT/LON, 부팅 때 바라보는 방향 = MOCK_START_HEADING(0 = 북쪽)으로 가정
 *   · 보드를 돌리면 heading이 바뀌어 화살표와 진동이 따라 바뀜
 *   · 화살표가 정면(GO)인 동안에는 바라보는 방향으로 MOCK_SPEED_MPS 속도로 "걸어감" → 도착 화면까지 확인 가능
 *
 * ── Bridge로 제공하는 함수 (Python: Bridge.call("이름", 인자...)) ──
 *   imu_ready()          → bool   : 최근 0.1초 주기의 IMU 읽기가 성공했으면 true
 *   read_imu_info()      → String : 모델, I2C 주소, WHO_AM_I, 초기화 상태
 *   read_imu()           → String : "ax,ay,az,gx,gy,gz,temp" (g, °/s, °C) / 실패 시 ""
 *   read_pitch()         → float  : 앞뒤 기울기(°). read_imu 직후에 부르면 같은 샘플의 값 / 실패 시 -999
 *   read_gps()           → String : "lat,lon" (소수 6자리, 가상 GPS일 때는 가상 위치) / 길안내에 쓸 위치가 없으면 ""
 *   read_gps_status()    → String : "link,mode,baud,rx_bytes,sentences,checksum_err,dropped,quality,sats_used,
 *                                    sats_view,best_cn0,hdop,fix_age_ms,utc,jump_rejects"
 *                                    link = NO_SIGNAL | GARBLED | NO_FIX | WEAK_FIX | FIX,  mode = REAL | MOCK | AUTO
 *                                    모르는 값은 빈칸 (fix_age_ms는 위치를 받은 적이 없으면 빈칸)
 *   start_gps_rx_probe() / read_gps_rx_probe() → D0 레벨을 5초 동안 직접 샘플링 ("high,low,edges,bytes"), 배선 점검용
 *   read_nav()           → String : "ms,state,turn,error,heading,bearing,dist,lat,lon,sats,mock,cal"
 *                                    state = IMU_ERR | CAL | NO_FIX | NO_HEADING | GUIDE | ARRIVED
 *                                    turn  = 0 직진, ±1 조금, ±2 크게 (−왼쪽 +오른쪽), 3 뒤로 / 모르는 값은 빈칸
 *   set_target(lat, lon) → bool   : 목적지 변경 (경로 안내 중이었으면 경로 목표점은 버림)
 *   set_waypoint(goal_lat, goal_lon, wp_lat, wp_lon, remaining_m) → bool
 *                                    : 경로 안내 (Linux가 TMAP 도보 경로에서 계산해 0.5초마다 보냄)
 *                                    · 화살표·진동은 경로 위 목표점(wp)을 향함
 *                                    · 화면·read_nav의 거리는 경로를 따라 남은 거리(remaining_m)
 *                                    · 도착 판정은 지금처럼 최종 목적지(set_target)까지의 직선 거리로 함
 *                                    · goal이 지금 목적지와 다르면 무시 (목적지가 막 바뀐 경우)
 *                                    · ROUTE_STALE_MS 동안 새 값이 없으면 목적지 직선 안내로 돌아감
 *   read_heading()       → float  : 길안내에 쓰는 heading (진북 기준 시계방향, 0 이상 360 미만) / 기준 없음 -999
 *                                    자이로 적분 + 나침반(보정 시) + GPS 진행 방향을 합친 값. Linux는 이 값만 씀
 *   set_heading(deg)     → bool   : 지금 바라보는 방향을 직접 지정 (0=북, 90=동, 0 이상 360 미만)
 *   set_gps_mock(on)     → bool   : 가상 GPS 켜기/끄기
 *   oled_canvas_write(offset, b64) → bool : Linux가 그린 128×64 화면(1024바이트, SSD1309 페이지 형식)을 조각으로 받음
 *                                    (Bridge 요청 한 개가 256바이트까지라 한 번에 최대 192바이트)
 *   oled_canvas_show(ttl_ms, flags, crc16) → bool : 받은 화면을 ttl_ms 동안 표시. CRC가 다르면 false (Linux가 전체를 다시 보냄)
 *                                    flags 1 = 사용자가 직접 연 화면(메뉴·상태)이라 길안내 중에도 표시. 0이면 길안내(GUIDE)·
 *                                    도착(ARRIVED) 화면은 가리지 않음. 다시 부르지 않으면 ttl 뒤 사라짐
 *   oled_canvas_clear()  → bool   : 표시 중인 화면을 바로 지움
 *   ※ 한글·QR·메뉴는 모두 Linux(oled_canvas.py, 갈무리 글꼴)가 그림. MCU는 받은 화면을 그대로 복사해 보여 줌
 *   read_touch()         → String : "pressed,held_ms,taps,doubles,longs,holds" (횟수는 부팅 후 누적 → 차이로 새 입력을 앎)
 *   vibrate(mode, on_ms, period_ms, repeat) → bool : 진동 시험·알림 (mode 1 왼쪽, 2 오른쪽, 3 번갈아, 4 양쪽)
 *
 * ── 터치 조작 (touch_input.h, PC 단위 테스트: tests/touch_input_test.cpp) ──
 *   MCU는 탭·두 번 탭·1초 누르기(HOLD)·5초 누르기(LONG)만 판정하고, 메뉴와 동작은 Linux(touch_menu.py)가 맡음
 *   · 평소: 탭 = 상태 보기, 두 번 톡톡 = 메뉴, 5초 길게 = Wi-Fi 설정 모드 (비상용)
 *   · 메뉴: 탭 = 다음 항목, 1초 누르기 = 실행, 두 번 톡톡 = 뒤로/닫기
 *   · 누르는 동안 맨 아랫줄에 진행 막대 (메뉴에서는 "OK"까지 1초, 평소에는 "WIFI"까지 5초)
 *   ※ 읽는 함수는 0.1초마다 통째로 복사해 둔 값(published)만 돌려줌 → 함수 안에서 I2C 통신·delay 없음
 *   ※ set_ 함수는 요청만 적어 두고(pending) loop()가 다음 바퀴(수 ms 안)에 반영함
 *     (Bridge 함수는 loop()와 다른 스레드에서 loop() 도중에 실행될 수 있어서, 센서·길안내 변수를 직접 건드리지 않게 함)
 *
 * ── 알려진 한계 ──────────────────────────────────────
 *   · MPU-9250은 AK8963의 기울기 보정 방위각을 사용한다. 진북을 쓰려면 방위각 보정과 자기 편각이 필요하다.
 *   · 진북 보정이 없으면 GPS 진행 방향 또는 set_heading으로 길안내 방향을 초기화한다.
 *   · 부팅 직후 약 2초는 가만히 둬야 함 (자이로 영점 측정, 화면에 "HOLD STILL")
 *   · pitch는 가속도만으로 계산 → 걷거나 고개를 빨리 움직이면 값이 튐
 *   · temp는 감지된 MPU-6050/MPU-9250 모델의 공식 사용. 미확인 호환 칩은 MPU-6050 공식 적용
 */

#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <SPI.h>
#include "compass_math.h"
#include "gps_nmea.h"
#include "touch_input.h"
#include "oled_font_ko.h"                // 한글 글꼴 (자동 생성: python3 tools/build_mcu_font.py)
#if __has_include("imu_calibration.h")
#include "imu_calibration.h"
#else
constexpr float BOARD_ACCEL_OFFSET_G[] = {0.0f, 0.0f, 0.0f};
#endif

// 구조체 미리 선언: Arduino가 자동으로 만드는 함수 선언이 아래 구조체 정의보다 앞에 들어가도 컴파일되게 함
struct imu_sample;
struct gps_fix;
struct nav_snapshot;

// ═════════ 1. 설정: 하드웨어에 맞게 여기만 고치면 됨 ═════════

// 실행 모드
#define GPS_MODE            0           // 0: 실제 GPS (출하용) / 1: 항상 가상 / 2: 자동 (개발용, 위 설명 참고)

// 목적지 (리눅스 config.py의 TARGET_LATITUDE / TARGET_LONGITUDE 기본값과 같은 값)
#define TARGET_LAT          37.4963
#define TARGET_LON          126.9572

// 가상 GPS (config.py의 MOCK_GPS 좌표와 같음: 목적지까지 약 242m, 방위각 약 53°)
#define MOCK_START_LAT      37.4950
#define MOCK_START_LON      126.9550
#define MOCK_START_HEADING  0.0f        // 부팅 때 바라보는 방향으로 가정할 값 (0 = 북쪽)
#define MOCK_SPEED_MPS      5.0f        // 가상으로 걸어가는 속도 [m/s] (0이면 제자리, 실제 걸음은 약 1.4)

// 터치센서 (TTP223)
#define TOUCH_PIN           2
#define TOUCH_ACTIVE_LOW    0           // 모듈 점퍼 A를 닫아 손이 닿으면 LOW가 되게 했으면 1

// 진동모터 핀
#define MOTOR_LEFT_PIN      5
#define MOTOR_RIGHT_PIN     6
#define MOTOR_ACTIVE_LOW    0           // 드라이버 모듈이 LOW에서 모터를 켜는 방식이면 1

// IMU I2C 버스: 헤더 SDA/SCL → Wire | Qwiic 커넥터 → Wire1 | A4/A5 → Wire2
#define IMU_WIRE            Wire
#define I2C_CLOCK_HZ        0           // 0: 코어 기본 속도 그대로 / 400000: 선이 짧을 때 고속

// OLED (128x64)
#define OLED_USE_SPI        1           // 1: 4선 SPI (결선도 rev 3.0, 출고 기본값) / 0: I2C (0Ω 저항을 옮겨 납땜한 경우)
// SPI일 때 (DIN→D11, CLK→D13은 하드웨어 SPI 핀으로 고정)
#define OLED_DC_PIN         7           // DC: 데이터/명령 선택
#define OLED_RST_PIN        8           // RES(RST): 리셋
#define OLED_CS_PIN         10          // CS: 칩 선택
#define OLED_SPI_HZ         4000000     // SPI 속도 [Hz] (SSD1306 최대 약 10MHz, 화면이 깨지면 1000000으로 낮춤)
// I2C일 때
#define OLED_WIRE           Wire        // IMU와 같은 SDA/SCL
#define OLED_ADDR           0x3C        // 대부분 0x3C, 일부 모듈은 0x3D
// 공통
#define OLED_CHIP           1309        // 1309: SSD1309 (Waveshare 1.51인치 투명 OLED) / 1306: SSD1306 (0.96인치) / 1106: SH1106 (1.3인치)
#define OLED_FLIP_H         0           // 1: 좌우 반전 (반사판·거울로 볼 때)
#define OLED_FLIP_V         0           // 1: 상하 반전

#if OLED_USE_SPI && OLED_CHIP == 1309
#define OLED_MOSI_PIN       11
#define OLED_SCK_PIN        13
unsigned long oled_test_started_ms = 0;
bool oled_test_active = false;
bool oled_test_lit = false;
#endif

// GPS UART (GPS의 TX → D0)
#define GPS_BAUD            9600        // 첫 보드레이트 (NEO-6M/M8N 공장 기본값)
#define GPS_AUTOBAUD        1           // 1: 문장이 계속 깨지면 다른 보드레이트를 차례로 시도 / 0: GPS_BAUD 고정
// D0/D1 UART의 이름은 보드 코어 버전에 따라 다름 → 자동 선택
//   코어 0.55 이상: Serial = Monitor(리눅스 콘솔), D0/D1 = Serial1
//   그 이전 코어  : D0/D1 = Serial, Serial1은 Bridge 전용 (GPS에 쓰면 Bridge가 끊김)
#if OLED_CHIP != 1309 && OLED_CHIP != 1306 && OLED_CHIP != 1106
#error "OLED_CHIP은 1309, 1306, 1106 중 하나여야 함"
#endif
#if GPS_MODE < 0 || GPS_MODE > 2
#error "GPS_MODE는 0, 1, 2 중 하나여야 함"
#endif

#ifndef GPS_SERIAL
#ifdef ARDUINO_ROUTER_SERIAL
#define GPS_SERIAL Serial1
#else
#define GPS_SERIAL Serial
#endif
#endif

// ═════════ 2. 판단 기준·주기 (필요하면 조정) ═════════
const unsigned long TICK_MS             = 100;      // 센서 읽기·판단 주기 [ms] (0.1초)
const float ALIGN_DEG                   = 20.0f;    // |angle error|가 이보다 작으면 "정면" (직진)
const float TURN_DEG                    = 60.0f;    // 이보다 크면 "크게 꺾기"
const float BACK_DEG                    = 135.0f;   // 이보다 크면 "뒤로 돌기"
const float HYST_DEG                    = 5.0f;     // 경계에서 깜빡이지 않게 두는 여유 (커질 때 +, 작아질 때 −)
const unsigned long TURN_HOLD_MS        = 300;      // 이탈이 이 시간 이상 이어져야 이탈로 판단 (잠깐 고개 돌림은 무시)
const unsigned long TURN_RELEASE_MS     = 100;      // 방향을 바로잡았을 때는 빨리 해제
const float ARRIVE_RADIUS_M             = 10.0f;    // 목적지에서 이 거리 안이면 도착
const float ARRIVE_EXIT_M               = 15.0f;    // 도착한 뒤 이 거리보다 멀어지면 다시 안내
const unsigned long ROUTE_STALE_MS      = 3000;     // 경로 목표점(set_waypoint)이 이 시간 동안 안 오면 직선 안내로 복귀
const double ROUTE_GOAL_MATCH_DEG       = 0.00001;  // set_waypoint의 goal이 목적지와 같다고 볼 오차 (약 1m)
const unsigned long GPS_TIMEOUT_MS      = 3000;     // 이 시간 동안 새 위치가 없으면 "GPS 없음"
const unsigned long GPS_LINK_TIMEOUT_MS = 3000;     // 이 시간 동안 바이트/문장이 없으면 링크 끊김 (모듈은 1초마다 출력)
const uint8_t GPS_MIN_SATS              = 4;        // 길안내에 쓸 최소 사용 위성 수 (3D fix 최소 조건)
const float GPS_MAX_HDOP                = 5.0f;     // 이보다 HDOP가 크면 위치가 부정확하다고 보고 안내를 멈춤
const float GPS_MAX_SPEED_MPS           = 30.0f;    // 1초에 이보다 많이 튄 위치는 버림 (사람 이동 속도 기준 넉넉하게)
const float GPS_JUMP_SLACK_M            = 50.0f;    // 튐 판정 여유 (첫 fix 직후 수십 m 흔들림 허용)
const uint8_t GPS_MAX_JUMP_REJECTS      = 5;        // 연속으로 이만큼 버리면 새 위치를 받아들임 (실제로 옮겨진 경우)
const unsigned long GPS_BAUD_HUNT_MS    = 4000;     // GARBLED가 이만큼 이어지면 다음 보드레이트로
const unsigned long GPS_LOST_ALERT_MS   = 10000;    // 안내 중 위치를 이만큼 잃으면 진동으로 한 번 알림
const float COURSE_MIN_SPEED_MPS        = 0.8f;     // 이 속도 이상으로 움직일 때만 GPS 진행 방향을 믿음
const uint8_t COURSE_INIT_COUNT         = 3;        // 진행 방향이 연속으로 이만큼 들어오면 heading을 그 값으로 시작
const float COURSE_GAIN                 = 0.1f;     // GPS 진행 방향 쪽으로 heading을 조금씩 당기는 비율 (자이로 드리프트 보정)
const unsigned long DEBUG_PRINT_MS      = 1000;     // Monitor에 상태 한 줄 출력 주기 [ms] (0이면 끔)

// 진동 패턴: 켜지는 시간 / 한 박자 길이 [ms]
const unsigned long VIB_SLIGHT_ON_MS    = 80;       // 조금 벗어남: 1초에 한 번 짧게
const unsigned long VIB_SLIGHT_PERIOD_MS = 1000;
const unsigned long VIB_HARD_ON_MS      = 120;      // 크게 벗어남: 0.4초마다
const unsigned long VIB_HARD_PERIOD_MS  = 400;
const unsigned long VIB_BACK_ON_MS      = 150;      // 뒤로 돌기: 왼쪽·오른쪽 번갈아
const unsigned long VIB_BACK_PERIOD_MS  = 600;
const unsigned long VIB_ARRIVE_ON_MS    = 300;      // 도착: 양쪽 동시에 3번
const unsigned long VIB_ARRIVE_PERIOD_MS = 500;
const uint8_t VIB_ARRIVE_REPEAT         = 3;
const unsigned long VIB_TOUCH_ON_MS     = 200;      // 5초 길게 누르기 인식: 양쪽 한 번
const unsigned long VIB_LOST_ON_MS      = 60;       // 안내 중 GPS를 오래 잃음: 양쪽 짧게 2번 (도착 진동과 구분)
const unsigned long VIB_LOST_PERIOD_MS  = 250;
const uint8_t VIB_LOST_REPEAT           = 2;

// 터치 판정 시간 [ms]
const TouchConfig TOUCH_CONFIG          = { 30, 600, 450, 1000, 5000 };   // 떨림 / 탭 / 두 번 탭 간격 / 누르기(실행) / 길게
const unsigned long TOUCH_BAR_MS        = 500;      // 이만큼 누르고 있으면 진행 막대를 보여 줌

// ═════════ 3. 자료형 (구조체는 첫 함수보다 위에 둠) ═════════
struct imu_sample {
  float ax, ay, az;                      // 가속도 [g]
  float gx, gy, gz;                      // 각속도 [°/s]
  float temp;                            // 온도 [°C]
  float pitch;                           // 앞뒤 기울기 [°] (같은 샘플의 가속도로 계산)
  unsigned long ms;                      // 읽은 시각 (millis)
  bool valid;                            // 실제로 읽은 값이면 true
};

struct gps_fix {
  double lat, lon;                       // 위도·경도 [°] (남반구·서경은 음수)
  float speed_mps;                       // 속도 [m/s]
  float course_deg;                      // 진행 방향 [°] (0=북, 시계방향)
  bool course_valid;                     // 진행 방향 값이 있는지 (멈춰 있으면 GPS가 비워 보냄)
  uint8_t sats;                          // 위성 수
  unsigned long ms;                      // 마지막으로 위치를 받은 시각 (millis)
  bool valid;                            // 지금 위치를 믿을 수 있으면 true (fix)
};

// read_gps_status용 GPS 수신 상태 (nav_snapshot 안에 함께 게시)
struct gps_status_snapshot {
  uint8_t link;                          // GpsLink
  uint8_t mode;                          // 0 REAL, 1 MOCK, 2 AUTO(아직 가상)
  unsigned long baud;
  unsigned long rx_bytes, sentences, checksum_errors, dropped_lines, jump_rejects;
  uint8_t quality, sats_used, sats_view, best_cn0;
  bool hdop_valid;
  float hdop;
  bool fix_age_valid;
  unsigned long fix_age_ms;
  bool utc_valid;
  unsigned long utc_hhmmss;
};

// loop()가 0.1초마다 Bridge 함수용으로 통째로 복사해 두는 값 묶음 ("게시판")
struct nav_snapshot {
  gps_status_snapshot gps;               // GPS 수신 상태
  imu_sample imu;                        // 최신 IMU 샘플
  bool fix_valid;                        // GPS 위치가 있는지
  double lat, lon;
  uint8_t sats;
  uint8_t state;                         // NAV_...
  int8_t turn;                           // 0 직진, ±1 조금, ±2 크게, 3 뒤로
  bool heading_ok, geo_ok, mock, cal;
  bool touch_pressed;
  unsigned long touch_held_ms, touch_taps, touch_doubles, touch_longs, touch_holds;
  float error_deg, heading_deg, bearing_deg, distance_m;
};

// Bridge의 set_ 함수가 적어 두는 요청 ("요청함"). loop()가 꺼내서 반영
struct bridge_request {
  bool target_set;
  double target_lat, target_lon;
  bool waypoint_set;
  double goal_lat, goal_lon;             // 이 경로가 어느 목적지의 경로인지 (목적지가 바뀐 직후의 옛 경로를 거르기 위함)
  double waypoint_lat, waypoint_lon;
  float remaining_m;
  bool heading_set;
  float heading_deg;
  bool mock_set;
  bool mock_on;
};

// 구조체를 쓰는 함수는 직접 선언해 둠 (Arduino 자동 선언을 쓰지 않게)
bool fetch_imu_data(imu_sample *out);
void gyro_bias_update(const imu_sample *s, unsigned long now);
void heading_update(const imu_sample *s);
gps_fix *gps_active();
void snapshot_read(nav_snapshot *out);
bool sample_fresh(const imu_sample *sample);

// OLED 덧씌움 화면 (Linux가 그린 메뉴·QR·한글 안내). Bridge가 받는 버퍼에 조각으로 적고, show 때 표시 버퍼로 복사
const uint16_t CANVAS_BYTES     = 1024;                // 128×64 / 8 (SSD1309 페이지 형식, oled_buf와 같음)
const uint8_t CANVAS_CHUNK_MAX  = 192;                 // 조각 하나의 최대 바이트 (base64 256자)

// 길안내 상태
const uint8_t NAV_IMU_ERROR   = 0;       // IMU를 읽지 못함
const uint8_t NAV_CALIBRATING = 1;       // 자이로 영점 측정 중 (가만히 두기)
const uint8_t NAV_NO_FIX      = 2;       // GPS 위치 없음
const uint8_t NAV_NO_HEADING  = 3;       // 위치는 있지만 바라보는 방향을 아직 모름
const uint8_t NAV_GUIDE       = 4;       // 안내 중
const uint8_t NAV_ARRIVED     = 5;       // 도착
const char *const NAV_STATE_NAME[6] = { "IMU_ERR", "CAL", "NO_FIX", "NO_HEADING", "GUIDE", "ARRIVED" };

// 진동 모드
const uint8_t MOTOR_OFF       = 0;
const uint8_t MOTOR_LEFT      = 1;
const uint8_t MOTOR_RIGHT     = 2;
const uint8_t MOTOR_ALTERNATE = 3;       // 왼쪽·오른쪽 번갈아
const uint8_t MOTOR_BOTH      = 4;       // 양쪽 동시에

// ═════════ 4. 상수 ═════════
// IMU
const uint8_t IMU_ADDR_LOW          = 0x68;     // AD0가 LOW일 때의 I2C 주소
const uint8_t IMU_ADDR_HIGH         = 0x69;     // AD0가 HIGH일 때의 I2C 주소
const uint8_t IMU_WHO_MPU6050       = 0x68;
const uint8_t IMU_WHO_MPU9250       = 0x71;
const uint8_t IMU_REG_CONFIG      = 0x1A;
const uint8_t IMU_REG_GYRO_CFG    = 0x1B;
const uint8_t IMU_REG_ACCEL_CFG   = 0x1C;
const uint8_t IMU_REG_ACCEL_CFG2    = 0x1D;     // MPU-9250의 가속도 저역통과 필터
const uint8_t IMU_REG_ACCEL_XOUT  = 0x3B;     // 여기부터 14바이트: 가속도 XYZ(6) + 온도(2) + 자이로 XYZ(6)
const uint8_t IMU_REG_INT_PIN_CFG = 0x37;
const uint8_t IMU_REG_USER_CTRL   = 0x6A;
const uint8_t IMU_REG_PWR_MGMT_1  = 0x6B;
const uint8_t IMU_REG_WHO_AM_I    = 0x75;     // 칩 ID가 들어 있는 레지스터 (I2C 주소 아님)
const uint8_t IMU_SLEEP_BIT       = 0x40;     // PWR_MGMT_1의 SLEEP 비트 (전원이 새로 들어오면 1로 시작)
const uint8_t MPU9250_ACCEL_FS    = 0x08;    // ±4 g: 센서 오프셋과 중력이 더해져도 포화되지 않도록 여유 확보
const float MPU9250_ACCEL_LSB_PER_G = 8192.0f;
const float IMU_ACCEL_LSB_PER_G   = 16384.0f; // MPU-6050과 호환 센서의 ±2 g 설정
const float IMU_GYRO_LSB_PER_DPS  = 65.5f;    // ±500 °/s (고개를 빨리 돌려도 포화되지 않게)
const float ERR_VALUE             = -999.0f;  // read_pitch 실패 시 반환값
const unsigned long IMU_WARMUP_MS    = 200;   // 센서를 깨운 뒤 값이 안정될 때까지 건너뛰는 시간
const unsigned long IMU_RETRY_MS     = 1000;  // 응답이 없을 때 다시 설정을 시도하는 간격
const unsigned long SAMPLE_STALE_MS  = 350;   // 이보다 오래된 샘플은 Bridge로 내보내지 않음
const unsigned long PITCH_LATCH_MS   = 200;   // read_imu 뒤 이 시간 안의 read_pitch는 같은 샘플의 값을 돌려줌
const unsigned long HEADING_LOST_MS  = 2000;  // IMU가 이보다 오래 끊기면 heading을 버림 (그동안 돈 양을 모름)

const uint8_t AK8963_ADDRESS = 0x0C;
const uint8_t AK8963_WIA = 0x00;
const uint8_t AK8963_ST1 = 0x02;
const uint8_t AK8963_CNTL1 = 0x0A;
const uint8_t AK8963_ASAX = 0x10;
const unsigned long MAG_FIELD_FRESH_MS = 400;
const unsigned long MAG_MOTOR_SETTLE_MS = 100;
const unsigned long MAG_CALIBRATION_TIMEOUT_MS = 45000;
const float MAG_DECLINATION_UNKNOWN = 361.0f;

// 자이로 영점(바이어스) 측정: 가만히 있는 구간의 평균을 영점으로 삼음
const uint8_t STILL_TICKS             = 20;     // 연속 2초 (0.1초 × 20)
const float STILL_GYRO_SPREAD_DPS     = 0.5f;   // 그동안 각속도 변동(최대−최소)이 이보다 작아야 "가만히"
const float STILL_ACCEL_SPREAD_G      = 0.04f;  // 가속도 크기 변동 한계
const float GYRO_BIAS_MAX_DPS         = 10.0f;  // 영점 오차로 볼 수 있는 최대 크기 (이보다 크면 "일정한 속도로 도는 중"으로 봄)
const float GYRO_BIAS_STEP_DPS        = 1.0f;   // 이미 잡은 영점에서 이보다 크게 달라진 값은 3번(6초) 연속 확인한 뒤에만 반영
const unsigned long GYRO_CAL_TIMEOUT_MS = 10000; // 이 시간 안에 못 잡으면 영점 0으로 일단 진행 (화면 HDG 뒤에 '?')
const float UP_ALPHA                  = 0.1f;   // 중력 방향 추정 저역통과 계수 (약 1초)

// 지구·각도
const double RAD_PER_DEG       = 0.017453292519943295;
const double EARTH_RADIUS_M    = 6371000.0;
const double METERS_PER_DEG    = 111320.0;      // 위도 1°의 길이 (가상 GPS 이동 계산용)

// OLED
const uint8_t OLED_PAGES              = 8;      // 64줄 = 8픽셀짜리 줄(page) 8개
#if OLED_USE_SPI
const uint8_t OLED_CHUNK              = 128;    // 한 번의 전송에 싣는 화면 데이터 바이트 수 (SPI: 한 줄 통째로)
#else
const uint8_t OLED_CHUNK              = 16;     // (I2C: Wire 버퍼 크기 안에서 작게 나눔)
#endif
const unsigned long OLED_RETRY_MS     = 2000;   // 응답이 없을 때 다시 초기화를 시도하는 간격
const unsigned long OLED_REFRESH_MS   = 5000;   // 설정을 다시 보내고 화면 전체를 새로 그리는 간격 (전원 순간 끊김 복구)
#if OLED_CHIP == 1106
const uint8_t OLED_COLUMN_OFFSET      = 2;      // SH1106은 내부 132칸 중 가운데 128칸을 씀
#else
const uint8_t OLED_COLUMN_OFFSET      = 0;
#endif

// 5x7 글꼴 (ASCII 0x20~0x7E, 글자당 5바이트 = 세로줄 5개, 비트0이 맨 위 픽셀)
const uint8_t FONT_5X7[] = {
  0x00,0x00,0x00,0x00,0x00,  0x00,0x00,0x5F,0x00,0x00,  0x00,0x07,0x00,0x07,0x00,  0x14,0x7F,0x14,0x7F,0x14,   // (space) ! " #
  0x24,0x2A,0x7F,0x2A,0x12,  0x23,0x13,0x08,0x64,0x62,  0x36,0x49,0x55,0x22,0x50,  0x00,0x05,0x03,0x00,0x00,   // $ % & '
  0x00,0x1C,0x22,0x41,0x00,  0x00,0x41,0x22,0x1C,0x00,  0x08,0x2A,0x1C,0x2A,0x08,  0x08,0x08,0x3E,0x08,0x08,   // ( ) * +
  0x00,0x50,0x30,0x00,0x00,  0x08,0x08,0x08,0x08,0x08,  0x00,0x60,0x60,0x00,0x00,  0x20,0x10,0x08,0x04,0x02,   // , - . /
  0x3E,0x51,0x49,0x45,0x3E,  0x00,0x42,0x7F,0x40,0x00,  0x42,0x61,0x51,0x49,0x46,  0x21,0x41,0x45,0x4B,0x31,   // 0 1 2 3
  0x18,0x14,0x12,0x7F,0x10,  0x27,0x45,0x45,0x45,0x39,  0x3C,0x4A,0x49,0x49,0x30,  0x01,0x71,0x09,0x05,0x03,   // 4 5 6 7
  0x36,0x49,0x49,0x49,0x36,  0x06,0x49,0x49,0x29,0x1E,  0x00,0x36,0x36,0x00,0x00,  0x00,0x56,0x36,0x00,0x00,   // 8 9 : ;
  0x00,0x08,0x14,0x22,0x41,  0x14,0x14,0x14,0x14,0x14,  0x41,0x22,0x14,0x08,0x00,  0x02,0x01,0x51,0x09,0x06,   // < = > ?
  0x32,0x49,0x79,0x41,0x3E,  0x7E,0x11,0x11,0x11,0x7E,  0x7F,0x49,0x49,0x49,0x36,  0x3E,0x41,0x41,0x41,0x22,   // @ A B C
  0x7F,0x41,0x41,0x22,0x1C,  0x7F,0x49,0x49,0x49,0x41,  0x7F,0x09,0x09,0x01,0x01,  0x3E,0x41,0x41,0x51,0x32,   // D E F G
  0x7F,0x08,0x08,0x08,0x7F,  0x00,0x41,0x7F,0x41,0x00,  0x20,0x40,0x41,0x3F,0x01,  0x7F,0x08,0x14,0x22,0x41,   // H I J K
  0x7F,0x40,0x40,0x40,0x40,  0x7F,0x02,0x04,0x02,0x7F,  0x7F,0x04,0x08,0x10,0x7F,  0x3E,0x41,0x41,0x41,0x3E,   // L M N O
  0x7F,0x09,0x09,0x09,0x06,  0x3E,0x41,0x51,0x21,0x5E,  0x7F,0x09,0x19,0x29,0x46,  0x46,0x49,0x49,0x49,0x31,   // P Q R S
  0x01,0x01,0x7F,0x01,0x01,  0x3F,0x40,0x40,0x40,0x3F,  0x1F,0x20,0x40,0x20,0x1F,  0x7F,0x20,0x18,0x20,0x7F,   // T U V W
  0x63,0x14,0x08,0x14,0x63,  0x03,0x04,0x78,0x04,0x03,  0x61,0x51,0x49,0x45,0x43,  0x00,0x00,0x7F,0x41,0x41,   // X Y Z [
  0x02,0x04,0x08,0x10,0x20,  0x41,0x41,0x7F,0x00,0x00,  0x04,0x02,0x01,0x02,0x04,  0x40,0x40,0x40,0x40,0x40,   // \ ] ^ _
  0x00,0x01,0x02,0x04,0x00,  0x20,0x54,0x54,0x54,0x78,  0x7F,0x48,0x44,0x44,0x38,  0x38,0x44,0x44,0x44,0x20,   // ` a b c
  0x38,0x44,0x44,0x48,0x7F,  0x38,0x54,0x54,0x54,0x18,  0x08,0x7E,0x09,0x01,0x02,  0x08,0x14,0x54,0x54,0x3C,   // d e f g
  0x7F,0x08,0x04,0x04,0x78,  0x00,0x44,0x7D,0x40,0x00,  0x20,0x40,0x44,0x3D,0x00,  0x00,0x7F,0x10,0x28,0x44,   // h i j k
  0x00,0x41,0x7F,0x40,0x00,  0x7C,0x04,0x18,0x04,0x78,  0x7C,0x08,0x04,0x04,0x78,  0x38,0x44,0x44,0x44,0x38,   // l m n o
  0x7C,0x14,0x14,0x14,0x08,  0x08,0x14,0x14,0x18,0x7C,  0x7C,0x08,0x04,0x04,0x08,  0x48,0x54,0x54,0x54,0x20,   // p q r s
  0x04,0x3F,0x44,0x40,0x20,  0x3C,0x40,0x40,0x20,0x7C,  0x1C,0x20,0x40,0x20,0x1C,  0x3C,0x40,0x30,0x40,0x3C,   // t u v w
  0x44,0x28,0x10,0x28,0x44,  0x0C,0x50,0x50,0x50,0x3C,  0x44,0x64,0x54,0x4C,0x44,  0x00,0x08,0x36,0x41,0x00,   // x y z {
  0x00,0x00,0x7F,0x00,0x00,  0x00,0x41,0x36,0x08,0x00,  0x08,0x04,0x08,0x10,0x08                                // | } ~
};

// ═════════ 5. 전역 상태 ═════════
// IMU
uint8_t imu_addr = IMU_ADDR_LOW;
uint8_t imu_who = 0;
bool imu_ok = false;                     // 센서 설정이 끝났는지
bool sleep_check = true;                 // 슬립 비트로 전원 끊김을 감지할지 (깨운 뒤 0으로 읽히는 칩에서만 켬)
unsigned long imu_wake_ms = 0;           // 마지막으로 센서를 깨운 시각
unsigned long imu_retry_ms = 0;          // 마지막으로 다시 설정을 시도한 시각
unsigned long imu_last_good_ms = 0;      // 마지막으로 읽기에 성공한 시각
imu_sample imu_latest;                   // 0.1초마다 읽어 두는 최신 샘플 (loop 전용)

bool mag_initialized = false;
bool mag_has_sample = false;
unsigned long mag_retry_ms = 0;
unsigned long mag_sample_ms = 0;
float mag_sensitivity[3];
CompassVector mag_raw;
CompassVector mag_offset = {0.0f, 0.0f, 0.0f};
CompassVector mag_scale = {1.0f, 1.0f, 1.0f};
CompassVector mag_forward = {1.0f, 0.0f, 0.0f};
float mag_declination = MAG_DECLINATION_UNKNOWN;
float magnetic_heading_deg = 0.0f;
bool magnetic_heading_valid = false;
bool mag_calibrated = false;
bool mag_calibrating = false;
unsigned long mag_calibration_started_ms = 0;
unsigned long motor_last_changed_ms = 0;

// 자이로 영점·방향 추정
float gyro_bias[3] = { 0.0f, 0.0f, 0.0f };   // 각 축의 영점 오차 [°/s]
bool gyro_bias_ok = false;               // 영점을 한 번이라도 측정했는지
bool gyro_cal_started = false;
bool gyro_cal_gave_up = false;           // 제한 시간 안에 못 잡아서 0으로 진행 중
unsigned long gyro_cal_start_ms = 0;
uint8_t still_count = 0;                 // "가만히" 구간에 쌓인 샘플 수
uint8_t still_far_count = 0;             // 지금 영점과 크게 다른 "가만히" 구간이 연속으로 나온 횟수
float still_sum[3], still_min[3], still_max[3];
float still_acc_min = 0.0f, still_acc_max = 0.0f;
float up_vec[3] = { 0.0f, 0.0f, 1.0f };  // 센서 기준 "위쪽" 방향 (가만히 있을 때 가속도계가 가리키는 방향)
bool up_ok = false;
float heading_deg = 0.0f;                // 지금 바라보는 방향 [°] (0=북, 시계방향)
bool heading_ok = false;                 // heading을 믿을 수 있는지
float yaw_rate_dps = 0.0f;               // 수직축 기준 회전 속도 [°/s] (위에서 볼 때 시계방향 +)
unsigned long heading_last_us = 0;
bool heading_have_last = false;

// GPS
const GpsLimits GPS_LIMITS = {
  GPS_MIN_SATS, GPS_MAX_HDOP, GPS_TIMEOUT_MS, GPS_LINK_TIMEOUT_MS,
  GPS_MAX_SPEED_MPS, GPS_JUMP_SLACK_M, GPS_MAX_JUMP_REJECTS,
};
const unsigned long GPS_BAUD_LIST[] = { GPS_BAUD, 9600, 38400, 115200, 57600, 4800 };
const uint8_t GPS_BAUD_COUNT = sizeof(GPS_BAUD_LIST) / sizeof(GPS_BAUD_LIST[0]);
GpsState gps_nmea;                       // NMEA 수신기 상태 (gps_nmea.h)
gps_fix gps_real;                        // 실제 GPS: gps_nmea에서 0.1초마다 옮겨 담은 값 (valid = 길안내에 써도 됨)
gps_fix gps_mock;                        // 가상 GPS 값
bool gps_use_mock = (GPS_MODE == 1 || GPS_MODE == 2);   // 지금 가상 GPS를 쓰는지
bool gps_auto = (GPS_MODE == 2);          // 자동 모드: GPS 문장이 들어오면 실제 GPS로 바꿈
uint8_t gps_link = GPS_LINK_NO_SIGNAL;   // 0.1초마다 갱신하는 링크 상태 (GpsLink)
uint8_t gps_baud_index = 0;              // GPS_BAUD_LIST에서 지금 쓰는 보드레이트
unsigned long gps_baud_since_ms = 0;     // 이 보드레이트로 바꾼 시각
bool gps_lost = false;                   // 위치를 받은 뒤 잃은 상태인지
unsigned long gps_lost_since_ms = 0;     // 잃은 시각
bool gps_lost_alerted = false;           // 이번에 잃은 것에 대해 이미 진동으로 알렸는지
unsigned long alert_until_ms = 0;        // 이 시각까지는 알림 진동(GPS 끊김·터치 확인)을 끊지 않음
TouchState touch;                        // 터치센서 판정 상태 (touch_input.h)
constexpr uint8_t GPS_RX_PIN = 0;
constexpr unsigned long GPS_PROBE_MS = 5000;
bool gps_probe_active = false;
unsigned long gps_probe_start = 0;
unsigned long gps_probe_bytes = 0;
unsigned long gps_probe_edges = 0;
unsigned long gps_probe_high = 0;
unsigned long gps_probe_low = 0;
int gps_probe_previous = HIGH;
unsigned long course_seq_used = 0;
uint8_t course_good_count = 0;
unsigned long mock_last_ms = 0;

// 길안내
double target_lat = TARGET_LAT;
double target_lon = TARGET_LON;
uint8_t nav_state = NAV_IMU_ERROR;
bool nav_geo_ok = false;                 // 거리·방위각을 계산했는지
float nav_distance_m = 0.0f;             // 화면·read_nav에 보여 줄 남은 거리 [m] (경로 안내 중이면 경로 거리)
float nav_bearing_deg = 0.0f;            // 화살표가 가리킬 방위각 [°] (경로 안내 중이면 경로 목표점 방향)
float goal_distance_m = 0.0f;            // 최종 목적지까지 직선 거리 [m] (도착 판정용)
// 경로 안내 (Linux가 set_waypoint로 보냄)
bool route_active = false;
double waypoint_lat = 0.0, waypoint_lon = 0.0;
float route_remaining_m = 0.0f;
unsigned long route_update_ms = 0;
float nav_error_deg = 0.0f;              // bearing − heading, −180~+180 (+: 오른쪽으로 돌기)
bool arrived = false;
uint8_t turn_level = 0;                  // 0 직진, 1 조금, 2 크게, 3 뒤로 (확정된 판단)
int8_t turn_side = 0;                    // −1 왼쪽, +1 오른쪽, 0 해당 없음
bool turn_pending = false;               // 바뀐 판단이 유지되는지 지켜보는 중
uint8_t turn_pending_level = 0;
int8_t turn_pending_side = 0;
unsigned long turn_pending_ms = 0;

// 진동모터
uint8_t motor_mode = MOTOR_OFF;
unsigned long motor_on_ms = 0;
unsigned long motor_period_ms = 0;
uint8_t motor_repeat = 0;                // 0이면 계속 반복
unsigned long motor_start_ms = 0;
bool motor_left_on = false;
bool motor_right_on = false;

// OLED
uint8_t oled_buf[1024];                  // 그리는 중인 화면 (page 8줄 × 128칸)
uint8_t oled_shadow[1024];               // OLED에 이미 보낸 화면
bool oled_page_force[8];                 // true면 비교하지 않고 그 줄 전체를 다시 보냄
bool oled_ok = false;
uint8_t oled_next_page = 0;
#if OLED_USE_SPI && OLED_CHIP != 1309
uint8_t oled_spi_buf[128];               // SPI로 보낼 복사본 (아래 oled_spi_write 설명 참고)
#endif
unsigned long oled_retry_ms = 0;
unsigned long oled_refresh_ms = 0;

// Bridge 연결 (이 변수들만 Bridge 함수와 loop가 함께 씀 → 복사할 때 noInterrupts로 보호)
nav_snapshot published;                  // loop → Bridge 함수: 0.1초마다 갱신되는 값 묶음
bridge_request pending;                  // Bridge 함수 → loop: 설정 요청
uint8_t canvas_pending[CANVAS_BYTES];    // Bridge 함수가 조각을 받아 쌓는 버퍼
uint8_t canvas_active[CANVAS_BYTES];     // 지금 표시하는 화면 (show 때 pending에서 복사)
bool canvas_on = false;
bool canvas_force = false;               // 사용자가 직접 연 화면: 길안내 중에도 표시
unsigned long canvas_until_ms = 0;
volatile bool canvas_changed = false;    // 새 화면을 받음 → loop가 바로 한 주기 실행
bool vibrate_pending = false;            // Bridge vibrate 요청
uint8_t vibrate_mode = 0;
unsigned long vibrate_on_ms = 0, vibrate_period_ms = 0;
uint8_t vibrate_repeat = 0;

imu_sample imu_latch;                    // read_imu가 마지막으로 내보낸 샘플 (read_pitch가 같은 샘플을 쓰도록)
unsigned long imu_latch_ms = 0;
bool imu_latch_valid = false;

// 주기
unsigned long last_tick_ms = 0;
unsigned long debug_last_ms = 0;
unsigned long tick_count = 0;

// ═════════ 6. 공용 도우미 ═════════
float wrap_360(float angle) {                      // 0 이상 360 미만으로
  if (!(angle > -100000.0f && angle < 100000.0f)) return 0.0f;
  while (angle >= 360.0f) angle -= 360.0f;
  while (angle < 0.0f) angle += 360.0f;
  return angle;
}

float wrap_180(float angle) {                      // −180 초과 +180 이하로
  if (!(angle > -100000.0f && angle < 100000.0f)) return 0.0f;
  while (angle > 180.0f) angle -= 360.0f;
  while (angle <= -180.0f) angle += 360.0f;
  return angle;
}

int round_to_int(float value) {
  return (int)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

// 숫자·문자열을 char 버퍼에 이어 쓰는 함수들 (끝 위치를 돌려줌, printf의 %f에 의존하지 않음)
char *put_str(char *p, const char *s) {
  while (*s) *p++ = *s++;
  *p = 0;
  return p;
}

char *put_uint(char *p, unsigned long value) {
  char digits[12];
  uint8_t count = 0;
  do {
    digits[count++] = (char)('0' + value % 10);
    value /= 10;
  } while (value > 0 && count < sizeof(digits));
  while (count > 0) *p++ = digits[--count];
  *p = 0;
  return p;
}

char *put_uint_padded(char *p, unsigned long value, uint8_t width) {   // 앞을 0으로 채움 (예: 053)
  unsigned long limit = 1;
  for (uint8_t i = 1; i < width; i++) limit *= 10;
  while (limit > 1 && value < limit) {
    *p++ = '0';
    limit /= 10;
  }
  return put_uint(p, value);
}

char *put_fixed(char *p, double value, uint8_t decimals) {             // 소수 자릿수를 고정해서 씀 (반올림)
  unsigned long scale = 1;
  for (uint8_t i = 0; i < decimals; i++) scale *= 10;
  bool negative = value < 0.0;
  if (negative) value = -value;
  double scaled = value * (double)scale + 0.5;
  if (!(scaled < 4294967040.0)) return put_str(p, "nan");              // NaN 또는 너무 큰 값
  unsigned long whole = (unsigned long)scaled;
  if (negative && whole != 0) *p++ = '-';
  p = put_uint(p, whole / scale);
  if (decimals > 0) {
    *p++ = '.';
    p = put_uint_padded(p, whole % scale, decimals);
  }
  return p;
}

char *put_hex8(char *p, uint8_t value) {                               // 1바이트를 16진수 두 글자로 (예: 0x68)
  const char *digits = "0123456789ABCDEF";
  *p++ = '0';
  *p++ = 'x';
  *p++ = digits[value >> 4];
  *p++ = digits[value & 0x0F];
  *p = 0;
  return p;
}

char *put_angle(char *p, float angle) {                                // 방위각 0.0 ~ 359.9 (반올림하면 360.0이 되는 값은 0.0으로)
  float wrapped = wrap_360(angle);
  if (wrapped >= 359.95f) wrapped = 0.0f;
  return put_fixed(p, wrapped, 1);
}

bool parse_decimal(const char *s, double *out) {                       // "123.45" → 123.45 (다른 글자가 섞이면 실패)
  bool negative = false;
  bool any_digit = false;
  double whole = 0.0, frac = 0.0, frac_div = 1.0;
  if (*s == '-') {
    negative = true;
    s++;
  } else if (*s == '+') {
    s++;
  }
  while (*s >= '0' && *s <= '9') {
    whole = whole * 10.0 + (double)(*s - '0');
    any_digit = true;
    s++;
  }
  if (*s == '.') {
    s++;
    while (*s >= '0' && *s <= '9') {
      frac = frac * 10.0 + (double)(*s - '0');
      frac_div *= 10.0;
      any_digit = true;
      s++;
    }
  }
  if (!any_digit || *s != 0) return false;
  double value = whole + frac / frac_div;
  *out = negative ? -value : value;
  return true;
}

// ═════════ 7. IMU ═════════
bool imu_bus_write(uint8_t address, uint8_t reg, uint8_t val) {
  IMU_WIRE.beginTransmission(address);
  IMU_WIRE.write(reg);
  IMU_WIRE.write(val);
  return IMU_WIRE.endTransmission() == 0;          // 0 = 센서가 ACK(응답)함
}

bool imu_bus_read(uint8_t address, uint8_t reg, uint8_t *buf, size_t len) {
  IMU_WIRE.beginTransmission(address);
  IMU_WIRE.write(reg);                             // 읽기 시작할 레지스터 주소
  if (IMU_WIRE.endTransmission(false) != 0) return false;
  if (IMU_WIRE.requestFrom(address, len) != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = (uint8_t)IMU_WIRE.read();
  return true;
}

bool imu_write_reg(uint8_t reg, uint8_t val) {
  return imu_bus_write(imu_addr, reg, val);
}

bool imu_read_regs(uint8_t reg, uint8_t *buf, size_t len) {
  return imu_bus_read(imu_addr, reg, buf, len);
}

bool imu_detect() {
  imu_who = 0;
  const uint8_t addresses[] = {IMU_ADDR_LOW, IMU_ADDR_HIGH};
  for (uint8_t address : addresses) {
    imu_addr = address;
    uint8_t id = 0;
    if (imu_read_regs(IMU_REG_WHO_AM_I, &id, 1) && id != 0 && id != 0xFF) {
      imu_who = id;
      return true;
    }
  }
  return false;
}

int16_t to_int16(const uint8_t *p) {               // 상위 바이트, 하위 바이트 → 부호 있는 16비트
  return (int16_t)((p[0] << 8) | p[1]);
}

// 슬립 해제 + 측정 설정 (delay 없음)
bool imu_config() {
  mag_initialized = false;
  mag_has_sample = false;
  magnetic_heading_valid = false;
  bool is_mpu9250 = imu_who == IMU_WHO_MPU9250;
  uint8_t accel_range = is_mpu9250 ? MPU9250_ACCEL_FS : 0;
  bool ok = imu_write_reg(IMU_REG_PWR_MGMT_1, 0x01)    // 슬립 해제 + 자이로 PLL 클럭 (응답 없으면 바로 실패)
         && imu_write_reg(IMU_REG_CONFIG, 0x06)        // 디지털 LPF 5Hz: 0.1초 주기로 읽어도 회전량이 빠지지 않게
         && imu_write_reg(IMU_REG_GYRO_CFG, 0x08)      // ±500 °/s → 65.5 LSB/(°/s)
         && imu_write_reg(IMU_REG_ACCEL_CFG, accel_range);
  if (!ok) return false;                           // 하나라도 실패하면 다음에 처음부터 다시

  if (is_mpu9250) {
    // MPU-9250에서는 자이로와 가속도 LPF를 각각 설정한다. A_DLPFCFG=6는 약 5Hz.
    uint8_t ranges[2];
    if (!imu_write_reg(IMU_REG_ACCEL_CFG2, 0x06) ||
        !imu_read_regs(IMU_REG_GYRO_CFG, ranges, sizeof(ranges)) ||
        (ranges[0] & 0x18) != 0x08 || (ranges[1] & 0x18) != accel_range) return false;
  }

  // 방금 슬립을 풀었으니 슬립 비트는 0으로 읽혀야 정상.
  // 깨운 뒤에도 1로 읽히는 칩(일부 호환 칩)은 이 비트로 전원 끊김을 판단할 수 없으므로 검사를 끔
  uint8_t pwr = 0;
  if (imu_read_regs(IMU_REG_PWR_MGMT_1, &pwr, 1)) sleep_check = !(pwr & IMU_SLEEP_BIT);

  imu_wake_ms = millis();                          // 안정화 시간 계산 시작
  return true;
}

// 부팅 때 한 번만: 리셋 후 설정 (setup()에서만 부르므로 delay가 있어도 됨)
bool imu_init() {
  if (!imu_detect() || !imu_write_reg(IMU_REG_PWR_MGMT_1, 0x80)) return false;
  delay(100);                                               // 리셋 완료 대기
  return imu_config();
}

bool fetch_imu_data(imu_sample *out) {
  bool is_mpu9250 = imu_who == IMU_WHO_MPU9250;
  // 전원이 순간 끊겼다 돌아오면 센서는 슬립 상태(측정값이 멈춤)로 다시 시작함.
  // I2C 응답은 정상이라 읽기가 "성공"해 버리므로, 슬립 비트를 먼저 확인해서 멈춘 값을 걸러냄
  if (sleep_check) {
    uint8_t pwr = 0;
    if (!imu_read_regs(IMU_REG_PWR_MGMT_1, &pwr, 1)) return false;
    if (pwr & IMU_SLEEP_BIT) return false;
  }
  if (is_mpu9250) {
    // MPU-9250은 리셋 후에도 SLEEP=0일 수 있어 자이로 범위가 초기값으로 돌아갔는지 검사한다.
    uint8_t range = 0;
    if (!imu_read_regs(IMU_REG_GYRO_CFG, &range, 1) || (range & 0x18) != 0x08) return false;
  }

  uint8_t buf[14];
  if (!imu_read_regs(IMU_REG_ACCEL_XOUT, buf, 14)) return false;   // 14바이트를 한 번에 → 7개 값이 같은 순간의 값
  float accel_scale = is_mpu9250 ? MPU9250_ACCEL_LSB_PER_G : IMU_ACCEL_LSB_PER_G;
  out->ax   = to_int16(&buf[0]) / accel_scale;
  out->ay   = to_int16(&buf[2]) / accel_scale;
  out->az   = to_int16(&buf[4]) / accel_scale;
  if (is_mpu9250) {
    out->ax -= BOARD_ACCEL_OFFSET_G[0];
    out->ay -= BOARD_ACCEL_OFFSET_G[1];
    out->az -= BOARD_ACCEL_OFFSET_G[2];
  }
  int16_t raw_temp = to_int16(&buf[6]);
  out->temp = is_mpu9250 ? raw_temp / 333.87f + 21.0f : raw_temp / 340.0f + 36.53f;
  out->gx   = to_int16(&buf[8])  / IMU_GYRO_LSB_PER_DPS;
  out->gy   = to_int16(&buf[10]) / IMU_GYRO_LSB_PER_DPS;
  out->gz   = to_int16(&buf[12]) / IMU_GYRO_LSB_PER_DPS;

  // 기울기도 같은 샘플로 계산. 모듈을 평평하게 눕히면 0°, X축 방향으로 기울이면 ±로 변함
  // (붙이는 방향에 따라 앞뒤 기울기가 다른 축에 나타날 수 있음)
  out->pitch = atan2f(-out->ax, sqrtf(out->ay * out->ay + out->az * out->az)) * 57.29578f;   // rad → deg
  return true;
}

// 0.1초마다: 센서를 읽어 imu_latest에 넣어 둠. Bridge 함수들은 이 값만 돌려줌
void imu_tick(unsigned long now) {
  if (!imu_ok) {                                   // 센서가 응답하지 않는 상태
    imu_latest.valid = false;
    if (now - imu_retry_ms >= IMU_RETRY_MS) {      // 1초에 한 번만 다시 설정 시도 (기다리지 않음)
      imu_retry_ms = now;
      imu_ok = imu_detect() && imu_config();
    }
    return;
  }
  if (now - imu_wake_ms < IMU_WARMUP_MS) {         // 깨운 직후에는 값이 안정될 때까지 건너뜀
    imu_latest.valid = false;
    return;
  }
  imu_sample fresh;
  if (!fetch_imu_data(&fresh)) {                   // 읽기 실패 또는 전원 끊김 감지
    imu_ok = false;
    imu_retry_ms = now - IMU_RETRY_MS;             // 다음 주기에 바로 다시 설정
    imu_latest.valid = false;
    return;
  }
  fresh.ms = now;
  fresh.valid = true;
  imu_latest = fresh;
}

bool mag_set_mode(uint8_t mode) {
  if (!imu_bus_write(AK8963_ADDRESS, AK8963_CNTL1, mode)) return false;
  delayMicroseconds(150);
  return true;
}

bool mag_init() {
  uint8_t id = 0;
  uint8_t adjustment[3];
  if (!imu_write_reg(IMU_REG_USER_CTRL, 0) || !imu_write_reg(IMU_REG_INT_PIN_CFG, 0x02) ||
      !imu_bus_read(AK8963_ADDRESS, AK8963_WIA, &id, 1) || id != 0x48 ||
      !mag_set_mode(0x00) || !mag_set_mode(0x0F) ||
      !imu_bus_read(AK8963_ADDRESS, AK8963_ASAX, adjustment, sizeof(adjustment)) ||
      !mag_set_mode(0x00) || !mag_set_mode(0x16)) return false;
  for (uint8_t axis = 0; axis < 3; axis++) {
    mag_sensitivity[axis] = 0.15f * (1.0f + (adjustment[axis] - 128.0f) / 256.0f);
  }
  return true;
}

void mag_tick(unsigned long now) {
  if (!imu_ok || imu_who != IMU_WHO_MPU9250) return;
  if (!mag_initialized) {
    if (now - mag_retry_ms >= IMU_RETRY_MS) {
      mag_retry_ms = now;
      mag_initialized = mag_init();
    }
    return;
  }
  if (motor_left_on || motor_right_on || now - motor_last_changed_ms < MAG_MOTOR_SETTLE_MS) return;

  uint8_t data[8];  // ST1, XYZ low-byte first, and ST2 to release the sample.
  if (!imu_bus_read(AK8963_ADDRESS, AK8963_ST1, data, sizeof(data))) {
    mag_initialized = false;
    mag_has_sample = false;
    magnetic_heading_valid = false;
    mag_retry_ms = now;
    return;
  }
  if (!(data[0] & 0x01) || (data[7] & 0x18) != 0x10) return;

  float measured[3];
  for (uint8_t axis = 0; axis < 3; axis++) {
    uint8_t low = 1 + 2 * axis;
    measured[axis] = (int16_t)((uint16_t)data[low + 1] << 8 | data[low]) * mag_sensitivity[axis];
  }
  mag_raw = {measured[1], measured[0], -measured[2]};  // AK8963 axes to MPU-9250 accel/gyro axes.
  mag_sample_ms = now;
  mag_has_sample = true;
  if (!imu_latest.valid) {
    magnetic_heading_valid = false;
    return;
  }
  CompassVector field = {(mag_raw.x - mag_offset.x) * mag_scale.x,
                         (mag_raw.y - mag_offset.y) * mag_scale.y,
                         (mag_raw.z - mag_offset.z) * mag_scale.z};
  magnetic_heading_valid = compass_heading(field, {imu_latest.ax, imu_latest.ay, imu_latest.az},
                                           mag_forward, magnetic_heading_deg);
}

bool mag_heading_fresh(unsigned long now) {
  return imu_latest.valid && magnetic_heading_valid && mag_has_sample && now - mag_sample_ms <= MAG_FIELD_FRESH_MS;
}

bool mag_true_heading_ready(unsigned long now) {
  return mag_heading_fresh(now) && mag_calibrated && !mag_calibrating &&
         mag_declination != MAG_DECLINATION_UNKNOWN;
}

void heading_fuse_compass(unsigned long now) {
  if (gps_use_mock || !mag_true_heading_ready(now) || mag_sample_ms != now) return;
  float reference = wrap_360(magnetic_heading_deg + mag_declination);
  heading_deg = heading_ok ? wrap_360(heading_deg + 0.15f * wrap_180(reference - heading_deg)) : reference;
  heading_ok = true;
}

// ═════════ 8. 방향(heading) 추정 ═════════
bool gyro_ready() {
  return gyro_bias_ok || gyro_cal_gave_up;
}

void still_restart(const float *rate, float acc_mag) {
  still_count = 1;
  for (uint8_t i = 0; i < 3; i++) {
    still_sum[i] = rate[i];
    still_min[i] = rate[i];
    still_max[i] = rate[i];
  }
  still_acc_min = acc_mag;
  still_acc_max = acc_mag;
}

// 가만히 있는 2초 구간을 찾으면 그 평균을 자이로 영점으로 삼음 (부팅 때와 그 뒤 가만히 있을 때마다)
void gyro_bias_update(const imu_sample *s, unsigned long now) {
  if (!gyro_cal_started) {
    gyro_cal_started = true;
    gyro_cal_start_ms = now;
  }
  if (!gyro_bias_ok && now - gyro_cal_start_ms > GYRO_CAL_TIMEOUT_MS) gyro_cal_gave_up = true;

  float rate[3] = { s->gx, s->gy, s->gz };
  float acc_mag = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
  if (still_count == 0) {
    still_restart(rate, acc_mag);
    return;
  }

  bool moving = (acc_mag < 0.90f || acc_mag > 1.10f);        // 중력(1g)과 다르면 움직이는 중
  for (uint8_t i = 0; i < 3; i++) {
    still_sum[i] += rate[i];
    if (rate[i] < still_min[i]) still_min[i] = rate[i];
    if (rate[i] > still_max[i]) still_max[i] = rate[i];
    if (still_max[i] - still_min[i] > STILL_GYRO_SPREAD_DPS) moving = true;
  }
  if (acc_mag < still_acc_min) still_acc_min = acc_mag;
  if (acc_mag > still_acc_max) still_acc_max = acc_mag;
  if (still_acc_max - still_acc_min > STILL_ACCEL_SPREAD_G) moving = true;
  still_count++;

  if (moving) {                                              // 움직였으면 이 샘플부터 다시 셈
    still_restart(rate, acc_mag);
    still_far_count = 0;
    return;
  }
  if (still_count < STILL_TICKS) return;

  // 2초 동안 변동이 없었음 → 평균이 영점 후보
  float mean[3];
  bool plausible = true, near_current = true;
  for (uint8_t i = 0; i < 3; i++) {
    mean[i] = still_sum[i] / (float)still_count;
    float step = mean[i] - gyro_bias[i];
    if (mean[i] > GYRO_BIAS_MAX_DPS || mean[i] < -GYRO_BIAS_MAX_DPS) plausible = false;
    if (step > GYRO_BIAS_STEP_DPS || step < -GYRO_BIAS_STEP_DPS) near_current = false;
  }
  still_count = 0;
  if (!plausible) {                                          // 변동은 없지만 값이 큼 = 일정한 속도로 도는 중 → 영점으로 쓰지 않음
    still_far_count = 0;
    return;
  }
  if (gyro_bias_ok && !near_current && ++still_far_count < 3) return;   // 크게 달라진 값은 6초 연속으로 같아야 믿음
  still_far_count = 0;
  for (uint8_t i = 0; i < 3; i++) gyro_bias[i] = mean[i];
  gyro_bias_ok = true;
}

// 자이로를 적분해서 heading 갱신.
// 센서가 어느 방향으로 붙어 있든, 중력 방향(위쪽) 둘레의 회전만 골라서 씀
void heading_update(const imu_sample *s) {
  unsigned long now_us = micros();
  float acc_mag = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
  if (acc_mag > 0.7f && acc_mag < 1.3f) {                    // 심하게 흔들릴 때의 가속도는 중력 추정에 쓰지 않음
    if (!up_ok) {
      up_vec[0] = s->ax;
      up_vec[1] = s->ay;
      up_vec[2] = s->az;
      up_ok = true;
    } else {
      up_vec[0] += UP_ALPHA * (s->ax - up_vec[0]);
      up_vec[1] += UP_ALPHA * (s->ay - up_vec[1]);
      up_vec[2] += UP_ALPHA * (s->az - up_vec[2]);
    }
  }
  float up_len = sqrtf(up_vec[0] * up_vec[0] + up_vec[1] * up_vec[1] + up_vec[2] * up_vec[2]);
  if (!up_ok || up_len < 0.1f) return;

  float wx = s->gx - gyro_bias[0];
  float wy = s->gy - gyro_bias[1];
  float wz = s->gz - gyro_bias[2];
  // 자이로는 위에서 볼 때 반시계방향이 +, 방위각은 시계방향이 + 이므로 부호를 뒤집음
  float previous_rate = yaw_rate_dps;
  yaw_rate_dps = -(wx * up_vec[0] + wy * up_vec[1] + wz * up_vec[2]) / up_len;

  if (heading_have_last && heading_ok && gyro_ready()) {
    float dt = (float)(now_us - heading_last_us) * 0.000001f;        // 실제로 지난 시간 [s]
    // 직전 값과 지금 값의 평균 × 시간 (사다리꼴 적분)
    if (dt > 0.0f && dt < 0.5f) heading_deg = wrap_360(heading_deg + 0.5f * (previous_rate + yaw_rate_dps) * dt);
  }
  heading_last_us = now_us;
  heading_have_last = true;
}

// ═════════ 9. GPS ═════════
// NMEA 해석과 품질 판정은 gps_nmea.h (하드웨어 의존 없음, PC에서 단위 테스트함)
gps_fix *gps_active() {                            // 지금 길안내에 쓰는 위치 (가상 또는 실제)
  return gps_use_mock ? &gps_mock : &gps_real;
}

unsigned long gps_current_baud() {
  return GPS_BAUD_LIST[gps_baud_index];
}

void gps_serial_begin(uint8_t baud_index, unsigned long now) {
  gps_baud_index = baud_index;
  gps_baud_since_ms = now;
  gps_nmea.len = 0;                                // 이전 보드레이트로 받던 줄은 버림
  GPS_SERIAL.begin(gps_current_baud());
}

// loop()가 돌 때마다: 도착해 있는 글자만 처리 (기다리지 않음)
void gps_poll(unsigned long now) {
  uint8_t budget = 96;                             // 한 바퀴에 처리할 최대 글자 수 (Bridge 응답이 늦어지지 않게)
  while (budget-- > 0 && GPS_SERIAL.available() > 0) {
    gps_feed(gps_nmea, (char)GPS_SERIAL.read(), now, GPS_LIMITS);
  }
}

// 0.1초마다: 문장이 계속 깨지면(GARBLED) 다음 보드레이트로 바꿔 봄
void gps_autobaud_tick(unsigned long now) {
#if GPS_AUTOBAUD
  if (gps_link != GPS_LINK_GARBLED) {
    gps_baud_since_ms = now;                       // 정상(또는 신호 없음)이면 지금 보드레이트 유지
    return;
  }
  if (now - gps_baud_since_ms < GPS_BAUD_HUNT_MS) return;
  uint8_t next = (uint8_t)((gps_baud_index + 1) % GPS_BAUD_COUNT);
  if (GPS_BAUD_LIST[next] == gps_current_baud()) next = (uint8_t)((next + 1) % GPS_BAUD_COUNT);   // 목록 첫 칸 중복 건너뜀
  gps_serial_begin(next, now);
  char text[96];
  char *p = put_str(text, "GPS: 문장이 계속 깨짐 → ");
  p = put_uint(p, gps_current_baud());
  put_str(p, " bps로 바꿔 봄\n");
  Monitor.print(text);
#else
  (void)now;
#endif
}

// 0.1초마다: 수신기 상태 → 길안내용 gps_real, 링크 상태
void gps_real_update(unsigned long now) {
  uint8_t link = (uint8_t)gps_link_status(gps_nmea, now, GPS_LIMITS);
  if (link != gps_link && !gps_use_mock) {
    char text[48];
    char *p = put_str(text, "GPS 링크: ");
    p = put_str(p, GPS_LINK_NAME[gps_link]);
    p = put_str(p, " → ");
    p = put_str(p, GPS_LINK_NAME[link]);
    put_str(p, "\n");
    Monitor.print(text);
  }
  gps_link = link;
  gps_real.valid = (link == GPS_LINK_FIX);
  gps_real.lat = gps_nmea.lat;
  gps_real.lon = gps_nmea.lon;
  gps_real.ms = gps_nmea.pos_ms;
  gps_real.speed_mps = gps_nmea.speed_mps;
  gps_real.course_deg = gps_nmea.course_deg;
  gps_real.course_valid = gps_nmea.course_valid;
  gps_real.sats = gps_nmea.sats_used;
}

void gps_mock_reset(unsigned long now) {
  gps_mock.lat = MOCK_START_LAT;
  gps_mock.lon = MOCK_START_LON;
  gps_mock.speed_mps = 0.0f;
  gps_mock.course_deg = MOCK_START_HEADING;
  gps_mock.course_valid = false;
  gps_mock.sats = 0;
  gps_mock.ms = now;
  gps_mock.valid = true;
  mock_last_ms = now;
  heading_deg = wrap_360(MOCK_START_HEADING);      // 부팅 때 바라보는 방향을 이 값으로 가정
  heading_ok = true;
}

// 0.1초마다: 실제 GPS는 수신기 상태 반영·보드레이트 탐색, 가상 GPS는 "걷기"
void gps_tick(unsigned long now) {
  gps_real_update(now);
  gps_autobaud_tick(now);
  if (!gps_use_mock) return;

  float dt = (float)(now - mock_last_ms) * 0.001f;
  mock_last_ms = now;
  gps_mock.ms = now;
  gps_mock.valid = true;
  gps_mock.speed_mps = 0.0f;
  // 안내 중이고 화살표가 정면(GO)으로 확정된 동안에만 바라보는 방향으로 이동 (책상에서 도착까지 확인하기 위한 가상 걸음)
  if (nav_state == NAV_GUIDE && turn_level == 0 && !turn_pending && heading_ok && dt > 0.0f && dt < 1.0f) {
    double step_m = (double)MOCK_SPEED_MPS * (double)dt;
    double heading_rad = (double)heading_deg * RAD_PER_DEG;
    gps_mock.lat += step_m * cos(heading_rad) / METERS_PER_DEG;
    gps_mock.lon += step_m * sin(heading_rad) / (METERS_PER_DEG * cos(gps_mock.lat * RAD_PER_DEG));
    gps_mock.speed_mps = MOCK_SPEED_MPS;
  }
}

// 걷는 중이면 GPS 진행 방향으로 heading을 시작·보정 (실제 GPS일 때만)
void heading_fuse_course() {
  if (gps_use_mock || mag_true_heading_ready(millis())) return;
  if (gps_nmea.course_seq == course_seq_used) return;   // 새 진행 방향이 들어왔을 때만
  course_seq_used = gps_nmea.course_seq;
  if (!gps_real.valid || !gps_real.course_valid || gps_real.speed_mps < COURSE_MIN_SPEED_MPS) {
    course_good_count = 0;                         // 느리거나 멈춰 있으면 진행 방향을 믿지 않음
    return;
  }
  if (!heading_ok) {
    if (++course_good_count >= COURSE_INIT_COUNT) {
      heading_deg = gps_real.course_deg;           // 처음: 걷는 방향 = 바라보는 방향으로 시작
      heading_ok = true;
    }
  } else {
    heading_deg = wrap_360(heading_deg + COURSE_GAIN * wrap_180(gps_real.course_deg - heading_deg));
  }
}

// ═════════ 10. 진동모터 ═════════
void motor_write(bool left_on, bool right_on) {
  if (left_on != motor_left_on || right_on != motor_right_on) motor_last_changed_ms = millis();
  if (left_on != motor_left_on) {
    digitalWrite(MOTOR_LEFT_PIN, (left_on != (MOTOR_ACTIVE_LOW != 0)) ? HIGH : LOW);
    motor_left_on = left_on;
  }
  if (right_on != motor_right_on) {
    digitalWrite(MOTOR_RIGHT_PIN, (right_on != (MOTOR_ACTIVE_LOW != 0)) ? HIGH : LOW);
    motor_right_on = right_on;
  }
}

// 패턴 지정. 같은 패턴을 다시 지정하면 박자를 유지하고, 달라지면 바로 첫 진동부터 시작
void motor_set_pattern(uint8_t mode, unsigned long on_ms, unsigned long period_ms, uint8_t repeat, unsigned long now) {
  if (mode == motor_mode && on_ms == motor_on_ms && period_ms == motor_period_ms && repeat == motor_repeat) return;
  motor_mode = mode;
  motor_on_ms = on_ms;
  motor_period_ms = period_ms;
  motor_repeat = repeat;
  motor_start_ms = now;
}

// loop()가 돌 때마다: 지금 시각에 맞춰 핀을 켜고 끔 (기다리지 않음)
void motor_update(unsigned long now) {
  if (mag_calibrating) {
    if (now - mag_calibration_started_ms < MAG_CALIBRATION_TIMEOUT_MS) {
      motor_write(false, false);
      return;
    }
    mag_calibrating = false;
  }
  bool left = false, right = false;
  if (motor_mode != MOTOR_OFF && motor_period_ms > 0) {
    unsigned long elapsed = now - motor_start_ms;
    unsigned long cycle = elapsed / motor_period_ms;
    unsigned long phase = elapsed % motor_period_ms;
    bool running = (motor_repeat == 0 || cycle < motor_repeat);
    bool first_half = running && phase < motor_on_ms;
    bool second_half = running && phase >= motor_period_ms / 2 && phase < motor_period_ms / 2 + motor_on_ms;
    if (motor_mode == MOTOR_LEFT) left = first_half;
    else if (motor_mode == MOTOR_RIGHT) right = first_half;
    else if (motor_mode == MOTOR_BOTH) left = right = first_half;
    else if (motor_mode == MOTOR_ALTERNATE) {
      left = first_half;
      right = second_half;
    }
  }
  motor_write(left, right);
}

// 판단 결과 → 진동 패턴
void motor_select(unsigned long now) {
  if (nav_state == NAV_ARRIVED) return;            // 도착 진동은 도착한 순간 한 번만 시작됨 (nav_tick)
  if ((long)(alert_until_ms - now) > 0) return;    // 알림 진동(GPS 끊김·터치 확인)이 끝날 때까지 기다림
  if (nav_state != NAV_GUIDE || turn_level == 0) {
    motor_set_pattern(MOTOR_OFF, 0, 0, 0, now);    // 정면이거나 안내 중이 아니면 끔
    return;
  }
  if (turn_level == 3) {
    motor_set_pattern(MOTOR_ALTERNATE, VIB_BACK_ON_MS, VIB_BACK_PERIOD_MS, 0, now);
    return;
  }
  uint8_t mode = (turn_side < 0) ? MOTOR_LEFT : MOTOR_RIGHT;     // 돌아야 하는 쪽 모터
  if (turn_level == 1) motor_set_pattern(mode, VIB_SLIGHT_ON_MS, VIB_SLIGHT_PERIOD_MS, 0, now);
  else motor_set_pattern(mode, VIB_HARD_ON_MS, VIB_HARD_PERIOD_MS, 0, now);
}

// ═════════ 11. 길안내 판단 ═════════
// 두 지점 사이의 거리 [m]와 방위각 [°] (리눅스 navigation.py와 같은 공식)
void geo_distance_bearing(double lat, double lon, double to_lat, double to_lon, float *distance_m, float *bearing_deg) {
  double phi_a = lat * RAD_PER_DEG;
  double phi_b = to_lat * RAD_PER_DEG;
  double d_phi = phi_b - phi_a;
  double d_lambda = (to_lon - lon) * RAD_PER_DEG;

  double sin_phi = sin(d_phi / 2.0);
  double sin_lambda = sin(d_lambda / 2.0);
  double a = sin_phi * sin_phi + cos(phi_a) * cos(phi_b) * sin_lambda * sin_lambda;
  if (a > 1.0) a = 1.0;
  *distance_m = (float)(2.0 * EARTH_RADIUS_M * atan2(sqrt(a), sqrt(1.0 - a)));

  double east = sin(d_lambda) * cos(phi_b);
  double north = cos(phi_a) * sin(phi_b) - sin(phi_a) * cos(phi_b) * cos(d_lambda);
  *bearing_deg = wrap_360((float)(atan2(east, north) / RAD_PER_DEG));
}

// 현재 위치 기준: 최종 목적지까지 직선 거리(도착 판정), 화살표 방향과 화면 거리(경로 안내 중이면 경로 기준)
void nav_compute_geometry(double lat, double lon) {
  float goal_bearing_deg;
  geo_distance_bearing(lat, lon, target_lat, target_lon, &goal_distance_m, &goal_bearing_deg);
  if (route_active) {
    float waypoint_distance_m;
    geo_distance_bearing(lat, lon, waypoint_lat, waypoint_lon, &waypoint_distance_m, &nav_bearing_deg);
    nav_distance_m = route_remaining_m;
  } else {
    nav_bearing_deg = goal_bearing_deg;
    nav_distance_m = goal_distance_m;
  }
  nav_geo_ok = true;
}

// |angle error|로 이탈 단계 결정. 경계에서 왔다 갔다 하지 않도록 지금 단계를 기준으로 여유(HYST_DEG)를 둠
uint8_t turn_level_for(float abs_error, uint8_t current) {
  const float limit[3] = { ALIGN_DEG, TURN_DEG, BACK_DEG };
  uint8_t level = current;
  while (level < 3 && abs_error > limit[level] + HYST_DEG) level++;
  while (level > 0 && abs_error < limit[level - 1] - HYST_DEG) level--;
  return level;
}

void turn_reset() {
  turn_level = 0;
  turn_side = 0;
  turn_pending = false;
}

// 방향 이탈 판단: 바뀐 단계가 일정 시간 유지돼야 확정
void turn_decide(unsigned long now) {
  float abs_error = nav_error_deg < 0.0f ? -nav_error_deg : nav_error_deg;
  uint8_t level = turn_level_for(abs_error, turn_level);
  int8_t side = 0;
  if (level == 1 || level == 2) side = (nav_error_deg < 0.0f) ? -1 : 1;   // 뒤로 돌기(3)는 좌우 구분 없음

  if (level == turn_level && side == turn_side) {
    turn_pending = false;
    return;
  }
  if (!turn_pending || level != turn_pending_level || side != turn_pending_side) {
    turn_pending = true;
    turn_pending_level = level;
    turn_pending_side = side;
    turn_pending_ms = now;
  }
  unsigned long hold = (level < turn_level) ? TURN_RELEASE_MS : TURN_HOLD_MS;
  if (now - turn_pending_ms >= hold) {
    turn_level = level;
    turn_side = side;
    turn_pending = false;
  }
}

int turn_code() {                                  // read_nav·디버그 출력용: 0, ±1, ±2, 3
  if (nav_state != NAV_GUIDE) return 0;
  if (turn_level == 3) return 3;
  return (int)turn_level * (int)turn_side;
}

// 안내 중이던 실제 GPS 위치를 GPS_LOST_ALERT_MS 동안 잃으면 진동으로 한 번 알림 (화면을 안 보는 상황 대비)
void gps_lost_alert_tick(uint8_t state, unsigned long now) {
  if (state != NAV_NO_FIX || gps_use_mock || !gps_nmea.had_fix) {
    gps_lost = false;
    gps_lost_alerted = false;
    return;
  }
  if (!gps_lost) {
    gps_lost = true;
    gps_lost_since_ms = now;
  }
  if (!gps_lost_alerted && now - gps_lost_since_ms >= GPS_LOST_ALERT_MS) {
    gps_lost_alerted = true;
    alert_until_ms = now + VIB_LOST_PERIOD_MS * VIB_LOST_REPEAT;
    motor_set_pattern(MOTOR_BOTH, VIB_LOST_ON_MS, VIB_LOST_PERIOD_MS, VIB_LOST_REPEAT, now);
    Monitor.print("GPS: 길안내 중 위치를 잃음 (진동으로 알림)\n");
  }
}

// 0.1초마다: 상태 결정 → 거리·방위각 → 이탈 판단
void nav_tick(unsigned long now) {
  if (route_active && now - route_update_ms > ROUTE_STALE_MS) {
    route_active = false;                          // Linux가 경로를 못 보내고 있음 (경로 요청 실패·앱 멈춤) → 직선 안내
    Monitor.print("route: waypoint lost -> straight guidance to the destination\n");
  }
  gps_fix *fix = gps_active();
  uint8_t state;
  if (!imu_latest.valid) {
    state = NAV_IMU_ERROR;
  } else if (!gyro_ready()) {
    state = NAV_CALIBRATING;
  } else if (!fix->valid) {
    state = NAV_NO_FIX;
    nav_geo_ok = false;
    arrived = false;
  } else {
    nav_compute_geometry(fix->lat, fix->lon);
    if (!arrived && goal_distance_m <= ARRIVE_RADIUS_M) arrived = true;        // 도착은 최종 목적지 직선 거리로만 판단
    else if (arrived && goal_distance_m > ARRIVE_EXIT_M) arrived = false;
    if (arrived) state = NAV_ARRIVED;
    else if (!heading_ok) state = NAV_NO_HEADING;
    else state = NAV_GUIDE;
  }

  if (state == NAV_GUIDE) {
    nav_error_deg = wrap_180(nav_bearing_deg - heading_deg);
    turn_decide(now);
  } else {
    turn_reset();
  }
  if (state == NAV_ARRIVED && nav_state != NAV_ARRIVED) {        // 도착한 순간: 양쪽 3번
    motor_set_pattern(MOTOR_BOTH, VIB_ARRIVE_ON_MS, VIB_ARRIVE_PERIOD_MS, VIB_ARRIVE_REPEAT, now);
  }
  gps_lost_alert_tick(state, now);
  nav_state = state;
}

// ═════════ 12. OLED (SSD1309 / SSD1306 / SH1106, 라이브러리 없이 SPI 또는 Wire로 직접 구동) ═════════
// ── 전송: 이 부분만 SPI / I2C에 따라 다름. 나머지(그리기·화면 갱신)는 공통 ──
#if OLED_USE_SPI
// DC 핀으로 명령(LOW)/데이터(HIGH)를 구분해서 보냄.
void oled_spi_write(bool is_data, const uint8_t *bytes, uint8_t count) {
  digitalWrite(OLED_DC_PIN, is_data ? HIGH : LOW);
#if OLED_CHIP == 1309
  // Waveshare 투명 OLED 예제의 SPI 모드 3. GPIO로 전송해 UNO Q의 SPI 핀 멀티플렉싱을 우회한다.
  digitalWrite(OLED_CS_PIN, LOW);
  for (uint8_t i = 0; i < count; i++) {
    for (uint8_t bit = 0x80; bit != 0; bit >>= 1) {
      digitalWrite(OLED_SCK_PIN, LOW);
      digitalWrite(OLED_MOSI_PIN, (bytes[i] & bit) ? HIGH : LOW);
      delayMicroseconds(1);
      digitalWrite(OLED_SCK_PIN, HIGH);
      delayMicroseconds(1);
    }
  }
  digitalWrite(OLED_CS_PIN, HIGH);
#else
  // UNO Q의 SPI.transfer는 송신 버퍼에 수신값을 덮어쓰므로 복사본을 사용한다.
  memcpy(oled_spi_buf, bytes, count);
  SPI.beginTransaction(SPISettings(OLED_SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(OLED_CS_PIN, LOW);
  SPI.transfer(oled_spi_buf, count);
  digitalWrite(OLED_CS_PIN, HIGH);
  SPI.endTransaction();
#endif
}

// setup()에서만: 핀 설정 + 하드웨어 리셋 (delay가 있어도 됨)
void oled_hw_setup() {
#if OLED_CHIP != 1309
  SPI.begin();
#endif
  pinMode(OLED_CS_PIN, OUTPUT);                    // SPI.begin() 뒤에 설정해야 CS를 직접 제어할 수 있음
  digitalWrite(OLED_CS_PIN, HIGH);
  pinMode(OLED_DC_PIN, OUTPUT);
  pinMode(OLED_RST_PIN, OUTPUT);
#if OLED_CHIP == 1309
  pinMode(OLED_MOSI_PIN, OUTPUT);
  pinMode(OLED_SCK_PIN, OUTPUT);
  digitalWrite(OLED_MOSI_PIN, LOW);
  digitalWrite(OLED_SCK_PIN, HIGH);
  const unsigned long reset_delay_ms = 100;
#else
  const unsigned long reset_delay_ms = 10;
#endif
  digitalWrite(OLED_RST_PIN, HIGH);
  delay(reset_delay_ms);
  digitalWrite(OLED_RST_PIN, LOW);                 // RES를 잠깐 LOW로 → 칩 초기화
  delay(reset_delay_ms);
  digitalWrite(OLED_RST_PIN, HIGH);
  delay(reset_delay_ms);
}
#else
void oled_hw_setup() {}                            // I2C는 Wire.begin()만 하면 됨 (setup의 ②)
#endif

// 명령 여러 개를 보냄. 성공하면 true
bool oled_command_list(const uint8_t *commands, uint8_t count) {
#if OLED_USE_SPI
  oled_spi_write(false, commands, count);
  return true;                                     // SPI는 응답(ACK)이 없어서 연결이 끊겨도 알 수 없음
#else
  OLED_WIRE.beginTransmission(OLED_ADDR);
  OLED_WIRE.write((uint8_t)0x00);                  // 컨트롤 바이트 0x00: 뒤따르는 바이트는 모두 명령
  for (uint8_t i = 0; i < count; i++) OLED_WIRE.write(commands[i]);
  return OLED_WIRE.endTransmission() == 0;         // 0 = OLED가 ACK(응답)함
#endif
}

#if OLED_USE_SPI && OLED_CHIP == 1309
// DIN/CLK also carry SDA/SCL on this module when the PCB is set to I2C.
// Release high levels so a slave can safely pull the data line low for ACK.
void oled_probe_line(uint8_t pin, bool release) {
  pinMode(pin, release ? INPUT_PULLUP : OUTPUT);
  delayMicroseconds(10);
}

bool oled_probe_address(uint8_t address) {
  oled_probe_line(OLED_MOSI_PIN, false);  // START
  oled_probe_line(OLED_SCK_PIN, false);
  uint8_t write_address = address << 1;
  for (uint8_t bit = 0x80; bit != 0; bit >>= 1) {
    oled_probe_line(OLED_MOSI_PIN, (write_address & bit) != 0);
    oled_probe_line(OLED_SCK_PIN, true);
    oled_probe_line(OLED_SCK_PIN, false);
  }
  oled_probe_line(OLED_MOSI_PIN, true);
  oled_probe_line(OLED_SCK_PIN, true);
  bool ack = digitalRead(OLED_SCK_PIN) == HIGH && digitalRead(OLED_MOSI_PIN) == LOW;
  oled_probe_line(OLED_SCK_PIN, false);
  oled_probe_line(OLED_MOSI_PIN, false);
  oled_probe_line(OLED_SCK_PIN, true);
  oled_probe_line(OLED_MOSI_PIN, true);   // STOP
  return ack;
}

String oled_probe_i2c() {
  digitalWrite(OLED_DC_PIN, LOW);
  digitalWrite(OLED_CS_PIN, LOW);
  oled_probe_line(OLED_MOSI_PIN, true);
  oled_probe_line(OLED_SCK_PIN, true);
  const char *result = "I2C lines held low";
  if (digitalRead(OLED_MOSI_PIN) == HIGH && digitalRead(OLED_SCK_PIN) == HIGH) {
    if (oled_probe_address(0x3C)) result = "I2C ACK at 0x3C";
    else if (oled_probe_address(0x3D)) result = "I2C ACK at 0x3D";
    else result = "No I2C ACK at 0x3C or 0x3D";
  }
  digitalWrite(OLED_CS_PIN, HIGH);
  pinMode(OLED_MOSI_PIN, OUTPUT);
  pinMode(OLED_SCK_PIN, OUTPUT);
  digitalWrite(OLED_SCK_PIN, HIGH);
  return result;
}

bool oled_test_start() {
  oled_test_started_ms = millis();
  oled_test_active = true;
  return true;
}

void oled_test_tick(unsigned long now) {
  if (!oled_test_active) return;
  unsigned long elapsed = now - oled_test_started_ms;
  bool light = elapsed < 90000 && elapsed % 3000 < 700;
  if (light != oled_test_lit) {
    const uint8_t commands[] = {0xAF, (uint8_t)(light ? 0xA5 : 0xA4)};
    oled_command_list(commands, sizeof(commands));
    oled_test_lit = light;
  }
  if (elapsed >= 90000) oled_test_active = false;
}
#endif

// 화면 데이터를 보냄 (count ≤ OLED_CHUNK). 성공하면 true
bool oled_data(const uint8_t *bytes, uint8_t count) {
#if OLED_USE_SPI
  oled_spi_write(true, bytes, count);
  return true;
#else
  OLED_WIRE.beginTransmission(OLED_ADDR);
  OLED_WIRE.write((uint8_t)0x40);                  // 컨트롤 바이트 0x40: 뒤따르는 바이트는 화면 데이터
  OLED_WIRE.write(bytes, count);
  return OLED_WIRE.endTransmission() == 0;
#endif
}

// display_off_first = true: 부팅 때 (화면을 껐다가 설정 후 켬) / false: 동작 중 재설정 (깜빡임 없음)
bool oled_send_config(bool display_off_first) {
  static const uint8_t config[] = {
    0xAE,                                          // 화면 끄기 (부팅 때만 보냄)
#if OLED_CHIP == 1309
    0xFD, 0x12,                                    // 명령 잠금 해제 (SSD1309, 혹시 잠겨 있어도 아래 명령이 먹도록)
    0xD5, 0x80,                                    // 표시 클럭 (Waveshare 1.51인치 예제)
#else
    0xD5, 0x80,                                    // 표시 클럭
#endif
    0xA8, 0x3F,                                    // 세로 64줄
    0xD3, 0x00,                                    // 세로 오프셋 없음
    0x40,                                          // 시작 줄 0
#if OLED_CHIP == 1106
    0xAD, 0x8B,                                    // 내부 승압 회로 켜기 (SH1106)
#elif OLED_CHIP == 1306
    0x8D, 0x14,                                    // 내부 승압 회로 켜기 (SSD1306)
    0x20, 0x02,                                    // 줄(page) 단위 주소 모드
    0x2E,                                          // 스크롤 끄기
#else
    // SSD1309에는 내부 승압 회로가 없음 → 승압은 모듈 보드의 12.5V 회로가 함 (명령 없음)
    0x20, 0x02,                                    // 줄(page) 단위 주소 모드
    0x2E,                                          // 스크롤 끄기
#endif
    (uint8_t)(OLED_FLIP_H ? 0xA0 : 0xA1),          // 좌우 방향
    (uint8_t)(OLED_FLIP_V ? 0xC0 : 0xC8),          // 상하 방향
    0xDA, 0x12,                                    // 패널 배선 방식 (128x64)
#if OLED_CHIP == 1309
    0x81, 0x6F,                                    // 밝기
    0xD9, 0x22,                                    // 프리차지 (Waveshare 1.51인치 예제)
    0xDB, 0x40,                                    // VCOMH (Waveshare 1.51인치 예제)
#else
    0x81, 0xCF,                                    // 밝기
    0xD9, 0xF1,                                    // 프리차지
    0xDB, 0x40,                                    // VCOMH
#endif
    0xA4,                                          // RAM 내용을 표시
    0xA6,                                          // 정상 표시 (반전 아님)
    0xAF                                           // 화면 켜기
  };
  uint8_t skip = display_off_first ? 0 : 1;
#if OLED_CHIP == 1309
  if (display_off_first) {
    if (!oled_command_list(config, sizeof(config) - 1)) return false;
    delay(200);                                    // Waveshare 예제의 설정 완료 후 화면 켜기 대기
    return oled_command_list(&config[sizeof(config) - 1], 1);
  }
#endif
  return oled_command_list(config + skip, (uint8_t)(sizeof(config) - skip));
}

bool oled_init() {
  if (!oled_send_config(true)) return false;
  for (uint8_t i = 0; i < OLED_PAGES; i++) oled_page_force[i] = true;   // 화면 전체를 한 번 다 보냄
  oled_refresh_ms = millis();
  return true;
}

// 한 줄(page)의 first~last 칸을 OLED로 보냄
bool oled_send_span(uint8_t page, uint8_t first, uint8_t last) {
  uint8_t column = (uint8_t)(first + OLED_COLUMN_OFFSET);
  uint8_t position[3] = { (uint8_t)(0xB0 | page), (uint8_t)(column & 0x0F), (uint8_t)(0x10 | (column >> 4)) };
  if (!oled_command_list(position, 3)) return false;

  uint16_t offset = (uint16_t)(page * 128 + first);
  uint8_t remaining = (uint8_t)(last - first + 1);
  while (remaining > 0) {
    uint8_t chunk = remaining > OLED_CHUNK ? OLED_CHUNK : remaining;
    if (!oled_data(&oled_buf[offset], chunk)) return false;
    memcpy(&oled_shadow[offset], &oled_buf[offset], chunk);
    offset = (uint16_t)(offset + chunk);
    remaining = (uint8_t)(remaining - chunk);
  }
  return true;
}

// loop()가 돌 때마다: 바뀐 줄을 하나만 찾아 바뀐 칸만 보냄 → 한 번에 오래 걸리지 않음
// 보낸 것이 있으면 true
bool oled_flush_step() {
  if (!oled_ok) return false;
  for (uint8_t i = 0; i < OLED_PAGES; i++) {
    uint8_t page = (uint8_t)((oled_next_page + i) % OLED_PAGES);
    const uint8_t *now_row = &oled_buf[page * 128];
    const uint8_t *sent_row = &oled_shadow[page * 128];
    int first = -1, last = -1;
    if (oled_page_force[page]) {
      first = 0;
      last = 127;
    } else {
      for (int x = 0; x < 128; x++) {
        if (now_row[x] != sent_row[x]) {
          if (first < 0) first = x;
          last = x;
        }
      }
    }
    if (first < 0) continue;                       // 이 줄은 바뀐 게 없음
    if (oled_send_span(page, (uint8_t)first, (uint8_t)last)) oled_page_force[page] = false;
    else oled_ok = false;                          // 응답 없음 → oled_maintain이 다시 초기화
    oled_next_page = (uint8_t)((page + 1) % OLED_PAGES);
    return true;
  }
  return false;
}

void oled_flush_all() {                            // setup()에서만: 화면 전체를 바로 보냄
  for (uint8_t i = 0; i < 2 * OLED_PAGES; i++) {
    if (!oled_flush_step()) break;
  }
}

// 0.1초마다: 응답이 없으면 다시 초기화, 주기적으로 설정을 다시 보내 스스로 복구
void oled_maintain(unsigned long now) {
  if (!oled_ok) {
    if (now - oled_retry_ms >= OLED_RETRY_MS) {
      oled_retry_ms = now;
      oled_ok = oled_init();
    }
    return;
  }
  if (now - oled_refresh_ms >= OLED_REFRESH_MS) {
    oled_refresh_ms = now;
    if (!oled_send_config(false)) {
      oled_ok = false;
      return;
    }
    for (uint8_t i = 0; i < OLED_PAGES; i++) oled_page_force[i] = true;
  }
}

// ── 그리기 (oled_buf에만 그림. 실제 전송은 oled_flush_step) ──
void oled_clear() {
  memset(oled_buf, 0, sizeof(oled_buf));
}

void oled_pixel(int x, int y) {
  if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
  oled_buf[(y >> 3) * 128 + x] |= (uint8_t)(1 << (y & 7));
}

void oled_hline(int x_from, int x_to, int y) {
  if (x_from > x_to) {
    int swap = x_from;
    x_from = x_to;
    x_to = swap;
  }
  for (int x = x_from; x <= x_to; x++) oled_pixel(x, y);
}

void oled_fill_rect(int x, int y, int w, int h) {
  for (int row = y; row < y + h; row++) oled_hline(x, x + w - 1, row);
}

long divide_rounded(long numerator, long denominator) {                 // 반올림 나눗셈 (denominator > 0)
  if (numerator >= 0) return (numerator + denominator / 2) / denominator;
  return -((-numerator + denominator / 2) / denominator);
}

void oled_fill_triangle(int xa, int ya, int xb, int yb, int xc, int yc) {
  int swap;
  if (ya > yb) { swap = ya; ya = yb; yb = swap; swap = xa; xa = xb; xb = swap; }   // 위에서 아래 순서로 정렬
  if (yb > yc) { swap = yb; yb = yc; yc = swap; swap = xb; xb = xc; xc = swap; }
  if (ya > yb) { swap = ya; ya = yb; yb = swap; swap = xa; xa = xb; xb = swap; }
  for (int y = ya; y <= yc; y++) {
    long x_long = (yc == ya) ? xa : xa + divide_rounded((long)(xc - xa) * (y - ya), yc - ya);   // 긴 변 (a→c)
    long x_short;
    if (y < yb) x_short = xa + divide_rounded((long)(xb - xa) * (y - ya), yb - ya);            // 위쪽 변 (a→b)
    else if (yc == yb) x_short = xb;
    else x_short = xb + divide_rounded((long)(xc - xb) * (y - yb), yc - yb);                   // 아래쪽 변 (b→c)
    oled_hline((int)x_long, (int)x_short, y);
  }
}

void oled_char(int x, int y, char c, uint8_t scale) {
  if (c < 0x20 || c > 0x7E) c = '?';
  const uint8_t *glyph = &FONT_5X7[(uint8_t)(c - 0x20) * 5];
  for (uint8_t col = 0; col < 5; col++) {
    for (uint8_t row = 0; row < 7; row++) {
      if (glyph[col] & (1 << row)) oled_fill_rect(x + col * scale, y + row * scale, scale, scale);
    }
  }
}

int oled_text_width(const char *s, uint8_t scale) {
  int length = (int)strlen(s);
  return length > 0 ? length * 6 * scale - scale : 0;
}

void oled_text(int x, int y, const char *s, uint8_t scale) {
  while (*s) {
    oled_char(x, y, *s++, scale);
    x += 6 * scale;
  }
}

void oled_text_center(int center_x, int y, const char *s, uint8_t scale) {
  oled_text(center_x - oled_text_width(s, scale) / 2, y, s, scale);
}

// 한글 글꼴(UTF-8)로 그림. top = 줄의 맨 윗 픽셀. 그린 폭을 돌려줌
//   KO_BOLD·KO_REGULAR: 한 줄 13px (한글 12px 폭), KO_SMALL: 한 줄 10px (한글 10px 폭)
int ko_text(int x, int top, const char *s, const KoFont &f) {
  int baseline = top + f.top - 1;
  int pen = x;
  while (*s) {
    const KoGlyph *g = ko_glyph(f, ko_next_char(s));
    if (!g) continue;
    for (uint8_t r = 0; r < g->h; r++) {
      for (uint8_t c = 0; c < g->w; c++) {
        if (ko_glyph_pixel(f, g, c, r)) oled_pixel(pen + g->xoff + c, baseline - (g->yoff + g->h - 1 - r));
      }
    }
    pen += g->advance;
  }
  return pen - x;
}

void ko_text_center(int top, const char *s, const KoFont &f) {
  ko_text((128 - ko_text_width(f, s)) / 2, top, s, f);
}

// 위(정면)를 가리키는 화살표를 시계방향으로 angle_deg만큼 돌려서 그림
void oled_arrow(int center_x, int center_y, float angle_deg) {
  // 화살표 모양의 꼭짓점 (x: 오른쪽 +, y: 위쪽 +). 0~2 머리, 3~6 몸통 (몸통 위쪽은 머리와 조금 겹침)
  static const int8_t shape[7][2] = { { 0, 27 }, { -17, 3 }, { 17, 3 }, { -6, 7 }, { 6, 7 }, { 6, -25 }, { -6, -25 } };
  float angle_rad = angle_deg * 0.017453293f;
  float sin_a = sinf(angle_rad);
  float cos_a = cosf(angle_rad);
  int px[7], py[7];
  for (uint8_t i = 0; i < 7; i++) {
    float x = (float)shape[i][0];
    float y = (float)shape[i][1];
    px[i] = center_x + round_to_int(x * cos_a + y * sin_a);
    py[i] = center_y - round_to_int(-x * sin_a + y * cos_a);     // 화면은 아래쪽이 +
  }
  oled_fill_triangle(px[0], py[0], px[1], py[1], px[2], py[2]);
  oled_fill_triangle(px[3], py[3], px[4], py[4], px[5], py[5]);
  oled_fill_triangle(px[3], py[3], px[5], py[5], px[6], py[6]);
}

void format_distance(char *out, float meters) {    // "242m", "1.2km", "35km"
  char *p = out;
  if (meters < 999.5f) {
    p = put_uint(p, (unsigned long)(meters + 0.5f));
    put_str(p, "m");
  } else if (meters < 9950.0f) {
    p = put_fixed(p, meters / 1000.0f, 1);
    put_str(p, "km");
  } else if (meters < 999500.0f) {
    p = put_uint(p, (unsigned long)(meters / 1000.0f + 0.5f));
    put_str(p, "km");
  } else {
    put_str(p, ">999km");
  }
}

void oled_pixel_off(int x, int y) {
  if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
  oled_buf[(y >> 3) * 128 + x] &= (uint8_t)~(1 << (y & 7));
}

// loop()마다: 터치센서를 읽어 탭·두 번 탭·길게 누르기 판정. 실제 동작(Wi-Fi 설정 등)은 Linux가 read_touch로 받아 처리
void touch_tick(unsigned long now) {
  bool level = digitalRead(TOUCH_PIN) == HIGH;
  TouchEvent event = touch_update(touch, TOUCH_ACTIVE_LOW ? !level : level, now, TOUCH_CONFIG);
  if (event == TOUCH_NONE) return;
  if (event == TOUCH_LONG) {                       // 손을 떼도 된다는 확인 진동
    alert_until_ms = now + VIB_TOUCH_ON_MS + 50;
    motor_set_pattern(MOTOR_BOTH, VIB_TOUCH_ON_MS, VIB_TOUCH_ON_MS + 50, 1, now);
  }
  static const char *const NAME[5] = { "", "탭", "두 번 톡톡", "5초 누르기", "1초 누르기" };
  char text[48];
  char *p = put_str(text, "터치: ");
  p = put_str(p, NAME[event]);
  put_str(p, "\n");
  Monitor.print(text);
}

// 누르는 동안 맨 아랫줄에 진행 막대
//   메뉴·안내 화면이 떠 있으면 "선택"까지 1초 (실행), 아니면 "Wi-Fi"까지 5초 (Wi-Fi 설정 모드)
void draw_touch_bar(unsigned long now, bool menu_like) {
  unsigned long held = touch_held_ms(touch, now);
  if (held < (menu_like ? 150UL : TOUCH_BAR_MS)) return;
  for (int y = 54; y < 64; y++) {
    for (int x = 0; x < 128; x++) oled_pixel_off(x, y);
  }
  if (menu_like ? touch.hold_fired : touch.long_fired) {
    ko_text_center(54, "손을 떼세요", KO_SMALL);
    return;
  }
  unsigned long goal = menu_like ? TOUCH_CONFIG.hold_ms : TOUCH_CONFIG.long_ms;
  ko_text(0, 54, menu_like ? "선택" : "Wi-Fi", KO_SMALL);
  int width = (int)((held > goal ? goal : held) * 98UL / goal);
  oled_fill_rect(28, 57, width, 5);
  oled_hline(28, 126, 56);
  oled_hline(28, 126, 62);
}

// 덧씌움 화면을 보여 줄지: 살아 있고, 사용자가 직접 연 화면이거나 길안내·도착 화면이 아닐 때만
bool canvas_visible(unsigned long now) {
  noInterrupts();
  bool on = canvas_on && (long)(canvas_until_ms - now) > 0;
  bool force = canvas_force;
  interrupts();
  return on && (force || (nav_state != NAV_GUIDE && nav_state != NAV_ARRIVED));
}

// 위치가 없을 때 화면: 원인을 링크 상태로 나눠서 보여 줌 (현장에서 바로 조치할 수 있게)
void draw_gps_problem(unsigned long now) {
  char text[48];
  char *p;
  if (gps_link == GPS_LINK_NO_SIGNAL) {            // 바이트가 하나도 안 옴 → 전원·배선
    ko_text_center(4, "GPS 신호 없음", KO_BOLD);
    ko_text_center(22, "GPS TX → 보드 D0", KO_REGULAR);
    ko_text_center(38, "배선을 확인하세요", KO_REGULAR);
  } else if (gps_link == GPS_LINK_GARBLED) {       // 바이트는 오는데 문장이 깨짐 → 보드레이트·노이즈
    ko_text_center(4, "GPS 데이터 오류", KO_BOLD);
    ko_text_center(22, GPS_AUTOBAUD ? "통신 속도 찾는 중" : "통신 속도 확인", KO_REGULAR);
    p = put_uint(text, gps_current_baud());
    put_str(p, " bps");
    ko_text_center(38, text, KO_REGULAR);
  } else if (gps_link == GPS_LINK_WEAK_FIX) {      // 위치는 있지만 품질 미달
    ko_text_center(4, "위치 약함", KO_BOLD);
    p = put_str(text, "위성 ");
    p = put_uint(p, gps_nmea.sats_used);
    p = put_str(p, "개 (");
    p = put_uint(p, GPS_MIN_SATS);
    put_str(p, "개 필요)");
    ko_text_center(22, text, KO_REGULAR);
    p = put_str(text, "HDOP ");
    if (gps_nmea.hdop_valid && gps_nmea.hdop < 99.0f) p = put_fixed(p, gps_nmea.hdop, 1);
    else p = put_str(p, "--");
    p = put_str(p, " (");
    p = put_fixed(p, GPS_MAX_HDOP, 1);
    put_str(p, " 이하)");
    ko_text_center(38, text, KO_REGULAR);
  } else {                                         // 문장은 정상, 위치 없음 → 위성 대기 (실내에서는 정상)
    ko_text_center(4, gps_nmea.had_fix ? "GPS 끊김" : "위성 찾는 중", KO_BOLD);
    p = put_str(text, "위성 ");
    p = put_uint(p, gps_sats_in_view(gps_nmea, now));
    p = put_str(p, "개 · 신호 ");
    put_uint(p, gps_best_cn0(gps_nmea, now));
    ko_text_center(22, text, KO_REGULAR);
    if (mag_heading_fresh(now)) {
      bool true_north = mag_true_heading_ready(now);
      p = put_str(text, true_north ? "진북 " : "자북 ");
      float degrees = true_north ? wrap_360(magnetic_heading_deg + mag_declination) : magnetic_heading_deg;
      p = put_uint(p, (unsigned long)round_to_int(degrees) % 360);
      p = put_str(p, "°");
      if (!mag_calibrated) put_str(p, " (보정 전)");
      ko_text_center(38, text, KO_REGULAR);
    } else {
      ko_text_center(38, "하늘이 트인 곳으로", KO_REGULAR);
    }
  }
}

// 0.1초마다: 상태에 맞는 화면을 oled_buf에 그림
void draw_frame(unsigned long now) {
  char text[48];
  char *p;
  oled_clear();
  if (canvas_visible(now)) {                       // Linux가 그린 메뉴·QR·한글 안내
    noInterrupts();
    memcpy(oled_buf, canvas_active, CANVAS_BYTES);
    interrupts();
    draw_touch_bar(now, true);
    return;
  }

  if (nav_state == NAV_IMU_ERROR) {
    ko_text_center(6, "IMU 오류", KO_BOLD);
    ko_text_center(24, "IMU 배선을", KO_REGULAR);
    ko_text_center(38, "확인하세요", KO_REGULAR);
  } else if (nav_state == NAV_CALIBRATING) {
    ko_text_center(6, "가만히 두세요", KO_BOLD);
    ko_text_center(24, "자이로 영점을", KO_REGULAR);
    ko_text_center(38, "맞추는 중", KO_REGULAR);
  } else if (nav_state == NAV_NO_FIX) {
    draw_gps_problem(now);                         // 링크 상태별로 원인과 할 일을 표시
  } else if (nav_state == NAV_ARRIVED) {
    ko_text_center(8, "도착했습니다", KO_BOLD);
    p = put_str(text, "남은 거리 ");
    format_distance(p, nav_distance_m);
    ko_text_center(30, text, KO_REGULAR);
  } else {
    // 왼쪽 64x64: 화살표 (방향을 모르면 '?')
    if (nav_state == NAV_GUIDE) oled_arrow(31, 32, 5.0f * (float)round_to_int(nav_error_deg / 5.0f));
    else oled_char(17, 11, '?', 6);

    // 오른쪽 (x 68~127): 남은 거리 / 안내 / 지금 방향 / 목적지 방향
    format_distance(text, nav_distance_m);
    oled_text(68, 1, text, 2);                     // 숫자는 크게 (5×7 글꼴 2배)

    const char *action;
    if (nav_state != NAV_GUIDE) action = "걸으세요"; // 걸어야 GPS 진행 방향으로 heading을 알 수 있음
    else if (turn_level == 0) action = "직진";
    else if (turn_level == 3) action = "뒤로";
    else action = (turn_side < 0) ? "왼쪽" : "오른쪽";
    int width = ko_text(68, 18, action, KO_BOLD);
    if (nav_state == NAV_GUIDE && turn_level != 0 && turn_level != 3) {   // 돌아야 할 각도 (들어갈 때만)
      p = put_uint(text, (unsigned long)round_to_int(nav_error_deg < 0.0f ? -nav_error_deg : nav_error_deg));
      put_str(p, "°");
      if (68 + width + 3 + ko_text_width(KO_SMALL, text) <= 128) ko_text(68 + width + 3, 20, text, KO_SMALL);
    }

    p = put_str(text, "방향 ");
    if (heading_ok) {
      p = put_uint(p, (unsigned long)round_to_int(heading_deg) % 360);
      p = put_str(p, "°");
    } else {
      p = put_str(p, "--");
    }
    if (!gyro_bias_ok) put_str(p, "?");            // 자이로 영점을 못 잡은 상태 (방향이 흐를 수 있음)
    ko_text(68, 32, text, KO_SMALL);

    p = put_str(text, "목표 ");
    p = put_uint(p, (unsigned long)round_to_int(nav_bearing_deg) % 360);
    put_str(p, "°");
    ko_text(68, 43, text, KO_SMALL);
  }

  // 맨 아랫줄: GPS 종류
  if (gps_use_mock) {
    put_str(text, "가상 GPS");
  } else {
    p = put_str(text, "위성 ");                    // 사용 위성 수 + HDOP (예: "위성 12 H0.9", 오른쪽 칸 60px에 맞춤)
    p = put_uint(p, gps_nmea.sats_used);
    p = put_str(p, " H");
    if (gps_nmea.hdop_valid && gps_nmea.hdop < 10.0f) put_fixed(p, gps_nmea.hdop, 1);
    else put_str(p, "--");
  }
  if (nav_state == NAV_GUIDE || nav_state == NAV_NO_HEADING) ko_text(68, 54, text, KO_SMALL);
  else ko_text_center(54, text, KO_SMALL);
  draw_touch_bar(now, false);
}

// ═════════ 13. Bridge 연결 ═════════
// Bridge 함수는 loop()와 다른 스레드에서, loop() 도중에 끼어들어 실행될 수 있음
// (Arduino_RPClite 0.3.0부터는 provide_safe로 등록해도 Bridge 스레드가 처리하는 경우가 있음)
// 그래서 Bridge 함수는 센서·길안내 변수를 직접 건드리지 않음
//   읽기: loop()가 0.1초마다 통째로 복사해 두는 published만 읽음
//   쓰기: pending에 요청만 적어 둠 → loop()가 다음 바퀴에 반영
// 복사하는 아주 짧은 순간에만 noInterrupts()로 끼어들기를 막음

// loop 쪽: 0.1초마다 현재 값을 published에 복사
void snapshot_publish() {
  gps_fix *fix = gps_active();
  nav_snapshot s;
  unsigned long now = millis();
  s.gps.link = gps_link;
  s.gps.mode = gps_auto ? 2 : (gps_use_mock ? 1 : 0);
  s.gps.baud = gps_current_baud();
  s.gps.rx_bytes = gps_nmea.rx_bytes;
  s.gps.sentences = gps_nmea.sentences;
  s.gps.checksum_errors = gps_nmea.checksum_errors;
  s.gps.dropped_lines = gps_nmea.dropped_lines;
  s.gps.jump_rejects = gps_nmea.jump_reject_total;
  s.gps.quality = gps_nmea.fix_quality;
  s.gps.sats_used = gps_nmea.sats_used;
  s.gps.sats_view = gps_sats_in_view(gps_nmea, now);
  s.gps.best_cn0 = gps_best_cn0(gps_nmea, now);
  s.gps.hdop_valid = gps_nmea.hdop_valid;
  s.gps.hdop = gps_nmea.hdop;
  s.gps.fix_age_valid = gps_nmea.had_fix;
  s.gps.fix_age_ms = now - gps_nmea.pos_ms;
  s.gps.utc_valid = gps_nmea.utc_valid;
  s.gps.utc_hhmmss = gps_nmea.utc_hhmmss;
  s.imu = imu_latest;
  s.fix_valid = fix->valid;
  s.lat = fix->lat;
  s.lon = fix->lon;
  s.sats = gps_real.sats;
  s.state = nav_state;
  s.turn = (int8_t)turn_code();
  s.heading_ok = heading_ok;
  s.geo_ok = nav_geo_ok;
  s.mock = gps_use_mock;
  s.cal = gyro_bias_ok;
  s.error_deg = nav_error_deg;
  s.heading_deg = heading_deg;
  s.bearing_deg = nav_bearing_deg;
  s.distance_m = nav_distance_m;
  s.touch_pressed = touch.pressed;
  s.touch_held_ms = touch_held_ms(touch, now);
  s.touch_taps = touch.taps;
  s.touch_doubles = touch.doubles;
  s.touch_longs = touch.longs;
  s.touch_holds = touch.holds;
  noInterrupts();
  published = s;
  interrupts();
}

// 가상 GPS ↔ 실제 GPS 전환 (자동 전환과 set_gps_mock이 함께 씀)
void gps_set_mock(bool on, unsigned long now) {
  if (on == gps_use_mock) return;
  gps_use_mock = on;
  arrived = false;
  turn_reset();
  course_good_count = 0;
  course_seq_used = gps_nmea.course_seq;
  if (gps_use_mock) gps_mock_reset(now);           // 가상 위치·방향을 처음 값으로
  else heading_ok = false;                         // 실제 GPS: 걷기 시작해야 방향을 알 수 있음 (가상으로 가정한 방향은 버림)
}

// 0.1초마다: 자동 모드에서 GPS 문장이 들어왔으면 실제 GPS로 바꿈
void gps_auto_select(unsigned long now) {
  if (!gps_auto || !gps_nmea.any_sentence) return;
  gps_auto = false;                                // 한 번 바꾸면 재부팅 전까지 유지 (실측 도중 가상으로 돌아가지 않게)
  if (gps_use_mock) {
    gps_set_mock(false, now);
    Monitor.print("GPS: D0에서 GPS 모듈을 찾음 → 실제 GPS 사용\n");
  }
}

// loop 쪽: Bridge로 들어온 설정 요청을 꺼내서 반영. 반영한 것이 있으면 true
bool bridge_apply_requests(unsigned long now) {
  noInterrupts();
  bridge_request request = pending;
  pending.target_set = false;
  pending.waypoint_set = false;
  pending.heading_set = false;
  pending.mock_set = false;
  interrupts();

  noInterrupts();
  bool canvas_new = canvas_changed;
  canvas_changed = false;
  bool vib = vibrate_pending;
  uint8_t vib_mode = vibrate_mode, vib_repeat = vibrate_repeat;
  unsigned long vib_on = vibrate_on_ms, vib_period = vibrate_period_ms;
  vibrate_pending = false;
  interrupts();

  if (vib) {                                       // 진동 시험·알림: 안내 진동이 끊지 않게 알림 시간을 잡아 둠
    alert_until_ms = now + vib_period * vib_repeat;
    motor_set_pattern(vib_mode, vib_on, vib_period, vib_repeat, now);
  }

  bool applied = canvas_new;                       // 새 화면은 다음 주기를 기다리지 않고 바로 그림
  if (request.target_set) {
    target_lat = request.target_lat;
    target_lon = request.target_lon;
    arrived = false;                               // 새 목적지 → 도착 판정 다시
    route_active = false;                          // 옛 목적지의 경로는 버림 (새 경로가 오면 다시 켜짐)
    applied = true;
  }
  if (request.waypoint_set) {
    if (fabs(request.goal_lat - target_lat) <= ROUTE_GOAL_MATCH_DEG && fabs(request.goal_lon - target_lon) <= ROUTE_GOAL_MATCH_DEG) {
      if (!route_active) Monitor.print("route: following the route from Linux\n");
      route_active = true;
      waypoint_lat = request.waypoint_lat;
      waypoint_lon = request.waypoint_lon;
      route_remaining_m = request.remaining_m;
      route_update_ms = now;
      applied = true;
    }                                              // 다르면: 목적지가 막 바뀌어 옛 경로가 온 것 → 무시
  }
  if (request.mock_set) {
    gps_auto = false;                              // 리눅스가 정하면 그 값으로 고정 (자동 전환 끝)
    gps_set_mock(request.mock_on, now);
    applied = true;
  }
  if (request.heading_set) {
    heading_deg = request.heading_deg;
    heading_ok = true;
    applied = true;
  }
  return applied;
}

// Bridge 쪽: published를 통째로 복사해 옴
void snapshot_read(nav_snapshot *out) {
  noInterrupts();
  *out = published;
  interrupts();
}

bool sample_fresh(const imu_sample *sample) {
  return sample->valid && (millis() - sample->ms <= SAMPLE_STALE_MS);
}

bool imu_ready() {
  nav_snapshot s;
  snapshot_read(&s);
  return sample_fresh(&s.imu);
}

String read_imu_info() {
  if (imu_who == 0) return "No IMU response at I2C 0x68/0x69";
  char text[80];
  const char *model = "Unknown MPU-compatible IMU";
  if (imu_who == IMU_WHO_MPU9250) model = "MPU-9250";
  else if (imu_who == IMU_WHO_MPU6050) model = "MPU-6050";
  char *p = put_str(text, model);
  p = put_str(p, " I2C=");
  p = put_hex8(p, imu_addr);
  p = put_str(p, " WHO_AM_I=");
  p = put_hex8(p, imu_who);
  put_str(p, imu_ok ? " configured" : " not configured");
  return text;
}

String read_mag() {
  if (!mag_has_sample || millis() - mag_sample_ms > MAG_FIELD_FRESH_MS) return "";
  char text[64];
  char *p = put_uint(text, mag_sample_ms); *p++ = ',';
  p = put_fixed(p, mag_raw.x, 2); *p++ = ',';
  p = put_fixed(p, mag_raw.y, 2); *p++ = ',';
  put_fixed(p, mag_raw.z, 2);
  return text;
}

String read_compass() {
  char text[40];
  char *p = text;
  unsigned long now = millis();
  if (mag_heading_fresh(now)) p = put_angle(p, magnetic_heading_deg);
  *p++ = ',';
  if (mag_true_heading_ready(now)) p = put_angle(p, wrap_360(magnetic_heading_deg + mag_declination));
  *p++ = ',';
  put_uint(p, mag_calibrated ? 1 : 0);
  return text;
}

bool set_mag_calibrating(bool enabled) {
  if (enabled && !mag_initialized) return false;
  mag_calibrating = enabled;
  mag_calibration_started_ms = millis();
  return true;
}

bool set_mag_calibration(float bx, float by, float bz, float sx, float sy, float sz,
                         float declination, int forward_axis) {
  const float offsets[] = {bx, by, bz};
  const float scales[] = {sx, sy, sz};
  for (uint8_t axis = 0; axis < 3; axis++) {
    if (!isfinite(offsets[axis]) || fabsf(offsets[axis]) > 4000.0f ||
        !isfinite(scales[axis]) || scales[axis] < 0.25f || scales[axis] > 4.0f) return false;
  }
  if ((!isfinite(declination) || fabsf(declination) > 180.0f) && declination != MAG_DECLINATION_UNKNOWN) return false;
  if (forward_axis == 0 || forward_axis < -3 || forward_axis > 3) return false;
  float forward[3] = {};
  forward[abs(forward_axis) - 1] = forward_axis < 0 ? -1.0f : 1.0f;
  mag_forward = {forward[0], forward[1], forward[2]};
  mag_offset = {bx, by, bz};
  mag_scale = {sx, sy, sz};
  mag_declination = declination;
  mag_calibrated = true;
  magnetic_heading_valid = false;
  return true;
}

String read_imu() {
  nav_snapshot s;
  snapshot_read(&s);
  if (!sample_fresh(&s.imu)) return String("");
  unsigned long now = millis();
  noInterrupts();
  imu_latch = s.imu;                               // read_pitch가 같은 샘플을 쓰도록 기억
  imu_latch_ms = now;
  imu_latch_valid = true;
  interrupts();

  char text[96];
  char *p = text;
  p = put_fixed(p, s.imu.ax, 3);   *p++ = ',';
  p = put_fixed(p, s.imu.ay, 3);   *p++ = ',';
  p = put_fixed(p, s.imu.az, 3);   *p++ = ',';
  p = put_fixed(p, s.imu.gx, 2);   *p++ = ',';
  p = put_fixed(p, s.imu.gy, 2);   *p++ = ',';
  p = put_fixed(p, s.imu.gz, 2);   *p++ = ',';
  p = put_fixed(p, s.imu.temp, 2);
  return String(text);
}

float read_pitch() {
  nav_snapshot s;
  snapshot_read(&s);
  unsigned long now = millis();
  noInterrupts();
  bool use_latch = imu_latch_valid && (now - imu_latch_ms <= PITCH_LATCH_MS);
  float latched_pitch = imu_latch.pitch;
  interrupts();
  // read_imu 직후라면 그때 내보낸 샘플의 pitch → 한 행의 7개 값과 pitch가 항상 같은 시점
  if (use_latch) return latched_pitch;
  if (!sample_fresh(&s.imu)) return ERR_VALUE;
  return s.imu.pitch;
}

float read_heading() {
  nav_snapshot s;
  snapshot_read(&s);
  return s.heading_ok ? s.heading_deg : -999.0f;
}

String read_gps() {
  nav_snapshot s;
  snapshot_read(&s);
  if (!s.fix_valid) return String("");
  char text[40];
  char *p = text;
  p = put_fixed(p, s.lat, 6);   *p++ = ',';
  p = put_fixed(p, s.lon, 6);
  return String(text);
}

// "link,mode,baud,rx_bytes,sentences,checksum_err,dropped,quality,sats_used,sats_view,best_cn0,hdop,fix_age_ms,utc,jump_rejects"
String read_gps_status() {
  static const char *const MODE_NAME[3] = { "REAL", "MOCK", "AUTO" };
  nav_snapshot s;
  snapshot_read(&s);
  const gps_status_snapshot &g = s.gps;
  char text[160];
  char *p = text;
  p = put_str(p, GPS_LINK_NAME[g.link]);           *p++ = ',';
  p = put_str(p, MODE_NAME[g.mode]);               *p++ = ',';
  p = put_uint(p, g.baud);                         *p++ = ',';
  p = put_uint(p, g.rx_bytes);                     *p++ = ',';
  p = put_uint(p, g.sentences);                    *p++ = ',';
  p = put_uint(p, g.checksum_errors);              *p++ = ',';
  p = put_uint(p, g.dropped_lines);                *p++ = ',';
  p = put_uint(p, g.quality);                      *p++ = ',';
  p = put_uint(p, g.sats_used);                    *p++ = ',';
  p = put_uint(p, g.sats_view);                    *p++ = ',';
  p = put_uint(p, g.best_cn0);                     *p++ = ',';
  if (g.hdop_valid) p = put_fixed(p, g.hdop, 2);
  *p++ = ',';
  if (g.fix_age_valid) p = put_uint(p, g.fix_age_ms);
  *p++ = ',';
  if (g.utc_valid) p = put_uint_padded(p, g.utc_hhmmss, 6);
  *p++ = ',';
  put_uint(p, g.jump_rejects);
  return String(text);
}

// base64 한 글자 → 0~63, 아니면 -1
int canvas_b64_digit(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

// 표준 base64(= 패딩 포함)를 풀어 out에 씀. 푼 바이트 수, 형식이 틀리거나 max_bytes를 넘으면 -1
int canvas_b64_decode(const String &text, uint8_t *out, unsigned int max_bytes) {
  unsigned int length = text.length();
  if (length == 0 || length % 4 != 0) return -1;
  unsigned int padding = (text[length - 1] == '=') + (text[length - 2] == '=');
  unsigned int bytes = length / 4 * 3 - padding;
  if (bytes > max_bytes) return -1;
  unsigned int written = 0;
  for (unsigned int i = 0; i < length; i += 4) {
    int v[4];
    for (uint8_t k = 0; k < 4; k++) {
      char c = text[i + k];
      bool pad_ok = c == '=' && i + 4 == length && k >= 2;
      v[k] = pad_ok ? 0 : canvas_b64_digit(c);
      if (v[k] < 0) return -1;
    }
    uint32_t chunk = ((uint32_t)v[0] << 18) | ((uint32_t)v[1] << 12) | ((uint32_t)v[2] << 6) | (uint32_t)v[3];
    for (uint8_t k = 0; k < 3 && written < bytes; k++) out[written++] = (uint8_t)(chunk >> (16 - 8 * k));
  }
  return (int)written;
}

// CRC-16/CCITT-FALSE (Linux oled_canvas.crc16과 같은 계산)
uint16_t canvas_crc16(const uint8_t *data, unsigned int length) {
  uint16_t crc = 0xFFFF;
  for (unsigned int i = 0; i < length; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0; bit < 8; bit++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

bool oled_canvas_write(int offset, String b64) {
  uint8_t chunk[CANVAS_CHUNK_MAX];
  int length = canvas_b64_decode(b64, chunk, CANVAS_CHUNK_MAX);
  if (length <= 0 || offset < 0 || offset + length > (int)CANVAS_BYTES) return false;
  noInterrupts();
  memcpy(&canvas_pending[offset], chunk, (size_t)length);
  interrupts();
  return true;
}

bool oled_canvas_show(int ttl_ms, int flags, int crc) {
  if (ttl_ms < 200 || ttl_ms > 60000) return false;
  // pending은 Bridge 함수만 쓰므로 여기서 읽어도 안전. 기대한 내용이 아니면(MCU 재시작 등) 거부 → Linux가 전체를 다시 보냄
  if (canvas_crc16(canvas_pending, CANVAS_BYTES) != (uint16_t)crc) return false;
  unsigned long now = millis();
  noInterrupts();
  memcpy(canvas_active, canvas_pending, CANVAS_BYTES);
  canvas_force = (flags & 1) != 0;
  canvas_until_ms = now + (unsigned long)ttl_ms;
  canvas_on = true;
  canvas_changed = true;
  interrupts();
  return true;
}

bool vibrate(int mode, int on_ms, int period_ms, int repeat) {
  if (mode < MOTOR_LEFT || mode > MOTOR_BOTH || on_ms < 20 || on_ms > 2000 ||
      period_ms < on_ms || period_ms > 5000 || repeat < 1 || repeat > 10) return false;
  noInterrupts();
  vibrate_mode = (uint8_t)mode;
  vibrate_on_ms = (unsigned long)on_ms;
  vibrate_period_ms = (unsigned long)period_ms;
  vibrate_repeat = (uint8_t)repeat;
  vibrate_pending = true;
  interrupts();
  return true;
}

bool oled_canvas_clear() {
  noInterrupts();
  canvas_on = false;
  canvas_changed = true;
  interrupts();
  return true;
}

// "pressed,held_ms,taps,doubles,longs,holds"
String read_touch() {
  nav_snapshot s;
  snapshot_read(&s);
  char text[64];
  char *p = text;
  *p++ = s.touch_pressed ? '1' : '0';           *p++ = ',';
  p = put_uint(p, s.touch_held_ms);              *p++ = ',';
  p = put_uint(p, s.touch_taps);                 *p++ = ',';
  p = put_uint(p, s.touch_doubles);              *p++ = ',';
  p = put_uint(p, s.touch_longs);                *p++ = ',';
  put_uint(p, s.touch_holds);
  return String(text);
}

bool start_gps_rx_probe() {
  gps_probe_start = millis();
  gps_probe_bytes = gps_nmea.rx_bytes;
  gps_probe_edges = 0;
  gps_probe_high = 0;
  gps_probe_low = 0;
  gps_probe_previous = digitalRead(GPS_RX_PIN);
  gps_probe_active = true;
  return true;
}

void gps_rx_probe_tick(unsigned long now) {
  if (!gps_probe_active) return;
  if (now - gps_probe_start >= GPS_PROBE_MS) {
    gps_probe_bytes = gps_nmea.rx_bytes - gps_probe_bytes;
    gps_probe_active = false;
    return;
  }
  // Read the input level through the GPIO register without changing the UART pin mux.
  int level = digitalRead(GPS_RX_PIN);
  if (level != gps_probe_previous) gps_probe_edges++;
  if (level == HIGH) gps_probe_high++;
  else gps_probe_low++;
  gps_probe_previous = level;
}

String read_gps_rx_probe() {
  if (gps_probe_active) return "running";
  char text[80];
  char *p = put_uint(text, gps_probe_high); *p++ = ',';
  p = put_uint(p, gps_probe_low); *p++ = ',';
  p = put_uint(p, gps_probe_edges); *p++ = ',';
  put_uint(p, gps_probe_bytes);
  return text;
}

// "ms,state,turn,error,heading,bearing,dist,lat,lon,sats,mock,cal" (모르는 값은 빈칸)
String read_nav() {
  nav_snapshot s;
  snapshot_read(&s);
  char text[160];
  char *p = text;
  p = put_uint(p, millis());                                        *p++ = ',';
  p = put_str(p, NAV_STATE_NAME[s.state]);                          *p++ = ',';
  if (s.turn < 0) *p++ = '-';
  p = put_uint(p, (unsigned long)(s.turn < 0 ? -s.turn : s.turn));  *p++ = ',';
  if (s.state == NAV_GUIDE) p = put_fixed(p, s.error_deg, 1);
  *p++ = ',';
  if (s.heading_ok) p = put_angle(p, s.heading_deg);
  *p++ = ',';
  if (s.geo_ok) p = put_angle(p, s.bearing_deg);
  *p++ = ',';
  if (s.geo_ok) p = put_fixed(p, s.distance_m, 1);
  *p++ = ',';
  if (s.fix_valid) p = put_fixed(p, s.lat, 6);
  *p++ = ',';
  if (s.fix_valid) p = put_fixed(p, s.lon, 6);
  *p++ = ',';
  p = put_uint(p, s.sats);                                          *p++ = ',';
  p = put_uint(p, s.mock ? 1 : 0);                                  *p++ = ',';
  p = put_uint(p, s.cal ? 1 : 0);
  return String(text);
}

bool set_target(double lat, double lon) {
  if (!(lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0)) return false;
  noInterrupts();
  pending.target_lat = lat;
  pending.target_lon = lon;
  pending.target_set = true;
  interrupts();
  return true;
}

bool set_waypoint(double goal_lat, double goal_lon, double wp_lat, double wp_lon, double remaining_m) {
  if (!(goal_lat >= -90.0 && goal_lat <= 90.0 && goal_lon >= -180.0 && goal_lon <= 180.0)) return false;
  if (!(wp_lat >= -90.0 && wp_lat <= 90.0 && wp_lon >= -180.0 && wp_lon <= 180.0)) return false;
  if (!(remaining_m >= 0.0 && remaining_m <= 100000.0)) return false;      // NaN·음수·100km 초과는 거부
  noInterrupts();
  pending.goal_lat = goal_lat;
  pending.goal_lon = goal_lon;
  pending.waypoint_lat = wp_lat;
  pending.waypoint_lon = wp_lon;
  pending.remaining_m = (float)remaining_m;
  pending.waypoint_set = true;
  interrupts();
  return true;
}

bool set_heading(double heading) {
  if (!(heading >= 0.0 && heading < 360.0)) return false;   // NaN·무한대·범위 밖은 거부 (Linux 쪽 검증과 같은 규칙)
  float wrapped = wrap_360((float)heading);
  noInterrupts();
  pending.heading_deg = wrapped;
  pending.heading_set = true;
  interrupts();
  return true;
}

bool set_gps_mock(bool on) {
  noInterrupts();
  pending.mock_on = on;
  pending.mock_set = true;
  interrupts();
  return on;
}

// ═════════ 14. 실행 순서 ═════════
// Monitor(App Lab 콘솔)에 상태 한 줄. 한 줄을 통째로 만들어 한 번에 보냄
void print_status(unsigned long now) {
  if (DEBUG_PRINT_MS == 0 || now - debug_last_ms < DEBUG_PRINT_MS) return;
  debug_last_ms = now;
  char text[256];
  char *p = text;
  p = put_str(p, "[nav] ");
  p = put_str(p, NAV_STATE_NAME[nav_state]);
  p = put_str(p, " turn=");
  int turn = turn_code();
  if (turn < 0) *p++ = '-';
  p = put_uint(p, (unsigned long)(turn < 0 ? -turn : turn));
  p = put_str(p, " err=");
  if (nav_state == NAV_GUIDE) p = put_fixed(p, nav_error_deg, 1);
  p = put_str(p, " hdg=");
  if (heading_ok) p = put_angle(p, heading_deg);
  p = put_str(p, " brg=");
  if (nav_geo_ok) p = put_angle(p, nav_bearing_deg);
  p = put_str(p, " dist=");
  if (nav_geo_ok) p = put_fixed(p, nav_distance_m, 1);
  p = put_str(p, route_active ? " route=ON" : " route=OFF");
  p = put_str(p, " gps=");
  p = put_str(p, gps_use_mock ? "MOCK" : GPS_LINK_NAME[gps_link]);
  p = put_str(p, " sats=");
  p = put_uint(p, gps_nmea.sats_used);
  p = put_str(p, " hdop=");
  if (gps_nmea.hdop_valid) p = put_fixed(p, gps_nmea.hdop, 2);
  p = put_str(p, " nmea=");
  p = put_uint(p, gps_nmea.sentences);
  p = put_str(p, " cks=");
  p = put_uint(p, gps_nmea.checksum_errors);
  p = put_str(p, " rx=");
  p = put_uint(p, gps_nmea.rx_bytes);
  p = put_str(p, " view=");
  p = put_uint(p, gps_sats_in_view(gps_nmea, now));
  p = put_str(p, " cn0=");
  p = put_uint(p, gps_best_cn0(gps_nmea, now));
  p = put_str(p, " yaw=");
  p = put_fixed(p, yaw_rate_dps, 1);
  p = put_str(p, " cal=");
  p = put_uint(p, gyro_bias_ok ? 1 : 0);
  p = put_str(p, imu_latest.valid ? " imu=OK" : " imu=FAIL");
  p = put_str(p, mag_initialized ? " mag=OK" : " mag=OFF");
#if OLED_USE_SPI
  p = put_str(p, " oled=SPI");
#else
  p = put_str(p, oled_ok ? " oled=OK" : " oled=FAIL");
#endif
  put_str(p, "\n");
  Monitor.print(text);
}

// 0.1초마다 실행되는 한 주기
void run_tick(unsigned long now) {
  imu_tick(now);                                   // ① IMU 읽기
  if (imu_latest.valid) {
    imu_last_good_ms = now;
    gyro_bias_update(&imu_latest, now);            // ② 가만히 있으면 자이로 영점 측정
    heading_update(&imu_latest);                   // ③ 자이로 적분 → heading
  } else {
    heading_have_last = false;                     // 못 읽은 구간은 적분하지 않음
    still_count = 0;
    still_far_count = 0;
    if (!gps_use_mock && heading_ok && now - imu_last_good_ms > HEADING_LOST_MS) heading_ok = false;
  }
  gps_auto_select(now);                            // ④ 자동 모드: GPS 문장이 들어왔으면 실제 GPS로
  gps_tick(now);                                   //    GPS 유효시간 검사 / 가상 GPS 걷기
  mag_tick(now);
  heading_fuse_compass(now);
  heading_fuse_course();                           // ⑤ 걷는 중이면 GPS 진행 방향으로 heading 보정
  nav_tick(now);                                   // ⑥ 거리·방위각 계산, 방향 이탈 판단
  motor_select(now);                               // ⑦ 판단 결과 → 진동 패턴
  draw_frame(now);                                 // ⑧ 화면 그리기 (전송은 loop에서 조금씩)
  oled_maintain(now);                              // ⑨ OLED 재연결·주기적 재설정
  snapshot_publish();                              // ⑩ Bridge 함수가 읽을 값 갱신
  tick_count++;
}

void setup() {
  // ⓪ 터치센서: 선이 빠져도 "안 눌림"으로 읽히게 반대쪽으로 당겨 둠
  pinMode(TOUCH_PIN, TOUCH_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
  touch_reset(touch, millis());

  // ① 진동모터 핀: 가장 먼저 꺼 둠 (리눅스 부팅을 기다리는 동안 울리지 않게)
  pinMode(MOTOR_LEFT_PIN, OUTPUT);
  pinMode(MOTOR_RIGHT_PIN, OUTPUT);
  digitalWrite(MOTOR_LEFT_PIN, (MOTOR_ACTIVE_LOW != 0) ? HIGH : LOW);
  digitalWrite(MOTOR_RIGHT_PIN, (MOTOR_ACTIVE_LOW != 0) ? HIGH : LOW);

  // ② I2C 시작, OLED 준비 후 시작 화면
  IMU_WIRE.begin();
#if !OLED_USE_SPI
  OLED_WIRE.begin();                               // 같은 버스(Wire)면 두 번 불러도 문제없음
#endif
#if I2C_CLOCK_HZ > 0
  IMU_WIRE.setClock(I2C_CLOCK_HZ);
#if !OLED_USE_SPI
  OLED_WIRE.setClock(I2C_CLOCK_HZ);
#endif
#endif
  oled_hw_setup();                                 // SPI: 핀 설정 + 리셋 / I2C: 할 일 없음
  oled_ok = oled_init();
  oled_clear();
  ko_text_center(8, "스마트 고글", KO_BOLD);
  ko_text_center(28, "시작하는 중", KO_REGULAR);
  ko_text_center(48, "Linux 준비를 기다림", KO_SMALL);
  oled_flush_all();

  // ③ Bridge: 리눅스 쪽 arduino-router가 준비될 때까지 기다림
  Bridge.begin();
  Monitor.begin(115200);

  // ④ IMU 리셋 후 설정 (delay는 여기서만)
  imu_ok = imu_init();

  // ⑤ GPS UART 시작, 가상 GPS 준비
  gps_reset(gps_nmea);
  gps_serial_begin(0, millis());
  if (gps_use_mock) gps_mock_reset(millis());

  // ⑥ 함수 등록: 리눅스에서 이 이름으로 호출함 (함수들은 published / pending 만 쓰므로 어느 스레드에서 실행돼도 안전)
  Bridge.provide_safe("imu_ready",    imu_ready);
  Bridge.provide_safe("read_imu_info", read_imu_info);
  Bridge.provide_safe("read_mag", read_mag);
  Bridge.provide_safe("read_compass", read_compass);
  Bridge.provide_safe("set_mag_calibrating", set_mag_calibrating);
  Bridge.provide_safe("set_mag_calibration", set_mag_calibration);
  Bridge.provide_safe("read_imu",     read_imu);
  Bridge.provide_safe("read_pitch",   read_pitch);
  Bridge.provide_safe("read_gps",     read_gps);
  Bridge.provide_safe("read_gps_status", read_gps_status);
  Bridge.provide_safe("start_gps_rx_probe", start_gps_rx_probe);
  Bridge.provide_safe("read_gps_rx_probe", read_gps_rx_probe);
  Bridge.provide_safe("read_nav",     read_nav);
  Bridge.provide_safe("set_target",   set_target);
  Bridge.provide_safe("set_waypoint", set_waypoint);
  Bridge.provide_safe("read_heading", read_heading);
  Bridge.provide_safe("set_heading",  set_heading);
  Bridge.provide_safe("set_gps_mock", set_gps_mock);
  Bridge.provide_safe("oled_canvas_write", oled_canvas_write);
  Bridge.provide_safe("oled_canvas_show", oled_canvas_show);
  Bridge.provide_safe("oled_canvas_clear", oled_canvas_clear);
  Bridge.provide_safe("read_touch",   read_touch);
  Bridge.provide_safe("vibrate",      vibrate);
#if OLED_USE_SPI && OLED_CHIP == 1309
  Bridge.provide_safe("oled_probe_i2c", oled_probe_i2c);
  Bridge.provide_safe("oled_test_start", oled_test_start);
#endif

  // ⑦ 부팅 결과 출력
  Monitor.println(read_imu_info());
  char text[160];
#if OLED_USE_SPI
  char *p = put_str(text, "OLED: SPI (DC D7, RST D8, CS D10) - 응답 확인 불가, 화면을 직접 보세요");
#else
  char *p = put_str(text, oled_ok ? "OLED: I2C 정상" : "OLED: I2C 응답 없음 (주소 0x3C/0x3D 확인)");
#endif
#if GPS_MODE == 2
  p = put_str(p, ", GPS: 자동 (D0에 NMEA가 오기 전까지 가상)\n");
#elif GPS_MODE == 1
  p = put_str(p, ", GPS: 가상 위치\n");
#else
  p = put_str(p, ", GPS: D0의 실제 모듈\n");
#endif
  Monitor.print(text);

  last_tick_ms = millis() - TICK_MS;               // 첫 주기를 바로 실행
}

void loop() {
  unsigned long now = millis();
  gps_rx_probe_tick(now);
  touch_tick(now);                                 // 터치센서 (떨림 제거·탭·길게 누르기 판정)
  gps_poll(now);                                   // ① GPS 글자 처리 (도착한 것만)
  if (bridge_apply_requests(now)) last_tick_ms = now - TICK_MS;   // ② Bridge 설정 요청 반영 → 바로 한 주기 실행
  if (now - last_tick_ms >= TICK_MS) {             // ③ 0.1초마다: 센서 읽기 → 판단 → 화면 그리기
    last_tick_ms += TICK_MS;
    if (now - last_tick_ms >= TICK_MS) last_tick_ms = now;   // 많이 밀렸으면 몰아서 하지 않고 지금부터 다시
    run_tick(now);
  }
  motor_update(millis());                          // ④ 진동 박자에 맞춰 핀 켜고 끄기
  oled_flush_step();                               // ⑤ 바뀐 화면을 한 번에 한 줄씩 전송
#if OLED_USE_SPI && OLED_CHIP == 1309
  oled_test_tick(millis());
#endif
  print_status(now);                                // ⑥ 1초마다 상태 한 줄 출력
  // ※ delay()를 넣지 말 것: loop가 한 바퀴 돌 때마다 Bridge 호출이 처리되므로 그만큼 응답이 늦어짐
}
