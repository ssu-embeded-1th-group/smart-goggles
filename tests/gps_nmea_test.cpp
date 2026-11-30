// gps_nmea_test.cpp — sketch/gps_nmea.h 단위 테스트 (PC에서 실행)
//
//   c++ -std=c++17 -Wall -Wextra -Werror -I sketch tests/gps_nmea_test.cpp -o /tmp/gps_nmea_test && /tmp/gps_nmea_test
//   (python3 -m unittest test_gps_nmea 가 위 명령을 대신 실행함)
//
// 실제 문장은 2026-11-30 NEO-M8N 실측 로그(diagnostics/gps/2026-11-30_GPS_실측값.md)에서 가져옴.
// 단, 공개 저장소이므로 위도·경도는 목적지 근처 가상 위치로 옮기고 체크섬을 다시 계산함 (나머지 값은 실측 그대로).

#include <cstdio>
#include <cstring>
#include <string>
#include "gps_nmea.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                              \
  do {                                                                           \
    checks++;                                                                    \
    if (!(cond)) {                                                               \
      failures++;                                                                \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);                \
    }                                                                            \
  } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((double)(a) - (double)(b)) <= (tol))

static const GpsLimits LIMITS = {
  /*min_sats*/ 4, /*max_hdop*/ 5.0f, /*fix_timeout_ms*/ 3000, /*link_timeout_ms*/ 3000,
  /*max_speed_mps*/ 30.0f, /*jump_slack_m*/ 50.0f, /*max_jump_rejects*/ 5,
};

static void feed(GpsState &g, const std::string &text, uint32_t now) {
  for (char c : text) gps_feed(g, c, now, LIMITS);
}

static void feed_line(GpsState &g, const std::string &sentence, uint32_t now) {
  feed(g, sentence + "\r\n", now);
}

// 본문("GNRMC,...")에 체크섬을 붙여 완전한 문장으로
static std::string nmea(const std::string &body) {
  uint8_t sum = 0;
  for (char c : body) sum ^= (uint8_t)c;
  char tail[8];
  std::snprintf(tail, sizeof(tail), "*%02X", sum);
  return "$" + body + tail;
}

// ── 실측 문장 ──
static const char *INDOOR_NO_FIX[] = {
  "$GPGSV,1,1,00,0*65",
  "$GLGSV,1,1,00,0*79",
  "$GNGLL,,,,,,V,N*7A",
  "$GNRMC,,V,,,,,,,,,,N,V*37",
  "$GNVTG,,,,,,,,,N*2E",
  "$GNGGA,,,,,,0,00,99.99,,,,,,*56",
  "$GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99,1*33",
  "$GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99,2*30",
};

static const char *OUTDOOR_FIX[] = {
  "$GNRMC,052609.00,A,3729.75820,N,12657.36923,E,0.055,,301126,,,A,V*16",
  "$GNGGA,052609.00,3729.75820,N,12657.36923,E,1,06,1.83,100.0,M,19.0,M,,*42",
  "$GPGSV,2,1,08,04,46,284,33,09,,,21,14,,,17,16,67,314,31,0*6D",
  "$GPGSV,2,2,08,18,19,074,32,27,54,198,44,29,02,038,17,32,,,15,0*5B",
  "$GLGSV,1,1,03,66,42,264,43,,,,17,,,,32,0*4C",
};

static void test_checksum_and_helpers() {
  char good[] = "$GNRMC,,V,,,,,,,,,,N,V*37";
  CHECK(gps_checksum_ok(good));
  char bad[] = "$GNRMC,,V,,,,,,,,,,N,V*38";
  CHECK(!gps_checksum_ok(bad));
  char no_star[] = "$GNRMC,,V,,,";
  CHECK(!gps_checksum_ok(no_star));
  char trailing[] = "$GNRMC,,V,,,,,,,,,,N,V*37X";
  CHECK(!gps_checksum_ok(trailing));

  double v;
  CHECK(gps_parse_number("3729.75820", &v));
  CHECK_NEAR(v, 3729.7582, 1e-9);
  CHECK(!gps_parse_number("", &v));
  CHECK(!gps_parse_number("12a", &v));

  double deg;
  CHECK(gps_to_degrees("3729.75820", "N", true, &deg));
  CHECK_NEAR(deg, 37.495970, 1e-6);
  CHECK(gps_to_degrees("12657.36923", "W", false, &deg));
  CHECK_NEAR(deg, -126.956154, 1e-6);
  CHECK(!gps_to_degrees("3660.0", "N", true, &deg));     // 60분 이상
  CHECK(!gps_to_degrees("3729.0", "E", true, &deg));     // 위도에 E
  CHECK(!gps_to_degrees("3729.0", "", true, &deg));
}

static void test_no_signal_at_boot() {
  GpsState g;
  gps_reset(g);
  CHECK(gps_link_status(g, 0, LIMITS) == GPS_LINK_NO_SIGNAL);
  CHECK(gps_link_status(g, 10000, LIMITS) == GPS_LINK_NO_SIGNAL);
  CHECK(!gps_fix_usable(g, 10000, LIMITS));
}

static void test_indoor_no_fix() {
  GpsState g;
  gps_reset(g);
  for (const char *s : INDOOR_NO_FIX) feed_line(g, s, 1000);
  CHECK(g.sentences == 8);
  CHECK(g.checksum_errors == 0);
  CHECK(gps_link_status(g, 1000, LIMITS) == GPS_LINK_NO_FIX);
  CHECK(g.gga_seen && g.fix_quality == 0 && g.sats_used == 0);
  CHECK(gps_sats_in_view(g, 1000) == 0);
  CHECK(!g.utc_valid);
}

static void test_outdoor_fix() {
  GpsState g;
  gps_reset(g);
  for (const char *s : OUTDOOR_FIX) feed_line(g, s, 5000);
  CHECK(g.checksum_errors == 0);
  CHECK(gps_link_status(g, 5000, LIMITS) == GPS_LINK_FIX);
  CHECK(gps_fix_usable(g, 5000, LIMITS));
  CHECK_NEAR(g.lat, 37.495970, 1e-6);
  CHECK_NEAR(g.lon, 126.956154, 1e-6);
  CHECK(g.sats_used == 6);
  CHECK_NEAR(g.hdop, 1.83, 1e-4);
  CHECK(g.fix_quality == 1);
  CHECK_NEAR(g.altitude_m, 100.0, 1e-4);
  CHECK(g.utc_valid && g.utc_hhmmss == 52609);
  CHECK_NEAR(g.speed_mps, 0.055 * 0.514444, 1e-4);
  CHECK(!g.course_valid);                          // 정지 상태: 진행 방향 칸이 빔
  CHECK(gps_sats_in_view(g, 5000) == 11);          // GPS 8 + GLONASS 3
  CHECK(gps_best_cn0(g, 5000) == 44);
  CHECK(g.had_fix);

  // 출력이 멈추면: 위치 무효 → 링크 끊김
  CHECK(gps_link_status(g, 5000 + 3001, LIMITS) == GPS_LINK_NO_SIGNAL);
  CHECK(!gps_fix_usable(g, 5000 + 3001, LIMITS));
}

static void test_weak_fix_is_not_usable() {
  GpsState g;
  gps_reset(g);
  feed_line(g, nmea("GNRMC,052609.00,A,3729.75820,N,12657.36923,E,0.1,,301126,,,A,V"), 0);
  feed_line(g, nmea("GNGGA,052609.00,3729.75820,N,12657.36923,E,1,03,2.10,100.0,M,19.0,M,,"), 0);
  CHECK(gps_link_status(g, 0, LIMITS) == GPS_LINK_WEAK_FIX);   // 위성 3개
  CHECK(!gps_fix_usable(g, 0, LIMITS));

  feed_line(g, nmea("GNGGA,052610.00,3729.75820,N,12657.36923,E,1,07,8.50,100.0,M,19.0,M,,"), 1000);
  CHECK(gps_link_status(g, 1000, LIMITS) == GPS_LINK_WEAK_FIX);  // HDOP 8.5

  feed_line(g, nmea("GNGGA,052611.00,3729.75820,N,12657.36923,E,6,07,1.20,100.0,M,19.0,M,,"), 2000);
  CHECK(gps_link_status(g, 2000, LIMITS) == GPS_LINK_WEAK_FIX);  // 품질 6 = 추정값

  feed_line(g, nmea("GNGGA,052612.00,3729.75820,N,12657.36923,E,1,07,1.20,100.0,M,19.0,M,,"), 3000);
  CHECK(gps_link_status(g, 3000, LIMITS) == GPS_LINK_FIX);
}

static void test_rmc_only_module() {
  GpsState g;
  gps_reset(g);
  feed_line(g, nmea("GPRMC,120000.00,A,3729.77800,N,12657.43200,E,2.0,45.0,301126,,,A"), 0);
  CHECK(!g.gga_seen);
  CHECK(gps_link_status(g, 0, LIMITS) == GPS_LINK_FIX);
  CHECK(g.course_valid);
  CHECK_NEAR(g.course_deg, 45.0, 1e-4);
  CHECK(g.course_seq == 1);
  feed_line(g, nmea("GPRMC,120001.00,V,,,,,,,301126,,,N"), 1000);
  CHECK(gps_link_status(g, 1000, LIMITS) == GPS_LINK_NO_FIX);
}

static void test_garbled_wrong_baud() {
  GpsState g;
  gps_reset(g);
  // 보드레이트가 틀리면 '$'는 가끔 오지만 줄이 깨지고 체크섬이 맞지 않음
  std::string junk;
  for (int i = 0; i < 400; i++) junk.push_back((char)(0x80 | (i * 37 & 0x7F)));
  junk += "$GN\x93\xff,,,\r\n$GPRMC,1*00\r\n";
  feed(g, junk, 100);
  CHECK(g.rx_bytes > 0);
  CHECK(g.sentences == 0);
  CHECK(g.checksum_errors >= 1);
  CHECK(g.dropped_lines >= 1);
  CHECK(gps_link_status(g, 100, LIMITS) == GPS_LINK_GARBLED);
}

static void test_corrupted_sentence_is_ignored() {
  GpsState g;
  gps_reset(g);
  for (const char *s : OUTDOOR_FIX) feed_line(g, s, 0);
  // 위도 숫자 하나가 바뀌었지만 체크섬은 그대로 → 버려야 함
  feed_line(g, "$GNRMC,052610.00,A,3739.75820,N,12657.36923,E,0.055,,301126,,,A,V*1E", 1000);
  CHECK(g.checksum_errors == 1);
  CHECK_NEAR(g.lat, 37.495970, 1e-6);
}

static void test_position_jump_rejected_then_accepted() {
  GpsState g;
  gps_reset(g);
  for (const char *s : OUTDOOR_FIX) feed_line(g, s, 0);
  // 1초 뒤 약 1.1 km 떨어진 위치 → 튐으로 보고 버림
  std::string far_rmc = nmea("GNRMC,052610.00,A,3730.35820,N,12657.36923,E,0.1,,301126,,,A,V");
  feed_line(g, far_rmc, 1000);
  CHECK_NEAR(g.lat, 37.495970, 1e-6);
  CHECK(g.jump_rejects == 1);
  // 같은 위치가 계속 오면 max_jump_rejects 다음에는 받아들임
  for (int i = 0; i < 5; i++) feed_line(g, far_rmc, 1100 + i * 100);
  CHECK_NEAR(g.lat, 37.505970, 1e-6);
  CHECK(g.jump_rejects == 0);
  CHECK(g.jump_reject_total == 5);

  // 걷는 속도(1초에 1.5 m)는 그대로 받아들임
  std::string near_rmc = nmea("GNRMC,052620.00,A,3730.35900,N,12657.36923,E,3.0,0.0,301126,,,A,V");
  feed_line(g, near_rmc, 2700);
  CHECK_NEAR(g.lat, 37.505983, 1e-6);
  CHECK(g.jump_rejects == 0);
}

static void test_line_handling() {
  GpsState g;
  gps_reset(g);
  // 너무 긴 줄은 버림
  feed(g, "$" + std::string(150, 'A') + "\r\n", 0);
  CHECK(g.sentences == 0);
  CHECK(g.dropped_lines == 1);
  // 문장 중간에 새 '$'가 오면 앞 줄은 버리고 새 문장을 받음
  feed(g, "$GNRMC,05", 0);
  feed_line(g, INDOOR_NO_FIX[3], 0);
  CHECK(g.sentences == 1);
  CHECK(g.dropped_lines == 2);
  // LF만 오는 줄도 처리
  feed(g, std::string(INDOOR_NO_FIX[0]) + "\n", 0);
  CHECK(g.sentences == 2);
}

static void test_gsv_multi_message_and_staleness() {
  GpsState g;
  gps_reset(g);
  feed_line(g, OUTDOOR_FIX[2], 0);
  feed_line(g, OUTDOOR_FIX[3], 0);
  CHECK(gps_sats_in_view(g, 0) == 8);
  CHECK(gps_best_cn0(g, 0) == 44);
  // 다음 주기의 첫 메시지가 오면 최댓값을 새로 계산
  feed_line(g, nmea("GPGSV,1,1,02,04,46,284,20,16,67,314,18,0"), 1000);
  CHECK(gps_sats_in_view(g, 1000) == 2);
  CHECK(gps_best_cn0(g, 1000) == 20);
  // 오래된 GSV는 버림
  CHECK(gps_sats_in_view(g, 1000 + GPS_GSV_FRESH_MS + 1) == 0);
}

static void test_millis_wraparound() {
  GpsState g;
  gps_reset(g);
  const uint32_t before_wrap = 0xFFFFFF00u;
  for (const char *s : OUTDOOR_FIX) feed_line(g, s, before_wrap);
  CHECK(gps_link_status(g, before_wrap + 500u, LIMITS) == GPS_LINK_FIX);   // 0x000000F4
  CHECK(gps_link_status(g, before_wrap + 4000u, LIMITS) == GPS_LINK_NO_SIGNAL);
}

int main() {
  test_checksum_and_helpers();
  test_no_signal_at_boot();
  test_indoor_no_fix();
  test_outdoor_fix();
  test_weak_fix_is_not_usable();
  test_rmc_only_module();
  test_garbled_wrong_baud();
  test_corrupted_sentence_is_ignored();
  test_position_jump_rejected_then_accepted();
  test_line_handling();
  test_gsv_multi_message_and_staleness();
  test_millis_wraparound();
  std::printf("%s: %d checks, %d failures\n", failures ? "FAILED" : "OK", checks, failures);
  return failures ? 1 : 0;
}
