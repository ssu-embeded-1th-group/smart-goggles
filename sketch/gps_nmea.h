#pragma once
// gps_nmea.h — NMEA 0183 수신·해석과 GPS 품질 판정 (하드웨어 의존 없음)
//
// 스케치와 PC 단위 테스트(tests/gps_nmea_test.cpp)가 같은 코드를 쓴다.
// Arduino API를 쓰지 않으므로 g++/clang++로 그대로 컴파일된다.
//
// 처리하는 문장 (토커 GP/GL/GA/GB/GN 모두 허용)
//   RMC : 유효 여부, 위치, 속도, 진행 방향, UTC 시각
//   GGA : fix 품질, 사용 위성 수, HDOP, 고도, 위치
//   GSV : 보이는 위성 수, 가장 강한 신호(C/N0)  ← 위치를 못 잡아도 수신 상태를 알 수 있음
//
// 링크 상태 (gps_link_status)
//   NO_SIGNAL : 일정 시간 동안 1바이트도 안 들어옴 → 전원·배선(모듈 TX → 보드 RX) 문제
//   GARBLED   : 바이트는 들어오는데 체크섬이 맞는 문장이 없음 → 보드레이트 불일치·노이즈
//   NO_FIX    : 문장은 정상, 위치 없음 → 위성 수신 대기 (실내라면 정상)
//   WEAK_FIX  : 위치는 있지만 품질 기준(위성 수, HDOP) 미달 → 길안내에 쓰지 않음
//   FIX       : 길안내에 써도 되는 위치

#include <stdint.h>
#include <string.h>
#include <math.h>

// ── 상수 ────────────────────────────────────────────
constexpr uint8_t GPS_NMEA_MAX_LINE   = 100;  // 표준은 82자. u-blox의 긴 GSV도 담을 수 있게 여유
constexpr uint8_t GPS_NMEA_MAX_FIELDS = 24;
constexpr uint8_t GPS_TALKER_COUNT    = 6;    // GP, GL, GA, GB, GQ, GN
constexpr uint32_t GPS_GSV_FRESH_MS   = 5000; // 이보다 오래된 GSV 정보는 버림

enum GpsLink : uint8_t {
  GPS_LINK_NO_SIGNAL = 0,
  GPS_LINK_GARBLED   = 1,
  GPS_LINK_NO_FIX    = 2,
  GPS_LINK_WEAK_FIX  = 3,
  GPS_LINK_FIX       = 4,
};
static const char *const GPS_LINK_NAME[5] = {"NO_SIGNAL", "GARBLED", "NO_FIX", "WEAK_FIX", "FIX"};

// 품질 기준 (스케치 설정부에서 값을 정해 넘김)
struct GpsLimits {
  uint8_t min_sats;            // 길안내에 쓸 최소 사용 위성 수
  float max_hdop;              // 길안내에 쓸 최대 HDOP
  uint32_t fix_timeout_ms;     // 이 시간 동안 새 위치가 없으면 위치 무효
  uint32_t link_timeout_ms;    // 이 시간 동안 바이트/문장이 없으면 링크 끊김
  float max_speed_mps;         // 이보다 빠른 위치 점프는 튐으로 보고 버림
  float jump_slack_m;          // 점프 판정 여유 (정지 상태 잡음)
  uint8_t max_jump_rejects;    // 연속으로 이만큼 버리면 새 위치를 받아들임 (진짜로 옮겨진 경우)
};

struct GpsState {
  // 수신 버퍼
  char line[GPS_NMEA_MAX_LINE];
  uint8_t len;

  // 링크 통계 (부팅 후 누적)
  uint32_t rx_bytes;
  uint32_t sentences;          // 체크섬이 맞은 문장 수
  uint32_t checksum_errors;    // '$'로 시작했지만 체크섬이 틀린 문장 수
  uint32_t dropped_lines;      // 너무 길거나 이상한 글자가 섞여 버린 줄 수
  bool any_byte, any_sentence;
  uint32_t last_byte_ms, last_sentence_ms;

  // RMC
  bool rmc_seen;
  bool rmc_active;             // 마지막 RMC의 상태가 'A'
  float speed_mps;
  float course_deg;
  bool course_valid;
  uint32_t course_seq;         // 유효한 RMC를 받을 때마다 +1 (진행 방향 갱신 신호)
  uint32_t utc_hhmmss;         // 예: 52609 = 05:26:09
  bool utc_valid;

  // GGA
  bool gga_seen;
  uint8_t fix_quality;         // 0 없음, 1 GPS, 2 DGPS, 4/5 RTK, 6 추정(dead reckoning)
  uint8_t sats_used;
  float hdop;
  bool hdop_valid;
  float altitude_m;
  bool altitude_valid;
  uint32_t gga_ms;

  // GSV (토커별)
  uint8_t view_by_talker[GPS_TALKER_COUNT];
  uint8_t cn0_by_talker[GPS_TALKER_COUNT];
  uint32_t gsv_ms_by_talker[GPS_TALKER_COUNT];
  bool gsv_seen_by_talker[GPS_TALKER_COUNT];

  // 받아들인 위치
  bool pos_valid;
  double lat, lon;
  uint32_t pos_ms;
  bool had_fix;                // 부팅 후 한 번이라도 위치를 받았는지 (끊김 표시용)
  uint8_t jump_rejects;        // 연속으로 버린 점프 수
  uint32_t jump_reject_total;
};

// ── 내부 도우미 ─────────────────────────────────────
inline int gps_hex_value(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// "123.45" → 123.45. 빈 칸이거나 다른 글자가 섞이면 false
inline bool gps_parse_number(const char *s, double *out) {
  bool negative = false, any_digit = false;
  double value = 0.0, scale = 1.0;
  if (*s == '-') { negative = true; s++; }
  else if (*s == '+') { s++; }
  while (*s >= '0' && *s <= '9') { value = value * 10.0 + (*s - '0'); any_digit = true; s++; }
  if (*s == '.') {
    s++;
    while (*s >= '0' && *s <= '9') { scale *= 0.1; value += (*s - '0') * scale; any_digit = true; s++; }
  }
  if (!any_digit || *s != 0) return false;
  *out = negative ? -value : value;
  return true;
}

// "$....*hh" 형식과 체크섬 확인. 맞으면 '*' 자리를 끊어 본문만 남김
inline bool gps_checksum_ok(char *line) {
  if (line[0] != '$') return false;
  uint8_t sum = 0;
  char *p = line + 1;
  while (*p && *p != '*') sum ^= (uint8_t)*p++;
  if (*p != '*') return false;
  int high = gps_hex_value(p[1]);
  int low = gps_hex_value(p[2]);
  if (high < 0 || low < 0 || p[3] != 0) return false;
  if (((high << 4) | low) != sum) return false;
  *p = 0;
  return true;
}

inline uint8_t gps_split(char *line, char **fields, uint8_t max_fields) {
  uint8_t count = 0;
  fields[count++] = line;
  while (*line && count < max_fields) {
    if (*line == ',') { *line = 0; fields[count++] = line + 1; }
    line++;
  }
  return count;
}

// "$GPRMC" → 'R','M','C' 비교
inline bool gps_is_type(const char *header, const char *type3) {
  return strlen(header) == 6 && header[0] == '$' && header[3] == type3[0] && header[4] == type3[1] && header[5] == type3[2];
}

inline int gps_talker_index(const char *header) {
  if (header[1] != 'G') return -1;
  switch (header[2]) {
    case 'P': return 0;
    case 'L': return 1;
    case 'A': return 2;
    case 'B': return 3;
    case 'Q': return 4;
    case 'N': return 5;
    default:  return -1;
  }
}

// NMEA "ddmm.mmmm" + 반구 → 도 단위 (남·서는 음수)
inline bool gps_to_degrees(const char *value, const char *hemisphere, bool is_lat, double *out) {
  double raw;
  if (!gps_parse_number(value, &raw) || raw < 0.0) return false;
  long whole = (long)(raw / 100.0);
  double minutes = raw - (double)whole * 100.0;
  if (minutes >= 60.0) return false;
  double deg = (double)whole + minutes / 60.0;
  char h = hemisphere[0];
  if (hemisphere[0] == 0 || hemisphere[1] != 0) return false;
  if (is_lat) {
    if (h != 'N' && h != 'S') return false;
    if (deg > 90.0) return false;
  } else {
    if (h != 'E' && h != 'W') return false;
    if (deg > 180.0) return false;
  }
  *out = (h == 'S' || h == 'W') ? -deg : deg;
  return true;
}

inline void gps_parse_utc(GpsState &g, const char *field) {
  double t;
  if (gps_parse_number(field, &t) && t >= 0.0 && t < 240000.0) {
    g.utc_hhmmss = (uint32_t)t;
    g.utc_valid = true;
  }
}

// 두 좌표 사이 거리 [m] (짧은 거리용 근사, 점프 판정에만 씀)
inline double gps_short_distance_m(double lat1, double lon1, double lat2, double lon2) {
  const double meters_per_deg = 111320.0;
  double dlat = (lat2 - lat1) * meters_per_deg;
  double dlon = (lon2 - lon1) * meters_per_deg * cos((lat1 + lat2) * 0.5 * 0.017453292519943295);
  return sqrt(dlat * dlat + dlon * dlon);
}

// 새 위치 후보 → 튐 검사 후 받아들임
inline void gps_offer_position(GpsState &g, double lat, double lon, uint32_t now, const GpsLimits &lim) {
  if (g.pos_valid && now - g.pos_ms <= lim.fix_timeout_ms) {
    double dt_s = (double)(now - g.pos_ms) * 0.001;
    if (dt_s < 1.0) dt_s = 1.0;                    // 같은 epoch의 RMC·GGA, 1Hz 출력
    double allowed = (double)lim.max_speed_mps * dt_s + (double)lim.jump_slack_m;
    if (gps_short_distance_m(g.lat, g.lon, lat, lon) > allowed && g.jump_rejects < lim.max_jump_rejects) {
      g.jump_rejects++;
      g.jump_reject_total++;
      return;
    }
  }
  g.jump_rejects = 0;
  g.lat = lat;
  g.lon = lon;
  g.pos_ms = now;
  g.pos_valid = true;
  g.had_fix = true;
}

inline void gps_invalidate_position(GpsState &g) {
  g.pos_valid = false;
  g.jump_rejects = 0;
}

// RMC: 1 시각, 2 상태, 3 위도, 4 N/S, 5 경도, 6 E/W, 7 속도(knot), 8 진행 방향
inline void gps_handle_rmc(GpsState &g, char **f, uint8_t n, uint32_t now, const GpsLimits &lim) {
  if (n < 7) return;
  g.rmc_seen = true;
  gps_parse_utc(g, f[1]);
  if (f[2][0] != 'A') {
    g.rmc_active = false;
    g.course_valid = false;
    gps_invalidate_position(g);
    return;
  }
  double lat, lon, number;
  if (!gps_to_degrees(f[3], f[4], true, &lat) || !gps_to_degrees(f[5], f[6], false, &lon)) return;
  g.rmc_active = true;
  g.speed_mps = (n > 7 && gps_parse_number(f[7], &number) && number >= 0.0) ? (float)(number * 0.514444) : 0.0f;
  if (n > 8 && gps_parse_number(f[8], &number) && number >= 0.0 && number < 360.0) {
    g.course_deg = (float)number;
    g.course_valid = true;
  } else {
    g.course_valid = false;                        // 멈춰 있으면 진행 방향 칸이 비어서 옴
  }
  gps_offer_position(g, lat, lon, now, lim);
  g.course_seq++;
}

// GGA: 1 시각, 2 위도, 3 N/S, 4 경도, 5 E/W, 6 품질, 7 위성 수, 8 HDOP, 9 고도
inline void gps_handle_gga(GpsState &g, char **f, uint8_t n, uint32_t now, const GpsLimits &lim) {
  if (n < 9) return;
  g.gga_seen = true;
  g.gga_ms = now;
  gps_parse_utc(g, f[1]);
  double number;
  g.fix_quality = (gps_parse_number(f[6], &number) && number >= 0.0 && number <= 9.0) ? (uint8_t)number : 0;
  g.sats_used = (gps_parse_number(f[7], &number) && number >= 0.0 && number < 100.0) ? (uint8_t)number : 0;
  g.hdop_valid = gps_parse_number(f[8], &number) && number > 0.0;
  g.hdop = g.hdop_valid ? (float)number : 99.99f;
  g.altitude_valid = n > 9 && gps_parse_number(f[9], &number);
  if (g.altitude_valid) g.altitude_m = (float)number;
  if (g.fix_quality == 0) {
    gps_invalidate_position(g);
    return;
  }
  double lat, lon;
  if (!gps_to_degrees(f[2], f[3], true, &lat) || !gps_to_degrees(f[4], f[5], false, &lon)) return;
  gps_offer_position(g, lat, lon, now, lim);
}

// GSV: 1 전체 메시지 수, 2 메시지 번호, 3 보이는 위성 수, 그 뒤로 (PRN, 고도각, 방위각, C/N0) × 최대 4
//      NMEA 4.1이면 맨 끝에 signal ID 한 칸이 더 붙음 (인덱스가 겹치지 않아 그대로 처리됨)
inline void gps_handle_gsv(GpsState &g, char **f, uint8_t n, uint32_t now) {
  if (n < 4) return;
  int t = gps_talker_index(f[0]);
  if (t < 0) return;
  double msg_no, view;
  if (!gps_parse_number(f[2], &msg_no) || !gps_parse_number(f[3], &view) || view < 0.0 || view > 99.0) return;
  if (msg_no <= 1.0 || now - g.gsv_ms_by_talker[t] > GPS_GSV_FRESH_MS) g.cn0_by_talker[t] = 0;
  g.view_by_talker[t] = (uint8_t)view;
  for (uint8_t i = 7; i < n; i += 4) {
    double cn0;
    if (gps_parse_number(f[i], &cn0) && cn0 > 0.0 && cn0 <= 99.0 && (uint8_t)cn0 > g.cn0_by_talker[t]) {
      g.cn0_by_talker[t] = (uint8_t)cn0;
    }
  }
  g.gsv_ms_by_talker[t] = now;
  g.gsv_seen_by_talker[t] = true;
}

inline void gps_parse_sentence(GpsState &g, char *line, uint32_t now, const GpsLimits &lim) {
  if (!gps_checksum_ok(line)) {
    g.checksum_errors++;
    return;
  }
  g.sentences++;
  g.any_sentence = true;
  g.last_sentence_ms = now;
  char *f[GPS_NMEA_MAX_FIELDS];
  uint8_t n = gps_split(line, f, GPS_NMEA_MAX_FIELDS);
  if (gps_is_type(f[0], "RMC")) gps_handle_rmc(g, f, n, now, lim);
  else if (gps_is_type(f[0], "GGA")) gps_handle_gga(g, f, n, now, lim);
  else if (gps_is_type(f[0], "GSV")) gps_handle_gsv(g, f, n, now);
}

// ── 공개 API ────────────────────────────────────────
inline void gps_reset(GpsState &g) {
  memset(&g, 0, sizeof(g));
  g.hdop = 99.99f;
}

// 수신 바이트 하나 처리. 문장 하나를 끝까지 받았으면 true
inline bool gps_feed(GpsState &g, char c, uint32_t now, const GpsLimits &lim) {
  g.rx_bytes++;
  g.any_byte = true;
  g.last_byte_ms = now;
  if (c == '$') {
    if (g.len > 0) g.dropped_lines++;              // 끝나지 않은 줄 위에 새 문장이 시작됨
    g.len = 0;
    g.line[g.len++] = c;
    return false;
  }
  if (c == '\r' || c == '\n') {
    if (g.len == 0) return false;
    g.line[g.len] = 0;
    g.len = 0;
    gps_parse_sentence(g, g.line, now, lim);
    return true;
  }
  if (g.len == 0) return false;                    // 문장 밖의 글자는 무시
  if ((uint8_t)c < 0x20 || (uint8_t)c > 0x7E || g.len >= GPS_NMEA_MAX_LINE - 1) {
    g.dropped_lines++;                             // 보드레이트가 틀리면 이런 글자가 섞임
    g.len = 0;
    return false;
  }
  g.line[g.len++] = c;
  return false;
}

// 보이는 위성 수 (최근 GSV, 토커 합계. GN이 따로 오면 GN만 씀)
inline uint8_t gps_sats_in_view(const GpsState &g, uint32_t now) {
  unsigned total = 0;
  for (uint8_t t = 0; t < GPS_TALKER_COUNT - 1; t++) {
    if (g.gsv_seen_by_talker[t] && now - g.gsv_ms_by_talker[t] <= GPS_GSV_FRESH_MS) total += g.view_by_talker[t];
  }
  const uint8_t gn = GPS_TALKER_COUNT - 1;
  if (total == 0 && g.gsv_seen_by_talker[gn] && now - g.gsv_ms_by_talker[gn] <= GPS_GSV_FRESH_MS) total = g.view_by_talker[gn];
  return total > 99 ? 99 : (uint8_t)total;
}

// 가장 강한 위성 신호 [dB-Hz] (최근 GSV)
inline uint8_t gps_best_cn0(const GpsState &g, uint32_t now) {
  uint8_t best = 0;
  for (uint8_t t = 0; t < GPS_TALKER_COUNT; t++) {
    if (g.gsv_seen_by_talker[t] && now - g.gsv_ms_by_talker[t] <= GPS_GSV_FRESH_MS && g.cn0_by_talker[t] > best) {
      best = g.cn0_by_talker[t];
    }
  }
  return best;
}

inline bool gps_position_fresh(const GpsState &g, uint32_t now, const GpsLimits &lim) {
  return g.pos_valid && now - g.pos_ms <= lim.fix_timeout_ms;
}

// 길안내에 써도 되는 위치인지
//   GGA를 받는 모듈: fix 품질 1/2/4/5, 위성 수, HDOP 기준을 모두 통과해야 함
//   GGA를 안 보내는 모듈(RMC만): RMC 'A'만으로 판단 (품질 정보가 없음)
inline bool gps_fix_usable(const GpsState &g, uint32_t now, const GpsLimits &lim) {
  if (!gps_position_fresh(g, now, lim)) return false;
  if (!g.gga_seen) return g.rmc_active;
  if (now - g.gga_ms > lim.fix_timeout_ms) return false;
  bool quality_ok = g.fix_quality == 1 || g.fix_quality == 2 || g.fix_quality == 4 || g.fix_quality == 5;
  return quality_ok && g.sats_used >= lim.min_sats && g.hdop_valid && g.hdop <= lim.max_hdop;
}

inline GpsLink gps_link_status(const GpsState &g, uint32_t now, const GpsLimits &lim) {
  if (!g.any_byte || now - g.last_byte_ms > lim.link_timeout_ms) return GPS_LINK_NO_SIGNAL;
  if (!g.any_sentence || now - g.last_sentence_ms > lim.link_timeout_ms) return GPS_LINK_GARBLED;
  if (!gps_position_fresh(g, now, lim)) return GPS_LINK_NO_FIX;
  if (!gps_fix_usable(g, now, lim)) return GPS_LINK_WEAK_FIX;
  return GPS_LINK_FIX;
}
