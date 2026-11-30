#pragma once
// touch_input.h — 터치센서(TTP223 등) 한 개로 탭·두 번 탭·길게 누르기를 구분 (하드웨어 의존 없음)
//
// 스케치와 PC 단위 테스트(tests/touch_input_test.cpp)가 같은 코드를 씀.
//   touch_update()를 loop()마다 호출: raw_active = 지금 손이 닿아 있는지 (센서 극성은 호출하는 쪽에서 맞춤)
//
// 판정
//   · 떨림 제거: 값이 debounce_ms 동안 그대로여야 눌림/뗌으로 인정
//   · 탭       : tap_max_ms 이하로 눌렀다 뗌 → double_gap_ms 동안 두 번째 탭이 없으면 TAP
//   · 두 번 탭 : 첫 탭을 뗀 뒤 double_gap_ms 안에 두 번째 탭을 시작해서 짧게 뗌 → DOUBLE (TAP은 내지 않음)
//   · 누르고 있기: hold_ms 동안 누르고 있으면 손을 떼기 전에 바로 HOLD (메뉴에서 "실행")
//   · 길게 누름: long_ms 동안 누르고 있으면 손을 떼기 전에 바로 LONG (같은 누름에서 HOLD 다음에 옴)
//   · tap_max_ms보다 길고 hold_ms보다 짧은 누름은 무시 (애매한 입력으로 동작하지 않게)

#include <stdint.h>

enum TouchEvent : uint8_t {
  TOUCH_NONE   = 0,
  TOUCH_TAP    = 1,
  TOUCH_DOUBLE = 2,
  TOUCH_LONG   = 3,
  TOUCH_HOLD   = 4,
};

struct TouchConfig {
  uint32_t debounce_ms;
  uint32_t tap_max_ms;
  uint32_t double_gap_ms;
  uint32_t hold_ms;
  uint32_t long_ms;
};

struct TouchState {
  bool raw_last;
  uint32_t raw_since;
  bool pressed;              // 떨림 제거 후 눌린 상태
  uint32_t press_start;
  bool hold_fired;           // 이번 누름에서 HOLD를 이미 냈는지
  bool long_fired;           // 이번 누름에서 LONG을 이미 냈는지
  bool tap_pending;          // 첫 탭을 뗐고 두 번째 탭을 기다리는 중
  uint32_t last_release;
  uint32_t taps, doubles, longs, holds;   // 부팅 후 누적 횟수 (Linux가 차이로 새 이벤트를 앎)
};

inline void touch_reset(TouchState &t, uint32_t now) {
  t = TouchState{};
  t.raw_since = now;
}

inline uint32_t touch_held_ms(const TouchState &t, uint32_t now) {
  return t.pressed ? now - t.press_start : 0;
}

inline TouchEvent touch_update(TouchState &t, bool raw_active, uint32_t now, const TouchConfig &c) {
  if (raw_active != t.raw_last) {
    t.raw_last = raw_active;
    t.raw_since = now;
  }
  bool stable = now - t.raw_since >= c.debounce_ms;

  if (stable && raw_active != t.pressed) {
    if (raw_active) {                                  // 눌림
      t.pressed = true;
      t.press_start = t.raw_since;                     // 실제로 손이 닿은 시각 (떨림 제거 시간 포함)
      t.hold_fired = false;
      t.long_fired = false;
    } else {                                           // 뗌
      t.pressed = false;
      uint32_t duration = t.raw_since - t.press_start;  // 실제로 뗀 시각까지
      if (!t.hold_fired && duration <= c.tap_max_ms) {
        if (t.tap_pending && t.press_start - t.last_release <= c.double_gap_ms) {
          t.tap_pending = false;
          t.doubles++;
          return TOUCH_DOUBLE;
        }
        t.tap_pending = true;
        t.last_release = t.raw_since;
      }
      return TOUCH_NONE;
    }
  }

  if (t.pressed && !t.hold_fired && now - t.press_start >= c.hold_ms) {
    t.hold_fired = true;
    t.tap_pending = false;                             // 누르고 있기 앞의 탭은 버림
    t.holds++;
    return TOUCH_HOLD;
  }

  if (t.pressed && !t.long_fired && now - t.press_start >= c.long_ms) {
    t.long_fired = true;
    t.tap_pending = false;                             // 길게 누르기 앞의 탭은 버림
    t.longs++;
    return TOUCH_LONG;
  }

  // 두 번째 탭이 시작되지 않은 채 기다리는 시간이 지나면 한 번 탭으로 확정
  if (t.tap_pending && !t.pressed && !(raw_active && !stable) && now - t.last_release > c.double_gap_ms) {
    t.tap_pending = false;
    t.taps++;
    return TOUCH_TAP;
  }
  return TOUCH_NONE;
}
