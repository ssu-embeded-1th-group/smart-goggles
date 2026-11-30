// touch_input_test.cpp — sketch/touch_input.h 단위 테스트 (PC에서 실행)
//   c++ -std=c++17 -Wall -Wextra -Werror -I sketch tests/touch_input_test.cpp -o /tmp/t && /tmp/t

#include <cstdio>
#include <vector>
#include "touch_input.h"

static int failures = 0, checks = 0;
#define CHECK(cond) do { checks++; if (!(cond)) { failures++; std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)

static const TouchConfig CFG = { /*debounce*/ 30, /*tap_max*/ 600, /*double_gap*/ 450, /*hold*/ 1000, /*long*/ 5000 };

// 1 ms 단위로 시뮬레이션: segments = {(손 닿음?, 지속 ms), ...}. 나온 이벤트와 시각을 돌려줌
struct Ev { TouchEvent e; uint32_t t; };
static std::vector<Ev> simulate(TouchState &s, const std::vector<std::pair<bool, uint32_t>> &segments, uint32_t &now) {
  std::vector<Ev> out;
  for (auto &seg : segments) {
    for (uint32_t i = 0; i < seg.second; i++, now++) {
      TouchEvent e = touch_update(s, seg.first, now, CFG);
      if (e != TOUCH_NONE) out.push_back({e, now});
    }
  }
  return out;
}

static std::vector<Ev> run(const std::vector<std::pair<bool, uint32_t>> &segments, TouchState *keep = nullptr) {
  TouchState s;
  uint32_t now = 1000;
  touch_reset(s, now);
  auto ev = simulate(s, segments, now);
  if (keep) *keep = s;
  return ev;
}

static void test_single_tap() {
  TouchState s;
  auto ev = run({{false, 100}, {true, 120}, {false, 1000}}, &s);
  CHECK(ev.size() == 1 && ev[0].e == TOUCH_TAP);
  CHECK(ev[0].t > 1220 + CFG.double_gap_ms);        // 두 번째 탭을 기다린 뒤 확정
  CHECK(s.taps == 1 && s.doubles == 0 && s.longs == 0);
}

static void test_double_tap() {
  TouchState s;
  auto ev = run({{false, 100}, {true, 100}, {false, 200}, {true, 100}, {false, 1000}}, &s);
  CHECK(ev.size() == 1 && ev[0].e == TOUCH_DOUBLE);
  CHECK(s.taps == 0 && s.doubles == 1);
}

static void test_two_slow_taps_are_two_taps() {
  TouchState s;
  auto ev = run({{false, 100}, {true, 100}, {false, 800}, {true, 100}, {false, 1000}}, &s);
  CHECK(ev.size() == 2 && ev[0].e == TOUCH_TAP && ev[1].e == TOUCH_TAP);
  CHECK(s.taps == 2 && s.doubles == 0);
}

static void test_second_tap_starting_at_gap_edge_is_double() {
  // 두 번째 탭이 간격 끝 직전에 시작 → 떨림 제거 시간이 간격을 넘겨도 두 번 탭
  auto ev = run({{false, 100}, {true, 100}, {false, CFG.double_gap_ms - 5}, {true, 100}, {false, 1000}});
  CHECK(ev.size() == 1 && ev[0].e == TOUCH_DOUBLE);
}

static void test_long_press_fires_hold_then_long_once_each() {
  TouchState s;
  auto ev = run({{false, 100}, {true, 8000}, {false, 1000}}, &s);
  CHECK(ev.size() == 2 && ev[0].e == TOUCH_HOLD && ev[1].e == TOUCH_LONG);
  CHECK(ev[0].t >= 1100 + CFG.hold_ms && ev[0].t < 1100 + CFG.hold_ms + 5);   // 떼기 전에 바로
  CHECK(ev[1].t >= 1100 + CFG.long_ms && ev[1].t < 1100 + CFG.long_ms + 5);
  CHECK(s.holds == 1 && s.longs == 1 && s.taps == 0);
}

static void test_hold_released_before_long() {
  TouchState s;
  auto ev = run({{false, 100}, {true, 1500}, {false, 1000}}, &s);
  CHECK(ev.size() == 1 && ev[0].e == TOUCH_HOLD);
  CHECK(s.holds == 1 && s.longs == 0 && s.taps == 0);
}

static void test_medium_press_is_ignored() {
  auto ev = run({{false, 100}, {true, 800}, {false, 1000}});         // 탭보다 길고 HOLD보다 짧음
  CHECK(ev.empty());
}

static void test_bounce_is_filtered() {
  // 접촉이 5 ms씩 떨려도(30 ms 미만) 탭 한 번
  std::vector<std::pair<bool, uint32_t>> seg = {{false, 100}};
  for (int i = 0; i < 4; i++) { seg.push_back({true, 5}); seg.push_back({false, 5}); }
  seg.push_back({true, 120});
  for (int i = 0; i < 3; i++) { seg.push_back({false, 5}); seg.push_back({true, 5}); }
  seg.push_back({false, 1000});
  TouchState s;
  auto ev = run(seg, &s);
  CHECK(ev.size() == 1 && ev[0].e == TOUCH_TAP);
  // 30 ms 미만의 잡음만 있으면 아무 일도 없음
  auto none = run({{false, 100}, {true, 20}, {false, 1000}});
  CHECK(none.empty());
}

static void test_held_ms_and_tap_before_long_is_dropped() {
  TouchState s;
  uint32_t now = 1000;
  touch_reset(s, now);
  simulate(s, {{false, 50}, {true, 100}, {false, 100}, {true, 2000}}, now);
  CHECK(s.pressed);
  CHECK(touch_held_ms(s, now) >= 1990 && touch_held_ms(s, now) <= 2000);
  auto ev = simulate(s, {{true, 4000}, {false, 1000}}, now);
  CHECK(ev.size() == 1 && ev[0].e == TOUCH_LONG);                     // HOLD는 이미 2초 시점에 나옴
  CHECK(s.taps == 0 && s.holds == 1);
  CHECK(touch_held_ms(s, now) == 0);
}

static void test_millis_wraparound() {
  TouchState s;
  uint32_t now = 0xFFFFFF00u;
  touch_reset(s, now);
  auto ev = simulate(s, {{false, 50}, {true, 100}, {false, 1000}}, now);
  CHECK(ev.size() == 1 && ev[0].e == TOUCH_TAP);
  ev = simulate(s, {{true, 6000}, {false, 100}}, now);
  CHECK(ev.size() == 2 && ev[0].e == TOUCH_HOLD && ev[1].e == TOUCH_LONG);
}

int main() {
  test_single_tap();
  test_double_tap();
  test_two_slow_taps_are_two_taps();
  test_second_tap_starting_at_gap_edge_is_double();
  test_long_press_fires_hold_then_long_once_each();
  test_hold_released_before_long();
  test_medium_press_is_ignored();
  test_bounce_is_filtered();
  test_held_ms_and_tap_before_long_is_dropped();
  test_millis_wraparound();
  std::printf("%s: %d checks, %d failures\n", failures ? "FAILED" : "OK", checks, failures);
  return failures ? 1 : 0;
}
