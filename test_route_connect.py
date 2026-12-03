"""
test_route_connect.py - main.py 경로 안내 연결 테스트 (네트워크·보드 없이 실행)

  1. 경로가 있으면 매 주기 MCU set_waypoint(목적지, 안내 목표점, 남은 경로 거리)를 보냄
  2. 관리 화면 등에서 목적지가 바뀌면 경로를 새로 요청하고, 새 목적지로 set_waypoint를 보냄
  3. 경로 요청이 실패하면 set_waypoint를 보내지 않음 (MCU는 3초 뒤 목적지 직선 안내로 돌아감)
  4. set_waypoint가 없는 옛 스케치여도 기록 루프는 멈추지 않음 (경고 한 번, 다시 시도하지 않음)
  5. ROUTE_PROVIDER가 none이면 아무것도 보내지 않음 (지금까지와 같은 직선 안내)

실행: python3 -m unittest test_route_connect
"""

import os
import tempfile
import unittest

os.environ.setdefault("GOGGLES_ROUTE_PROVIDER", "none")   # tmap_app_key 파일이 있어도 테스트 중 실제 TMAP 호출 안 함
import main
import route_guidance as rg

START = (37.4950, 126.9550)
GOAL = (37.4963, 126.9572)
CORNER = (37.4963, 126.9550)


class FakeBridge:
    """MCU 대신: 호출을 기록하고 정해 둔 값을 돌려줌"""

    def __init__(self, waypoint_supported=True):
        self.calls = []
        self.waypoint_supported = waypoint_supported
        self.gps = "%.6f,%.6f" % START

    def call(self, name, *args):
        self.calls.append((name, args))
        if name == "set_waypoint":
            if not self.waypoint_supported:
                raise RuntimeError("method not found")
            return True
        return {
            "imu_ready": True,
            "read_imu": "0.0,0.0,1.0,0.0,0.0,0.0,25.0",
            "read_pitch": 0.0,
            "read_gps": self.gps,
            "read_heading": 45.0,
            "read_gps_status": "",
        }.get(name, True)

    def waypoints(self):
        return [args for name, args in self.calls if name == "set_waypoint"]


def make_controller(bridge, fetch, enabled=True):
    clock = [0.0]
    guide = rg.RouteGuide(fetch=fetch, clock=lambda: clock[0], background=False, enabled=enabled,
                          lookahead_m=15.0, off_route_m=30.0, cooldown_s=30.0)
    csv_path = os.path.join(tempfile.mkdtemp(), "t.csv")
    ctrl = main.SmartGogglesController(target_lat=GOAL[0], target_lon=GOAL[1], initial_heading=None,
                                       csv_file=csv_path, interval=0.5, gps_source="bridge",
                                       bridge_instance=bridge, route_guide=guide)
    return ctrl, clock


def l_route(start, goal):
    return rg.Route(points=[start, CORNER, goal] if goal == GOAL else [start, goal], api_distance_m=0, provider="test")


class TestRouteConnect(unittest.TestCase):
    def test_sends_waypoint_every_step(self):
        bridge = FakeBridge()
        ctrl, clock = make_controller(bridge, l_route)
        for _ in range(3):
            record = ctrl.step()
            clock[0] += 0.5
        sent = bridge.waypoints()
        self.assertEqual(len(sent), 3)                                 # 목표점이 그대로여도 매 주기 (남은 거리 갱신)
        goal_lat, goal_lon, wp_lat, wp_lon, remaining = sent[0]
        self.assertEqual((goal_lat, goal_lon), GOAL)                    # 어느 목적지의 경로인지 같이 보냄
        self.assertAlmostEqual(wp_lon, START[1], places=6)              # 첫 구간은 북쪽: 목표점도 같은 경도
        self.assertGreater(wp_lat, START[0])
        self.assertAlmostEqual(remaining, l_route(START, GOAL).length_m, delta=1.0)
        self.assertEqual(record["route_state"], "guiding")
        self.assertIn("route_remaining_m", record)

    def test_goal_change_requests_new_route(self):
        bridge = FakeBridge()
        fetched = []
        ctrl, clock = make_controller(bridge, lambda s, g: fetched.append(g) or l_route(s, g))
        ctrl.step()
        new_goal = (37.4945, 126.9560)
        ctrl.target_lat, ctrl.target_lon = new_goal                     # web_admin.set_target이 하는 일
        clock[0] += 0.5
        ctrl.step()
        self.assertEqual(fetched, [GOAL, new_goal])
        self.assertEqual(bridge.waypoints()[-1][:2], new_goal)

    def test_route_failure_sends_nothing(self):
        bridge = FakeBridge()

        def fail(start, goal):
            raise rg.RouteError("HTTP 403")

        ctrl, clock = make_controller(bridge, fail)
        record = ctrl.step()
        self.assertEqual(bridge.waypoints(), [])
        self.assertEqual(record["route_state"], "error")
        self.assertTrue(ctrl.route_state.startswith("error"))

    def test_old_sketch_without_set_waypoint(self):
        bridge = FakeBridge(waypoint_supported=False)
        ctrl, clock = make_controller(bridge, l_route)
        for _ in range(3):
            record = ctrl.step()
            clock[0] += 0.5
        self.assertEqual(len(bridge.waypoints()), 1)                    # 한 번 실패하면 다시 부르지 않음
        self.assertFalse(ctrl._waypoint_supported)
        self.assertNotEqual(record["status"], "error")                  # 기록 루프는 계속

    def test_disabled_provider_does_nothing(self):
        bridge = FakeBridge()
        ctrl, clock = make_controller(bridge, l_route, enabled=False)
        record = ctrl.step()
        self.assertEqual(bridge.waypoints(), [])
        self.assertNotIn("route_state", record)


if __name__ == "__main__":
    unittest.main()
