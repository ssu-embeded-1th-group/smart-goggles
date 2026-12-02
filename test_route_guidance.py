"""
test_route_guidance.py - 지도 API 경로 안내 테스트 (네트워크·API 키 없이 실행)

  1. TMAP 보행자 경로 요청 형식 (POST JSON, X=경도 Y=위도, appKey 헤더)
  2. GeoJSON 응답 파싱(LineString 구간 잇기)과 HTTP·네트워크 오류 처리
  3. 경로 위 진행 위치, 남은 경로 거리, 안내 목표점, 경로 이탈
  4. RouteGuide: 경로 요청, 목표점 재전송 조건, 이탈 시 재요청 간격, 목적지 변경

실행: python3 -m unittest test_route_guidance
"""

import io
import json
import types
import unittest
import urllib.error

import route_guidance as rg

# 북쪽으로 약 200 m 간 뒤 동쪽으로 약 200 m (숭실대 근처 좌표)
LAT0, LON0 = 37.4940, 126.9570
DLAT = 200.0 / 111195.0                                  # 200 m 의 위도 차
DLON = 200.0 / (111195.0 * 0.79363)                      # 200 m 의 경도 차 (cos 37.494°)
CORNER = (LAT0 + DLAT, LON0)
END = (LAT0 + DLAT, LON0 + DLON)
PATH = [(LAT0, LON0), (LAT0 + DLAT / 2, LON0), CORNER, (CORNER[0], LON0 + DLON / 2), END]


def tmap_payload(points=PATH, distance=420, duration=300):
    """TMAP 보행자 응답 모양: 출발 Point → LineString 두 구간(모퉁이 좌표 중복) → 도착 Point"""
    coords = [[lon, lat] for lat, lon in points]
    return {"type": "FeatureCollection", "features": [
        {"type": "Feature", "geometry": {"type": "Point", "coordinates": coords[0]},
         "properties": {"totalDistance": distance, "totalTime": duration, "pointType": "SP"}},
        {"type": "Feature", "geometry": {"type": "LineString", "coordinates": coords[:3]},
         "properties": {"distance": 200}},
        {"type": "Feature", "geometry": {"type": "Point", "coordinates": coords[2]},
         "properties": {"turnType": 12}},
        {"type": "Feature", "geometry": {"type": "LineString", "coordinates": coords[2:]},
         "properties": {"distance": 200}},
        {"type": "Feature", "geometry": {"type": "Point", "coordinates": coords[-1]},
         "properties": {"pointType": "EP"}},
    ]}


class FakeResponse(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class TmapClientTest(unittest.TestCase):
    def test_request_is_post_json_with_x_lon_y_lat(self):
        req = rg.build_tmap_request((37.5, 127.0), (37.6, 127.1), "key123")
        self.assertEqual(req.get_method(), "POST")
        self.assertEqual(req.full_url, rg.TMAP_PEDESTRIAN_URL)
        self.assertEqual(req.get_header("Appkey"), "key123")
        self.assertEqual(req.get_header("Content-type"), "application/json")
        body = json.loads(req.data.decode("utf-8"))
        self.assertEqual((body["startX"], body["startY"]), ("127.0000000", "37.5000000"))
        self.assertEqual((body["endX"], body["endY"]), ("127.1000000", "37.6000000"))
        self.assertEqual(body["reqCoordType"], "WGS84GEO")
        self.assertEqual(body["resCoordType"], "WGS84GEO")
        self.assertEqual(body["searchOption"], "0")
        self.assertTrue(body["startName"] and body["endName"])     # 필수 항목

    def test_missing_key_is_error(self):
        with self.assertRaises(rg.RouteError):
            rg.build_tmap_request((37.5, 127.0), (37.6, 127.1), "")

    def test_parse_joins_segments_in_order_without_duplicates(self):
        route = rg.parse_tmap_response(tmap_payload())
        self.assertEqual(route.points, PATH)                       # 모퉁이 중복 제거, 순서 유지
        self.assertEqual(route.provider, "tmap")
        self.assertEqual(route.api_distance_m, 420)
        self.assertEqual(route.api_duration_s, 300)
        self.assertAlmostEqual(route.length_m, 400.0, delta=1.0)

    def test_parse_no_features(self):
        with self.assertRaises(rg.RouteError):
            rg.parse_tmap_response({"type": "FeatureCollection", "features": []})

    def test_parse_bad_shape(self):
        with self.assertRaises(rg.RouteError):
            rg.parse_tmap_response({"error": "x"})

    def test_parse_points_only_is_error(self):
        payload = tmap_payload()
        payload["features"] = [f for f in payload["features"] if f["geometry"]["type"] == "Point"]
        with self.assertRaises(rg.RouteError):
            rg.parse_tmap_response(payload)

    def test_fetch_success_with_fake_opener(self):
        seen = {}

        def opener(req, timeout):
            seen["url"], seen["timeout"] = req.full_url, timeout
            return FakeResponse(json.dumps(tmap_payload()).encode("utf-8"))

        route = rg.fetch_tmap_route((LAT0, LON0), END, "key", timeout=3.0, opener=opener)
        self.assertEqual(len(route.points), len(PATH))
        self.assertEqual(seen["timeout"], 3.0)
        self.assertEqual(seen["url"], rg.TMAP_PEDESTRIAN_URL)

    def test_fetch_http_403_mentions_key(self):
        def opener(req, timeout):
            body = io.BytesIO(json.dumps({"error": {"id": "403", "code": "INVALID_API_KEY",
                                                    "message": "Forbidden"}}).encode("utf-8"))
            raise urllib.error.HTTPError(req.full_url, 403, "Forbidden", {}, body)

        with self.assertRaises(rg.RouteError) as ctx:
            rg.fetch_tmap_route((LAT0, LON0), END, "key", opener=opener)
        self.assertIn("403", str(ctx.exception))
        self.assertIn("appKey", str(ctx.exception))
        self.assertIn("INVALID_API_KEY", str(ctx.exception))

    def test_fetch_network_error(self):
        def opener(req, timeout):
            raise urllib.error.URLError("no network")

        with self.assertRaises(rg.RouteError):
            rg.fetch_tmap_route((LAT0, LON0), END, "key", opener=opener)

    def test_fetch_route_dispatches_tmap(self):
        settings = types.SimpleNamespace(TMAP_APP_KEY="", TMAP_SEARCH_OPTION="0",
                                         TMAP_PEDESTRIAN_URL=rg.TMAP_PEDESTRIAN_URL, ROUTE_TIMEOUT_S=1)
        with self.assertRaises(rg.RouteError) as ctx:                # 키 없음 → 요청 전에 실패
            rg.fetch_route("tmap", (LAT0, LON0), END, settings)
        self.assertIn("appKey", str(ctx.exception))

    def test_fetch_route_unknown_provider(self):
        with self.assertRaises(rg.RouteError):
            rg.fetch_route("naver", (LAT0, LON0), END, types.SimpleNamespace())


class TrackerTest(unittest.TestCase):
    def setUp(self):
        self.route = rg.Route(points=PATH, api_distance_m=420)

    def test_route_length_vs_straight_line(self):
        self.assertAlmostEqual(self.route.length_m, 400.0, delta=1.0)
        self.assertAlmostEqual(rg.haversine_m(PATH[0], END), 283.0, delta=2.0)   # 직선은 경로보다 짧음

    def test_progress_on_route(self):
        tracker = rg.RouteTracker(self.route, lookahead_m=15, off_route_m=30)
        p = tracker.update((LAT0 + DLAT / 4, LON0 + 0.00002))       # 50 m 지점, 경로에서 약 1.8 m 옆
        self.assertAlmostEqual(p.along_m, 50.0, delta=1.0)
        self.assertAlmostEqual(p.remaining_m, 350.0, delta=1.5)
        self.assertLess(p.offset_m, 3.0)
        self.assertFalse(p.off_route)
        self.assertAlmostEqual(rg.haversine_m(p.waypoint, self.route.point_at(65.0)), 0.0, delta=0.5)

    def test_waypoint_turns_the_corner(self):
        tracker = rg.RouteTracker(self.route, lookahead_m=15)
        p = tracker.update((CORNER[0] - 5.0 / 111195.0, LON0))      # 모퉁이 5 m 전
        self.assertGreater(p.waypoint[1], LON0)                     # 목표점은 이미 동쪽 구간 위
        self.assertAlmostEqual(p.remaining_m, 205.0, delta=1.5)

    def test_waypoint_clamped_at_destination(self):
        tracker = rg.RouteTracker(self.route, lookahead_m=15)
        p = tracker.update(END)
        self.assertAlmostEqual(p.remaining_m, 0.0, delta=0.5)
        self.assertAlmostEqual(rg.haversine_m(p.waypoint, END), 0.0, delta=0.5)

    def test_off_route(self):
        tracker = rg.RouteTracker(self.route, off_route_m=30)
        p = tracker.update((LAT0 + DLAT / 2, LON0 - 60.0 / (111195.0 * 0.79363)))   # 경로에서 서쪽 60 m
        self.assertTrue(p.off_route)
        self.assertAlmostEqual(p.offset_m, 60.0, delta=1.0)

    def test_progress_does_not_jump_back_on_loop(self):
        loop = [(LAT0, LON0), (LAT0 + DLAT, LON0), (LAT0 + DLAT, LON0 + 0.00005), (LAT0, LON0 + 0.00005)]
        tracker = rg.RouteTracker(rg.Route(points=loop, api_distance_m=0), backtrack_m=10)
        tracker.update((LAT0 + DLAT, LON0 + 0.000025))              # 윗변 (약 200 m 지점)
        p = tracker.update((LAT0 + 0.00001, LON0 + 0.000025))       # 출발점 근처지만 돌아오는 구간
        self.assertGreater(p.along_m, 300.0)


class GuideTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.calls = []

    def clock(self):
        return self.now

    def fetch(self, start, goal):
        self.calls.append((start, goal))
        return rg.Route(points=PATH, api_distance_m=420)

    def make(self, fetch=None, **kw):
        return rg.RouteGuide(fetch or self.fetch, clock=self.clock, background=False, **kw)

    def test_disabled_and_no_goal(self):
        self.assertEqual(self.make(enabled=False).update((LAT0, LON0)).state, "disabled")
        self.assertEqual(self.make().update((LAT0, LON0)).state, "no_goal")

    def test_fetches_once_and_sends_waypoint(self):
        guide = self.make()
        guide.set_goal(*END)
        r = guide.update((LAT0, LON0))
        self.assertEqual(r.state, "guiding")
        self.assertIsNotNone(r.send_target)
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(self.calls[0][1], END)
        r2 = guide.update((LAT0 + 1.0 / 111195.0, LON0))            # 1 m 이동 → 목표점 거의 그대로
        self.assertIsNone(r2.send_target)
        r3 = guide.update((LAT0 + DLAT / 4, LON0))                  # 50 m 이동 → 새 목표점
        self.assertIsNotNone(r3.send_target)
        self.assertEqual(len(self.calls), 1)

    def test_error_then_retry_after_cooldown(self):
        attempts = []

        def failing(start, goal):
            attempts.append(1)
            raise rg.RouteError("TMAP 보행자 경로 HTTP 401")

        guide = self.make(fetch=failing, cooldown_s=30)
        guide.set_goal(*END)
        r = guide.update((LAT0, LON0))
        self.assertEqual(r.state, "error")
        self.assertIn("401", r.message)
        self.now = 10
        guide.update((LAT0, LON0))
        self.assertEqual(len(attempts), 1)                          # 재요청 간격 전에는 다시 부르지 않음
        self.now = 31
        guide.update((LAT0, LON0))
        self.assertEqual(len(attempts), 2)

    def test_off_route_reroutes_after_cooldown(self):
        guide = self.make(cooldown_s=30, off_route_m=30)
        guide.set_goal(*END)
        guide.update((LAT0, LON0))
        far = (LAT0 + DLAT / 2, LON0 - 60.0 / (111195.0 * 0.79363))
        self.now = 5
        self.assertEqual(guide.update(far).state, "off_route")
        self.assertEqual(len(self.calls), 1)
        self.now = 40
        guide.update(far)
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(self.calls[1][0], far)                     # 지금 위치에서 다시 요청

    def test_goal_change_drops_old_route(self):
        guide = self.make()
        guide.set_goal(*END)
        guide.update((LAT0, LON0))
        guide.set_goal(*CORNER)
        guide.update((LAT0, LON0))
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(self.calls[1][1], CORNER)

    def test_make_guide_from_settings(self):
        settings = types.SimpleNamespace(ROUTE_PROVIDER="none", ROUTE_LOOKAHEAD_M=15, ROUTE_OFF_ROUTE_M=30,
                                         ROUTE_REROUTE_COOLDOWN_S=30)
        self.assertFalse(rg.make_guide(settings).enabled)
        settings.ROUTE_PROVIDER = "tmap"
        self.assertTrue(rg.make_guide(settings).enabled)


if __name__ == "__main__":
    unittest.main()
