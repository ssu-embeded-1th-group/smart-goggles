"""
route_probe.py - TMAP 보행자 경로안내 연결 확인 (보드 없이 PC나 고글 리눅스에서 실행)

  레포 폴더에 tmap_app_key 파일(키 한 줄)을 두거나 GOGGLES_TMAP_APP_KEY 환경변수 설정
  (SK open API 콘솔에서 발급한 appKey, TMAP 보행자 경로안내 사용 신청 필요)
  python3 tools/route_probe.py                                  # config 목적지, 숭실대 정문 근처에서 출발
  python3 tools/route_probe.py 37.4963 126.9572 37.4943 126.9575 # 출발 위도 경도 → 도착 위도 경도

경로 거리와 직선 거리, 경로 좌표 수를 출력합니다. 키는 출력하지 않습니다.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config                      # noqa: E402
import route_guidance as rg        # noqa: E402

DEFAULT_START = (37.4943, 126.9575)   # 숭실대 정문 근처 (예시)


def main(argv):
    if len(argv) == 4:
        start, goal = (float(argv[0]), float(argv[1])), (float(argv[2]), float(argv[3]))
    elif not argv:
        start, goal = DEFAULT_START, (config.TARGET_LATITUDE, config.TARGET_LONGITUDE)
    else:
        print(__doc__)
        return 2
    print(f"출발 {start[0]:.6f}, {start[1]:.6f} → 도착 {goal[0]:.6f}, {goal[1]:.6f}")
    print(f"요청 주소 {config.TMAP_PEDESTRIAN_URL} (searchOption={config.TMAP_SEARCH_OPTION})")
    try:
        route = rg.fetch_route("tmap", start, goal, config)
    except rg.RouteError as exc:
        print(f"실패: {exc}")
        return 1
    straight = rg.haversine_m(start, goal)
    print(f"성공: 경로 좌표 {len(route.points)}개")
    print(f"  API 경로 거리   {route.api_distance_m:8.0f} m  (예상 {route.api_duration_s / 60:.1f}분, 도보 기준)")
    print(f"  좌표로 잰 길이  {route.length_m:8.0f} m")
    print(f"  직선 거리       {straight:8.0f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
