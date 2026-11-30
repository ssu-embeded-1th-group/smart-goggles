"""
gps_selftest.py - GPS 조립·출하 점검 (UNO Q 앱 컨테이너 안에서 실행)

  PC에서:  diagnostics/gps/run_selftest.sh            (배선·수신 점검, 실내 가능)
           diagnostics/gps/run_selftest.sh --require-fix   (야외: 위치 확정까지 점검)

판정 항목
  1. read_gps_status 응답      : 스케치가 새 펌웨어인지
  2. GPS 모드                  : REAL (가상 GPS면 출하 불가)
  3. D0 신호 (5초 프로브)       : 레벨 변화와 수신 바이트가 있는지 → 없으면 배선/전원
  4. NMEA 문장                 : 체크섬이 맞는 문장이 들어오는지 → 없으면 보드레이트/노이즈
  5. 문장 오류율               : 체크섬 오류 + 버린 줄이 1% 이하인지 → 넘으면 접촉 불량/노이즈
  6. 보드레이트                : 설정값(9600)인지 (자동 탐색으로 바뀌었으면 모듈 설정 확인)
  7. (--require-fix) 위치 확정  : 제한 시간 안에 FIX, 위성 GPS_MIN_SATS 이상, HDOP 기준 이하

종료 코드: 0 = 모두 통과, 1 = 실패 항목 있음, 2 = Bridge 연결 실패
"""

import argparse
import sys
import time

try:
    from arduino.app_utils import Bridge
except ImportError:  # PC에서 실수로 실행한 경우
    print("이 스크립트는 UNO Q 앱 컨테이너 안에서 실행해야 합니다 (run_selftest.sh 사용).")
    sys.exit(2)

EXPECTED_BAUD = 9600
MIN_SATS = 4
MAX_HDOP = 5.0
MAX_ERROR_RATE = 0.01
FIELDS = ("link", "mode", "baud", "rx_bytes", "sentences", "checksum_errors", "dropped_lines",
          "quality", "sats_used", "sats_view", "best_cn0", "hdop", "fix_age_ms", "utc", "jump_rejects")

results = []


def record(name, ok, detail, hint=""):
    results.append(ok)
    mark = "PASS" if ok else "FAIL"
    print(f"[{mark}] {name}: {detail}")
    if not ok and hint:
        print(f"       → {hint}")


def read_status():
    raw = Bridge.call("read_gps_status")
    parts = str(raw).split(",")
    if len(parts) != len(FIELDS):
        return None, raw
    status = dict(zip(FIELDS, parts))
    for key in FIELDS[2:11] + ("jump_rejects",):
        status[key] = int(status[key] or 0)
    status["hdop"] = float(status["hdop"]) if status["hdop"] else None
    return status, raw


def main():
    parser = argparse.ArgumentParser(description="Smart Goggles GPS 자가진단")
    parser.add_argument("--require-fix", action="store_true", help="위치 확정까지 점검 (야외)")
    parser.add_argument("--fix-timeout", type=int, default=300, help="위치 확정 대기 시간 [초] (기본 300)")
    args = parser.parse_args()

    print("=== Smart Goggles GPS 자가진단 ===")
    try:
        status, raw = read_status()
    except Exception as exc:
        print(f"[FAIL] Bridge 연결: {exc}")
        return 2

    record("펌웨어", status is not None, f"read_gps_status = {raw!r}",
           "스케치가 오래된 버전입니다. sketch/ 폴더를 보드에 올리고 앱을 다시 시작하세요.")
    if status is None:
        return 1

    record("GPS 모드", status["mode"] == "REAL", status["mode"],
           "sketch.ino의 GPS_MODE를 0으로 하고, 리눅스에서 set_gps_mock(True)를 호출하지 않았는지 확인하세요.")

    Bridge.call("start_gps_rx_probe")
    time.sleep(5.5)
    probe = str(Bridge.call("read_gps_rx_probe"))
    try:
        high, low, edges, nbytes = (int(x) for x in probe.split(","))
    except ValueError:
        high = low = edges = nbytes = 0
    record("D0 신호", edges > 0 and nbytes > 0,
           f"high={high} low={low} edges={edges} bytes={nbytes} (5초)",
           "D0에 신호가 없습니다. 모듈 VCC/GND, 'GPS TX → D0(RX←0)' 배선을 확인하세요. "
           "TX를 D1에 꽂으면 edges=0이 됩니다 (docs/hardware/wiring_guide.md 5장).")

    before = status
    time.sleep(3)
    status, _ = read_status()
    new_sentences = status["sentences"] - before["sentences"]
    record("NMEA 문장", new_sentences > 0, f"3초 동안 {new_sentences}개, 링크 {status['link']}",
           "바이트는 오지만 문장이 깨집니다. 보드레이트(모듈 설정)와 GND 공통 연결을 확인하세요.")

    errors = status["checksum_errors"] + status["dropped_lines"]
    total = status["sentences"] + errors
    rate = errors / total if total else 1.0
    record("문장 오류율", total > 0 and rate <= MAX_ERROR_RATE,
           f"{errors}/{total} ({rate * 100:.2f}%)",
           "깨진 문장이 많습니다. 점퍼선 접촉, 긴 선, 모터 전원 노이즈를 확인하세요.")

    record("보드레이트", status["baud"] == EXPECTED_BAUD, f"{status['baud']} baud",
           f"자동 탐색으로 {status['baud']}에 맞춰졌습니다. 모듈 설정이 바뀐 것이므로 u-center로 9600 기본값을 복원하세요.")

    print(f"       위성 {status['sats_used']}/{status['sats_view']} (사용/보임), "
          f"최고 CN0 {status['best_cn0']} dB-Hz, HDOP {status['hdop']}")

    if args.require_fix:
        deadline = time.time() + args.fix_timeout
        while status["link"] != "FIX" and time.time() < deadline:
            time.sleep(5)
            status, _ = read_status()
            print(f"       ... {status['link']} 위성 {status['sats_used']}/{status['sats_view']} "
                  f"CN0 {status['best_cn0']} HDOP {status['hdop']}")
        record("위치 확정", status["link"] == "FIX",
               f"{status['link']}, 위성 {status['sats_used']}, HDOP {status['hdop']}",
               "하늘이 트인 곳에서 다시 시도하세요. 위성이 보이는데(CN0 > 0) 계속 실패하면 안테나 연결(u.FL)을 확인하세요.")
        if status["link"] == "FIX":
            record("위치 품질", status["sats_used"] >= MIN_SATS and (status["hdop"] or 99) <= MAX_HDOP,
                   f"위성 {status['sats_used']} (≥{MIN_SATS}), HDOP {status['hdop']} (≤{MAX_HDOP})")
            print(f"       read_gps = {Bridge.call('read_gps')}")

    failed = results.count(False)
    print(f"=== 결과: {len(results) - failed}/{len(results)} 통과 ===")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
