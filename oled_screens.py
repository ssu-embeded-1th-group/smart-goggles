"""
oled_screens.py - OLED 덧씌움 화면 배치 (한글). 화면은 바꿀 수 없는 튜플로 표현해 같은 화면인지 쉽게 비교함

  ("text", 제목, 본문, 아랫줄, 구석)       예: ("text", "코스 설정됨", "정문 앞", "안내를 시작합니다", "")
  ("menu", 메뉴 이름, "2/6", 항목, 도움말)  예: ("menu", "메뉴", "2/6", "데모 코스", "탭 다음 · 1초 선택")
  ("qr", QR 내용, 줄1, 줄2, 줄3)            예: ("qr", "http://…", "관리 화면", "카메라로", "찍으세요")

글꼴: 제목·항목 = 갈무리11 Bold, 본문 = 갈무리11, 작은 글씨 = 갈무리9.
맨 아래 55~63 줄은 펌웨어가 터치 진행 막대를 그리는 자리라 비워 둠.
"""

from typing import Tuple

import qrcodegen

from oled_canvas import WIDTH, Canvas, font

Frame = Tuple[str, ...]


def render(frame: Frame) -> bytes:
    kind = frame[0]
    canvas = Canvas()
    bold, regular, small = font("galmuri11-bold"), font("galmuri11"), font("galmuri9")
    if kind == "text":
        _, title, body, foot, corner = frame
        canvas.text_center(2, title, bold)
        canvas.text_center(21, body, regular)
        canvas.text_center(40, foot, small)
        if corner:
            corner = small.fit(corner, 40)
            canvas.text(WIDTH - small.width(corner) - 1, 52, corner, small)
    elif kind == "menu":
        _, title, position, item, hint = frame
        canvas.text(1, 1, small.fit(title, 90), small)
        canvas.text(WIDTH - small.width(position) - 1, 1, position, small)
        canvas.hline(0, WIDTH - 1, 12)
        canvas.text_center(21, item, bold, left=2, width=WIDTH - 4)
        canvas.text_center(41, hint, small)
    elif kind == "qr":
        _, payload, line1, line2, line3 = frame
        size = canvas.qr(payload, 0, 1)
        left = size + 3
        width = WIDTH - left
        canvas.text(left, 6, small.fit(line1, width), small)
        canvas.text(left, 22, bold.fit(line2, width), bold)
        canvas.text(left, 42, small.fit(line3, width), small)
    else:
        raise ValueError(f"모르는 화면 종류: {kind}")
    return canvas.bytes()


def qr_fits(payload: str) -> bool:
    """OLED에 칸당 2px로 그릴 수 있는 QR(버전 3, 29×29 이하)인지"""
    try:
        qrcodegen.QrCode.encode_segments(qrcodegen.QrSegment.make_segments(payload),
                                         qrcodegen.QrCode.Ecc.LOW, 1, 3, -1, True)
        return True
    except qrcodegen.DataTooLongError:
        return False
