// oled_font_ko_test.cpp — sketch/oled_font_ko.h를 PC에서 확인 (test_mcu_font.py가 빌드·실행)
//   인자로 받은 UTF-8 문자열마다 "굵게 보통 작게" 폭을 한 줄씩 출력하고,
//   마지막 줄에 글자 하나를 '#'으로 그려 비트맵 순서를 확인할 수 있게 함
#include <cstdio>
#include "oled_font_ko.h"

int main(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    std::printf("%d %d %d\n", ko_text_width(KO_BOLD, argv[i]), ko_text_width(KO_REGULAR, argv[i]),
                ko_text_width(KO_SMALL, argv[i]));
  }
  const char *s = "가";
  const KoGlyph *g = ko_glyph(KO_REGULAR, ko_next_char(s));
  for (uint8_t r = 0; r < g->h; r++) {
    for (uint8_t c = 0; c < g->w; c++) std::putchar(ko_glyph_pixel(KO_REGULAR, g, c, r) ? '#' : '.');
    std::putchar('/');
  }
  std::putchar('\n');
  return 0;
}
