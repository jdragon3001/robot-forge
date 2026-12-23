// The same brain and shell on the Mac: lines in, lines out. clang++ -I<sketch folder> native.cpp
#include "shell.h"
int main() {
  Brain b; char line[256], out[512]; bool t;
  brain_start(b); setvbuf(stdout, 0, _IOLBF, 0);
  while (fgets(line, sizeof line, stdin)) { line[strcspn(line, "\r\n")] = 0; if (shell_line(b, line, out, sizeof out, true, t)) puts(out); else puts("ERR?"); }
}
