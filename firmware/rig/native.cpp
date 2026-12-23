// The same scan on this computer, for checks/c7_rig.py. clang++ -I<sketch folder> native.cpp
#include "scan.h"
#include <stdlib.h>
int main() {
  static Scan s; char l[128], out[200];
  while (fgets(l, sizeof l, stdin)) { l[strcspn(l, "\r\n")] = 0; if (*l == 'T') scan_test(s, l, [](const char *b) { puts(b); }); else puts(scan_line(s, l, out, sizeof out) ? out : "ERR"); fflush(stdout); }
}
