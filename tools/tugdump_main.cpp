// tugdump - decodes a candump-format CAN log into readable lines, like a bus
// analyzer's trace view.
//
//   tugdump runs/ped/can.log                 every frame
//   tugdump runs/ped/can.log --id 0x300,0x301  only the conveyor handshake
//   tugdump runs/ped/can.log --from 20 --to 25
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>

#include "tugline/candump.h"

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: tugdump CAN_LOG [--id 0x100,0x180] [--from SEC] [--to SEC]\n";
    return 2;
  }
  std::string path;
  std::set<unsigned> ids;
  double from = -1e18, to = 1e18;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--id" && i + 1 < argc) {
      std::stringstream ss(argv[++i]);
      for (std::string item; std::getline(ss, item, ',');) ids.insert(static_cast<unsigned>(std::stoul(item, nullptr, 0)));
    } else if (a == "--from" && i + 1 < argc) {
      from = std::stod(argv[++i]);
    } else if (a == "--to" && i + 1 < argc) {
      to = std::stod(argv[++i]);
    } else {
      path = a;
    }
  }
  std::ifstream in(path);
  if (!in) {
    std::cerr << "cannot open " << path << '\n';
    return 1;
  }
  std::string line;
  int bad = 0;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    const auto f = tug::parseCandump(line);
    if (!f) {
      ++bad;
      continue;
    }
    if (f->time < from || f->time > to) continue;
    if (!ids.empty() && !ids.count(f->frame.id)) continue;
    char head[48];
    std::snprintf(head, sizeof head, "%10.3f  %03X  ", f->time, f->frame.id);
    std::cout << head << tug::describeFrame(f->frame) << '\n';
  }
  if (bad) std::cerr << bad << " unreadable line(s) skipped\n";
  return 0;
}
