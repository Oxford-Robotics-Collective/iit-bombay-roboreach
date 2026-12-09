#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "../RobotControl.h"
using namespace robot;
static int checks = 0, failures = 0;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)
Input centered(bool vehicle = true) {
  Input f = {{1500,1500,1500,1500,1000,1000}};
  f.channel[4] = vehicle ? 1000 : 2000;
  return f;
}
void packet(uint8_t *b, const Input &f) {
  memset(b, 0, 32); b[0] = 0x20; b[1] = 0x40;
  for (int i = 0; i < 14; ++i) {
    uint16_t v = i < 6 ? f.channel[i] : 1500;
    b[2+2*i] = v & 255; b[3+2*i] = v >> 8;
  }
  uint16_t sum = 0xffff;
  for (int i = 0; i < 30; ++i) sum -= b[i];
  b[30] = sum & 255; b[31] = sum >> 8;
}
bool feedPacket(IbusDecoder &d, const uint8_t *b, Input &f, uint32_t t) {
  bool accepted = false;
  for (int i = 0; i < 32; ++i) accepted = d.feed(b[i], t, f) || accepted;
  return accepted;
}
int main() {
  {
    Controller c; c.update(0, 0);
    CHECK(!c.armed()); CHECK(strcmp(c.enableReason(), "NO_IBUS") == 0);
    CHECK(c.leftUs() == 1500 && c.rightUs() == 1500);
    // Original non-centering throttle trace: no centering/dwell/CH6 required.
    Input f = {{1496,1511,1006,1500,1000,1000}};
    c.update(20, &f);
    CHECK(c.mode() == Mode::Vehicle); CHECK(c.armed());
    CHECK(c.leftUs() == 1500 && c.rightUs() == 1500);
    CHECK(strcmp(c.enableReason(), "READY") == 0);
    f.channel[5] = 2000; c.update(40, &f); CHECK(c.armed());
    f.channel[5] = 1500; c.update(60, &f); CHECK(c.armed());
    f.channel[5] = 0; c.update(80, &f); CHECK(c.armed());
    f.channel[4] = 2000; c.update(100, &f);
    CHECK(c.mode() == Mode::Arm && c.armed());
    CHECK(c.leftUs() == 1500 && c.rightUs() == 1500);
    f.channel[4] = 1000; c.update(120, &f);
    CHECK(c.mode() == Mode::Vehicle && c.armed());
    f.channel[4] = 1500; c.update(140, &f);
    CHECK(!c.armed()); CHECK(strcmp(c.enableReason(), "CHECK_CH5") == 0);
    CHECK(c.leftUs() == 1500 && c.rightUs() == 1500);
    f.channel[4] = 1000; c.update(160, &f); CHECK(c.armed());
    c.update(410, 0); CHECK(!c.armed()); CHECK(c.leftUs() == 1500);
    c.update(430, &f); CHECK(c.armed()); // Automatic resume on fresh valid input.
    f.channel[0] = 2500; c.update(450, &f); CHECK(!c.armed());
  }
  {
    // CH2 throttle, CH1 steering: straight, pivot, diagonals and neutral noise.
    const int cases[][4] = {
      {1500,1500,1500,1500}, {1500,2000,2000,2000},
      {1500,1000,1000,1000}, {2000,1500,2000,1000},
      {1000,1500,1000,2000}, {2000,2000,2000,1500},
      {1000,2000,1500,2000}, {2000,1000,1500,1000},
      {1000,1000,1000,1500}, {1496,1511,1500,1500},
      {2100,2100,2000,1500}, {900,900,1000,1500}
    };
    Controller c; Input f = centered(); uint32_t t = 0;
    for (const auto &row : cases) {
      f.channel[0] = row[0]; f.channel[1] = row[1];
      c.update(t, &f); t += 20;
      CHECK(c.leftUs() == row[2] && c.rightUs() == row[3]);
    }
    f.channel[0] = 1500; f.channel[1] = 2000;
    f.channel[2] = 1000; c.update(t, &f); t += 20;
    CHECK(c.leftUs() == 2000 && c.rightUs() == 2000);
    f.channel[2] = 2000; c.update(t, &f); t += 20;
    CHECK(c.leftUs() == 2000 && c.rightUs() == 2000);
    c.update(t + 250, 0);
    CHECK(c.leftUs() == 1500 && c.rightUs() == 1500 && !c.armed());
  }
  {
    Controller c; Input f = centered(false); c.update(0, &f);
    CHECK(c.armed()); CHECK(c.mode() == Mode::Arm);
    f.channel[0] = 2000; c.update(20, &f);
    CHECK(c.armUs(0) > 1500);
    for (uint32_t t = 40; t < 4000; t += 20) c.update(t, &f);
    CHECK(c.armUs(0) == 1900);
    f.channel[0] = 1000;
    for (uint32_t t = 4000; t < 8000; t += 20) c.update(t, &f);
    CHECK(c.armUs(0) == 1100);
    const int held = c.armUs(0);
    c.update(8250, 0); CHECK(c.armUs(0) == held); CHECK(!c.armed());
    f = centered(); c.update(8270, &f);
    CHECK(c.armed()); CHECK(c.armUs(0) == held);
  }
  {
    Controller c; Input f = centered(); c.update(UINT32_MAX - 10, &f);
    CHECK(c.armed()); c.update(20, &f); CHECK(c.armed());
    c.update(270, 0); CHECK(!c.armed());
  }
  {
    // Non-centering CH3/CH4 select positions instead of continuous velocity.
    for (uint8_t joint = 2; joint < 4; ++joint) {
      Controller c; Input f = centered(false); f.channel[joint] = 1000;
      for (uint32_t t = 0; t <= 4000; t += 20) c.update(t, &f);
      CHECK(c.armed()); CHECK(c.armUs(joint) == 1100);
      f.channel[joint] = 1500;
      for (uint32_t t = 4020; t <= 8000; t += 20) c.update(t, &f);
      CHECK(c.armUs(joint) == 1500);
      f.channel[joint] = 2000;
      for (uint32_t t = 8020; t <= 12000; t += 20) c.update(t, &f);
      CHECK(c.armUs(joint) == 1900);
      f.channel[joint] = 1750;
      for (uint32_t t = 12020; t <= 16000; t += 20) c.update(t, &f);
      CHECK(c.armUs(joint) == 1700);
      const int held = c.armUs(joint);
      f.channel[4] = 1000; f.channel[joint] = 1000;
      for (uint32_t t = 16020; t <= 17000; t += 20) c.update(t, &f);
      CHECK(c.armUs(joint) == held);
    }
  }
  {
    IbusDecoder d; Input in = centered(), out = {}; uint8_t b[32];
    packet(b, in); CHECK(feedPacket(d, b, out, 0));
    CHECK(out.channel[4] == 1000 && out.channel[5] == 1000);
    b[10] ^= 1; CHECK(!feedPacket(d, b, out, 10));
    packet(b, in); b[1] = 0x41; CHECK(!feedPacket(d, b, out, 20));
    in.channel[0] = 2500; packet(b, in);
    CHECK(!feedPacket(d, b, out, 30));
    in = centered(false); packet(b, in);
    d.feed(0x20, 40, out); d.feed(0x40, 40, out);
    CHECK(feedPacket(d, b, out, 50)); // Interrupted packet recovers after gap.
    d.feed(0x99, 60, out); d.feed(0x20, 60, out);
    CHECK(feedPacket(d, b, out, 60)); // Misalignment recovers without gap.
  }
  printf("%d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
