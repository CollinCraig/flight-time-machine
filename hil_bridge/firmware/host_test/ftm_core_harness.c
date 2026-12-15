/*
 * Host harness for the bridge core. It compiles the very same ftm_core.h the sketch uses
 * and drives it from a script on stdin, so a test can compare its output, byte for byte,
 * with the Python model (flight_time_machine.hil.device.MockDevice).
 *
 * Build:  cc -std=c99 -Wall -Wextra -O1 -I ../ftm_hil_bridge -o ftm_core_harness ftm_core_harness.c
 * Add -g -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer to
 * run it under AddressSanitizer and UndefinedBehaviorSanitizer (the tests do, with
 * FTM_HARNESS_SANITIZE=1).
 *
 * Script lines:
 *   R <hex>                       bytes received from the host
 *   T <ms>                        advance the clock to <ms>; prints "<ms> <hex>" when a frame goes out
 *   P <0|1>                       SIM STOP button level
 *   A <ax> <ay> <az> <gx> <gy> <gz>   sensor reading (milli-g, tenths of a degree per second)
 *   V <mv>                        potentiometer voltage in millivolts
 *   I <0|1>                       IMU present
 * The last output line is "END <frames_ok> <crc_errors> <seq_gaps> <tx_dropped>".
 */
#include <stdio.h>
#include <stdlib.h>

#include "ftm_core.h"

static int hex_value(int c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

int main(void) {
  static ftm_core_t core;
  static char line[1024];
  uint8_t out[FTM_TX_SLOT_BYTES];
  ftm_core_init(&core);
  while (fgets(line, sizeof(line), stdin)) {
    char command = line[0];
    const char *rest = line + 1;
    if (command == 'R') {
      uint8_t bytes[400];
      uint16_t count = 0;
      while (*rest == ' ') ++rest;
      while (hex_value(rest[0]) >= 0 && hex_value(rest[1]) >= 0 && count < sizeof(bytes)) {
        bytes[count++] = (uint8_t)(hex_value(rest[0]) * 16 + hex_value(rest[1]));
        rest += 2;
      }
      ftm_core_receive(&core, bytes, count);
    } else if (command == 'T') {
      uint32_t now = (uint32_t)strtoul(rest, NULL, 10);
      uint8_t length = ftm_core_tick(&core, now, out);
      if (length) {
        uint8_t i;
        printf("%lu ", (unsigned long)now);
        for (i = 0; i < length; ++i) printf("%02x", out[i]);
        printf("\n");
      }
    } else if (command == 'P') {
      core.sim_stop_pressed = (uint8_t)(strtol(rest, NULL, 10) != 0);
    } else if (command == 'A') {
      long v[6] = {0, 0, 0, 0, 0, 0};
      int i;
      if (sscanf(rest, "%ld %ld %ld %ld %ld %ld", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
        for (i = 0; i < 3; ++i) {
          core.sensor_accel_mg[i] = (int16_t)v[i];
          core.sensor_gyro_ddps[i] = (int16_t)v[i + 3];
        }
      }
    } else if (command == 'V') {
      core.pot_mv = (uint16_t)strtoul(rest, NULL, 10);
    } else if (command == 'I') {
      core.imu_ok = (uint8_t)(strtol(rest, NULL, 10) != 0);
    }
  }
  printf("END %u %u %u %lu\n", (unsigned)core.parser.frames_ok, (unsigned)core.parser.crc_errors,
         (unsigned)core.parser.seq_gaps, (unsigned long)core.tx_dropped);
  return 0;
}
