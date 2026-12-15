/*
 * FTM HIL bridge device core: everything the bridge does that is not hardware I/O.
 * Plain C99. The Arduino sketch feeds it serial bytes, sensor readings and the clock;
 * the same file is compiled on a PC by firmware/host_test to prove it matches the
 * Python model (flight_time_machine.hil.device.MockDevice) byte for byte.
 */
#ifndef FTM_CORE_H
#define FTM_CORE_H

#include "ftm_protocol.h"

#define FTM_FW_MAJOR 1u
#define FTM_FW_MINOR 1u
#define FTM_TX_QUEUE_FRAMES 16u
#define FTM_TX_SLOT_BYTES 32u    /* the longest device frame is IMU_STATE: 11 + 16 + 2 = 29 bytes */

typedef struct {
  ftm_parser_t parser;
  uint32_t now_ms;
  uint16_t tx_seq;

  /* IMU injection. */
  uint8_t inject_on;
  int16_t bias_accel_mg[3];
  int16_t bias_gyro_ddps[3];
  uint16_t noise_accel_mg;
  uint16_t noise_gyro_ddps;
  uint16_t clip_accel_mg;
  uint32_t rng;

  /* GPS fault trigger. */
  uint8_t gps_mode;
  uint8_t gps_timed;
  uint32_t gps_until_ms;
  int16_t gps_glitch_north_dm;
  int16_t gps_glitch_east_dm;

  /* Battery simulation. */
  uint8_t batt_on;
  uint8_t batt_use_host_rest;
  uint8_t batt_cells;
  uint16_t batt_rest_mv;
  uint16_t batt_resistance_mohm;
  uint16_t batt_load_ca;
  uint16_t batt_extra_sag_mv;

  /* Replay source. */
  uint8_t replay_on;
  uint32_t replay_ms;
  int16_t replay_accel_mg[3];
  int16_t replay_gyro_ddps[3];
  uint16_t replay_batt_mv;
  uint16_t replay_batt_ca;
  uint8_t replay_gps_fix;
  uint8_t replay_flags;

  /* Safety state. */
  uint8_t sim_stop_pressed;     /* input: the SIM STOP button level, set by the sketch */
  uint8_t sim_stop_latched;
  uint8_t watchdog_armed;
  uint8_t watchdog_expired;
  uint32_t last_host_ms;

  /* Inputs from the hardware, set by the sketch. */
  uint8_t imu_ok;
  int16_t sensor_accel_mg[3];
  int16_t sensor_gyro_ddps[3];
  uint16_t pot_mv;

  uint16_t clip_count;

  /* Transmit queue. */
  uint8_t queue[FTM_TX_QUEUE_FRAMES][FTM_TX_SLOT_BYTES];
  uint8_t queue_length[FTM_TX_QUEUE_FRAMES];
  uint8_t queue_head;
  uint8_t queue_count;
  uint8_t tx_started;
  uint32_t last_tx_ms;
  uint32_t next_imu_ms;
  uint32_t next_status_ms;
  uint32_t tx_dropped;
} ftm_core_t;

static inline void ftm_core_init(ftm_core_t *core) {
  memset(core, 0, sizeof(*core));
  ftm_parser_init(&core->parser);
  core->rng = 1;
  core->imu_ok = 1;
  core->sensor_accel_mg[2] = 1000;
  core->pot_mv = 15500;
  core->next_imu_ms = FTM_IMU_PERIOD_MS;
  core->next_status_ms = FTM_STATUS_PERIOD_MS;
}

static inline void ftm_core_queue(ftm_core_t *core, uint8_t type, const uint8_t *payload, uint8_t length,
                                  uint8_t droppable) {
  uint8_t slot;
  if (core->queue_count >= FTM_TX_QUEUE_FRAMES) {
    core->tx_dropped++;
    if (droppable) return;
    core->queue_head = (uint8_t)((core->queue_head + 1u) % FTM_TX_QUEUE_FRAMES);   /* drop the oldest frame */
    core->queue_count--;
  }
  slot = (uint8_t)((core->queue_head + core->queue_count) % FTM_TX_QUEUE_FRAMES);
  core->queue_length[slot] = ftm_encode_frame(core->queue[slot], type, core->tx_seq, core->now_ms, payload, length);
  core->queue_count++;
  core->tx_seq++;
}

static inline void ftm_core_ack(ftm_core_t *core, const ftm_frame_t *frame, uint8_t result) {
  uint8_t payload[FTM_LEN_ACK];
  payload[0] = frame->type;
  ftm_put_u16(payload + 1, frame->seq);
  payload[3] = result;
  ftm_core_queue(core, FTM_MSG_ACK, payload, FTM_LEN_ACK, 0);
}

static inline void ftm_core_event(ftm_core_t *core, uint8_t kind, uint8_t detail) {
  uint8_t payload[FTM_LEN_FAULT_EVENT];
  payload[0] = kind;
  payload[1] = detail;
  payload[2] = 0;
  payload[3] = 0;
  ftm_core_queue(core, FTM_MSG_FAULT_EVENT, payload, FTM_LEN_FAULT_EVENT, 0);
}

static inline uint8_t ftm_core_replay_active(const ftm_core_t *core) {
  return (uint8_t)(core->replay_on && (uint32_t)(core->now_ms - core->replay_ms) <= FTM_REPLAY_TIMEOUT_MS);
}

/* Drop everything the host put in place of the hardware: injections and the replay source. */
static inline void ftm_core_clear_injections(ftm_core_t *core) {
  core->inject_on = 0;
  core->batt_on = 0;
  core->replay_on = 0;
  if (core->gps_mode != FTM_GPS_OK) {
    core->gps_mode = FTM_GPS_OK;
    core->gps_timed = 0;
    ftm_core_event(core, FTM_EV_GPS_FAULT_END, 0);
  }
}

/* The pack voltage the bridge presents: V = rest - I * R - extra sag. */
static inline uint16_t ftm_core_battery_mv(const ftm_core_t *core) {
  uint8_t replaying = ftm_core_replay_active(core);
  uint32_t rest;
  uint32_t load;
  uint32_t sag;
  if (core->batt_on && core->batt_use_host_rest) {
    rest = core->batt_rest_mv;
  } else if (replaying && core->replay_batt_mv > 0) {
    rest = core->replay_batt_mv;
  } else {
    rest = core->pot_mv;
  }
  if (!core->batt_on) return (uint16_t)rest;
  load = core->batt_load_ca > 0 ? core->batt_load_ca : (replaying ? core->replay_batt_ca : 0u);
  sag = (load * (uint32_t)core->batt_resistance_mohm) / 100u + core->batt_extra_sag_mv;
  return (uint16_t)(sag >= rest ? 0u : rest - sag);
}

static inline uint8_t ftm_core_status_flags(const ftm_core_t *core) {
  uint8_t flags = 0;
  if (core->imu_ok) flags |= FTM_ST_IMU_OK;
  if (core->sim_stop_latched) flags |= FTM_ST_SIM_STOP;
  if (core->watchdog_expired) flags |= FTM_ST_WATCHDOG;
  if (ftm_core_replay_active(core)) flags |= FTM_ST_REPLAY;
  if (core->gps_mode != FTM_GPS_OK) flags |= FTM_ST_GPS_FAULT;
  if (core->batt_on) flags |= FTM_ST_BATT_SIM;
  if (core->inject_on) flags |= FTM_ST_IMU_INJECT;
  return flags;
}

static inline void ftm_core_queue_status(ftm_core_t *core) {
  uint8_t payload[FTM_LEN_STATUS];
  payload[0] = ftm_core_status_flags(core);
  payload[1] = core->gps_mode;
  ftm_put_u16(payload + 2, ftm_core_battery_mv(core));
  ftm_put_u16(payload + 4, core->pot_mv);
  ftm_put_u16(payload + 6, core->parser.frames_ok);
  ftm_put_u16(payload + 8, core->parser.crc_errors);
  ftm_put_u16(payload + 10, core->parser.seq_gaps);
  payload[12] = FTM_FW_MAJOR;
  payload[13] = FTM_FW_MINOR;
  ftm_core_queue(core, FTM_MSG_STATUS, payload, FTM_LEN_STATUS, 0);
}

static inline void ftm_core_handle(ftm_core_t *core, const ftm_frame_t *frame) {
  uint8_t expected;
  uint8_t i;
  core->last_host_ms = core->now_ms;
  core->watchdog_armed = 1;
  if (core->watchdog_expired) {
    core->watchdog_expired = 0;
    ftm_core_event(core, FTM_EV_WATCHDOG_RECOVERED, 0);
  }
  switch (frame->type) {
    case FTM_MSG_HEARTBEAT: expected = FTM_LEN_HEARTBEAT; break;
    case FTM_MSG_IMU_INJECT: expected = FTM_LEN_IMU_INJECT; break;
    case FTM_MSG_GPS_FAULT: expected = FTM_LEN_GPS_FAULT; break;
    case FTM_MSG_BATT_SIM: expected = FTM_LEN_BATT_SIM; break;
    case FTM_MSG_REPLAY_SAMPLE: expected = FTM_LEN_REPLAY_SAMPLE; break;
    case FTM_MSG_CLEAR_FAULTS: expected = 0; break;
    case FTM_MSG_REQUEST_STATUS: expected = 0; break;
    default:
      ftm_core_ack(core, frame, FTM_ACK_UNSUPPORTED);
      return;
  }
  if (frame->length != expected) {
    ftm_core_ack(core, frame, FTM_ACK_BAD_LENGTH);
    return;
  }
  if (frame->type == FTM_MSG_HEARTBEAT) return;
  if (frame->type == FTM_MSG_REQUEST_STATUS) {
    ftm_core_queue_status(core);
    return;
  }
  if (frame->type == FTM_MSG_REPLAY_SAMPLE) {
    if (core->sim_stop_latched) {
      ftm_core_ack(core, frame, FTM_ACK_DENIED);   /* SIM STOP also stops the replay source */
      return;
    }
    for (i = 0; i < 3; ++i) {
      core->replay_accel_mg[i] = ftm_get_i16(frame->payload + 2u * i);
      core->replay_gyro_ddps[i] = ftm_get_i16(frame->payload + 6u + 2u * i);
    }
    core->replay_batt_mv = ftm_get_u16(frame->payload + 12);
    core->replay_batt_ca = ftm_get_u16(frame->payload + 14);
    core->replay_gps_fix = frame->payload[16];
    core->replay_flags = frame->payload[17];
    core->replay_on = 1;
    core->replay_ms = core->now_ms;
    return;
  }
  if (frame->type == FTM_MSG_CLEAR_FAULTS) {
    if (core->sim_stop_pressed) {
      ftm_core_ack(core, frame, FTM_ACK_DENIED);   /* the button must be released first */
      return;
    }
    ftm_core_clear_injections(core);
    if (core->sim_stop_latched) {
      core->sim_stop_latched = 0;
      ftm_core_event(core, FTM_EV_SIM_STOP_RELEASED, 0);
    }
    ftm_core_ack(core, frame, FTM_ACK_OK);
    return;
  }
  if (core->sim_stop_latched) {
    ftm_core_ack(core, frame, FTM_ACK_DENIED);     /* no injection while SIM STOP is latched */
    return;
  }
  if (frame->type == FTM_MSG_IMU_INJECT) {
    uint16_t seed;
    for (i = 0; i < 3; ++i) {
      core->bias_accel_mg[i] = ftm_get_i16(frame->payload + 2u * i);
      core->bias_gyro_ddps[i] = ftm_get_i16(frame->payload + 6u + 2u * i);
    }
    core->noise_accel_mg = ftm_get_u16(frame->payload + 12);
    core->noise_gyro_ddps = ftm_get_u16(frame->payload + 14);
    core->clip_accel_mg = ftm_get_u16(frame->payload + 16);
    seed = ftm_get_u16(frame->payload + 18);
    core->rng = seed ? seed : 1u;
    core->inject_on = 1;
    ftm_core_ack(core, frame, FTM_ACK_OK);
  } else if (frame->type == FTM_MSG_GPS_FAULT) {
    uint8_t mode = frame->payload[0];
    uint8_t previous = core->gps_mode;
    uint16_t duration = ftm_get_u16(frame->payload + 6);
    if (mode > FTM_GPS_GLITCH) {
      ftm_core_ack(core, frame, FTM_ACK_BAD_VALUE);
      return;
    }
    core->gps_mode = mode;
    core->gps_glitch_north_dm = ftm_get_i16(frame->payload + 2);
    core->gps_glitch_east_dm = ftm_get_i16(frame->payload + 4);
    core->gps_timed = (uint8_t)(mode != FTM_GPS_OK && duration != 0);
    core->gps_until_ms = core->now_ms + duration;
    if (mode != FTM_GPS_OK) {
      ftm_core_event(core, FTM_EV_GPS_FAULT_BEGIN, mode);
    } else if (previous != FTM_GPS_OK) {
      ftm_core_event(core, FTM_EV_GPS_FAULT_END, 0);
    }
    ftm_core_ack(core, frame, FTM_ACK_OK);
  } else if (frame->type == FTM_MSG_BATT_SIM) {
    uint8_t cells = frame->payload[1];
    if (cells < 1 || cells > 12) {
      ftm_core_ack(core, frame, FTM_ACK_BAD_VALUE);
      return;
    }
    core->batt_use_host_rest = (uint8_t)(frame->payload[0] & 1u);
    core->batt_cells = cells;
    core->batt_rest_mv = ftm_get_u16(frame->payload + 2);
    core->batt_resistance_mohm = ftm_get_u16(frame->payload + 4);
    core->batt_load_ca = ftm_get_u16(frame->payload + 6);
    core->batt_extra_sag_mv = ftm_get_u16(frame->payload + 8);
    core->batt_on = 1;
    ftm_core_ack(core, frame, FTM_ACK_OK);
  }
}

/* Feed serial bytes from the host. */
static inline void ftm_core_receive(ftm_core_t *core, const uint8_t *data, uint16_t length) {
  ftm_frame_t frame;
  uint16_t i;
  for (i = 0; i < length; ++i) {
    ftm_parser_push(&core->parser, data[i]);
    while (ftm_parser_next(&core->parser, &frame)) ftm_core_handle(core, &frame);
  }
}

static inline int32_t ftm_core_noise(ftm_core_t *core, uint16_t amplitude) {
  if (amplitude == 0) return 0;
  core->rng = ftm_xorshift32(core->rng);
  return (int32_t)(core->rng % (2u * (uint32_t)amplitude + 1u)) - (int32_t)amplitude;
}

static inline int16_t ftm_core_i16(int32_t value) {
  if (value > 32767) return 32767;
  if (value < -32768) return -32768;
  return (int16_t)value;
}

static inline void ftm_core_queue_imu(ftm_core_t *core) {
  uint8_t replaying = ftm_core_replay_active(core);
  uint8_t flags = replaying ? FTM_IS_REPLAY : 0u;
  uint8_t payload[FTM_LEN_IMU_STATE];
  int16_t accel[3];
  int16_t gyro[3];
  uint8_t i;
  for (i = 0; i < 3; ++i) {
    accel[i] = replaying ? core->replay_accel_mg[i] : core->sensor_accel_mg[i];
    gyro[i] = replaying ? core->replay_gyro_ddps[i] : core->sensor_gyro_ddps[i];
  }
  if (core->inject_on) {
    uint8_t clipped = 0;
    for (i = 0; i < 3; ++i) {
      int32_t value = (int32_t)accel[i] + core->bias_accel_mg[i] + ftm_core_noise(core, core->noise_accel_mg);
      int32_t limit = (int32_t)core->clip_accel_mg;
      if (limit > 0 && (value > limit || value < -limit)) {
        value = value > 0 ? limit : -limit;
        clipped = 1;
      }
      accel[i] = ftm_core_i16(value);
    }
    for (i = 0; i < 3; ++i) {
      gyro[i] = ftm_core_i16((int32_t)gyro[i] + core->bias_gyro_ddps[i] + ftm_core_noise(core, core->noise_gyro_ddps));
    }
    if (clipped) {
      core->clip_count++;
      flags |= FTM_IS_CLIPPED;
    }
  }
  for (i = 0; i < 3; ++i) {
    ftm_put_u16(payload + 2u * i, (uint16_t)accel[i]);
    ftm_put_u16(payload + 6u + 2u * i, (uint16_t)gyro[i]);
  }
  ftm_put_u16(payload + 12, core->clip_count);
  payload[14] = flags;
  payload[15] = 0;
  ftm_core_queue(core, FTM_MSG_IMU_STATE, payload, FTM_LEN_IMU_STATE, 1);
}

/* True when the next tick will emit an IMU sample, so the sketch can read the sensor first. */
static inline uint8_t ftm_core_imu_due(const ftm_core_t *core, uint32_t now_ms) {
  return (uint8_t)((int32_t)(now_ms - core->next_imu_ms) >= 0);
}

/*
 * Advance the clock to now_ms. Copies at most one frame into out (at least FTM_TX_SLOT_BYTES)
 * and returns its length, or 0 when nothing is due.
 */
static inline uint8_t ftm_core_tick(ftm_core_t *core, uint32_t now_ms, uint8_t *out) {
  core->now_ms = now_ms;
  if (core->sim_stop_pressed && !core->sim_stop_latched) {
    core->sim_stop_latched = 1;
    ftm_core_clear_injections(core);
    ftm_core_event(core, FTM_EV_SIM_STOP, 0);
  }
  if (core->watchdog_armed && !core->watchdog_expired
      && (uint32_t)(now_ms - core->last_host_ms) > FTM_WATCHDOG_MS) {
    core->watchdog_expired = 1;
    ftm_core_clear_injections(core);
    ftm_core_event(core, FTM_EV_WATCHDOG, 0);
  }
  if (core->gps_mode != FTM_GPS_OK && core->gps_timed && (int32_t)(now_ms - core->gps_until_ms) >= 0) {
    core->gps_mode = FTM_GPS_OK;
    core->gps_timed = 0;
    ftm_core_event(core, FTM_EV_GPS_FAULT_END, 0);
  }
  if ((int32_t)(now_ms - core->next_imu_ms) >= 0) {
    core->next_imu_ms += FTM_IMU_PERIOD_MS;
    if ((int32_t)(now_ms - core->next_imu_ms) >= 0) core->next_imu_ms = now_ms + FTM_IMU_PERIOD_MS;
    ftm_core_queue_imu(core);
  }
  if ((int32_t)(now_ms - core->next_status_ms) >= 0) {
    core->next_status_ms += FTM_STATUS_PERIOD_MS;
    if ((int32_t)(now_ms - core->next_status_ms) >= 0) core->next_status_ms = now_ms + FTM_STATUS_PERIOD_MS;
    ftm_core_queue_status(core);
  }
  if (core->queue_count && (!core->tx_started || (uint32_t)(now_ms - core->last_tx_ms) >= FTM_TX_GAP_MS)) {
    uint8_t length = core->queue_length[core->queue_head];
    memcpy(out, core->queue[core->queue_head], length);
    core->queue_head = (uint8_t)((core->queue_head + 1u) % FTM_TX_QUEUE_FRAMES);
    core->queue_count--;
    core->tx_started = 1;
    core->last_tx_ms = now_ms;
    return length;
  }
  return 0;
}

#endif /* FTM_CORE_H */
