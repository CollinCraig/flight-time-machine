/*
 * FTM HIL bridge wire protocol, version 1. Plain C99, no dependencies.
 *
 * The same rules live in src/flight_time_machine/hil/protocol.py. Keep both in step.
 * All multi-byte fields are little endian.
 *
 *   offset  size  field
 *   0       1     SYNC1    0xA5
 *   1       1     SYNC2    0x5A
 *   2       1     VERSION  0x01
 *   3       1     TYPE     host to device below 0x80, device to host from 0x80
 *   4       2     SEQ      per-sender counter, wraps at 65535
 *   6       4     TIME_MS  sender clock in milliseconds
 *   10      1     LEN      payload length, 0 to 64
 *   11      LEN   PAYLOAD
 *   11+LEN  2     CRC      CRC-16/CCITT-FALSE over bytes 2 .. 10+LEN
 *
 * Units: acceleration in milli-g, angular rate in tenths of a degree per second,
 * voltage in millivolts, current in centiamps, resistance in milliohms.
 */
#ifndef FTM_PROTOCOL_H
#define FTM_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#define FTM_SYNC1 0xA5u
#define FTM_SYNC2 0x5Au
#define FTM_VERSION 1u
#define FTM_HEADER_LEN 11u
#define FTM_MAX_PAYLOAD 64u
#define FTM_MAX_FRAME (FTM_HEADER_LEN + FTM_MAX_PAYLOAD + 2u)
#define FTM_BAUD 115200UL

/* Host to device. */
#define FTM_MSG_HEARTBEAT 0x01u
#define FTM_MSG_IMU_INJECT 0x10u
#define FTM_MSG_GPS_FAULT 0x11u
#define FTM_MSG_BATT_SIM 0x12u
#define FTM_MSG_REPLAY_SAMPLE 0x13u
#define FTM_MSG_CLEAR_FAULTS 0x1Fu
#define FTM_MSG_REQUEST_STATUS 0x20u
/* Device to host. */
#define FTM_MSG_ACK 0x80u
#define FTM_MSG_STATUS 0x81u
#define FTM_MSG_IMU_STATE 0x82u
#define FTM_MSG_FAULT_EVENT 0x83u

/* Payload sizes in bytes. */
#define FTM_LEN_HEARTBEAT 2u
#define FTM_LEN_IMU_INJECT 20u
#define FTM_LEN_GPS_FAULT 8u
#define FTM_LEN_BATT_SIM 10u
#define FTM_LEN_REPLAY_SAMPLE 18u
#define FTM_LEN_ACK 4u
#define FTM_LEN_STATUS 14u
#define FTM_LEN_IMU_STATE 16u
#define FTM_LEN_FAULT_EVENT 4u

#define FTM_ACK_OK 0u
#define FTM_ACK_BAD_LENGTH 1u
#define FTM_ACK_UNSUPPORTED 2u
#define FTM_ACK_DENIED 3u
#define FTM_ACK_BAD_VALUE 4u

#define FTM_GPS_OK 0u
#define FTM_GPS_DROPOUT 1u
#define FTM_GPS_GLITCH 2u

/* STATUS.flags bits. */
#define FTM_ST_IMU_OK 0x01u
#define FTM_ST_SIM_STOP 0x02u
#define FTM_ST_WATCHDOG 0x04u
#define FTM_ST_REPLAY 0x08u
#define FTM_ST_GPS_FAULT 0x10u
#define FTM_ST_BATT_SIM 0x20u
#define FTM_ST_IMU_INJECT 0x40u

/* IMU_STATE.flags bits. */
#define FTM_IS_CLIPPED 0x01u
#define FTM_IS_REPLAY 0x02u

/* FAULT_EVENT.kind values. */
#define FTM_EV_GPS_FAULT_BEGIN 1u
#define FTM_EV_GPS_FAULT_END 2u
#define FTM_EV_SIM_STOP 3u
#define FTM_EV_WATCHDOG 4u
#define FTM_EV_SIM_STOP_RELEASED 5u
#define FTM_EV_WATCHDOG_RECOVERED 6u

#define FTM_WATCHDOG_MS 1500UL      /* every injection is dropped after this much host silence */
#define FTM_STATUS_PERIOD_MS 500UL
#define FTM_IMU_PERIOD_MS 20UL
#define FTM_TX_GAP_MS 6UL           /* minimum spacing of device frames (UNO R4 WiFi USB bridge pacing) */
#define FTM_REPLAY_TIMEOUT_MS 500UL

/* CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR. */
static inline uint16_t ftm_crc16(const uint8_t *data, uint16_t length, uint16_t crc) {
  uint16_t i;
  uint8_t bit;
  for (i = 0; i < length; ++i) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

/* The deterministic generator used for injected noise. */
static inline uint32_t ftm_xorshift32(uint32_t state) {
  state ^= state << 13;
  state ^= state >> 17;
  state ^= state << 5;
  return state;
}

static inline void ftm_put_u16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)(v >> 8);
}

static inline void ftm_put_u32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline uint16_t ftm_get_u16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline int16_t ftm_get_i16(const uint8_t *p) {
  return (int16_t)ftm_get_u16(p);
}

static inline uint32_t ftm_get_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Write one frame into out (at least FTM_MAX_FRAME bytes). Returns the frame length, 0 if the payload is too long. */
static inline uint8_t ftm_encode_frame(uint8_t *out, uint8_t type, uint16_t seq, uint32_t time_ms,
                                       const uint8_t *payload, uint8_t length) {
  uint16_t crc;
  if (length > FTM_MAX_PAYLOAD) return 0;
  out[0] = FTM_SYNC1;
  out[1] = FTM_SYNC2;
  out[2] = FTM_VERSION;
  out[3] = type;
  ftm_put_u16(out + 4, seq);
  ftm_put_u32(out + 6, time_ms);
  out[10] = length;
  if (length) memcpy(out + FTM_HEADER_LEN, payload, length);
  crc = ftm_crc16(out + 2, (uint16_t)(FTM_HEADER_LEN - 2u + length), 0xFFFFu);
  ftm_put_u16(out + FTM_HEADER_LEN + length, crc);
  return (uint8_t)(FTM_HEADER_LEN + length + 2u);
}

typedef struct {
  uint8_t type;
  uint16_t seq;
  uint32_t time_ms;
  uint8_t length;
  uint8_t payload[FTM_MAX_PAYLOAD];
} ftm_frame_t;

/* Streaming decoder. Push bytes one at a time, then drain ftm_parser_next until it returns 0. */
typedef struct {
  uint8_t buffer[FTM_MAX_FRAME + 1u];
  uint8_t length;
  uint16_t frames_ok;
  uint16_t crc_errors;
  uint16_t seq_gaps;
  uint16_t last_seq;
  uint8_t have_seq;
} ftm_parser_t;

static inline void ftm_parser_init(ftm_parser_t *parser) {
  memset(parser, 0, sizeof(*parser));
}

static inline void ftm_parser_drop(ftm_parser_t *parser, uint8_t count) {
  if (count >= parser->length) {
    parser->length = 0;
    return;
  }
  memmove(parser->buffer, parser->buffer + count, (size_t)(parser->length - count));
  parser->length = (uint8_t)(parser->length - count);
}

static inline void ftm_parser_push(ftm_parser_t *parser, uint8_t byte) {
  if (parser->length >= sizeof(parser->buffer)) ftm_parser_drop(parser, 1);   /* cannot happen: see ftm_parser_next */
  parser->buffer[parser->length++] = byte;
}

/* Returns 1 and fills frame when a complete, CRC-valid frame is waiting. Resynchronises after garbage. */
static inline int ftm_parser_next(ftm_parser_t *parser, ftm_frame_t *frame) {
  for (;;) {
    uint8_t start = 0;
    uint8_t found = 0;
    uint8_t payload_length;
    uint8_t total;
    uint16_t crc;
    uint16_t seq;
    while ((uint8_t)(start + 1u) < parser->length) {
      if (parser->buffer[start] == FTM_SYNC1 && parser->buffer[start + 1u] == FTM_SYNC2) {
        found = 1;
        break;
      }
      ++start;
    }
    if (!found) {
      /* Keep a trailing SYNC1: its partner may be the next byte to arrive. */
      if (parser->length && parser->buffer[parser->length - 1u] == FTM_SYNC1) {
        parser->buffer[0] = FTM_SYNC1;
        parser->length = 1;
      } else {
        parser->length = 0;
      }
      return 0;
    }
    if (start) ftm_parser_drop(parser, start);
    if (parser->length < FTM_HEADER_LEN) return 0;
    payload_length = parser->buffer[10];
    if (parser->buffer[2] != FTM_VERSION || payload_length > FTM_MAX_PAYLOAD) {
      ftm_parser_drop(parser, 1);   /* not a real header: look for the next sync */
      continue;
    }
    total = (uint8_t)(FTM_HEADER_LEN + payload_length + 2u);
    if (parser->length < total) return 0;
    crc = ftm_get_u16(parser->buffer + FTM_HEADER_LEN + payload_length);
    if (crc != ftm_crc16(parser->buffer + 2, (uint16_t)(FTM_HEADER_LEN - 2u + payload_length), 0xFFFFu)) {
      parser->crc_errors++;
      ftm_parser_drop(parser, 1);
      continue;
    }
    seq = ftm_get_u16(parser->buffer + 4);
    if (parser->have_seq && seq != (uint16_t)(parser->last_seq + 1u)) parser->seq_gaps++;
    parser->last_seq = seq;
    parser->have_seq = 1;
    parser->frames_ok++;
    frame->type = parser->buffer[3];
    frame->seq = seq;
    frame->time_ms = ftm_get_u32(parser->buffer + 6);
    frame->length = payload_length;
    if (payload_length) memcpy(frame->payload, parser->buffer + FTM_HEADER_LEN, payload_length);
    ftm_parser_drop(parser, total);
    return 1;
  }
}

#endif /* FTM_PROTOCOL_H */
