// What the board puts into the black box, and its ways out: camera link, USB and messages.
// docs/logging.md lists every record.
#pragma once

#include "board.h"
#include "core/pointing.h"
#include "protocols/link.h"

namespace Siyi_A8 {

void log_init();

// Control only. They read its records and change nothing but the log.
void log_tick(const Sensor_Frame &frame, const Gimbal::Output &output);  // each pass
void log_control(uint64_t now_us, const Sensor_Frame &frame, const Gimbal::Pointing &pointing,
                 const Gimbal::Output &output, const Gimbal::Command *answered);  // one pass in four

// Main loop only
void log_setting(uint8_t index, float value, uint8_t result);
void log_poll(uint64_t now_us, Gimbal::Protocol::Link &link, Gimbal::Protocol::Status (*status)(uint64_t));
size_t log_frame(uint8_t *out, size_t capacity, Gimbal::Protocol::Link &link, uint64_t now_us);

// USB interrupt. Payload for one answer.
uint8_t log_read(uint8_t kind, uint16_t from, uint8_t payload[APCAM_GMCU_LOG_PAYLOAD]);

bool log_stream_ready(apcam_gmcu_bench &out);  // five new samples
void log_stream_sent(bool taken);
void log_stream_want();

}  // namespace Siyi_A8
