#pragma once
// Installs gimbal firmware that arrived over the network or on the card. One thread runs
// the card updater (gimbal_mcu/selfupdate/camera_sender.cpp); the main loop owns the UART
// and passes its bytes on. Compiled only with APCAM_GIMBAL_UPDATE=1.
#include <stddef.h>
#include <stdint.h>

#include "apcam/gimbal_update.h"

struct ca_backend;
struct ca_mavlink_server;

int ca_gimbal_update_open();
int ca_gimbal_update_fd();  // readable when there is something to send
void ca_gimbal_update_service(ca_backend *backend, ca_mavlink_server *mavlink);  // main loop
void ca_gimbal_update_received(const uint8_t *data, size_t length);              // main loop
void ca_gimbal_update_request(apcam_update_ipc &packet);                         // main loop
void ca_gimbal_update_close();
