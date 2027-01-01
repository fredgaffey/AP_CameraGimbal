#ifndef APCAM_GIMBAL_UPDATE_H
#define APCAM_GIMBAL_UPDATE_H
/*
 * Gimbal updates over the network, shared by the web server and the camera app.
 * Both must be built with APCAM_GIMBAL_UPDATE=1. It is off by default.
 * See gimbal_mcu/docs/network-update.md.
 *
 * The web server only stores an upload and asks the camera app to install it. The
 * camera app checks it and sends it with the same code as an update from the card.
 *
 * An upload is a gimbal package (A8GIMBAL.PKG), or a joint file for both halves: a text
 * header of APCAM_UPDATE_HEAD bytes padded with NUL, the gimbal package, then the camera
 * firmware. gimbal_mcu/tools/joint_update.py writes it.
 */
#include <stdint.h>

#define APCAM_UPDATE_HEAD 1024U
#define APCAM_UPDATE_TITLE "A8UPDATE 1\n"
#define APCAM_UPDATE_DIRECTORY "gimbal-update"     /* on the card, or in camera memory */
#define APCAM_UPDATE_INCOMING "upload.bin"
#define APCAM_UPDATE_PARTIAL "upload.tmp"
#define APCAM_UPDATE_CAMERA_FILE "SIYI_4K_MINI_UpgradeSD.bin" /* the boot loader takes it from the card */
#define APCAM_UPDATE_MAGIC UINT32_C(0x474d5532)
#define APCAM_UPDATE_GIMBAL_MAX (1024U * 1024U)

enum apcam_update_action : uint32_t {
    APCAM_UPDATE_STATUS = 1,
    APCAM_UPDATE_MAY_START,  /* would a START be refused now? */
    APCAM_UPDATE_START,      /* install DIRECTORY/upload.bin */
    APCAM_UPDATE_ROLLBACK,   /* install the previous gimbal package again */
};
enum apcam_update_vehicle : uint8_t {
    APCAM_VEHICLE_UNKNOWN, APCAM_VEHICLE_DISARMED, APCAM_VEHICLE_ARMED,
};
enum apcam_update_phase : uint8_t {
    APCAM_UPDATE_IDLE, APCAM_UPDATE_CHECKING, APCAM_UPDATE_SENDING, APCAM_UPDATE_TRIAL,
    APCAM_UPDATE_CAMERA, APCAM_UPDATE_RESTORING,
};
enum apcam_update_outcome : uint8_t {
    APCAM_UPDATE_NONE,
    APCAM_UPDATE_DONE,
    APCAM_UPDATE_UNCHANGED,  /* failed, and every half runs what it ran before */
    APCAM_UPDATE_MIXED,      /* only one half of a joint update is installed */
    APCAM_UPDATE_UNCERTAIN,  /* the gimbal did not report the outcome */
};
struct apcam_update_ipc {
    uint32_t magic, action;
    int32_t result;          /* negative errno, see web/APC_GimbalUpdate.h */
    uint8_t unknown_ok;      /* the user confirmed that the vehicle state is unknown */
    uint8_t in_memory;       /* there is no card */
    uint8_t vehicle, phase, outcome, percent;
    uint8_t motors;          /* the gimbal says that its motors may move */
    uint8_t gimbal_answers;  /* the running firmware takes updates */
    uint8_t healthy, trial;
    uint32_t unit, updates;  /* gimbal, and updates written to it from this card */
    uint32_t job;            /* changes with every job */
    uint32_t job_ms;         /* time taken by the job so far, or by the last one */
    char gimbal_build[17], gimbal_version[21], previous_build[17];
    char camera_version[48], message[360];
};
#endif
