/*
 * fw_version.h — Board B (FOC motor control)
 *
 * Reported to Board A over CMD_FW_VERSION and shown on the Settings →
 * Firmware page, so all three boards can be identified without a serial
 * console.  Bump on every release; the wire form is three bytes,
 * [major, minor, patch].
 */
#pragma once

#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 0
#define FW_VERSION_PATCH 0

/** "1.0.0" — for logs.  Two macro levels so the numbers are expanded
 *  before they are stringized. */
#define FW_STR_(x) #x
#define FW_STR(x)  FW_STR_(x)
#define FW_VERSION_STRING FW_STR(FW_VERSION_MAJOR) "." \
                          FW_STR(FW_VERSION_MINOR) "." \
                          FW_STR(FW_VERSION_PATCH)
