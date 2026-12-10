# SPDX-License-Identifier: Apache-2.0
# Copyright (C) 2026 Tobas, Inc.

std_msgs/Header header

uint16 message_type
uint16 message_subtype
uint16 reference_station_id
uint16 UNKNOWN_VALUE = 65535  # Unavailable message type, subtype, or station ID

uint8 error_status
uint8 ERROR_UNKNOWN = 0
uint8 ERROR_FREE = 1
uint8 ERRONEOUS = 2

uint8 message_used
uint8 USAGE_UNKNOWN = 0
uint8 NOT_USED = 1
uint8 USED = 2
