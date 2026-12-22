#ifndef TELEMETRY_PROTOCOL_H
#define TELEMETRY_PROTOCOL_H

#include "control_types.h"

typedef struct
{
    motion_command_t command;
    int command_updated;
    int stop_requested;
    int clear_fault_requested;
} protocol_result_t;

void protocol_init(protocol_result_t* protocol);
void protocol_process_line(protocol_result_t* protocol, const char* line);
void protocol_format_telemetry(const control_telemetry_t* telemetry, char* out, unsigned int out_len);

#endif
