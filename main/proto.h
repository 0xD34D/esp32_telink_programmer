#pragma once

#include <stdbool.h>
#include <stdint.h>

#define FLASHER_VERSION                 0x00000032U

#define CMD_GET_VERSION                 1
#define CMD_RESET_ESP                   2
#define CMD_RESET                       11
#define CMD_SET_POWER                   13
#define CMD_SET_TESTP                   14
#define CMD_ERASE_ALL                   28
#define CMD_PASS_THROUGH                50
#define CMD_SELECT_TLSR                 63
#define CMD_SELECT_PORT                 70
#define CMD_READ_FLASH                  81
#define CMD_WRITE_FLASH                 83
#define CMD_SET_OFFSET                  84
#define CMD_COMPLETE                    88

#define CMD_TLSR_SWS_INIT               100
#define CMD_TLSR_SWS_WRITE              101
#define CMD_TLSR_SWS_READ               102
#define CMD_TLSR_BKPT_SET               103
#define CMD_TLSR_BKPT_CLR               104
#define CMD_TLSR_BKPT_STATUS            105
#define CMD_TLSR_CPU_HALT               106
#define CMD_TLSR_CPU_RESUME             107
#define CMD_TLSR_CPU_REGS               108
#define CMD_TLSR_REBOOT                 109
#define CMD_TLSR_HW_RESET               110
#define CMD_TLSR_SWS_ATTACH_PASSIVE     111
#define CMD_TLSR_SWS_IS_HALTED          112

#define PROTO_MAX_PAYLOAD               4200

void proto_init(void);
void proto_run_forever(void);
