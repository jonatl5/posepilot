#pragma once
#include <stdint.h>
typedef int (*cmd_handle_cb)(int argc, char *argv[], char argv2[]);
int shell_cmd_init();
int cmd_register(char *cmd, cmd_handle_cb cb);
int cmd_unknown_handle_register(cmd_handle_cb cb);
int cmd_process(uint8_t val);
