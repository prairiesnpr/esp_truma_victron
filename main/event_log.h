#pragma once
#include <stddef.h>

void event_log_init(void);
void event_log_add(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
size_t event_log_dump_json(char *out, size_t out_size);
