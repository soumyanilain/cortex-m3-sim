#pragma once
#include <stdint.h>
int semihost(int op, const void *arg);
void put(const char *s);
void put_hex(uint32_t v);
void quit(int code);
#define REG(a) (*(volatile uint32_t *)(a))
