#pragma once
#include <stdint.h>
#include <stdbool.h>
uint32_t profile_crc(const void *p, uint32_t n);
bool at24_transfer(unsigned addr, void *buf, unsigned len, bool write);
