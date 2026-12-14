#pragma once
#include <stdbool.h>
#include <stdint.h>
void i2c_bus_init(void);
bool i2c_acquire(uint32_t ms);
void i2c_release(bool failed);
