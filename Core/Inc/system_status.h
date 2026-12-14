#ifndef SYSTEM_STATUS_H
#define SYSTEM_STATUS_H

#include <stdint.h>

typedef enum {
  UMH_SYSTEM_CONNECTED = 1u << 0,
  UMH_SYSTEM_PLAYING = 1u << 1,
  UMH_SYSTEM_FPGA_READY = 1u << 2,
  UMH_SYSTEM_FLASH_READY = 1u << 3,
  UMH_SYSTEM_CALIBRATION_VALID = 1u << 4,
  UMH_SYSTEM_UNDERRUN = 1u << 5,
  UMH_SYSTEM_ERROR = 1u << 6,
  UMH_SYSTEM_RESERVED_7 = 1u << 7,
  UMH_SYSTEM_RESERVED_8 = 1u << 8,
  UMH_SYSTEM_RESERVED_9 = 1u << 9,
  UMH_SYSTEM_RESERVED_10 = 1u << 10,
  UMH_SYSTEM_RESERVED_11 = 1u << 11,
  UMH_SYSTEM_USB_AUDIO = 1u << 12
} umh_system_flag_t;

typedef enum {
  UMH_SYNC_VALID = 1u << 0,
  UMH_SYNC_FRESH = 1u << 1,
  UMH_SYNC_OVERCAPTURE = 1u << 2,
  UMH_SYNC_INPUT_HIGH = 1u << 3
} umh_sync_flag_t;

typedef struct {
  uint64_t device_time_us;
  uint32_t edge_tick_us;
  uint32_t flags;
} umh_sync_status_t;

_Static_assert(sizeof(umh_sync_status_t) == 16u, "sync status wire size");

/* Stable, short identifiers used by the OLED and the USB error counters.
 * Keep these codes semantic: the UI can explain the cause without exposing
 * a source-file-dependent numeric error. */
typedef enum {
  UMH_FAULT_NONE = 0u,
  UMH_FAULT_FPGA_SPI_START = 1u,
  UMH_FAULT_FPGA_SPI_TIMEOUT,
  UMH_FAULT_FPGA_SPI_DMA,
  UMH_FAULT_FPGA_PROTOCOL,
  UMH_FAULT_FPGA_UNDERRUN,
  UMH_FAULT_FPGA_OVERFLOW,
  UMH_FAULT_FPGA_INVALID_FRAME,
  UMH_FAULT_FPGA_OUTPUT,
  UMH_FAULT_PROTOCOL_NACK,
  UMH_FAULT_PROTOCOL_PARSE,
  UMH_FAULT_BLOCK_PARSE,
  UMH_FAULT_PLAN_START,
  UMH_FAULT_FRAME_RING,
  UMH_FAULT_FLASH_IO,
  UMH_FAULT_EEPROM_IO,
  UMH_FAULT_USB_RX_DROP,
  UMH_FAULT_USB_TX_DROP,
  UMH_FAULT_HAL_INIT,
  UMH_FAULT_CAL_MIC_SILENT,
  UMH_FAULT_CAL_SOLVER,
  UMH_FAULT_CAL_QUALITY,
  UMH_FAULT_COUNT
} umh_fault_code_t;

typedef enum {
  UMH_FAULT_INFO = 0u,
  UMH_FAULT_WARNING = 1u,
  UMH_FAULT_CRITICAL = 2u
} umh_fault_severity_t;

typedef struct {
  volatile uint32_t flags;
  volatile uint32_t protocol_errors;
  volatile uint32_t parser_errors;
  volatile uint32_t fpga_errors;
  volatile uint32_t underruns;
  volatile uint32_t usb_dropped;
  volatile uint32_t rx_dropped;
  volatile uint32_t frame_dropped;
  volatile uint16_t frame_count;
  volatile uint16_t frame_free;
  volatile uint16_t fpga_credit;
  volatile uint16_t fpga_depth;
  volatile uint32_t device_time;
  volatile uint32_t uptime_ms;
  volatile uint32_t last_fault_time_ms;
  volatile uint32_t fault_count;
  volatile uint32_t last_fault_arg;
  volatile uint16_t last_fault_code;
  volatile uint8_t last_fault_severity;
  volatile uint8_t reserved;
  volatile uint32_t critical_fault_time_ms;
  volatile uint32_t critical_fault_arg;
  volatile uint16_t critical_fault_code;
  volatile uint8_t critical_fault_valid;
  volatile uint8_t reserved2;
  volatile uint8_t cal_state;
  volatile uint8_t cal_rms_deg_x10;
  volatile int16_t cal_tilt_x_x10;
  volatile int16_t cal_tilt_y_x10;
  volatile uint16_t cal_good_mics;
  volatile uint32_t cal_last_ms;
  volatile uint8_t self_test_valid;
  volatile uint8_t self_test_pass;
  volatile uint8_t self_test_good_mics;
  volatile uint8_t self_test_reserved;
  volatile int16_t self_test_gain_x10;
  volatile uint16_t self_test_coherence_x1000;
  volatile uint8_t heartbeat;
} umh_system_status_t;

void system_status_init(void);
void system_time_init(void);
uint64_t system_time_us(void);
void system_sync_set_monitor(uint8_t enabled);
void system_sync_snapshot(umh_sync_status_t *snapshot);
umh_system_status_t *system_status_get(void);
void system_status_set(uint32_t flags);
void system_status_clear(uint32_t flags);
void system_status_modify(uint32_t clear_mask, uint32_t set_mask);
void system_status_fault(umh_fault_code_t code, uint32_t argument,
                         umh_fault_severity_t severity);

#endif
