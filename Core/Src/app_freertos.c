#include "engine.h"
#include "us_calibration.h"
#include "fpga_link.h"
#include "i2c_bus.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdatomic.h>
#include <string.h>

arena_t arena;
uint8_t mode;
static TaskHandle_t rt, comms, ops;
static atomic_bool halt, local_cal, abort_cal;
static atomic_uint faults;
static uint32_t missed, generation;
static uint16_t cpu;
static sense_t sensing;
static uint32_t first_sample;
static bool wait_tx, wait_rx;
static volatile uint32_t captured_us;
static atomic_bool triggered;

static bool origin_valid;
static uint32_t origin_us;

void TIM2_IRQHandler(void)
{
  if (!(TIM2->DIER & TIM_DIER_CC3IE) || !(TIM2->SR & TIM_SR_CC3IF))
    return;
  TIM2->DIER = 0;
  captured_us = system_capture();
  triggered = true;
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveFromISR(rt, &wake);
  portYIELD_FROM_ISR(wake);
}
static void monitor_edge(void)
{
  taskENTER_CRITICAL();
  TIM2->DIER = 0;
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  triggered = false;
  if (wait_tx || wait_rx) {
    TIM2->SR = ~(TIM_SR_CC3IF | TIM_SR_CC3OF);
    TIM2->DIER = TIM_DIER_CC3IE;
  }
  taskEXIT_CRITICAL();
}
static int arm_tx(void)
{
  // A wait request is acknowledged only when the first bank is ready.
  uint32_t start = TIM2->CNT;
  do {
    if (!transact(SPI_STATUS, 0, NULL, 0))
      return IO_ERROR;
    if (link_status.prepared) {
      wait_tx = true;
      monitor_edge();
      return OK;
    }
  } while (TIM2->CNT - start < 150);
  return IO_ERROR;
}

static cal_status_t cal;
static resonance_t resonance;
static bool dry_run, tuned;
static uint32_t fpga_hz, batch_us = 400;
static profile_t profile;
static trims_t requested;
static unsigned job;
static atomic_bool completed;
static bool loaded, job_ok;
static uint32_t last_heartbeat;

// Each producer owns the pointees until the consumer returns the ticket.
typedef struct {
  const packet_t *req;
  packet_t *out;
  int rc;
  uint32_t deadline;
} command_t;
static _Atomic(command_t *) command;
typedef struct {
  const field_t *field;
  const sense_t *sense;
  uint32_t burst, hz;
  int rc;
} probe_t;
static _Atomic(probe_t *) probe;
static uint32_t probe_end;
static bool probing;

void fault(uint32_t bits) { atomic_fetch_or(&faults, bits); }
void missed_frames(uint32_t n)
{
  missed += n;
  fault(FAULT_TIMING);
}
void publish_load(unsigned load) { cpu = load; }
void wake_comms(void) { xTaskNotifyGive(comms); }
void wake_comms_isr(void)
{
  BaseType_t w = pdFALSE;
  vTaskNotifyGiveFromISR(comms, &w);
  portYIELD_FROM_ISR(w);
}
void emergency(void)
{
  halt = true;
  xTaskNotifyGive(rt);
}
void request_calibration(void)
{
  local_cal = true;
  xTaskNotifyGive(rt);
}
bool cancelled(void) { return abort_cal; }
void status_snapshot(status_t *s)
{
  uint8_t phase;
  taskENTER_CRITICAL();
  *s = (status_t){TIM2->CNT,
                  faults,
                  generation,
                  missed,
                  link_status.fill,
                  cpu,
                  mode,
                  link_status.flags,
                  link_status.ready,
                  sensing.width ? sensing.flags | 0x80 : 0,
                  carrier_sync_mode(),
                  carrier_sync_phase(&phase),
                  job == RES_START ? resonance.state : cal.state,
                  job == RES_START ? resonance.progress : cal.progress};
  taskEXIT_CRITICAL();
}
int route(const packet_t *req, packet_t *reply)
{
  command_t ticket = {req, reply, 0, TIM2->CNT + 20000};
  command = &ticket;
  xTaskNotifyGive(rt);
  while (command)
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  return ticket.rc;
}
int measure(const field_t *f, const sense_t *s, uint32_t burst_us, uint32_t hz)
{
  if (abort_cal)
    return -1;
  probe_t ticket = {f, s, burst_us, hz, 0};
  probe = &ticket;
  xTaskNotifyGive(rt);
  // Consume the completion even if the higher-priority owner has already replied.
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  return ticket.rc;
}
static void sys_ops(void *arg)
{
  (void)arg;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (job == CAL_START) {
      us_calibration_run(&profile, &cal);
      job_ok = cal.state == US_CAL_OK;
    } else if (job == RES_START)
      job_ok = resonance_run(&profile, &resonance, dry_run);
    else if (job == CAL_COMMIT)
      job_ok = profile_commit(&profile, &requested);
    else
      job_ok = profile_load(&profile);
    completed = true;
    xTaskNotifyGive(rt);
  }
}
// Confirm the sequence echo before allowing another emission. An older
// FPGA rejects SET_CARRIER: never advertise a frequency we failed to apply.
static bool tune(uint32_t hz)
{
  if (hz == fpga_hz)
    return true;
  fpga_hz = 0;
  if (hz < MIN_HZ || hz > MAX_HZ || !transact(SET_CARRIER, 0, &hz, 2) ||
      !transact(SPI_STATUS, 0, NULL, 0))
    return false;
  fpga_hz = hz;
  return true;
}
static void finish_job(void)
{
  if (!job_ok && job != CAL_START && job != RES_START)
    fault(FAULT_NV);
  if (job == CAL_COMMIT) {
    cal.state = job_ok ? US_CAL_OK : US_CAL_FAIL;
    cal.progress = 100;
  }
  if (job == CAL_START || job == RES_START) {
    bool stopped = sense_start(NULL);
    if (!program_guard(false) || !stopped)
      fault(FAULT_SPI);
  }
  uint32_t hz = profile.hz ? profile.hz : NOMINAL_HZ;
  tuned = tune(hz);
  if (tuned) {
    if (carrier_hz != hz)
      cal = (cal_status_t){0}; // old distance/verification belong to the previous carrier
    carrier_hz = hz;
    batch_us = 16000000u / hz;
  } else {
    fault(FAULT_SPI);
    job_ok = false;
    resonance.quality |= CAL_Q_MEASURE;
  }
  resonance.saved_hz = profile.hz;
  if (job == RES_START) {
    resonance.progress = 100;
    resonance.state = job_ok ? US_CAL_OK : US_CAL_FAIL;
  }
  renderer_init(&renderer, &profile.trim);
  generation = profile.generation;
  loaded = true;
  job = 0;
  mode = IDLE;
}
static int start_job(unsigned op)
{
  if (!loaded || !tuned || job || mode != IDLE || sensing.width)
    return BUSY;
  if (op == CAL_START || op == RES_START) {
    if (op == RES_START && carrier_sync_mode() != UMH_CARRIER_SYNC_OFF)
      return BUSY;
    if (link_status.fading)
      return BUSY;
    uint8_t phase;
    if (!carrier_sync_phase(&phase))
      return UNLOCKED;
    if (!(link_status.flags & AWAKE))
      return NOT_READY;
    if (!program_guard(true))
      return IO_ERROR;
    if (op == RES_START)
      resonance = (resonance_t){.state = US_CAL_WAIT, .saved_hz = profile.hz};
    else
      cal = (cal_status_t){.state = US_CAL_WAIT};
    memset(&arena.solver, 0, sizeof arena.solver);
    abort_cal = false;
    mode = CALIBRATING;
  }
  if (op == CAL_COMMIT)
    cal = (cal_status_t){.state = US_CAL_WRITE};
  job = op;
  xTaskNotifyGive(ops);
  return OK;
}
static void end_probe(int rc)
{
  probe_t *t = probe;
  probing = false;
  if (t) {
    t->rc = rc;
    probe = NULL;
    xTaskNotifyGive(ops);
  }
}
static void clear_tx(void)
{
  sequence_clear();
  envelope_clear();
  emitter_reset();
  if (!job)
    mode = IDLE;
  wake_comms();
}
static bool stop_all(void)
{
  wait_tx = wait_rx = origin_valid = false;
  monitor_edge();
  abort_cal = true;
  local_cal = false;
  bool tx = transact(TX_STOP, 0, NULL, 0);
  bool ok = sense_start(NULL) && tx;
  if (!ok)
    fault(FAULT_SPI);
  clear_tx();
  sensing = (sense_t){0};
  emitter_gate(false);
  stream_reset();
  end_probe(-1);
  return ok;
}
static void failure(int rc)
{
  fault(rc == UNLOCKED ? FAULT_SYNC : FAULT_SPI);
  stop_all();
}
static void service_probe(void)
{
  probe_t *t = probe;
  if (!t)
    return;
  if (abort_cal) {
    end_probe(-1);
    return;
  }
  if (!probing) {
    target.field = *t->field;
    output_options(255, false);
    if (!tune(t->hz) || !credit() || !sense_start(t->sense)) {
      failure(IO_ERROR);
      return;
    }
    int rc = emit(true);
    if (rc) {
      failure(rc);
      return;
    }
    probe_end = TIM2->CNT + t->burst;
    probing = true;
  } else if ((int32_t)(TIM2->CNT - probe_end) >= 0) {
    if (!transact(TX_STOP, 0, NULL, 0) || !(link_status.flags & DONE) ||
        link_status.ready != t->sense->count ||
        !sense_read(0, t->sense->count, 16, (uint8_t *)arena.solver.capture.iq)) {
      failure(IO_ERROR);
      return;
    }

    emitter_reset();
    end_probe(0);
  }
}
static unsigned stride(void) { return sensing.flags & BASEBAND ? 8 : 16; }
static int configure_sense(const sense_t *s, bool edge)
{
  if (s) {
    if (!s->width || s->width > 64 || !s->count || s->count > 64 || s->flags & ~3u || s->reserved ||
        s->step < s->width)
      return INVALID;
    if (!(link_status.flags & AWAKE))
      return NOT_READY;
    if (!wait_tx && !(s->flags & CONTINUOUS) && mode != ENVELOPE && !credit())
      return IO_ERROR;
  }
  sense_t hw = {0};
  if (s) {
    hw = *s;
    if (edge)
      hw.flags |= 4;
  }
  if (!sense_start(s ? &hw : NULL))
    return IO_ERROR;
  stream_reset();
  wait_rx = edge;
  monitor_edge();
  origin_valid = false;
  first_sample = 0;
  sensing = s ? *s : (sense_t){0};
  emitter_gate(s && !edge && !(s->flags & CONTINUOUS));
  return OK;
}
// Coalesce 16 carrier periods at full rate, independent of the TX scheduler.
enum { BATCH_CYCLES = 16 };
static int drain(uint32_t previous)
{
  // Every SPI transfer already carries a coherent watermark. A TX during
  // this tick makes a separate STATUS transaction redundant.
  if (link_status.epoch == previous && !transact(SPI_STATUS, 0, NULL, 0))
    return IO_ERROR;
  if (link_status.flags & OVERFLOW)
    fault(FAULT_OVERFLOW);
  unsigned n = link_status.ready;
  if (n * sensing.width < BATCH_CYCLES)
    return OK;
  stream_packet_t *p = stream_reserve();
  if (!p)
    return OK;
  unsigned limit = sizeof p->samples / stride();
  if (n > limit)
    n = limit;
  if (!sense_read(0, n, stride(), p->samples))
    return IO_ERROR;
  origin_us = link_status.origin_us;
  origin_valid = true;
  p->info = (stream_t){first_sample,  origin_us,     n,
                       sensing.flags, sensing.width, (link_status.flags & OVERFLOW) != 0};
  p->h = (header_t){V8_MAGIC, MIC_DATA, OK, first_sample, sizeof p->info + n * stride(), 0};
  first_sample += n;
  stream_publish();
  return OK;
}
enum { MORE_GATES = -1 };
static int dispatch(const packet_t *req, packet_t *out)
{
  unsigned op = req->h.op, n = req->h.bytes;
  const uint8_t *p = req->data;
  uint8_t phase;
  bool edge = req->h.flags & WAIT_SYNC;
  if ((req->h.flags & ~(NO_ACK | WAIT_SYNC)) ||
      (edge && op != SEQ_PLAY && op != ENV_PLAY && op != MIC_START))
    return INVALID;
  if (edge && carrier_sync_mode() != UMH_CARRIER_SYNC_OFF)
    return BUSY;
  switch (op) {
  case ESTOP:
    if (n)
      return INVALID;
    return stop_all() ? OK : IO_ERROR;
  case RES_STATUS:
    if (n)
      return INVALID;
    memcpy(out->data, &resonance, sizeof resonance);
    out->h.bytes = sizeof resonance;
    return OK;
  case DESCRIBE: {
    if (!loaded || !tuned)
      return NOT_READY;
    if (n)
      return INVALID;
    memcpy(out->data, &device, sizeof device);
    memcpy(out->data + offsetof(umh_device_profile_t, carrier_hz), &carrier_hz, 4);
    memcpy(out->data + offsetof(umh_device_profile_t, sound_speed_um_per_s), &sound_speed_um_per_s,
           4);
    memcpy(out->data + offsetof(umh_device_profile_t, generation), &generation, 4);
    out->h.bytes = sizeof device;
    return OK;
  }
  case STATUS: {
    if (n)
      return INVALID;
    if (!transact(SPI_STATUS, 0, NULL, 0))
      return IO_ERROR;
    status_t s;
    status_snapshot(&s);
    memcpy(out->data, &s, sizeof s);
    out->h.bytes = sizeof s;
    return OK;
  }
  case SYNC_GET: {
    if (n)
      return INVALID;
    sync_t s;
    system_sync_snapshot(&s.edge);
    carrier_sync_get_status(&s.carrier);
    memcpy(out->data, &s, sizeof s);
    out->h.bytes = sizeof s;
    return OK;
  }
  case CAL_STATUS:
    if (n)
      return INVALID;
    memcpy(out->data, &cal, sizeof cal);
    out->h.bytes = sizeof cal;
    return OK;
  case CAL_READ:
    if (!loaded)
      return NOT_READY;
    if (n)
      return INVALID;
    memcpy(out->data, &renderer.trim, sizeof renderer.trim);
    out->h.bytes = sizeof renderer.trim;
    return OK;
  }
  if (job || !loaded || !tuned)
    return op == ENV_FEED ? NOT_READY : BUSY;
  if (link_status.fading && (op == DIRECT || op == SEQ_BEGIN || op == GUARD || op == CAL_START ||
                             op == RES_START ||
                             op == ENV_BEGIN || op == SYNC_SET || op == MIC_START)) {
    if (!transact(SPI_STATUS, 0, NULL, 0))
      return IO_ERROR;
    if (link_status.fading)
      return BUSY;
  }
  switch (op) {
  case SYNC_SET: {
    umh_carrier_sync_config_t c;
    if (n != sizeof c || p[0] > 2 || p[2] || p[3])
      return INVALID;
    if (mode != IDLE || wait_rx)
      return BUSY;
    memcpy(&c, p, n);
    return carrier_sync_configure(&c) ? INVALID : OK;
  }
  case RES_START:
    if (n > 1 || (n && p[0] > 1))
      return INVALID;
    dry_run = n && p[0];
    return start_job(op);
  case CAL_START:
    return n ? INVALID : start_job(op);
  case CAL_COMMIT:
    if (n != sizeof requested)
      return INVALID;
    memcpy(&requested, p, n);
    for (unsigned i = 0; i < CHANNELS; i++)
      if (requested.ch[i].enabled > 1)
        return INVALID;
    return requested.reserved ? INVALID : start_job(op);
  case MEDIUM: {
    uint32_t speed;
    if (n != 4)
      return INVALID;
    if (wait_tx)
      return BUSY;
    memcpy(&speed, p, 4);
    if (speed < 200000000u || speed > 500000000u)
      return INVALID;
    sound_speed_um_per_s = speed;
    renderer_init(&renderer, &renderer.trim);
    return OK;
  }
  case GUARD: {
    if (wait_tx)
      return BUSY;
    if (n != 2 && n != 3)
      return INVALID;
    return guard(p[0], p[1], n == 3 ? p[2] : master_gain());
  }
  case RGB:
    return n == 3 ? emit_rgb((rgb_t){p[0], p[1], p[2]}) : INVALID;
  case MIC_START: {
    sense_t s;
    if (n != sizeof s)
      return INVALID;
    memcpy(&s, p, n);
    return configure_sense(&s, edge);
  }
  case MIC_STOP:
    return n ? INVALID : configure_sense(NULL, false);
  case MIC_ORIGIN:
    if (n)
      return INVALID;
    if (!origin_valid)
      return NOT_READY;
    memcpy(out->data, &origin_us, 4);
    out->h.bytes = 4;
    return OK;
  case MIC_READ: {
    if (n != 2 || !p[1] || p[0] + p[1] > sensing.count || (sensing.flags & CONTINUOUS))
      return INVALID;
    if (!out->h.bytes) {
      if (!transact(SPI_STATUS, 0, NULL, 0))
        return IO_ERROR;
      if (!(link_status.flags & DONE))
        return NOT_READY;
    }
    // A completed gate is immutable. Leave the ticket with RT and yield
    // between slices so a long indexed read cannot monopolize SPI1.
    unsigned offset = out->h.bytes / stride();
    unsigned count = p[1] - offset;
    if (mode == SEQUENCE && count > 4)
      count = 4;
    if (!sense_read(p[0] + offset, count, stride(), out->data + out->h.bytes))
      return IO_ERROR;
    origin_us = link_status.origin_us;
    origin_valid = true;
    out->h.bytes += count * stride();
    return offset + count == p[1] ? OK : MORE_GATES;
  }
  case STOP: {
    if (n)
      return INVALID;
    int rc = fade();
    wait_tx = false;
    monitor_edge();
    clear_tx();
    return rc;
  }
  }
  if (!carrier_sync_phase(&phase))
    return UNLOCKED;
  if (wait_tx && op != ENV_FEED && op != ENV_STATUS)
    return BUSY;
  if (op == DIRECT) {
    if (mode == ENVELOPE)
      return steer(p, n);
    if (mode != IDLE && mode != DIRECT_MODE)
      return BUSY;
    int rc = decode_field(p, n, false);
    if (rc)
      return rc;
    mode = DIRECT_MODE;
    return emit(false);
  }
  if (op >= SEQ_BEGIN && op <= SEQ_TARGET) {
    if (mode != IDLE && mode != SEQUENCE)
      return BUSY;
    if (edge && sequence_active())
      return BUSY;
    int rc = sequence_command(op, p, n);
    if (rc || !edge)
      return rc;
    rc = sequence_arm();
    return rc ? rc : arm_tx();
  }
  if (op >= ENV_BEGIN && op <= ENV_STATUS) {
    if ((op == ENV_BEGIN && mode != IDLE) || (op != ENV_BEGIN && mode != ENVELOPE))
      return NOT_READY;
    // An armed FIFO cannot drain before the external edge. Never park
    // CDC OUT indefinitely behind it: STOP must remain reachable.
    if (wait_tx && op == ENV_FEED && !envelope_room(n))
      return NOT_READY;
    if (edge) {
      if (n)
        return INVALID;
      int rc = envelope_arm();
      return rc ? rc : arm_tx();
    }
    return envelope_command(op, p, n, out);
  }
  return UNSUPPORTED;
}

static void sleep_us(uint32_t us)
{
  TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_URS;
  TIM7->ARR = us > 1 ? us - 1 : 1;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0;
  TIM7->CR1 |= TIM_CR1_CEN;
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  TIM7->CR1 &= ~TIM_CR1_CEN;
}
void TIM7_IRQHandler(void)
{
  TIM7->SR = 0;
  BaseType_t w = pdFALSE;
  vTaskNotifyGiveFromISR(rt, &w);
  portYIELD_FROM_ISR(w);
}
static void rt_engine(void *arg)
{
  (void)arg;
  __HAL_RCC_TIM7_CLK_ENABLE();
  TIM7->PSC = 169;
  TIM7->DIER = TIM_DIER_UIE;
  HAL_NVIC_SetPriority(TIM7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(TIM7_IRQn);
  HAL_NVIC_SetPriority(TIM2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  link_init();
  emitter_init();
  defaults(&profile);
  renderer_init(&renderer, &profile.trim);
  stop_all();
  if (!program_guard(false))
    fault(FAULT_SPI);
  xTaskNotifyGive(ops);
  for (;;) {
    if (atomic_exchange(&completed, false))
      finish_job();
    bool stopped = atomic_exchange(&halt, false);
    if (stopped)
      stop_all();
    if (atomic_exchange(&local_cal, false))
      start_job(CAL_START);
    uint8_t phase;
    if (mode != IDLE && !carrier_sync_phase(&phase) && !(job && abort_cal))
      failure(UNLOCKED);
    uint32_t previous = link_status.epoch;
    if (atomic_exchange(&triggered, false) && (wait_tx || wait_rx)) {
      if (!transact(FIRE, 0, NULL, 0))
        failure(IO_ERROR);
      else if (wait_tx && mode == SEQUENCE)
        sequence_release(captured_us);
      wait_rx = wait_tx = false;
    }
    command_t *t = command;
    // Do not start a new DMA slice while a sequence deadline is due.
    // Bound host latency even for a sequence beyond the sustainable rate.
    if (t && !stopped && t->req->h.op == MIC_READ && mode == SEQUENCE && !wait_tx &&
        sequence_due(TIM2->CNT) && (int32_t)(t->deadline - TIM2->CNT) > 0)
      t = NULL;
    if (t) {
      t->rc = stopped ? BUSY : dispatch(t->req, t->out);
      if (t->rc == IO_ERROR || (t->rc == UNLOCKED && mode != IDLE))
        failure(t->rc);
      if (t->rc != MORE_GATES) {
        command = NULL;
        wake_comms();
      }
    }
    uint32_t start = TIM2->CNT, wait = mode == IDLE ? 5000 : 250;
    service_probe();
    if (!wait_tx && mode == SEQUENCE) {
      uint32_t due = sequence_tick(start);
      if (!due)
        failure(IO_ERROR);
      else if (due < wait)
        wait = due;
    } else if (!wait_tx && mode == ENVELOPE) {
      int rc = envelope_poll(previous);
      if (rc)
        failure(rc);
      wait = 250;
    }
    if (mode == DIRECT_MODE || probing) {
      int rc = emitter_poll();
      if (rc)
        failure(rc);
    }
    if (!wait_rx && (sensing.flags & CONTINUOUS)) {
      if (drain(previous))
        failure(IO_ERROR);
      if (wait > batch_us)
        wait = batch_us;
    }
    if (start - last_heartbeat >= 10000) {
      last_heartbeat = start;
      (void)system_time_us(); // Extend TIM2 even when the host never requests a snapshot.
      if (link_status.epoch == previous && !transact(SPI_STATUS, 0, NULL, 0))
        failure(IO_ERROR);
    }
    uint32_t elapsed = TIM2->CNT - start;
    // Never rearm TIM7 for a deadline that has already passed. The
    // next DMA operation yields to lower priorities while SPI is busy.
    if (command || elapsed >= wait)
      continue;
    sleep_us(wait - elapsed);
  }
}

static StaticTask_t tcbs[5];
static CCM StackType_t rt_stack[1024], comm_stack[512], ui_stack[640];
static StackType_t ops_stack[1536], idle_stack[configMINIMAL_STACK_SIZE];
void vApplicationGetIdleTaskMemory(StaticTask_t **t, StackType_t **s, uint32_t *n)
{
  *t = &tcbs[4];
  *s = idle_stack;
  *n = configMINIMAL_STACK_SIZE;
}
void vApplicationStackOverflowHook(TaskHandle_t t, char *name)
{
  (void)t;
  (void)name;
  Error_Handler();
}
void MX_FREERTOS_Init(void)
{
  i2c_bus_init();
  rt = xTaskCreateStatic(rt_engine, "rt_engine", 1024, NULL, 4, rt_stack, &tcbs[0]);
  comms = xTaskCreateStatic(comms_task, "comms", 512, NULL, 3, comm_stack, &tcbs[1]);
  ops = xTaskCreateStatic(sys_ops, "sys_ops", 1536, NULL, 2, ops_stack, &tcbs[2]);
  xTaskCreateStatic(ui_task, "ui", 640, NULL, 1, ui_stack, &tcbs[3]);
}
