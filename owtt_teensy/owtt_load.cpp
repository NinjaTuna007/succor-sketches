// Bench load generator and PPS interval report (#PPSDT).
//
// $ZLOAD=OFF
// $ZLOAD=<mode>,<min_ms>,<max_ms>,<busy_us>[-<busy_max_us>][,<prio>]
//   Every period, drawn uniformly from [min_ms, max_ms] so the busy windows
//   sweep across the PPS phase instead of locking to it, run 8x8 float matrix
//   multiplies for busy_us, or for a duration drawn uniformly from
//   [busy_us, busy_max_us] when a range is given.
//   LOOP  software timer polled from loop(); interrupts off while busy.
//   ISR   PIT interrupt; interrupts off while busy.
//   NEST  PIT interrupt at NVIC priority <prio> (default 128); interrupts on,
//         so a GPIO edge interrupt pre-empts it only if its priority number
//         is lower. This is the only mode where $ZGPIOPRIO matters: an
//         interrupts-off section holds every priority.
// $ZLOAD?          #LOAD,<mode>,<min_ms>,<max_ms>,<busy>,<prio>,<runs>,<longest_us>
//                  (<busy> is "200" or "100-500", as set)
// $ZGPIOPRIO=<n>   NVIC priority of the GPIO edge interrupt (0 highest; the
//                  core keeps the top 4 bits, so steps of 16). Default 128.
//                  Takes effect only with OWTT_BENCH_GPIO_CAPTURE 1 and
//                  $ZLOAD=NEST; with GPT2 capture no edge uses that IRQ.
// $ZGPIOPRIO?      #GPIOPRIO,<n>
//
// $ZTICKHZ=<hz>    Stamp resolution: PPS and receive-flag stamps are floored
//                  to a grid of 10 MHz / hz OCXO ticks, as if GPT2 ran
//                  behind a prescaler. hz must divide 10 MHz; 10000000 is off
//                  (the default). The grid is anchored on the counter and
//                  carried from PPS to PPS, so it stays continuous across the
//                  32-bit wrap the way a slow hardware counter would.
//                  #PPSDT keeps the raw stamps.
// $ZTICKHZ?        #TICKHZ,<hz>
//
// With OWTT_BENCH_GPIO_CAPTURE 1 every PPS edge also gives
//   #PPSDT,<ticks>
// the GPIO stamp minus the previous one, in 100 ns OCXO ticks. A PPS
// interrupt held off by d shows as +d on that interval and -d on the next.

#include "owtt_load.h"

#if OWTT_BENCH_LOAD
#include "owtt_io.h"

#include <IntervalTimer.h>

enum LoadMode : uint8_t {
  LOAD_OFF = 0,
  LOAD_LOOP = 1,
  LOAD_ISR = 2,
  LOAD_NEST = 3
};

static const char *const LOAD_MODE_NAMES[] = {"OFF", "LOOP", "ISR", "NEST"};

static volatile LoadMode load_mode = LOAD_OFF;
static uint32_t load_min_ms = 0;
static uint32_t load_max_ms = 0;
static uint32_t load_busy_us = 0;
static uint32_t load_busy_max_us = 0;
static uint8_t load_prio = 128;
static IntervalTimer load_timer;
static uint32_t loop_next_due_us = 0;
static volatile uint32_t load_runs = 0;
static volatile uint32_t load_longest_cycles = 0;
static uint32_t rng_state = 0x2545F491UL;
static uint32_t tick_div = 1;
static uint32_t tick_grid_ref = 0;

static float mat_a[8][8];
static float mat_b[8][8];
static float mat_c[8][8];
static volatile float mat_sink = 0.0f;


// Uniform in [lo, hi]. xorshift32: no need for quality, only for the phase
// and the duration to wander.
static uint32_t uniform_us(uint32_t lo, uint32_t hi)
{
  if (hi <= lo) {
    return lo;
  }
  rng_state ^= rng_state << 13;
  rng_state ^= rng_state >> 17;
  rng_state ^= rng_state << 5;
  return lo + rng_state % (hi - lo + 1UL);
}


static uint32_t next_period_us()
{
  return uniform_us(load_min_ms * 1000UL, load_max_ms * 1000UL);
}


static void busy_matmul(uint32_t busy_us)
{
  const uint32_t start = ARM_DWT_CYCCNT;
  const uint32_t cycles = busy_us * (F_CPU_ACTUAL / 1000000UL);
  while ((uint32_t)(ARM_DWT_CYCCNT - start) < cycles) {
    for (int i = 0; i < 8; i++) {
      for (int j = 0; j < 8; j++) {
        float sum = 0.0f;
        for (int k = 0; k < 8; k++) {
          sum += mat_a[i][k] * mat_b[k][j];
        }
        mat_c[i][j] = sum;
      }
    }
  }
  mat_sink = mat_c[3][5];
}


static void run_load(bool interrupts_off)
{
  const uint32_t start = ARM_DWT_CYCCNT;
  if (interrupts_off) {
    __disable_irq();
  }
  busy_matmul(uniform_us(load_busy_us, load_busy_max_us));
  if (interrupts_off) {
    __enable_irq();
  }
  const uint32_t took = ARM_DWT_CYCCNT - start;
  if (took > load_longest_cycles) {
    load_longest_cycles = took;
  }
  load_runs++;
}


static void load_timer_isr()
{
  run_load(load_mode == LOAD_ISR);
  load_timer.update(next_period_us());
}


static void load_stop()
{
  load_timer.end();
  load_mode = LOAD_OFF;
}


static void load_report()
{
  char busy[24];
  if (load_busy_max_us > load_busy_us) {
    snprintf(busy, sizeof(busy), "%lu-%lu", (unsigned long)load_busy_us,
             (unsigned long)load_busy_max_us);
  } else {
    snprintf(busy, sizeof(busy), "%lu", (unsigned long)load_busy_us);
  }
  char msg[112];
  snprintf(
    msg,
    sizeof(msg),
    "#LOAD,%s,%lu,%lu,%s,%u,%lu,%lu",
    LOAD_MODE_NAMES[load_mode],
    (unsigned long)load_min_ms,
    (unsigned long)load_max_ms,
    busy,
    (unsigned)load_prio,
    (unsigned long)load_runs,
    (unsigned long)(load_longest_cycles / (F_CPU_ACTUAL / 1000000UL))
  );
  host_send_line(msg);
}


static bool parse_load_args(const char *args)
{
  char buf[48];
  strncpy(buf, args, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';

  char *fields[5] = {NULL, NULL, NULL, NULL, NULL};
  int n = 0;
  for (char *tok = strtok(buf, ","); tok != NULL && n < 5; tok = strtok(NULL, ",")) {
    fields[n++] = tok;
  }

  if (n == 1 && strcmp(fields[0], "OFF") == 0) {
    load_stop();
    return true;
  }
  if (n < 4) {
    return false;
  }

  LoadMode mode;
  if (strcmp(fields[0], "LOOP") == 0) {
    mode = LOAD_LOOP;
  } else if (strcmp(fields[0], "ISR") == 0) {
    mode = LOAD_ISR;
  } else if (strcmp(fields[0], "NEST") == 0) {
    mode = LOAD_NEST;
  } else {
    return false;
  }
  const unsigned long min_ms = strtoul(fields[1], NULL, 10);
  const unsigned long max_ms = strtoul(fields[2], NULL, 10);
  char *dash = NULL;
  const unsigned long busy_us = strtoul(fields[3], &dash, 10);
  const unsigned long busy_max_us =
    (dash != NULL && *dash == '-') ? strtoul(dash + 1, NULL, 10) : busy_us;
  const unsigned long prio = (n == 5) ? strtoul(fields[4], NULL, 10) : 128UL;
  if (min_ms < 1 || max_ms < min_ms || max_ms > 10000 ||
      busy_us < 1 || busy_max_us < busy_us || busy_max_us > 5000 ||
      busy_max_us >= min_ms * 1000UL || prio > 255) {
    return false;
  }

  load_stop();
  for (int i = 0; i < 8; i++) {
    for (int j = 0; j < 8; j++) {
      mat_a[i][j] = 0.01f * (float)(i + 2 * j + 1);
      mat_b[i][j] = 0.02f * (float)(3 * i - j + 5);
    }
  }
  load_min_ms = min_ms;
  load_max_ms = max_ms;
  load_busy_us = busy_us;
  load_busy_max_us = busy_max_us;
  load_prio = (uint8_t)prio;
  load_runs = 0;
  load_longest_cycles = 0;

  if (mode == LOAD_LOOP) {
    loop_next_due_us = micros() + next_period_us();
    load_mode = LOAD_LOOP;
    return true;
  }
  load_mode = mode;
  load_timer.priority(load_prio);
  if (!load_timer.begin(load_timer_isr, next_period_us())) {
    load_mode = LOAD_OFF;
    return false;
  }
  return true;
}


bool bench_load_command(const char *line)
{
  if (strcmp(line, "$ZLOAD?") == 0) {
    load_report();
    return true;
  }
  static const char load_prefix[] = "$ZLOAD=";
  if (starts_with(line, load_prefix)) {
    if (!parse_load_args(line + strlen(load_prefix))) {
      host_send_line("#LOAD,ERROR");
      return true;
    }
    load_report();
    return true;
  }

  if (strcmp(line, "$ZTICKHZ?") == 0) {
    char msg[32];
    snprintf(msg, sizeof(msg), "#TICKHZ,%lu",
             (unsigned long)(10000000UL / tick_div));
    host_send_line(msg);
    return true;
  }
  static const char tick_prefix[] = "$ZTICKHZ=";
  if (starts_with(line, tick_prefix)) {
    char *end = NULL;
    const char *text = line + strlen(tick_prefix);
    const unsigned long hz = strtoul(text, &end, 10);
    if (text[0] == '\0' || end == NULL || *end != '\0' || hz < 1 ||
        hz > 10000000UL || 10000000UL % hz != 0) {
      host_send_line("#TICKHZ,ERROR");
      return true;
    }
    noInterrupts();
    tick_div = 10000000UL / hz;
    tick_grid_ref = GPT2_CNT;  // any phase; a prescaler starts anywhere too
    interrupts();
    char msg[32];
    snprintf(msg, sizeof(msg), "#TICKHZ,%lu", hz);
    host_send_line(msg);
    return true;
  }

  if (strcmp(line, "$ZGPIOPRIO?") == 0) {
    char msg[32];
    snprintf(msg, sizeof(msg), "#GPIOPRIO,%u",
             (unsigned)NVIC_GET_PRIORITY(IRQ_GPIO6789));
    host_send_line(msg);
    return true;
  }
  static const char prio_prefix[] = "$ZGPIOPRIO=";
  if (starts_with(line, prio_prefix)) {
    char *end = NULL;
    const char *text = line + strlen(prio_prefix);
    const unsigned long prio = strtoul(text, &end, 10);
    if (text[0] == '\0' || end == NULL || *end != '\0' || prio > 255) {
      host_send_line("#GPIOPRIO,ERROR");
      return true;
    }
    NVIC_SET_PRIORITY(IRQ_GPIO6789, (uint8_t)prio);
    char msg[32];
    snprintf(msg, sizeof(msg), "#GPIOPRIO,%u",
             (unsigned)NVIC_GET_PRIORITY(IRQ_GPIO6789));
    host_send_line(msg);
    return true;
  }
  return false;
}


uint32_t bench_quantize_stamp(uint32_t stamp, bool is_pps)
{
  if (tick_div <= 1) {
    return stamp;
  }
  // Signed offset from the last on-grid PPS: a receive flag latched just
  // before that PPS lands slightly negative and must floor downwards.
  const int32_t d = (int32_t)(stamp - tick_grid_ref);
  int32_t r = d % (int32_t)tick_div;
  if (r < 0) {
    r += (int32_t)tick_div;
  }
  const uint32_t q = stamp - (uint32_t)r;
  if (is_pps) {
    tick_grid_ref = q;
  }
  return q;
}


// PPS intervals from the GPIO ISR, emitted from loop().
static constexpr uint8_t PPSDT_RING = 16;
static volatile uint32_t ppsdt_ring[PPSDT_RING];
static volatile uint8_t ppsdt_head = 0;
static volatile uint8_t ppsdt_tail = 0;
static uint32_t ppsdt_last_stamp = 0;
static bool ppsdt_have_last = false;


void bench_note_pps(uint32_t gpio_stamp)
{
  const uint32_t interval = gpio_stamp - ppsdt_last_stamp;
  const bool have_last = ppsdt_have_last;
  ppsdt_last_stamp = gpio_stamp;
  ppsdt_have_last = true;
  if (!have_last) {
    return;
  }
  const uint8_t next = (uint8_t)((ppsdt_head + 1) % PPSDT_RING);
  if (next == ppsdt_tail) {
    return;
  }
  ppsdt_ring[ppsdt_head] = interval;
  ppsdt_head = next;
}


void bench_load_service()
{
  if (load_mode == LOAD_LOOP &&
      (int32_t)(micros() - loop_next_due_us) >= 0) {
    run_load(true);
    loop_next_due_us = micros() + next_period_us();
  }

  while (ppsdt_tail != ppsdt_head) {
    noInterrupts();
    const uint32_t ticks = ppsdt_ring[ppsdt_tail];
    ppsdt_tail = (uint8_t)((ppsdt_tail + 1) % PPSDT_RING);
    interrupts();
    char msg[32];
    snprintf(msg, sizeof(msg), "#PPSDT,%lu", (unsigned long)ticks);
    host_send_line(msg);
  }
}

#endif  // OWTT_BENCH_LOAD
