// SPDX-License-Identifier: GPL-3.0-only
/* Host check of usb_io.c: the send task never waits for USB (neither for s_usb nor for room in the
 * TX ring); its lines and records are dropped and counted instead, while the other tasks keep their
 * REC_WAIT. The driver, the mutex and the current task are simulated below. By hand (in tests/),
 * with the empty stub headers of acq_test: cc -O2 -Wall -I$U -I/tmp/inc -o /tmp/usb_test usb_test.c
 * $U/unity.c -lm && /tmp/usb_test */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "unity.h"
typedef void *SemaphoreHandle_t, *QueueHandle_t, *TaskHandle_t;
typedef struct {
    int tx_buffer_size, rx_buffer_size;
} usb_serial_jtag_driver_config_t;
#define pdTRUE 1
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_ERROR_CHECK(x) (x)
static TaskHandle_t cur;           /* the running task */
static bool held, room;            /* s_usb held by another task; the ring has room */
static uint32_t last_wait, writes; /* ticks of the last driver write; driver writes */
static int64_t now_us;
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return cur; }
int xSemaphoreTake(SemaphoreHandle_t s, uint32_t ticks)
{
    TEST_ASSERT_TRUE_MESSAGE(!held || ticks == 0, "a blocking take of a held s_usb");
    return held ? 0 : (held = true);
}
int xSemaphoreGive(SemaphoreHandle_t s) { return held = false, 1; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { return NULL; }
int usb_serial_jtag_write_bytes(const void *p, size_t n, uint32_t ticks)
{
    last_wait = ticks, ++writes;
    now_us += room ? 0 : ticks * 1000;
    return room ? (int)n : 0;
}
int usb_serial_jtag_driver_install(usb_serial_jtag_driver_config_t *c) { return 0; }
int64_t esp_timer_get_time(void) { return now_us; }
TaskHandle_t s_send = (TaskHandle_t)1;
#include "../firmware/main/usb_io.c"

void setUp(void) {}
void tearDown(void) {}

/* ring full while the host stalls: the send task's line and record do not wait, another task's line
 * waits REC_WAIT */
static void test_send_no_wait(void)
{
    room = false, cur = s_send;
    say("# B %u\n", 5773);
    TEST_ASSERT_EQUAL(0, last_wait);
    rec_write("h", 1, "p", 1);
    TEST_ASSERT_EQUAL(0, last_wait);
    TEST_ASSERT_EQUAL(1, s_sayskip);
    TEST_ASSERT_EQUAL(1, s_recskip);
    TEST_ASSERT_FALSE(held);
    cur = (TaskHandle_t)2;
    say("# HOP\n");
    TEST_ASSERT_EQUAL(REC_WAIT, last_wait);
    TEST_ASSERT_EQUAL(2, s_sayskip);
    cur = s_send;
    usb_write("x", 1, 100); /* IQ records (send task): backpressure by design */
    TEST_ASSERT_EQUAL(100, last_wait);
}

/* s_usb held by another task (its line waiting for room): the send task skips instead of waiting
 * for the mutex */
static void test_send_mutex_busy(void)
{
    room = true, held = true, cur = s_send, writes = 0;
    uint32_t ss = s_sayskip, rs = s_recskip;
    say("# B\n");
    rec_write("h", 1, "p", 1);
    TEST_ASSERT_EQUAL(0, writes);
    TEST_ASSERT_EQUAL(ss + 1, s_sayskip);
    TEST_ASSERT_EQUAL(rs + 1, s_recskip);
    held = false;
    say("# B\n");
    TEST_ASSERT_EQUAL(1, writes);
    TEST_ASSERT_EQUAL(ss + 1, s_sayskip);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_send_no_wait);
    RUN_TEST(test_send_mutex_busy);
    return UNITY_END();
}
