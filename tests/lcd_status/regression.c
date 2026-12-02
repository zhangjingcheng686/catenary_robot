/* Runs real production C in an ARM emulator. Only RTOS and hardware I/O are replaced. */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdatomic.h>
#include "MotorControl.h"
#include "MotorFeedback.h"
#include "HostComm.h"
#include "DBusSys.h"
#include "zigbee.h"
#include "lcd_status.h"

static uint32_t now;
uint32_t HAL_GetTick(void) { return now; }
static bool mock_host_online;
bool HostComm_IsOnline(void) { return mock_host_online; }
bool MotorFeedback_GetLatest(MotorFeedback_t *out) { (void)out; return false; }
TestRemote_t remoter;
uint8_t Remote_Data_Valid;
uint32_t Zigbee_Last_Update_Time;
float Motor_TargetAngles[CONTROLLED_MOTOR_COUNT];
osMessageQueueId_t TeachTargetQueueHandle;
static TeachTarget_t incoming_target;
static bool incoming_ready;
int osMessageQueueGet(osMessageQueueId_t queue, void *message, uint8_t *priority, uint32_t timeout)
{
    (void)queue; (void)priority; (void)timeout;
    if (!incoming_ready) return -1;
    memcpy(message, &incoming_target, sizeof(incoming_target));
    incoming_ready = false;
    return osOK;
}

static unsigned int draw_calls;
static bool draw_fails;
static unsigned int draw_x, draw_y;
static char draw_text[LCD_STATUS_COLUMNS + 1U];
bool LCD_DrawString(uint16_t x, uint16_t y, const char *text, uint16_t fg, uint16_t bg)
{
    (void)fg; (void)bg; draw_calls++; draw_x = x; draw_y = y;
    size_t size = strlen(text);
    if (size > LCD_STATUS_COLUMNS) return false;
    memcpy(draw_text, text, size + 1U);
    return !draw_fails;
}

#include "ScrewControl.c"
#include "ClawControl.c"
#include "TeachControl.c"
/* Publication tests isolate the RL producer; RL itself is exercised in host_comm tests. */
uint32_t RLControl_GetEpoch(void) { return 7; }
uint8_t RLControl_GetClawClampedMask(void) { return 1; }
uint8_t RLControl_GetClawStates(void) { return CLAW_FEEDBACK_CLOSED | (CLAW_FEEDBACK_OPEN << 3); }
TargetCheckStatus_t RLControl_GetStatus(uint8_t *motor) { *motor = UINT8_MAX; return TARGET_STATUS_WAIT; }
void RLControl_GetReport(RLControlReport_t *out)
{
    *out = (RLControlReport_t){.session_id = 77, .generated_time_ms = 1234,
        .receive_time_ms = 1000, .received_sequence = 65535, .applied_sequence = 65534,
        .have_received = 1, .have_applied = 1, .reason = RL_REASON_WAIT, .rejected_motor = UINT8_MAX};
}
/* Generated afresh from MotorControl.c's publication block by run.py. */
#include "control_status.inc"
#include "LCDDisplay.c"

volatile uint32_t test_count;
volatile uint32_t test_failures;
volatile uint32_t test_results[256];
LCDStatusPage_t preview_page;
LCDStatusPage_t preview_old_page;
LCDStatusPage_t preview_rl_page;
uint32_t preview_rows, preview_columns, preview_color_offset, preview_size;
uint32_t preview_width, preview_height, preview_divider_x, preview_divider_y, preview_divider_width;
uint16_t preview_row_y[LCD_STATUS_ROWS];
#define CHECK(condition) do { unsigned int n = test_count++; if (!(condition)) { test_failures++; test_results[n] = __LINE__; } } while (0)

#include "view_cases.inc"
#include "driver_cases.inc"

static void TestScrew(void)
{
    MotorFeedback_t fb = {0};
    MotorCommand_t command[9] = {0};
    now = 1000;
    remoter.online = 1; remoter.rc.ch[0] = 992; remoter.rc.ch[1] = 992;
    ScrewControl_Update(&fb, command);
    CHECK(ScrewControl_GetStatus(0) == SCREW_STATUS_IDLE);
    remoter.rc.ch[0] = 1100;
    for (unsigned int i = 0; i <= 25; i++) {
        now = 1000U + i * 20U;
        fb.motor[3] = (MotorFeedbackItem_t){.valid = 1, .torque = 1.0f, .last_receive_time_ms = now};
        ScrewControl_Update(&fb, command);
    }
    CHECK(ScrewControl_GetStatus(0) == SCREW_STATUS_STALL_LOCK && command[3].target.torque_ff == 0);
    ScrewControl_ResetMonitoring();
    CHECK(left_state.stop_latched && ScrewControl_GetStatus(0) == SCREW_STATUS_STALL_LOCK);
    ScrewControl_Update(&fb, command);
    CHECK(command[3].target.torque_ff == 0);
    remoter.rc.ch[0] = 992;
    ScrewControl_Update(&fb, command);
    CHECK(!left_state.stop_latched && ScrewControl_GetStatus(0) == SCREW_STATUS_IDLE);
    remoter.rc.ch[0] = 1100;
    now = 2000; fb.motor[3].last_receive_time_ms = now; fb.motor[3].torque = 2.1f;
    ScrewControl_Update(&fb, command);
    ScrewControl_Update(&fb, command);
    CHECK(left_state.over_torque_count == 1 && command[3].target.torque_ff == 1.5f);
    for (unsigned int i = 1; i < 5; i++) {
        now = 2000U + i * 20U; fb.motor[3].last_receive_time_ms = now;
        ScrewControl_Update(&fb, command);
    }
    CHECK(ScrewControl_GetStatus(0) == SCREW_STATUS_TORQUE_LOCK && command[3].target.torque_ff == 0);
    remoter.rc.ch[0] = 992; ScrewControl_Update(&fb, command);
    remoter.rc.ch[0] = 900; ScrewControl_Update(&fb, command);
    CHECK(ScrewControl_GetStatus(0) == SCREW_STATUS_RUN_NEGATIVE && command[3].target.torque_ff == -1.5f);
    fb.motor[3].valid = 0; ScrewControl_Update(&fb, command);
    CHECK(ScrewControl_GetStatus(0) == SCREW_STATUS_FEEDBACK_OLD && command[3].target.torque_ff == 0);
    remoter.online = 0; ScrewControl_Update(&fb, command);
    CHECK(ScrewControl_GetStatus(0) == SCREW_STATUS_REMOTE_OFF && command[3].target.torque_ff == 0);
}

static void TestTeach(void)
{
    MotorFeedback_t fb = {0};
    MotorCommand_t command[9] = {0};
    TeachControl_Reset(); now = 3000;
    TeachControl_Update(&fb, command);
    CHECK(TeachControl_GetStatus(NULL) == TARGET_STATUS_WAIT);
    incoming_target = (TeachTarget_t){.receive_time_ms = now}; incoming_ready = true;
    incoming_target.input_deg[0] = 90; incoming_target.input_deg[2] = 46;
    fb.motor[2] = (MotorFeedbackItem_t){.valid = 1, .error_code = 1, .last_receive_time_ms = now};
    TeachControl_Update(&fb, command);
    CHECK(TeachControl_GetStatus(NULL) == TARGET_STATUS_ACTIVE);
    CHECK(fabsf(command[0].target.position - 1.5707963f) < 0.001f && command[2].target.torque_ff == 8.0f);
    incoming_target.input_deg[5] = 121; incoming_ready = true;
    command[6].target.position = 0.7f;
    TeachControl_Update(&fb, command);
    uint8_t rejected;
    CHECK(TeachControl_GetStatus(&rejected) == TARGET_STATUS_LIMIT && rejected == 6);
    CHECK(command[6].target.position == 0.7f);
    incoming_target.input_deg[5] = 0; incoming_target.input_deg[2] = NAN; incoming_ready = true;
    TeachControl_Update(&fb, command);
    CHECK(TeachControl_GetStatus(&rejected) == TARGET_STATUS_INVALID && rejected == 2);
    CHECK(command[2].target.torque_ff == 0 && command[7].target.torque_ff == 0);
    now = 3501; TeachControl_Update(&fb, command);
    CHECK(TeachControl_GetStatus(NULL) == TARGET_STATUS_EXPIRED);
}

static void TeachClawFrame(MotorFeedback_t *feedback, MotorCommand_t command[9],
                           float left_input, float right_input)
{
    incoming_target = (TeachTarget_t){.receive_time_ms = now};
    incoming_target.input_deg[2] = left_input;
    incoming_target.input_deg[6] = right_input;
    incoming_ready = true;
    TeachControl_Update(feedback, command);
}

static void TestTeachClaws(void)
{
    MotorFeedback_t fb = {0};
    MotorCommand_t command[9] = {0};
    uint8_t rejected;
    TeachControl_Reset(); now = 5000;
    fb.motor[2] = (MotorFeedbackItem_t){.valid = 1, .error_code = 1,
                                       .position = 12.49f, .last_receive_time_ms = now};
    fb.motor[7] = fb.motor[2];
    fb.motor[7].position = -12.49f;
    TeachClawFrame(&fb, command, TEACH_CLAW_DEADBAND_DEG, -TEACH_CLAW_DEADBAND_DEG);
    CHECK(command[2].target.torque_ff == 0 && command[7].target.torque_ff == 0);
    const float outside = TEACH_CLAW_DEADBAND_DEG + 0.01f;
    TeachClawFrame(&fb, command, outside, -outside);
    CHECK(command[2].mode == MOTOR_COMMAND_MIT && command[2].target.torque_ff == 8.0f);
    CHECK(command[2].target.kp == 0 && command[2].target.kd == 0);
    CHECK(command[7].mode == MOTOR_COMMAND_MIT && command[7].target.torque_ff == -8.0f);
    CHECK(left_claw.phase == CLAW_STARTING && left_claw.direction == 1);
    CHECK(right_claw.direction == -1 && !right_claw.clamped);

    now += 20;
    fb.motor[2].position = -12.49f;
    fb.motor[7].position = 12.49f;
    fb.motor[2].torque = 8.005f;
    fb.motor[7].torque = -8.005f;
    fb.motor[2].last_receive_time_ms = fb.motor[7].last_receive_time_ms = now;
    TeachClawFrame(&fb, command, 46, -46);
    CHECK(command[2].target.torque_ff == 6.0f && command[7].target.torque_ff == -6.0f);
    TeachControl_Update(&fb, command);
    CHECK(command[2].target.torque_ff == 6.0f && command[7].target.torque_ff == -6.0f);

    fb.motor[2].torque = 6.0f;
    fb.motor[7].torque = -6.0f;
    for (unsigned int n = 0; n < 15U; n++) {
        now += 20;
        fb.motor[2].last_receive_time_ms = fb.motor[7].last_receive_time_ms = now;
        if (n < 10U) {
            /* Small movements accumulate even when adjacent samples differ by <0.01 rad. */
            fb.motor[7].position -= 0.002f;
        }
        TeachClawFrame(&fb, command, 46, -46);
    }
    CHECK(command[2].target.torque_ff == 0 && command[7].target.torque_ff == -6.0f);
    CHECK(TeachControl_GetStatus(NULL) == TARGET_STATUS_ACTIVE);
    CHECK(left_claw.clamped);
    CHECK(right_claw.direction == -1 && !right_claw.clamped);

    for (unsigned int n = 0; n < 15U; n++) {
        now += 20;
        fb.motor[2].last_receive_time_ms = fb.motor[7].last_receive_time_ms = now;
        TeachClawFrame(&fb, command, -46, -46);
    }
    CHECK(command[2].target.torque_ff == 0 && command[7].target.torque_ff == 0);
    CHECK(TeachControl_GetStatus(NULL) == TARGET_STATUS_ACTIVE);
    CHECK(left_claw.clamped);
    CHECK(!right_claw.clamped);

    TeachClawFrame(&fb, command, TEACH_CLAW_DEADBAND_DEG, -TEACH_CLAW_DEADBAND_DEG);
    CHECK(left_claw.clamped);
    CHECK(!right_claw.clamped);
    TeachClawFrame(&fb, command, 0, -46);
    CHECK(command[7].target.torque_ff == 0 && right_claw.opened);
    TeachClawFrame(&fb, command, 0, 0);
    TeachClawFrame(&fb, command, 0, 46);
    now += 20;
    fb.motor[2].last_receive_time_ms = fb.motor[7].last_receive_time_ms = now;
    fb.motor[7].position += 0.02f;
    TeachClawFrame(&fb, command, 0, 46);
    CHECK(command[7].target.torque_ff == 6.0f);

    now += 20;
    fb.motor[2].last_receive_time_ms = fb.motor[7].last_receive_time_ms = now;
    fb.motor[7].torque = -9.5f;
    TeachClawFrame(&fb, command, 0, 46);
    CHECK(command[7].target.torque_ff == 6.0f && TeachControl_GetStatus(NULL) == TARGET_STATUS_ACTIVE);

    now += 20;
    fb.motor[2].last_receive_time_ms = fb.motor[7].last_receive_time_ms = now;
    fb.motor[7].torque = -10.0f;
    TeachClawFrame(&fb, command, 0, 46);
    CHECK(command[2].target.torque_ff == 0 && command[7].target.torque_ff == 0);
    CHECK(TeachControl_GetStatus(&rejected) == TARGET_STATUS_LIMIT && rejected == 7);
    CHECK(right_claw.phase == CLAW_STOPPED && !right_claw.clamped);
    TeachClawFrame(&fb, command, TEACH_CLAW_DEADBAND_DEG, -TEACH_CLAW_DEADBAND_DEG);
    CHECK(command[2].target.torque_ff == 0 && command[7].target.torque_ff == 0);

    now += 20;
    fb.motor[2].last_receive_time_ms = fb.motor[7].last_receive_time_ms = now;
    fb.motor[7].torque = 10.0f;
    TeachClawFrame(&fb, command, -46, 46);
    CHECK(command[2].target.torque_ff == -8.0f && command[7].target.torque_ff == 0);
    CHECK(TeachControl_GetStatus(&rejected) == TARGET_STATUS_LIMIT && rejected == 7);

    for (unsigned int n = 0; n < 25U; n++) {
        now += 20;
        fb.motor[2].last_receive_time_ms = now;
        TeachClawFrame(&fb, command, -46, 0);
    }
    CHECK(command[2].target.torque_ff == 0 && TeachControl_GetStatus(&rejected) == TARGET_STATUS_EXPIRED);
    CHECK(rejected == 2);
    TeachClawFrame(&fb, command, 0, 0);
    now += 120;
    TeachClawFrame(&fb, command, 46, 0);
    CHECK(command[2].target.torque_ff == 0 && TeachControl_GetStatus(NULL) == TARGET_STATUS_EXPIRED);
    fb.motor[2].last_receive_time_ms = now;
    TeachClawFrame(&fb, command, 46, 0);
    CHECK(command[2].target.torque_ff == 0);
    TeachClawFrame(&fb, command, 0, 0);
    TeachClawFrame(&fb, command, 46, 0);
    CHECK(command[2].target.torque_ff == 8.0f);
    TeachClawFrame(&fb, command, 0, 0);
    CHECK(left_claw.phase == CLAW_IDLE && !left_claw.clamped);
    fb.motor[2].valid = 0;
    TeachClawFrame(&fb, command, 0, 0);
    CHECK(!left_claw.clamped);
}

static void TestPublication(void)
{
    RobotControlStatus_t result;
    CHECK(!MotorControl_GetStatus(NULL));
    CHECK(!MotorControl_GetStatus(&result));
    now = 4000; active_mode = ROBOT_MODE_TEACH; remoter.online = 1;
    Remote_Data_Valid = 1; Zigbee_Last_Update_Time = now;
    PublishControlStatus();
    CHECK(MotorControl_GetStatus(&result));
    CHECK(result.mode == ROBOT_MODE_TEACH && result.remote_online && result.teach_online && result.teach_seen);
    CHECK(result.target_status == TARGET_STATUS_EXPIRED && result.target_rejected_motor == UINT8_MAX);
    CHECK(result.publish_time_ms == now);
    MotorFeedback_t fb = {0};
    TeachControl_Reset();
    fb.motor[2] = (MotorFeedbackItem_t){.valid = 1, .error_code = 1, .last_receive_time_ms = now};
    incoming_target = (TeachTarget_t){.receive_time_ms = now};
    incoming_target.input_deg[2] = 46; incoming_target.input_deg[5] = 121; incoming_ready = true;
    TeachControl_Update(&fb, motor_commands);
    left_state.status = SCREW_STATUS_TORQUE_LOCK;
    right_state.status = SCREW_STATUS_FEEDBACK_OLD;
    remoter.online = 0;
    PublishControlStatus();
    CHECK(MotorControl_GetStatus(&result));
    CHECK(result.target_status == TARGET_STATUS_LIMIT);
    CHECK(result.target_rejected_motor == 6 && !result.remote_online);
    CHECK(result.screw[0] == SCREW_STATUS_TORQUE_LOCK);
    CHECK(result.screw[1] == SCREW_STATUS_FEEDBACK_OLD);
    CHECK(result.claw_clamped_mask == 0);
    active_mode = ROBOT_MODE_RL; PublishControlStatus();
    CHECK(MotorControl_GetStatus(&result) && result.screw[0] == ScrewControl_GetRLStatus(0) && result.target_status == TARGET_STATUS_WAIT);
    CHECK(result.claw_clamped_mask == 1);
    CHECK(result.claw_states == (CLAW_FEEDBACK_CLOSED | (CLAW_FEEDBACK_OPEN << 3)));
    CHECK(result.control_epoch == 7 && result.rl.session_id == 77 && result.rl.generated_time_ms == 1234);
    CHECK(result.rl.received_sequence == 65535 && result.rl.applied_sequence == 65534 && result.rl.have_applied == 1);
    atomic_store(&status_version, 1U);
    CHECK(!MotorControl_GetStatus(&result));
    atomic_store(&status_version, UINT32_MAX - 1U);
    PublishControlStatus();
    CHECK(atomic_load(&status_version) == 0U && MotorControl_GetStatus(&result));
}

static void TestPartialDrawing(void)
{
    const unsigned int row = LCD_STATUS_MOTOR_FIRST_ROW;
    memset(row_valid, 0, sizeof(row_valid)); draw_calls = 0;
    memset(page.text[row], ' ', LCD_STATUS_COLUMNS); page.text[row][LCD_STATUS_COLUMNS] = 0; page.color[row] = LCD_WHITE;
    memcpy(page.text[row], "L1", 2);
    CHECK(DrawChangedRow(row) && draw_calls == 1 && strlen(draw_text) == LCD_STATUS_COLUMNS);
    CHECK(DrawChangedRow(row) && draw_calls == 1);
    page.text[row][10] = '9';
    CHECK(DrawChangedRow(row) && draw_calls == 2 && draw_x == 80 && draw_y == 68 && strcmp(draw_text, "9") == 0);
    page.text[row][10] = ' '; draw_fails = true;
    CHECK(!DrawChangedRow(row) && displayed.text[row][10] == '9');
    draw_fails = false;
    CHECK(DrawChangedRow(row) && strcmp(draw_text, " ") == 0);
    page.color[row] = LCD_YELLOW;
    CHECK(DrawChangedRow(row) && draw_x == 0 && strlen(draw_text) == LCD_STATUS_COLUMNS);
}

static void TestHostIndicator(void)
{
    active_mode = ROBOT_MODE_IDLE;
    remoter.online = 0;
    PublishControlStatus();
    CHECK(RefreshPage() && strstr(displayed.text[0], "MODE:HOME RC:OFF HOST:OFF") != NULL);
    mock_host_online = true;
    CHECK(RefreshPage() && strstr(displayed.text[0], "MODE:HOME RC:OFF HOST:OK") != NULL);
    CHECK(lcd_display_debug.rows_redrawn == 1U);
    mock_host_online = false;
    CHECK(RefreshPage() && strstr(displayed.text[0], "MODE:HOME RC:OFF HOST:OFF") != NULL);
}

int TestMain(void)
{
    TestView(); TestDriver(); TestScrew(); TestTeachClaws(); TestTeach(); TestPublication(); TestPartialDrawing();
    TestHostIndicator();
    preview_rows = LCD_STATUS_ROWS;
    preview_width = LCD_WIDTH;
    preview_height = LCD_HEIGHT;
    preview_divider_x = LCD_STATUS_DIVIDER_X;
    preview_divider_y = LCD_STATUS_DIVIDER_Y;
    preview_divider_width = LCD_STATUS_DIVIDER_WIDTH;
    preview_columns = LCD_STATUS_COLUMNS;
    preview_color_offset = offsetof(LCDStatusPage_t, color);
    preview_size = sizeof(LCDStatusPage_t);
    for (unsigned int i = 0; i < LCD_STATUS_ROWS; i++) preview_row_y[i] = LCDStatus_RowY(i);
    return (int)test_failures;
}
