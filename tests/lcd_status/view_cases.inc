static bool IsCentered(const char *text)
{
    size_t first = strspn(text, " ");
    size_t last = strlen(text);
    while (last > first && text[last - 1U] == ' ') last--;
    size_t trailing = strlen(text) - last;
    return first <= trailing + 1U && trailing <= first + 1U;
}

static void TestView(void)
{
    LCDStatusPage_t view, unchanged;
    const unsigned int first_motor = LCD_STATUS_MOTOR_FIRST_ROW;
    now = 1000;
    MotorFeedback_t fb = {.publish_time_ms = now};
    RobotControlStatus_t status = {.publish_time_ms = now, .mode = ROBOT_MODE_TEACH,
        .remote_online = 1, .teach_online = 1, .teach_seen = 1,
        .target_status = TARGET_STATUS_ACTIVE, .target_rejected_motor = UINT8_MAX};
    for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) {
        fb.motor[i] = (MotorFeedbackItem_t){.position = 1.5707963f, .torque = -1.5f,
            .last_receive_time_ms = now, .valid = 1, .error_code = 1};
    }
    LCDStatus_BuildPage(NULL, NULL, false, now, NULL);
    LCDStatus_BuildPage(NULL, NULL, false, now, &view);
    CHECK(strstr(view.text[0], "MODE:START RC:-- HOST:OFF") != NULL);
    CHECK(view.color[0] == LCD_YELLOW);
    CHECK(strstr(view.text[first_motor], "WAIT") != NULL && strstr(view.text[first_motor], "--") != NULL);

    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[0], "MODE:TEACH RC:OK HOST:OFF") != NULL && view.color[0] == LCD_CYAN);
    CHECK(strstr(view.text[LCD_STATUS_TABLE_ROW], "MOTOR") != NULL);
    CHECK(strstr(view.text[first_motor], "90.0") != NULL && strstr(view.text[first_motor], "-1.50") != NULL);
    CHECK(strstr(view.text[first_motor], "ON") != NULL && view.color[first_motor] == LCD_WHITE);
    CHECK(strstr(view.text[first_motor + 3U], "L4-S") != NULL && strstr(view.text[first_motor + 8U], "R5-S") != NULL);
    CHECK(LCD_STATUS_ROWS == LCD_STATUS_MOTOR_FIRST_ROW + ROBOT_MOTOR_COUNT);
    for (unsigned int i = 0; i < LCD_STATUS_ROWS; i++) {
        CHECK(strlen(view.text[i]) == LCD_STATUS_COLUMNS && IsCentered(view.text[i]));
        CHECK(LCDStatus_RowY(i) + 16U <= LCD_HEIGHT);
        if (i > 0U) CHECK(LCDStatus_RowY(i) >= LCDStatus_RowY(i - 1U) + 16U);
        CHECK(strstr(view.text[i], "TGT:") == NULL && strstr(view.text[i], "WARN:") == NULL &&
              strstr(view.text[i], "RX:") == NULL && strstr(view.text[i], "SC L:") == NULL);
    }
    CHECK(LCDStatus_RowY(0) == 8U && LCDStatus_RowY(LCD_STATUS_ROWS - 1U) == 252U);
    CHECK(LCDStatus_RowY(LCD_STATUS_ROWS) == LCD_HEIGHT);
    status.mode = (RobotMode_t)3;
    status.remote_online = 0;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[0], "MODE:UNKNOWN RC:OFF HOST:OFF") != NULL &&
          strlen(view.text[0]) == LCD_STATUS_COLUMNS && IsCentered(view.text[0]));
    status.mode = ROBOT_MODE_TEACH;
    status.remote_online = 1;

    /* Simulated values exercise alignment and generate source-derived previews. */
    MotorFeedback_t demo = fb;
    static const float demo_angles[9] = {90.0f, -35.4f, 12.8f, 20.6f, 18.5f, 87.2f, -22.1f, 9.3f, 0.9f};
    static const float demo_torques[9] = {0.62f, 0.18f, 3.20f, 1.12f, -0.43f, 0.51f, 0.14f, -2.40f, 0.08f};
    for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) {
        demo.motor[i].position = demo_angles[i] * (3.1415926f / 180.0f);
        demo.motor[i].torque = demo_torques[i];
    }
    LCDStatus_BuildPage(&demo, &status, true, now, &preview_page);

    status.remote_online = 0;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[0], "RC:OFF HOST:OFF") != NULL && view.color[0] == LCD_RED);
    CHECK(strstr(view.text[first_motor], "ON") != NULL);
    status.remote_online = 1;
    status.publish_time_ms = now - 101U;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[0], "MODE:OLD RC:-- HOST:OFF") != NULL && view.color[0] == LCD_YELLOW);
    status.publish_time_ms = now - 100U;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[0], "RC:OK") != NULL);
    status.publish_time_ms = now;
    status.mode = ROBOT_MODE_IDLE;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[0], "MODE:HOME") != NULL && strstr(view.text[0], "STOP") == NULL);
    status.mode = ROBOT_MODE_RL;
    status.target_status = TARGET_STATUS_WAIT;
    LCDStatus_BuildPage(&fb, &status, true, now, &preview_rl_page);
    CHECK(strstr(preview_rl_page.text[0], "MODE:RL RC:OK HOST:OK") != NULL);
    status.mode = ROBOT_MODE_TEACH;
    status.target_status = TARGET_STATUS_ACTIVE;
    LCDStatus_BuildPage(&fb, &status, false, now, &unchanged);
    /* Removing diagnostics from the page must not convert them into a new
     * aggregate warning or change motor feedback. Control checks remain tested. */
    for (unsigned int target = TARGET_STATUS_WAIT; target <= TARGET_STATUS_INACTIVE; target++) {
        status.target_status = (TargetCheckStatus_t)target;
        status.screw[0] = SCREW_STATUS_STALL_LOCK;
        status.screw[1] = SCREW_STATUS_TORQUE_LOCK;
        LCDStatus_BuildPage(&fb, &status, false, now, &view);
        CHECK(memcmp(&view, &unchanged, sizeof(view)) == 0);
    }

    fb.motor[1].last_receive_time_ms = now - 501U;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 1U], "OLD") != NULL && strstr(view.text[first_motor + 1U], "90.0") == NULL);
    CHECK(view.color[first_motor + 1U] == LCD_YELLOW && view.color[first_motor] == LCD_WHITE);
    preview_old_page = view;
    fb.motor[1].last_receive_time_ms = now - 500U;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 1U], "ON") != NULL);
    fb.publish_time_ms = now - 101U;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) {
        CHECK(strstr(view.text[first_motor + i], "OLD") != NULL &&
              strstr(view.text[first_motor + i], "90.0") == NULL);
    }
    fb.publish_time_ms = now;
    fb.motor[1].last_receive_time_ms = now;
    fb.motor[1].valid = 0;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 1U], "OLD") != NULL);
    fb.motor[1].valid = 1;

    /* Each failed motor keeps its own indication; concurrent faults are visible. */
    fb.motor[0].error_code = 8;
    fb.motor[8].error_code = 0xE;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor], "E08") != NULL && view.color[first_motor] == LCD_RED);
    CHECK(strstr(view.text[first_motor + 8U], "E0E") != NULL && view.color[first_motor + 8U] == LCD_RED);
    fb.motor[0].error_code = fb.motor[8].error_code = 1;
    for (unsigned int code = 8; code <= 0xE; code++) {
        char expected[6];
        (void)snprintf(expected, sizeof(expected), "E%02X", code);
        fb.motor[3].error_code = code;
        LCDStatus_BuildPage(&fb, &status, false, now, &view);
        CHECK(strstr(view.text[first_motor + 3U], expected) != NULL && view.color[first_motor + 3U] == LCD_RED);
    }
    fb.motor[3].error_code = 3;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 3U], "U03") != NULL && view.color[first_motor + 3U] == LCD_YELLOW);
    fb.motor[3].error_code = 0;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 3U], "DIS") != NULL && view.color[first_motor + 3U] == LCD_YELLOW);
    fb.motor[3].error_code = 1;
    fb.motor[2].position = NAN;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 2U], "BAD") != NULL && view.color[first_motor + 2U] == LCD_RED);
    fb.motor[2].position = INFINITY;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 2U], "BAD") != NULL);
    fb.motor[2].position = 1e30f;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 2U], "BAD") != NULL);
    fb.motor[2].position = 0;
    fb.motor[2].torque = -0.00001f;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[first_motor + 2U], "-0.00") == NULL);
    now = 32;
    fb.publish_time_ms = status.publish_time_ms = UINT32_MAX - 7U;
    for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) fb.motor[i].last_receive_time_ms = UINT32_MAX - 15U;
    LCDStatus_BuildPage(&fb, &status, false, now, &view);
    CHECK(strstr(view.text[0], "MODE:TEACH RC:OK HOST:OFF") != NULL);
    for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) CHECK(strstr(view.text[first_motor + i], "ON") != NULL);
}
