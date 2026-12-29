/* Appended to the extracted V4 control functions by test_control.py. */
static void ready_to_fill(void)
{
    state = NEED_MIN;
    fillTimeMs = riseMs = 0;
    paused = badCount = goodCount = lowCount = upCount = 0;
    Reset_PID();
    sensorStatus = DIST_OK;
    adcOK = 1;
    adcValue = ADC_STOP;
    distance = DIST_AT_3_CM;
    waterLevel = 3.0f;
    setpoint = 7.0f;
    for (int i = 0; i < 6; ++i) Control(SAMPLE_MS);
    assert(state == PID_READY && pwmApplied == 0);
    adcValue = ADC_AT_MAX;
    for (int i = 0; i < 4; ++i) Control(SAMPLE_MS);
    assert(state == PID_READY && pwmApplied == 0);
    Control(SAMPLE_MS);
    assert(state == AUTO_FILL && pwmApplied == 85 && timer.CCR2 == 850);
}

int main(void)
{
    assert(TinggiTerkalibrasi(EMPTY_DISTANCE_CM) == 0.0f);
    assert(TinggiTerkalibrasi(DIST_AT_3_CM) == 3.0f);
    assert(TinggiTerkalibrasi(DIST_AT_5_CM) == 5.0f);
    assert(TinggiTerkalibrasi(DIST_AT_7_CM) == 7.0f);
    Filtered_Level(DIST_AT_3_CM);
    assert(Filtered_Level(DIST_AT_7_CM) == 3.0f);
    assert(Filtered_Level(DIST_AT_3_CM) == 3.0f);
    puts("PASS calibration and median filter");

    ready_to_fill();
    waterLevel = 7.0f;
    distance = DIST_AT_7_CM;
    Control(SAMPLE_MS);
    assert(pwmApplied == 0 && timer.CCR2 == 0 && pidOutput == 0);
    waterLevel = 6.8f;
    distance = 5.2f;
    Control(SAMPLE_MS);
    assert(pwmApplied == 0);
    waterLevel = 6.5f;
    distance = 5.6f;
    Control(SAMPLE_MS);
    assert(pwmApplied >= PWM_MIN_PERCENT);
    adcValue = ADC_STOP;
    Control(SAMPLE_MS);
    assert(state == NEED_MIN && pwmApplied == 0);
    puts("PASS arming, PWM, target stop, restart and manual stop");

    ready_to_fill();
    for (int i = 0; i < 19; ++i) Control(SAMPLE_MS);
    assert(pwmApplied > 0);
    Control(SAMPLE_MS);
    assert(state == LOCK_NO_RISE && pwmApplied == 0);
    Control(SAMPLE_MS);
    assert(state == LOCK_NO_RISE && pwmApplied == 0);
    puts("PASS no-rise lock at 4 seconds");

    ready_to_fill();
    sensorStatus = ECHO_NO_RISE;
    distance = -1.0f;
    Control(SAMPLE_MS);
    assert(paused && pwmApplied == 0);
    Control(SAMPLE_MS);
    Control(SAMPLE_MS);
    assert(state == LOCK_SENSOR && pwmApplied == 0);
    puts("PASS sensor pause and lock");

    ready_to_fill();
    fillTimeMs = TEST_BUDGET_MS - SAMPLE_MS;
    Control(SAMPLE_MS);
    assert(state == LOCK_TIME && pwmApplied == 0);
    puts("PASS cumulative time limit");

    ready_to_fill();
    Control(2 * SAMPLE_MS + 1);
    assert(state == LOCK_SENSOR && pwmApplied == 0);
    puts("PASS late sample lock");
    return 0;
}
