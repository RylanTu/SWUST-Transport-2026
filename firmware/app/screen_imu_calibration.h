#ifndef SCREEN_IMU_CALIBRATION_H
#define SCREEN_IMU_CALIBRATION_H

/* Called only while parked, before route locking. SDK CALGYROACC calibrates
 * gyro and accelerometer together; StopAccCali also saves sensor parameters.
 * No chassis, slide, lift or gripper motion is commanded here. */
static uint8_t screen_imu_hold;
static uint16_t screen_imu_sequence;
static uint8_t screen_imu_seen;

static uint8_t screen_imu_handle(const HMI_RoutePacket *packet)
{
    if (packet->kind != 6) return 0;
    if (packet->token == 2) {
        screen_imu_hold = 0;
        hmi_set_text("t1", "IMU EXIT");
        return 1;
    }
    if (packet->token == 3) {
        screen_imu_hold = 1;
        car_move(0, 0, 0);
        hmi_set_text("t1", "IMU READY / CONFIRM");
        return 1;
    }
    if (packet->token != 1) return 1;
    if (screen_imu_seen && packet->sequence == screen_imu_sequence) return 1;
    screen_imu_seen = 1;
    screen_imu_sequence = packet->sequence;
    screen_imu_hold = 1;
    car_move(0, 0, 0);
    hmi_set_text("t1", "IMU KEEP STILL 3S");
    Serial_SendString("~D0 IMU KEEP STILL\n");
    delay_ms1(3000);
    if (WitStartAccCali() != WIT_HAL_OK) {
        hmi_set_text("t1", "IMU START ERR");
        Serial_SendString("~D0 IMU START ERR\n");
        return 1;
    }
    hmi_set_text("t1", "IMU CAL 8S");
    delay_ms1(8000);
    if (WitStopAccCali() != WIT_HAL_OK) {
        hmi_set_text("t1", "IMU SAVE ERR");
        Serial_SendString("~D0 IMU SAVE ERR\n");
        return 1;
    }
    delay_ms1(1000);
    hmi_set_text("t1", "IMU SAVED / EXIT");
    Serial_SendString("~D0 IMU SAVED\n");
    return 1;
}
#endif
