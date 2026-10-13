#ifndef START_HEADING_PREPARE_H
#define START_HEADING_PREPARE_H
/* Establish road yaw after route calculation, before accepting start. No gyro-bias calibration,
 * flash save or motion is performed. Wait for the route-confirm touch disturbance to settle before defining road yaw. */
static const char *start_heading_failure="IMU ZERO FAILED";
static uint8_t start_heading_prepare(void)
{
    uint32_t begin=pwm_sample_millis(),seq=0,previous=0,stamp=0,stable_since=begin;
    float yaw=0,last=0;
    car_move(0,0,0);
    hmi_show_stats(&match_stats,"IMU SETTLING");
    while(pwm_sample_millis()-begin<4000U) {
        imu_yaw_sample(&yaw,&seq,&stamp);
        if(seq && seq!=previous && pwm_sample_millis()-stamp<100U && isfinite(yaw)) {
            float delta=yaw-last;
            if(delta>180) delta-=360;
            if(delta< -180) delta+=360;
            if(!previous || fabsf(delta)>0.10f) {
                stable_since=pwm_sample_millis();last=yaw;
            }
            previous=seq;
            if(pwm_sample_millis()-stable_since>=400U) break;
        } else if(pwm_sample_millis()-stamp>=100U) stable_since=pwm_sample_millis();
        delay_ms1(10);
    }
    if(pwm_sample_millis()-begin>=4000U) {
        start_heading_failure=(!seq || pwm_sample_millis()-stamp>=100U) ?
            "IMU DATA STALE":"IMU NOT STILL";
        return 0;
    }
    if(WHT101_ANGLEZCali()!=WIT_HAL_OK) {
        start_heading_failure="IMU ZERO CMD ERR";
        return 0;
    }
    begin=stable_since=pwm_sample_millis();previous=seq;
    hmi_show_stats(&match_stats,"IMU ZERO CHECK");
    while(pwm_sample_millis()-begin<2000U) {
        imu_yaw_sample(&yaw,&seq,&stamp);
        if(seq!=previous && pwm_sample_millis()-stamp<100U && isfinite(yaw)) {
            previous=seq;
            if(fabsf(yaw)>0.5f) stable_since=pwm_sample_millis();
            else if(pwm_sample_millis()-stable_since>=300U) return 1;
        } else if(pwm_sample_millis()-stamp>=100U) stable_since=pwm_sample_millis();
        delay_ms1(10);
    }
    start_heading_failure=(pwm_sample_millis()-stamp>=100U) ?
        "IMU DATA STALE":"IMU ZERO CHECK ERR";
    return 0;
}
#endif
