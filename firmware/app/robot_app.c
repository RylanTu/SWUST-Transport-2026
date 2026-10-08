#include "robot_internal.h"

RouteConfig route_config = {1, 0, 0};
TaskPlan task_plan;
MatchStats match_stats;
Station current_station = ST_START;
uint8_t vision_online = 0;
uint8_t qr_request_inflight = 0;
uint8_t task_plan_ready = 0;
uint8_t nav_departed_early = 0;
uint8_t tray_clearance_pending = 0;
uint8_t raw_prefetched_batch = 0xff;
uint8_t raw_visit_count = 0;
uint8_t temp_visit_count = 0;
uint8_t station_prefetched_command = 0;
uint8_t station_heading_corrections = 0;
uint8_t station_prefetched_corrections = 0;

#if NAV_DISTANCE_TEST_MODE
#include "nav_distance_test.h"
#endif

void robot_run(void)
{
    robot_init_2026();
    memset(&task_plan, 0, sizeof(task_plan));
    memset(&match_stats, 0, sizeof(match_stats));

#if NAV_DISTANCE_TEST_MODE
    nav_distance_test_run(); /* Screen start only; no vision or arm workflow. */
#endif

#if PLACEMENT_CALIBRATION_MODE
    /* Dedicated calibration images enter the G-protocol loop immediately.
     * Do not wait for route configuration, launch, QR scan or a raw-area stop. */
    placement_calibration_run();
#endif

    if (
#if AUTO_START_ZONE2_WHEN_VISION_READY
        wait_vision_and_start_zone2(&route_config)
#else
        wait_route_config(&route_config, 1)
#endif
        == 0)
    {
        safe_stop(&match_stats, "CONFIG ERR");
    }
    if (
#if AUTO_START_ZONE2_WHEN_VISION_READY
        !vision_online
#else
        !vision_query(3000U)
#endif
        )
    {
        safe_stop(&match_stats, "VISION OFFLINE");
    }

    mypid.integral = 0;
    WHT101_ANGLEZCali();
    delay_ms1(1000); /* 独立等待IMU零偏写入和首批新角度数据，不能依赖转向动作耗时。 */

    if (!navigate_start_to_qr(&route_config))
    {
        /* A reversal or an ineligible corner keeps the QR waypoint stop. */
        Serial_ClearRxPacket();
        Serial_SendByte('1');
        qr_request_inflight = 1;
        hmi_show_stats(&match_stats, "QR SCANNING");
        navigate_qr_to_raw(&route_config);
    }
    if(!task_plan_ready) {
        hmi_show_vision_state("QR SEARCH");
        if (wait_serial_message('1', SERIAL_MSG_TASK, QR_TIMEOUT_MS) == 0)
            safe_stop(&match_stats, "QR TIMEOUT");
        if (parse_task_plan(&task_plan) == 0)
            safe_stop(&match_stats, "TASK INVALID");
        task_plan_ready=1;
    }
    hmi_show_vision_state("QR OK");
    hmi_show_task(&task_plan);
    raw_request_first(0); /* Preserve a position reply already being prefetched. */
    raw_prefetch_first(0);
    if (collect_batch(0, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "RAW B1 ERR");
    }
    navigate_raw_to_rough(&route_config);
    if (process_rough(0, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "ROUGH B1 ERR");
    }
    navigate_rough_to_temp(&route_config);
    if (place_first_batch(&task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "TEMP B1 ERR");
    }

    navigate_temp_to_raw(&route_config);
    if (collect_batch(1, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "RAW B2 ERR");
    }
    navigate_raw_to_rough(&route_config);
    if (process_rough(1, &task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "ROUGH B2 ERR");
    }
    navigate_rough_to_temp(&route_config);
    if (stack_second_batch(&task_plan, &match_stats) == 0)
    {
        safe_stop(&match_stats, "STACK ERR");
    }

    navigate_temp_to_start(&route_config);
    hmi_command("click b36,1"); /* Show the end-of-run task and counters. */
    safe_stop(&match_stats, "FINISHED");

    return;
}