/* Station line, coarse and fine positioning retries.
 * Included once by main.c; shared state stays in that translation unit. */
static uint8_t align_station_once(uint8_t coarse_command, uint8_t fine_command)
{
	float coarse_x, coarse_y, coarse_move_x, coarse_move_y;
	float fine_x, fine_y, fine_move_x, fine_move_y;
	float gain_x, gain_y;
	float retry_total_x = 0.0f, retry_total_y = 0.0f;
	uint8_t fine_retry = 0, fine_confirmed = 0,coarse_ready=0;
	if (!station_heading_ready()) return 0;
	if (!station_align_line(coarse_command,&coarse_ready)) return 0;
	/* The Jetson validates two consecutive ring centres per response. */
	if (!coarse_ready && !wait_serial_message(coarse_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
	if (Serial_RxPacket[8] == '4') { hmi_show_vision_state("COARSE FAIL"); return 0; }
	hmi_show_vision_point("C");
	transfer_position_sehuan(0x01, 0x02);
	coarse_x = direct_x; coarse_y = direct_y;
	coarse_move_x = station_one_pass_command(coarse_x,
	    STATION_INITIAL_MOTION_GAIN, STATION_COARSE_TOLERANCE_MM,
	    STATION_COARSE_STEP_MM);
	coarse_move_y = station_one_pass_command(coarse_y,
	    STATION_INITIAL_MOTION_GAIN, STATION_COARSE_TOLERANCE_MM,
	    STATION_COARSE_STEP_MM);
	if (!nav_camera_adjust(coarse_move_x, coarse_move_y, 60)) return 0;

	if (!wait_serial_message(fine_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
	if (Serial_RxPacket[8] == '4') { hmi_show_vision_state("FINE FAIL"); return 0; }
	hmi_show_vision_point("F");
	transfer_position_sehuan(0x02, 0x02);
	fine_x = station_fine_x_mm(x_origin);
	fine_y = station_fine_y_mm(y_origin);
	gain_x = station_one_pass_gain(coarse_x, fine_x, coarse_move_x);
	gain_y = station_one_pass_gain(coarse_y, fine_y, coarse_move_y);
	if (gain_x == 0.0f || gain_y == 0.0f)
	{ hmi_show_vision_state("COARSE DIVERGE"); return 0; }
	fine_move_x = station_one_pass_command(fine_x, gain_x,
	    STATION_FINE_TOLERANCE_MM, STATION_FINE_STEP_MM);
	fine_move_y = station_one_pass_command(fine_y, gain_y,
	    STATION_FINE_TOLERANCE_MM, STATION_FINE_STEP_MM);
	if (!nav_camera_adjust(fine_move_x, fine_move_y, 40)) return 0;
	while (1)
	{
		if (!wait_serial_message(fine_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
		if (Serial_RxPacket[8] == '4')
		{ hmi_show_vision_state("FINE CHECK FAIL"); return 0; }
		hmi_show_vision_point("F");
		transfer_position_sehuan(0x02, 0x02);
		fine_x = station_fine_x_mm(x_origin);
		fine_y = station_fine_y_mm(y_origin);
		if (fabsf(fine_x) <= STATION_FINE_TOLERANCE_MM &&
		    fabsf(fine_y) <= STATION_FINE_TOLERANCE_MM)
		{
			if (++fine_confirmed >= 2) return station_heading_ready();
			continue;
		}
		fine_confirmed = 0;
		if (fine_retry >= STATION_FINE_RETRY_MAX)
		{ hmi_show_vision_state("FINE LIMIT"); return 0; }
		fine_move_x = station_one_pass_command(fine_x, gain_x,
		    STATION_FINE_TOLERANCE_MM, STATION_FINE_RETRY_STEP_MM);
		fine_move_y = station_one_pass_command(fine_y, gain_y,
		    STATION_FINE_TOLERANCE_MM, STATION_FINE_RETRY_STEP_MM);
		fine_move_x = retry_total_x >= STATION_FINE_RETRY_TOTAL_MM ? 0.0f :
		    station_step(fine_move_x, STATION_FINE_RETRY_TOTAL_MM - retry_total_x);
		fine_move_y = retry_total_y >= STATION_FINE_RETRY_TOTAL_MM ? 0.0f :
		    station_step(fine_move_y, STATION_FINE_RETRY_TOTAL_MM - retry_total_y);
		if (fine_move_x == 0.0f && fine_move_y == 0.0f)
		{ hmi_show_vision_state("FINE LIMIT"); return 0; }
		retry_total_x += fabsf(fine_move_x);
		retry_total_y += fabsf(fine_move_y);
		if (!nav_camera_adjust(fine_move_x, fine_move_y, 40)) return 0;
		++fine_retry;
	}
}

/* ALIGN_STATION_RETRY_BEGIN */
static uint8_t align_station(uint8_t coarse_command, uint8_t fine_command)
{
    uint8_t attempt;
    /* One initial round plus one complete retry. Each round reacquires the
     * ring line, coarse centre and fine centre at the car's current pose.
     * Do not restore the old pose or reuse the preceding round's gain. */
    for(attempt=0;attempt<2;++attempt) {
        if(attempt) hmi_show_vision_state("ALIGN RETRY");
        if(align_station_once(coarse_command,fine_command)) return 1;
    }
    /* User-selected continuation: this is a skipped alignment, not proof
     * of alignment success. Caller proceeds with its configured grab/place. */
    hmi_show_vision_state("ALIGN SKIP GO");
    return 1;
}
/* ALIGN_STATION_RETRY_END */
