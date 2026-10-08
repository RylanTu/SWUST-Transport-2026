# Heading sample timing

Translation control runs at 25 ms per tick (40 Hz).
NAV_HEADING_CONTROL_PERIOD_MS can be set to 50 to restore 20 Hz. KP=4.0, KD=7.5,
output limit and all route speeds/distances remain unchanged. Stationary-turn
PID parameters, cadence and derivative formula remain independent.

Each complete IMU angle frame now publishes yaw, receive time and sequence
as one snapshot. Reception uses the existing TIM2 counter with 1 ms resolution;
the old 20 ms motion clock is unchanged. Pending timer overflows are accounted
for, and timer overflow publication is atomic.

Translation updates only for a new frame. D uses error change * 50 / elapsed_ms,
so the existing KD retains its strength at the reference 50 ms interval.
Filter alpha follows the actual interval and preserves alpha=0.25 at 50 ms.
Each translation segment clears derivative state and starts from its current
sample. A duplicate timestamp cannot produce a derivative spike. Intervals
over 250 ms reset D; stale frames still follow the existing motion error path.

Freshness is measured from reception, including on the first movement tick;
reading an old frame does not extend its lifetime. The requested IMU output rate is 100 Hz (NAV_IMU_OUTPUT_RATE_HZ; 50 is also
supported). At boot the sensor link is upgraded to 115200 if needed and
checked before increasing traffic. Output contains acceleration, angular
velocity, angle and magnetic field. Rate setup does not save sensor flash;
failed baud/link/content setup leaves the existing rate. The actual achieved
frame rate must still be measured on the vehicle before physical tuning.
Ordinary turn output cap is 170 (was 145), half-turn cap is 115 (was 95),
and turn acceleration is 170 (was 150). Final trim speed and P/D are unchanged. Desktop tests cannot establish wheel slip or mechanical PID
response. Rebuild and flash STM32; no Jetson deployment is required.

The timer reload, elapsed route time, ramp integration, path displacement,
position preview and wheel pulse/speed conversion all use the selected period.
The D gain reference remains 50 ms, so increasing the control frequency does
not double its strength. Stationary turns use a separate fixed 50 ms tick.
Position-mode feedback polling now covers all four wheels every 100 ms.
Both 25 ms and 50 ms are tested for equal endpoint travel and command speed.
