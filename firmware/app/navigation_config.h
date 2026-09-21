#ifndef NAVIGATION_CONFIG_H
#define NAVIGATION_CONFIG_H
/* Exportable map geometry in world mm. Small node trims are reversed before
 * departing; graph connectivity and obstacle-mask numbering stay unchanged. */
#define NAV_GRID_X0 275
#define NAV_GRID_X1 1200
#define NAV_GRID_X2 2125
#define NAV_GRID_Y0 275
#define NAV_GRID_Y1 1200
#define NAV_GRID_Y2 2125
#define NAV_POINT_INITIALIZER { \
 {NAV_GRID_X0,NAV_GRID_Y0},{NAV_GRID_X1,NAV_GRID_Y0},{NAV_GRID_X2,NAV_GRID_Y0}, \
 {NAV_GRID_X0,NAV_GRID_Y1},{NAV_GRID_X1,NAV_GRID_Y1},{NAV_GRID_X2,NAV_GRID_Y1}, \
 {NAV_GRID_X0,NAV_GRID_Y2},{NAV_GRID_X1,NAV_GRID_Y2},{NAV_GRID_X2,NAV_GRID_Y2} }
#define NAV_TRIM_INITIALIZER {{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}}
#define NAV_STATION_YAW_INITIALIZER {0,0,90,-90,-180}
#define NAV_DOCK_INITIALIZER {0,0,0,0,0}
#define NAV_START_INITIALIZER {{2250,150},{2250,2250}}
#define NAV_WORLD_X_SIGN (-1.0f)
#define NAV_WORLD_Y_SIGN (1.0f)
#define NAV_ROUTE_SPEED 80
#define NAV_TRIM_SPEED 25
#endif
