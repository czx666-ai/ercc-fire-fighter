/* Headings use the field map: north is zero, increasing counterclockwise.
 * Stop distances are measured from the probe faces, as in nb3fire.
 * Travel estimates use the v11 route geometry and the current stop distances.
 * Aim headings are initial estimates from the field map. */
static const __code struct route_step route[] = {
    {WEST,  FRONT,      135,  94, 0,    0, 0,   0, TURN_BOOST_OFF}, /* 1: S2 departure */
    {SOUTH, FRONT,      225,  75, 6, -150, 0,  25, TURN_BOOST_RIGHT}, /* 2: fire 6 checkpoint */
    {SOUTH, FRONT,      175,   5, 0,    0, 0,   0, TURN_BOOST_OFF}, /* 2: advance 5 cm after returning from fire */
    {WEST,  FRONT,      210,  76, 5,  133, WALL_ASSIST_LEFT,  20, TURN_BOOST_RIGHT}, /* 3: check fire 5 at the 21 cm endpoint */
    {NORTH, FRONT,      155,  72, 0,    0, 0,   0, TURN_BOOST_RIGHT}, /* 4 */
    {EAST,  FRONT,      235,  20, 4,  -55, 0,  15, TURN_BOOST_RIGHT}, /* 5 */
    {SOUTH, FRONT,      150,  80, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 6 */
    {EAST,  FRONT,      130,  52, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 7 */
    {NORTH, REAR,       542,  39, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 8 */
    {EAST,  REAR_DELTA, 400,  40, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 9: rear grows 40 cm */
    {SOUTH, FRONT,      185,  36, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 10 */
    {EAST,  FRONT,      275,  56, 7, -137, WALL_ASSIST_OFF, -20, TURN_LEGACY}, /* 11: check fire 5 cm before endpoint */
    {EAST,  FRONT,      225,   5, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 11: finish after the check */
    {NORTH, FRONT,      185,  30, 8,  -40, WALL_ASSIST_OFF, -15, TURN_LEGACY}, /* 12: check fire at the endpoint */
    {WEST,  FRONT,      145, 115, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 13 */
    {NORTH, REAR,       901,  40, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}, /* 14: strictly above 90 cm */
    {EAST,  FRONT,      445,  93, 0,    0, WALL_ASSIST_OFF,   0, TURN_LEGACY}  /* 15: return to S2 */
};
