# Ceiling perch status
#
# Published by the ceiling_perch module while it flies a perch: phase, the gap
# between the vehicle's top and the ceiling from the upward distance sensor,
# and the collective thrust it commands while hanging on the ceiling.

uint64 timestamp # [us] Time since system start
uint64 timestamp_sample # [us] Time of the upward distance reading the gap comes from

uint8 phase # Perch phase
uint8 PHASE_IDLE = 0 # Not flying a perch
uint8 PHASE_ENGAGE = 1 # Streaming setpoints, waiting for offboard (and arming when started on the ground)
uint8 PHASE_TAKEOFF = 2 # Taking off to PERCH_HOVER_ALT
uint8 PHASE_CLIMB = 3 # Climbing at PERCH_CLIMB_VEL until the gap reads PERCH_CREEP_GAP
uint8 PHASE_CREEP = 4 # Creeping up at PERCH_CREEP_VEL until contact
uint8 PHASE_PERCHED = 5 # On the ceiling, attitude and thrust setpoints
uint8 PHASE_RELEASE = 6 # Thrust below the holding thrust to let go
uint8 PHASE_BRAKE = 7 # Near-hover thrust before position control takes over
uint8 PHASE_CATCH = 8 # Holding PERCH_CATCH_GAP below the ceiling
uint8 PHASE_LAND = 9 # Landing
uint8 PHASE_DONE = 10 # Finished or stopped

float32 gap # [m] [@invalid NaN] Gap between the top of the vehicle and the ceiling, from the upward distance sensor
float32 gap_last_valid # [m] [@invalid NaN] Last valid gap
uint8 sensor_quality # [%] Signal quality of the upward distance sensor (0: invalid)
float32 thrust # [-] [@invalid NaN] Collective thrust setpoint while on attitude setpoints
float32 z_contact # [m] [@invalid NaN] Local position z (NED) when contact was called
float32 battery_remaining # [@range 0,1] [@invalid -1] Remaining battery charge the module acts on
float32 rotor_speed_ratio # [-] [@invalid NaN] Mean ESC rotor speed over the speed measured in the climb
float32 rotor_speed_target # [-] [@invalid NaN] Rotor speed held on the ceiling, as that ratio (NaN: open-loop thrust)
uint16 topups # [-] Thrust top-ups on the ceiling, after the gap began to open
bool topup_active # A thrust top-up is on until the gap closes again
float32 rotor_speed_shortfall # [-] [@invalid NaN] Rotor speed below its reference while perched (speed loop target, or the slow average on fixed thrust); above PERCH_SEAL_DROP the seal leaks
uint16 seal_leaks # [-] Leaks seen from the rotor speed while perched
uint8 probe_state # Lowest holding speed probe
uint8 PROBE_OFF = 0 # Not probing (disabled, or no speed loop)
uint8 PROBE_SETTLING = 1 # Settling on the ceiling before probing
uint8 PROBE_PROBING = 2 # Lowering the held rotor speed
uint8 PROBE_DONE = 3 # Holding the speed found (or the floor)
float32 probe_found # [-] [@invalid NaN] Rotor speed at which the probe's leak began, fraction of the climb's
float32 hover_thrust # [-] [@invalid NaN] Thrust that turns the rotors at the climb's speed in free air, found in the brake; the hover thrust estimator restarts from it

uint8 release_reason # Why the vehicle left the ceiling or stopped climbing
uint8 RELEASE_NONE = 0 # Not released
uint8 RELEASE_TIME = 1 # PERCH_HOLD_T elapsed
uint8 RELEASE_COMMAND = 2 # 'release' or 'abort' command
uint8 RELEASE_BATTERY = 3 # Battery at PERCH_BAT_RES or critical
uint8 RELEASE_DETACHED = 4 # Came off the ceiling unexpectedly while perched
