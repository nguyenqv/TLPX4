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
uint8 PHASE_TAKEOFF = 2 # Taking off to PERCH_HOVER_ALT (lower under a low ceiling), then waiting for the vertical speed check
uint8 PHASE_CLIMB = 3 # Climbing at PERCH_CLIMB_VEL until the gap reads PERCH_CREEP_GAP
uint8 PHASE_CREEP = 4 # Creeping up at PERCH_CREEP_VEL until contact
uint8 PHASE_PERCHED = 5 # On the ceiling, attitude and thrust setpoints
uint8 PHASE_RELEASE = 6 # Thrust below the holding thrust, stepping down until the vehicle lets go
uint8 PHASE_BRAKE = 7 # Arresting the fall on attitude setpoints before position control takes over
uint8 PHASE_CATCH = 8 # Holding PERCH_CATCH_GAP below the ceiling
uint8 PHASE_LAND = 9 # Landing
uint8 PHASE_DONE = 10 # Finished or stopped

bool sealed # On the ceiling with evidence of it: the gap read closed, the rotors unloaded, or held up on less than hover thrust. EKF2 fuses zero horizontal velocity on this
bool attached # On the ceiling, about to be (the last of the creep, or not climbing on a high thrust), or not yet seen clear of it after a release, when the catch has read the ceiling above the vehicle again. No other flight mode can let go
bool hand_back # The catch is over, and the vehicle is held for the offboard source that asked for this perch to take back; it lands if the source does not

float32 gap # [m] [@invalid NaN] Gap between the top of the vehicle and the ceiling, from the upward distance sensor
float32 gap_last_valid # [m] [@invalid NaN] Last valid gap
uint8 sensor_quality # [%] Signal quality of the upward distance sensor (0: invalid)
uint8 sensor_state # Upward distance sensor
uint8 SENSOR_SILENT = 0 # No message for 0.3 s
uint8 SENSOR_NO_TARGET = 1 # Messages without a valid reading (out of range)
uint8 SENSOR_VALID = 2 # A valid gap
float32 thrust # [-] [@invalid NaN] Collective thrust setpoint while on attitude setpoints
float32 hover_thrust_ref # [-] [@invalid NaN] Hover thrust the perch's thrusts are fractions of: the climb's, else the hover thrust estimator's
float32 z_contact # [m] [@invalid NaN] Local position z (NED) when contact was called
float32 battery_remaining # [@range 0,1] [@invalid -1] Remaining battery charge the module acts on
float32 rotor_speed_ratio # [-] [@invalid NaN] Rotor speed (the ESCs' median) over the speed measured in the climb
uint8 rotor_speed_escs # ESCs the rotor speed is taken from, one bit each (0: no speed)
float32 rotor_speed_scale # [-] What the ESCs' median is multiplied by to make up for an ESC that left or rejoined it (1: nothing)
float32 rotor_speed_target # [-] [@invalid NaN] Rotor speed held on the ceiling, as that ratio (NaN: open-loop thrust)
uint16 topups # [-] Thrust top-ups on the ceiling, after the gap began to open
bool topup_active # A thrust top-up is on until the gap closes again
float32 rotor_speed_shortfall # [-] [@invalid NaN] Rotor speed below the speed held while perched (on a fixed thrust or the thrust floor, below what they have turned at for their thrust); above PERCH_SEAL_DROP the seal leaks
uint16 seal_leaks # [-] Leaks seen from the rotor speed while perched
uint8 probe_state # Lowest holding speed probe
uint8 PROBE_OFF = 0 # Not probing (disabled, or no speed loop)
uint8 PROBE_SETTLING = 1 # Settling on the ceiling before probing
uint8 PROBE_PROBING = 2 # Lowering the held rotor speed
uint8 PROBE_DONE = 3 # Holding the speed found (or the floor)
float32 probe_found # [-] [@invalid NaN] Rotor speed at which the probe's leak began, fraction of the climb's
float32 hover_thrust # [-] [@invalid NaN] Hover thrust measured in the brake, clear of the ceiling; the hover thrust estimator restarts from it
float32 vertical_speed_bias # [m/s] [@invalid NaN] Climb speed estimate less a distance sensor's: the upward sensor's in the climb and creep, the downward one's otherwise. Perched: what the estimate reads at rest, as a climb
uint8 release_attempts # [-] Releases begun on this perch (more than one: a release did not let go)

uint8 release_reason # Why the vehicle left the ceiling or stopped climbing
uint8 RELEASE_NONE = 0 # Not released
uint8 RELEASE_TIME = 1 # PERCH_HOLD_T elapsed
uint8 RELEASE_COMMAND = 2 # 'release' or 'abort' command
uint8 RELEASE_BATTERY = 3 # Battery at PERCH_BAT_RES or critical
uint8 RELEASE_DETACHED = 4 # Came off the ceiling unexpectedly while perched
uint8 RELEASE_TAKEOVER = 5 # The pilot moved the sticks
uint8 RELEASE_MANUAL_CONTROL_LOST = 6 # Manual control lost
uint8 RELEASE_SENSOR = 7 # The upward distance sensor went silent on the way up
uint8 RELEASE_STALL = 8 # Held by something the upward sensor did not see: no climb on a high thrust, or no descent in the catch
uint8 RELEASE_SPEED_CHECK = 9 # The vertical speed estimate disagreed with a distance sensor
uint8 RELEASE_NO_CEILING = 10 # No ceiling found, or no contact, in time
uint8 RELEASE_STOP = 11 # The module was stopped
uint8 RELEASE_MODE_CHANGE = 12 # Another flight mode was asked for on the ceiling
uint8 RELEASE_FAILSAFE = 13 # A failsafe waited for the vehicle to be off the ceiling
