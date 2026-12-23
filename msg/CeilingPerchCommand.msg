# Ceiling perch command
#
# Asks the ceiling_perch module to fly a perch or to let go, as its shell
# commands do. Sent by an offboard source that flies the vehicle (the AE3
# bridge), to perch from its hover and to have the vehicle back afterwards.

uint64 timestamp # [us] Time since system start

uint8 command # [@enum COMMAND] What to do
uint8 COMMAND_PERCH = 1 # Fly a perch from where the vehicle is
uint8 COMMAND_RELEASE = 2 # Let go of the ceiling; before contact, stop the climb

bool hand_back # With COMMAND_PERCH: the sender flies the vehicle in offboard mode now, and takes it back after the catch by sending its setpoints again
