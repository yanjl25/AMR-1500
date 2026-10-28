#include "../../config/host_command_gate.h"
_Static_assert(AMR_HOST_COMMAND_CALLBACK_ENABLED==EXPECTED_GATE,
               "Chassis callback isolation does not match the selected profile");
int main(void){return 0;}
