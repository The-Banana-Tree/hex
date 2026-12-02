// command_parser.h - text in, Command out. It knows nothing about kinematics or motors.
//
// A line is either plain text (you, in the serial monitor):      foot 80 20 -100 2000
// or one flat JSON object (later: the Raspberry Pi):             {"command":"move_foot","leg":1,"x":80,"y":20,"z":-100,"duration_ms":2000}
// Both end up as the same Command, so the rest of the program doesn't care who sent it.
// Anything that isn't exactly right is refused. Nothing is guessed or filled in.

#pragma once
#include <stdint.h>

enum class CommandType { NOT_MINE, BAD, FK, IK, FOOT, STATUS, DRYRUN_ON, DRYRUN_OFF, ARM, DISARM, CLEAR, PING, HELP, STOP };

struct Command {
  CommandType type;
  bool json;                // came as JSON, so answer as JSON
  int leg;
  double x, y, z;           // mm
  uint32_t durationMs;
  const char* error;        // what's wrong, if type is BAD
};

// NOT_MINE = not one of the new commands: let the existing manual commands have it.
Command parseCommand(const char* line);

// The existing manual commands turn rubbish into 0 ("p abc" -> 0 -> clamped to 600 us -> the servo moves!).
// True if a manual command has an argument that isn't a whole number.
bool manualCommandMalformed(const char* line);

const double MAX_COORDINATE_MM = 1000;   // anything bigger is certainly a typing mistake
const int MAX_LINE = 160;                // longest line that's accepted
