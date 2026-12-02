// command_parser.cpp - see command_parser.h.

#include "command_parser.h"
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {

Command bad(Command c, const char* why) { c.type = CommandType::BAD; c.error = why; return c; }

// Text -> number, strictly: the WHOLE text must be a plain number. (strtod alone also accepts "12abc", "nan" and "0x1f".)
bool toNumber(const char* text, double& value) {
  if (*text == 0) return false;                             // a C text ends with the character 0
  for (const char* p = text; *p; p++)
    if (!isdigit((unsigned char)*p) && !strchr("+-.eE", *p)) return false;
  char* end;
  value = strtod(text, &end);                               // end = where strtod stopped reading
  return *end == 0 && end != text && isfinite(value);
}

// Only digits, at most 9 of them.
bool toWhole(const char* text, uint32_t& value) {
  size_t n = strlen(text);
  if (n == 0 || n > 9) return false;
  for (const char* p = text; *p; p++) if (!isdigit((unsigned char)*p)) return false;
  value = strtoul(text, nullptr, 10);
  return true;
}

bool coordinate(const char* text, double& value) { return toNumber(text, value) && fabs(value) <= MAX_COORDINATE_MM; }

// Cut a line into words, in place: every space becomes an end-of-text. Returns the number of words (max+1 = too many).
int split(char* line, char* words[], int max) {
  int n = 0;
  for (char* p = strtok(line, " \t"); p; p = strtok(nullptr, " \t")) {
    if (n == max) return max + 1;
    words[n++] = p;
  }
  return n;
}

Command parseText(const char* line) {
  Command c = {};
  c.leg = 1;
  char copy[MAX_LINE + 1];
  strcpy(copy, line);                                       // parseCommand has checked that it fits
  char* w[6];
  int n = split(copy, w, 6);
  if (n == 0) { c.type = CommandType::NOT_MINE; return c; }

  if (!strcmp(w[0], "foot")) {                              // strcmp gives 0 if two texts are the same
    if (n != 5) return bad(c, "use: foot <x> <y> <z> <duration_ms>");
    if (!coordinate(w[1], c.x) || !coordinate(w[2], c.y) || !coordinate(w[3], c.z)) return bad(c, "x, y and z must be numbers from -1000 to 1000");
    if (!toWhole(w[4], c.durationMs)) return bad(c, "duration_ms must be a whole number");
    c.type = CommandType::FOOT;
    return c;
  }
  if (!strcmp(w[0], "ik")) {
    if (n != 4) return bad(c, "use: ik <x> <y> <z>");
    if (!coordinate(w[1], c.x) || !coordinate(w[2], c.y) || !coordinate(w[3], c.z)) return bad(c, "x, y and z must be numbers from -1000 to 1000");
    c.type = CommandType::IK;
    return c;
  }
  if (!strcmp(w[0], "dryrun")) {
    if (n == 1 || (n == 2 && !strcmp(w[1], "on"))) c.type = CommandType::DRYRUN_ON;
    else if (n == 2 && !strcmp(w[1], "off")) c.type = CommandType::DRYRUN_OFF;
    else return bad(c, "use: dryrun, dryrun on or dryrun off");
    return c;
  }
  // Commands without arguments.
  const struct { const char* word; CommandType type; } simple[] = {
    {"fk", CommandType::FK}, {"status", CommandType::STATUS}, {"arm", CommandType::ARM}, {"disarm", CommandType::DISARM},
    {"clear", CommandType::CLEAR}, {"ping", CommandType::PING}, {"help", CommandType::HELP}};
  for (const auto& s : simple)
    if (!strcmp(w[0], s.word)) {
      if (n != 1) return bad(c, "this command has no arguments");
      c.type = s.type;
      return c;
    }
  c.type = CommandType::NOT_MINE;
  return c;
}

// ---- JSON. Only what we need: one flat object with texts and numbers. No nesting, lists, or escapes.

struct Reader {
  const char* p;
  void spaces() { while (*p == ' ' || *p == '\t') p++; }
  bool take(char ch) { spaces(); if (*p != ch) return false; p++; return true; }
  bool text(char* out, int size) {                          // "..."
    if (!take('"')) return false;
    int n = 0;
    while (*p && *p != '"') {
      if (*p == '\\' || n >= size - 1) return false;
      out[n++] = *p++;
    }
    out[n] = 0;
    return take('"');
  }
  bool bare(char* out, int size) {                          // a number: everything up to a space, comma or }
    spaces();
    int n = 0;
    while (*p && !strchr(" \t,}", *p)) {
      if (n >= size - 1) return false;
      out[n++] = *p++;
    }
    out[n] = 0;
    return n > 0;
  }
};

Command parseJson(const char* line) {
  Command c = {};
  c.json = true;
  Reader r = {line};
  const char* const keys[] = {"command", "leg", "x", "y", "z", "duration_ms"};
  enum { K_COMMAND = 1, K_LEG = 2, K_X = 4, K_Y = 8, K_Z = 16, K_DURATION = 32 };
  int seen = 0;                                             // one bit per key that we've had
  char key[16], value[24], name[24] = "";
  if (!r.take('{')) return bad(c, "not a JSON object");
  do {
    if (!r.text(key, sizeof key) || !r.take(':')) return bad(c, "bad JSON");
    int k = -1;
    for (int i = 0; i < 6; i++) if (!strcmp(key, keys[i])) k = i;
    if (k < 0) return bad(c, "unknown key");
    if (seen & (1 << k)) return bad(c, "the same key twice");
    seen |= 1 << k;
    if (k == 0) { if (!r.text(name, sizeof name)) return bad(c, "command must be a text"); continue; }
    if (!r.bare(value, sizeof value)) return bad(c, "bad JSON value");
    uint32_t whole = 0;
    bool fine = k == 1 ? toWhole(value, whole) : k == 2 ? coordinate(value, c.x) : k == 3 ? coordinate(value, c.y)
              : k == 4 ? coordinate(value, c.z) : toWhole(value, c.durationMs);
    if (!fine) return bad(c, "bad number");
    if (k == 1) c.leg = whole > 1000 ? 1000 : (int)whole;
  } while (r.take(','));
  if (!r.take('}')) return bad(c, "bad JSON");
  r.spaces();
  if (*r.p != 0) return bad(c, "text after the JSON object");

  // Each command needs exactly these keys, no more and no fewer.
  // An emergency stop is accepted with ANY valid extra keys: never refuse a stop because of a formality.
  if (!strcmp(name, "stop")) { c.type = CommandType::STOP; return c; }
  const struct { const char* word; CommandType type; int need; } table[] = {
    {"move_foot", CommandType::FOOT, K_COMMAND | K_LEG | K_X | K_Y | K_Z | K_DURATION},
    {"ik", CommandType::IK, K_COMMAND | K_LEG | K_X | K_Y | K_Z},
    {"fk", CommandType::FK, K_COMMAND | K_LEG},
    {"status", CommandType::STATUS, K_COMMAND},
    {"ping", CommandType::PING, K_COMMAND}};
  for (const auto& t : table)
    if (!strcmp(name, t.word)) {
      if (seen != t.need) return bad(c, "missing or extra keys for this command");
      if ((t.need & K_LEG) == 0) c.leg = 1;
      c.type = t.type;
      return c;
    }
  return bad(c, "unknown command");
}
}  // namespace

Command parseCommand(const char* line) {
  while (*line == ' ' || *line == '\t') line++;
  if (strlen(line) > (size_t)MAX_LINE) {
    Command c = {};
    c.json = *line == '{';
    return bad(c, "line too long");
  }
  return *line == '{' ? parseJson(line) : parseText(line);
}

bool manualCommandMalformed(const char* line) {
  if (strlen(line) > (size_t)MAX_LINE) return true;
  char copy[MAX_LINE + 1];
  strcpy(copy, line);
  char* w[6];
  int n = split(copy, w, 6);
  uint32_t ignored;
  if (n == 0) return false;
  if (!strcmp(w[0], "p")) return n != 2 || !toWhole(w[1], ignored);
  if (!strcmp(w[0], "set")) {
    if (n != 4) return true;
    for (int i = 1; i < 4; i++) if (strcmp(w[i], "-") && !toWhole(w[i], ignored)) return true;   // "-" = leave alone
    return false;
  }
  if (!strcmp(w[0], "couple")) {
    if (n != 3) return true;
    for (int i = 1; i < 3; i++) {
      const char* t = w[i];
      if (*t == '-' || *t == '+') t++;                      // a window edge may be negative
      if (!toWhole(t, ignored)) return true;
    }
    return false;
  }
  if (w[0][0] == '+' || w[0][0] == '-') return n != 1 || (w[0][1] != 0 && !toWhole(w[0] + 1, ignored));
  return false;
}
