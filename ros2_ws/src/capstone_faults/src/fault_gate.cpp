#include "capstone_faults/fault_gate.hpp"

#include <stdexcept>

namespace capstone_faults {

CmdMode parse_cmd_mode(const std::string &name) {
  if (name == "forward") {
    return CmdMode::FORWARD;
  }
  if (name == "drop") {
    return CmdMode::DROP;
  }
  if (name == "replay") {
    return CmdMode::REPLAY;
  }

  throw std::invalid_argument(
      "Invalid command mode '" + name +
      "'. Valid modes: forward, drop, replay");
}

std::string to_string(CmdMode mode) {
  switch (mode) {
    case CmdMode::FORWARD:
      return "forward";
    case CmdMode::DROP:
      return "drop";
    case CmdMode::REPLAY:
      return "replay";
  }

  throw std::invalid_argument("Invalid CmdMode value");
}

void FaultGate::set_scan_dropout(bool on) {
  scan_dropout_ = on;
}

void FaultGate::set_cmd_mode(CmdMode mode) {
  // Validate enum values, including values created through an explicit cast.
  (void)to_string(mode);
  cmd_mode_ = mode;
}

bool FaultGate::on_scan() {
  if (scan_dropout_) {
    ++dropped_scans_;
    return false;
  }

  return true;
}

CmdAction FaultGate::on_cmd() {
  if (cmd_mode_ == CmdMode::FORWARD) {
    has_forwarded_ = true;
    return CmdAction::FORWARD_INCOMING;
  }

  ++dropped_cmds_;
  return CmdAction::NONE;
}

CmdAction FaultGate::on_tick() {
  if (cmd_mode_ == CmdMode::REPLAY && has_forwarded_) {
    ++replayed_cmds_;
    return CmdAction::REPLAY_FROZEN;
  }

  return CmdAction::NONE;
}

void FaultGate::reset() {
  *this = FaultGate{};
}

}  // namespace capstone_faults
