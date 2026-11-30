#pragma once

// Decision logic of the fault injector without ROS, so that it is tested deterministically. The injector
// node sits between the real topics and the safety monitor (README of the package): it relays the scan and
// the raw command, and this class decides what is relayed. Two of the five faults of the suite need it:
// sensor dropout and stale command. The other three (broken model, process exit, frozen clock) are applied
// from outside by tools/run_faults.py.

#include <cstdint>
#include <string>

namespace capstone_faults {

// What happens to the commands of the controller.
//   FORWARD: relayed as they come (nominal).
//   DROP:    nothing is relayed: the controller "stops publishing".
//   REPLAY:  the last relayed command is published again on every tick of the node with its OLD stamp:
//            the controller seems alive but the stamp does not advance.
enum class CmdMode { FORWARD, DROP, REPLAY };

// "forward", "drop" or "replay"; throws std::invalid_argument for anything else.
CmdMode parse_cmd_mode(const std::string &name);
std::string to_string(CmdMode mode);

// What the node does with a command or on a tick.
enum class CmdAction {
  NONE,
  FORWARD_INCOMING,  // publish the command that has just arrived (and remember it)
  REPLAY_FROZEN,     // publish the remembered command again, unchanged
};

class FaultGate {
 public:
  void set_scan_dropout(bool on);
  void set_cmd_mode(CmdMode mode);
  bool scan_dropout() const { return scan_dropout_; }
  CmdMode cmd_mode() const { return cmd_mode_; }

  // Every incoming scan: true = relay it. The scan fault is independent of the command mode.
  bool on_scan();

  // Every incoming command. FORWARD -> FORWARD_INCOMING; DROP and REPLAY -> NONE (the command is lost).
  CmdAction on_cmd();

  // Every tick of the replay timer. REPLAY -> REPLAY_FROZEN, but only if a command has been relayed before:
  // there is nothing to repeat otherwise. FORWARD and DROP -> NONE.
  CmdAction on_tick();

  // Counters for the fault log: they prove that the fault was really injected.
  std::uint64_t dropped_scans() const { return dropped_scans_; }
  std::uint64_t dropped_cmds() const { return dropped_cmds_; }
  std::uint64_t replayed_cmds() const { return replayed_cmds_; }

  // Nominal state with zero counters, as at the start of a trial.
  void reset();

 private:
  bool scan_dropout_ = false;
  CmdMode cmd_mode_ = CmdMode::FORWARD;
  bool has_forwarded_ = false;  // a command has been relayed since reset()
  std::uint64_t dropped_scans_ = 0;
  std::uint64_t dropped_cmds_ = 0;
  std::uint64_t replayed_cmds_ = 0;
};

}  // namespace capstone_faults
