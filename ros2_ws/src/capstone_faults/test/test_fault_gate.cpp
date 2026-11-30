// Unit tests of the fault injector logic without ROS.

#include <stdexcept>

#include <gtest/gtest.h>
#include "capstone_faults/fault_gate.hpp"

namespace {

using capstone_faults::CmdAction;
using capstone_faults::CmdMode;
using capstone_faults::FaultGate;

TEST(FaultGateTest, NominalStatePassesEverything) {
  FaultGate gate;
  EXPECT_FALSE(gate.scan_dropout());
  EXPECT_EQ(gate.cmd_mode(), CmdMode::FORWARD);
  EXPECT_TRUE(gate.on_scan());
  EXPECT_EQ(gate.on_cmd(), CmdAction::FORWARD_INCOMING);
  EXPECT_EQ(gate.on_tick(), CmdAction::NONE);  // nothing to repeat in the nominal mode
  EXPECT_EQ(gate.dropped_scans() + gate.dropped_cmds() + gate.replayed_cmds(), 0u);
}

TEST(FaultGateTest, ScanDropoutStopsTheScanAndCountsIt) {
  FaultGate gate;
  gate.set_scan_dropout(true);
  EXPECT_FALSE(gate.on_scan());
  EXPECT_FALSE(gate.on_scan());
  EXPECT_EQ(gate.dropped_scans(), 2u);
  gate.set_scan_dropout(false);  // the sensor comes back: scans flow again
  EXPECT_TRUE(gate.on_scan());
  EXPECT_EQ(gate.dropped_scans(), 2u);
}

TEST(FaultGateTest, ScanDropoutDoesNotTouchCommands) {
  FaultGate gate;
  gate.set_scan_dropout(true);
  EXPECT_EQ(gate.on_cmd(), CmdAction::FORWARD_INCOMING);
  EXPECT_EQ(gate.dropped_cmds(), 0u);
}

TEST(FaultGateTest, DropLosesCommandsAndRepeatsNothing) {
  FaultGate gate;
  gate.on_cmd();  // one command before the fault
  gate.set_cmd_mode(CmdMode::DROP);
  EXPECT_EQ(gate.on_cmd(), CmdAction::NONE);
  EXPECT_EQ(gate.on_cmd(), CmdAction::NONE);
  EXPECT_EQ(gate.on_tick(), CmdAction::NONE);
  EXPECT_EQ(gate.dropped_cmds(), 2u);
  EXPECT_EQ(gate.replayed_cmds(), 0u);
  EXPECT_TRUE(gate.on_scan());  // sensors are not affected
}

TEST(FaultGateTest, ReplayRepeatsTheLastRelayedCommand) {
  FaultGate gate;
  EXPECT_EQ(gate.on_cmd(), CmdAction::FORWARD_INCOMING);
  gate.set_cmd_mode(CmdMode::REPLAY);
  EXPECT_EQ(gate.on_cmd(), CmdAction::NONE);  // new commands no longer get through
  EXPECT_EQ(gate.on_tick(), CmdAction::REPLAY_FROZEN);
  EXPECT_EQ(gate.on_tick(), CmdAction::REPLAY_FROZEN);
  EXPECT_EQ(gate.replayed_cmds(), 2u);
  EXPECT_EQ(gate.dropped_cmds(), 1u);
}

TEST(FaultGateTest, ReplayWithoutAnyRelayedCommandHasNothingToRepeat) {
  FaultGate gate;
  gate.set_cmd_mode(CmdMode::REPLAY);
  EXPECT_EQ(gate.on_tick(), CmdAction::NONE);
  EXPECT_EQ(gate.replayed_cmds(), 0u);
}

TEST(FaultGateTest, EndOfTheFaultResumesForwarding) {
  FaultGate gate;
  gate.on_cmd();
  gate.set_cmd_mode(CmdMode::REPLAY);
  gate.on_tick();
  gate.set_cmd_mode(CmdMode::FORWARD);
  EXPECT_EQ(gate.on_cmd(), CmdAction::FORWARD_INCOMING);
  EXPECT_EQ(gate.on_tick(), CmdAction::NONE);
}

TEST(FaultGateTest, ResetReturnsToTheNominalState) {
  FaultGate gate;
  gate.on_cmd();
  gate.set_scan_dropout(true);
  gate.set_cmd_mode(CmdMode::REPLAY);
  gate.on_scan();
  gate.on_tick();
  gate.reset();
  EXPECT_FALSE(gate.scan_dropout());
  EXPECT_EQ(gate.cmd_mode(), CmdMode::FORWARD);
  EXPECT_EQ(gate.dropped_scans() + gate.dropped_cmds() + gate.replayed_cmds(), 0u);
  gate.set_cmd_mode(CmdMode::REPLAY);
  EXPECT_EQ(gate.on_tick(), CmdAction::NONE);  // the remembered command is gone too
}

TEST(CmdModeTest, ParsesAndPrintsTheParameterValues) {
  EXPECT_EQ(capstone_faults::parse_cmd_mode("forward"), CmdMode::FORWARD);
  EXPECT_EQ(capstone_faults::parse_cmd_mode("drop"), CmdMode::DROP);
  EXPECT_EQ(capstone_faults::parse_cmd_mode("replay"), CmdMode::REPLAY);
  for (const auto mode : {CmdMode::FORWARD, CmdMode::DROP, CmdMode::REPLAY}) {
    EXPECT_EQ(capstone_faults::parse_cmd_mode(capstone_faults::to_string(mode)), mode);
  }
}

TEST(CmdModeTest, RejectsUnknownNames) {
  EXPECT_THROW(capstone_faults::parse_cmd_mode("stall"), std::invalid_argument);
  EXPECT_THROW(capstone_faults::parse_cmd_mode(""), std::invalid_argument);
  EXPECT_THROW(capstone_faults::parse_cmd_mode("DROP"), std::invalid_argument);  // exact names only
}

}  // namespace
