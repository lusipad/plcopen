# PLCopen Motion Control Part 1 I/O Declaration Matrix

> Generated from `plcopen-motion-part1-io.yml`; do not edit by hand.
> Normative names, directions and B/E levels follow Part 1 v2.0 Appendix B3.
> This is unsigned #3a engineering evidence and is not PLCopen approval or Logo authorization.

## MC_Power

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_Power | B | in_out | `Axis` | Yes | FbPower.axis_ref (ST AXIS_REF via binding_ref) |
| MC_Power | B | input | `Enable` | Yes | FbPower.enable (ST BOOL via direct) |
| MC_Power | E | input | `EnablePositive` | Yes | FbPower.enable_positive (ST BOOL via direct) -- directional inhibit enforced by AxisModel::set_power (KB-079 D-03) |
| MC_Power | E | input | `EnableNegative` | Yes | FbPower.enable_negative (ST BOOL via direct) -- directional inhibit enforced by AxisModel::set_power (KB-079 D-03) |
| MC_Power | B | output | `Status` | Yes | FbPower.status (ST BOOL via direct) |
| MC_Power | E | output | `Valid` | Yes | FbPower.valid (ST BOOL via direct) |
| MC_Power | B | output | `Error` | Yes | FbPower.error (ST BOOL via direct) |
| MC_Power | E | output | `ErrorID` | Yes | FbPower.error_id (ST DINT via direct) |

## MC_Home

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_Home | B | in_out | `Axis` | Yes | FbHome.axis_ref (ST AXIS_REF via binding_ref) |
| MC_Home | B | input | `Execute` | Yes | FbHome.execute (ST BOOL via direct) |
| MC_Home | B | input | `Position` | Yes | FbHome.position (ST LREAL via direct) |
| MC_Home | E | input | `BufferMode` | Yes | FbHome.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_Home | B | output | `Done` | Yes | FbHome.outputs.done (ST BOOL via direct) |
| MC_Home | E | output | `Busy` | Yes | FbHome.outputs.busy (ST BOOL via direct) |
| MC_Home | E | output | `Active` | Yes | FbHome.outputs.active (ST BOOL via direct) |
| MC_Home | E | output | `CommandAborted` | Yes | FbHome.outputs.command_aborted (ST BOOL via direct) |
| MC_Home | B | output | `Error` | Yes | FbHome.outputs.error (ST BOOL via direct) |
| MC_Home | E | output | `ErrorID` | Yes | FbHome.outputs.error_id (ST DINT via direct) |

## MC_Stop

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_Stop | B | in_out | `Axis` | Yes | FbStop.axis_ref (ST AXIS_REF via binding_ref) |
| MC_Stop | B | input | `Execute` | Yes | FbStop.execute (ST BOOL via direct) |
| MC_Stop | E | input | `Deceleration` | Yes | FbStop.deceleration (ST LREAL via direct) |
| MC_Stop | E | input | `Jerk` | Yes | FbStop.jerk (ST LREAL via direct) |
| MC_Stop | B | output | `Done` | Yes | FbStop.outputs.done (ST BOOL via direct) |
| MC_Stop | E | output | `Busy` | Yes | FbStop.outputs.busy (ST BOOL via direct) |
| MC_Stop | E | output | `CommandAborted` | Yes | FbStop.outputs.command_aborted (ST BOOL via direct) |
| MC_Stop | B | output | `Error` | Yes | FbStop.outputs.error (ST BOOL via direct) |
| MC_Stop | E | output | `ErrorID` | Yes | FbStop.outputs.error_id (ST DINT via direct) |

## MC_Halt

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_Halt | B | in_out | `Axis` | Yes | FbHalt.axis_ref (ST AXIS_REF via binding_ref) |
| MC_Halt | B | input | `Execute` | Yes | FbHalt.execute (ST BOOL via direct) |
| MC_Halt | E | input | `Deceleration` | Yes | FbHalt.deceleration (ST LREAL via direct) |
| MC_Halt | E | input | `Jerk` | Yes | FbHalt.jerk (ST LREAL via direct) |
| MC_Halt | E | input | `BufferMode` | Yes | FbHalt.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_Halt | B | output | `Done` | Yes | FbHalt.outputs.done (ST BOOL via direct) |
| MC_Halt | E | output | `Busy` | Yes | FbHalt.outputs.busy (ST BOOL via direct) |
| MC_Halt | E | output | `Active` | Yes | FbHalt.outputs.active (ST BOOL via direct) |
| MC_Halt | E | output | `CommandAborted` | Yes | FbHalt.outputs.command_aborted (ST BOOL via direct) |
| MC_Halt | B | output | `Error` | Yes | FbHalt.outputs.error (ST BOOL via direct) |
| MC_Halt | E | output | `ErrorID` | Yes | FbHalt.outputs.error_id (ST DINT via direct) |

## MC_MoveAbsolute

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_MoveAbsolute | B | in_out | `Axis` | Yes | FbMoveAbsolute.axis_ref (ST AXIS_REF via binding_ref) |
| MC_MoveAbsolute | B | input | `Execute` | Yes | FbMoveAbsolute.execute (ST BOOL via direct) |
| MC_MoveAbsolute | E | input | `ContinuousUpdate` | Yes | FbMoveAbsolute.continuous_update (ST BOOL via direct) |
| MC_MoveAbsolute | B | input | `Position` | Yes | FbMoveAbsolute.position (ST LREAL via direct) |
| MC_MoveAbsolute | B | input | `Velocity` | Yes | FbMoveAbsolute.velocity (ST LREAL via direct) |
| MC_MoveAbsolute | E | input | `Acceleration` | Yes | FbMoveAbsolute.acceleration (ST LREAL via direct) |
| MC_MoveAbsolute | E | input | `Deceleration` | Yes | FbMoveAbsolute.deceleration (ST LREAL via direct) |
| MC_MoveAbsolute | E | input | `Jerk` | Yes | FbMoveAbsolute.jerk (ST LREAL via direct) |
| MC_MoveAbsolute | B | input | `Direction` | Yes | FbMoveAbsolute.direction (ST MC_DIRECTION via enum_cast) -- linear axis sign rule without modulo multi-turn shortest_way (KB-079) |
| MC_MoveAbsolute | E | input | `BufferMode` | Yes | FbMoveAbsolute.buffer_mode (ST MC_BUFFER_MODE via enum_cast) -- Aborting Buffered BlendingLow and BlendingHigh supported (KB-071) |
| MC_MoveAbsolute | B | output | `Done` | Yes | FbMoveAbsolute.outputs.done (ST BOOL via direct) |
| MC_MoveAbsolute | E | output | `Busy` | Yes | FbMoveAbsolute.outputs.busy (ST BOOL via direct) |
| MC_MoveAbsolute | E | output | `Active` | Yes | FbMoveAbsolute.outputs.active (ST BOOL via direct) |
| MC_MoveAbsolute | E | output | `CommandAborted` | Yes | FbMoveAbsolute.outputs.command_aborted (ST BOOL via direct) |
| MC_MoveAbsolute | B | output | `Error` | Yes | FbMoveAbsolute.outputs.error (ST BOOL via direct) |
| MC_MoveAbsolute | E | output | `ErrorID` | Yes | FbMoveAbsolute.outputs.error_id (ST DINT via direct) |

## MC_MoveRelative

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_MoveRelative | B | in_out | `Axis` | Yes | FbMoveRelative.axis_ref (ST AXIS_REF via binding_ref) |
| MC_MoveRelative | B | input | `Execute` | Yes | FbMoveRelative.execute (ST BOOL via direct) |
| MC_MoveRelative | E | input | `ContinuousUpdate` | Yes | FbMoveRelative.continuous_update (ST BOOL via direct) |
| MC_MoveRelative | B | input | `Distance` | Yes | FbMoveRelative.distance (ST LREAL via direct) |
| MC_MoveRelative | E | input | `Velocity` | Yes | FbMoveRelative.velocity (ST LREAL via direct) |
| MC_MoveRelative | E | input | `Acceleration` | Yes | FbMoveRelative.acceleration (ST LREAL via direct) |
| MC_MoveRelative | E | input | `Deceleration` | Yes | FbMoveRelative.deceleration (ST LREAL via direct) |
| MC_MoveRelative | E | input | `Jerk` | Yes | FbMoveRelative.jerk (ST LREAL via direct) |
| MC_MoveRelative | E | input | `BufferMode` | Yes | FbMoveRelative.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_MoveRelative | B | output | `Done` | Yes | FbMoveRelative.outputs.done (ST BOOL via direct) |
| MC_MoveRelative | E | output | `Busy` | Yes | FbMoveRelative.outputs.busy (ST BOOL via direct) |
| MC_MoveRelative | E | output | `Active` | Yes | FbMoveRelative.outputs.active (ST BOOL via direct) |
| MC_MoveRelative | E | output | `CommandAborted` | Yes | FbMoveRelative.outputs.command_aborted (ST BOOL via direct) |
| MC_MoveRelative | B | output | `Error` | Yes | FbMoveRelative.outputs.error (ST BOOL via direct) |
| MC_MoveRelative | E | output | `ErrorID` | Yes | FbMoveRelative.outputs.error_id (ST DINT via direct) |

## MC_MoveAdditive

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_MoveAdditive | B | in_out | `Axis` | Yes | FbMoveAdditive.axis_ref (ST AXIS_REF via binding_ref) |
| MC_MoveAdditive | B | input | `Execute` | Yes | FbMoveAdditive.execute (ST BOOL via direct) |
| MC_MoveAdditive | E | input | `ContinuousUpdate` | Yes | FbMoveAdditive.continuous_update (ST BOOL via direct) |
| MC_MoveAdditive | B | input | `Distance` | Yes | FbMoveAdditive.distance (ST LREAL via direct) |
| MC_MoveAdditive | E | input | `Velocity` | Yes | FbMoveAdditive.velocity (ST LREAL via direct) |
| MC_MoveAdditive | E | input | `Acceleration` | Yes | FbMoveAdditive.acceleration (ST LREAL via direct) |
| MC_MoveAdditive | E | input | `Deceleration` | Yes | FbMoveAdditive.deceleration (ST LREAL via direct) |
| MC_MoveAdditive | E | input | `Jerk` | Yes | FbMoveAdditive.jerk (ST LREAL via direct) |
| MC_MoveAdditive | E | input | `BufferMode` | Yes | FbMoveAdditive.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_MoveAdditive | B | output | `Done` | Yes | FbMoveAdditive.outputs.done (ST BOOL via direct) |
| MC_MoveAdditive | E | output | `Busy` | Yes | FbMoveAdditive.outputs.busy (ST BOOL via direct) |
| MC_MoveAdditive | E | output | `Active` | Yes | FbMoveAdditive.outputs.active (ST BOOL via direct) |
| MC_MoveAdditive | E | output | `CommandAborted` | Yes | FbMoveAdditive.outputs.command_aborted (ST BOOL via direct) |
| MC_MoveAdditive | B | output | `Error` | Yes | FbMoveAdditive.outputs.error (ST BOOL via direct) |
| MC_MoveAdditive | E | output | `ErrorID` | Yes | FbMoveAdditive.outputs.error_id (ST DINT via direct) |

## MC_MoveSuperimposed

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_MoveSuperimposed | B | in_out | `Axis` | Yes | FbMoveSuperimposed.axis_ref (ST AXIS_REF via binding_ref) |
| MC_MoveSuperimposed | B | input | `Execute` | Yes | FbMoveSuperimposed.execute (ST BOOL via direct) |
| MC_MoveSuperimposed | E | input | `ContinuousUpdate` | Yes | FbMoveSuperimposed.continuous_update (ST BOOL via direct) |
| MC_MoveSuperimposed | B | input | `Distance` | Yes | FbMoveSuperimposed.distance (ST LREAL via direct) |
| MC_MoveSuperimposed | E | input | `VelocityDiff` | Yes | FbMoveSuperimposed.velocity (ST LREAL via direct) |
| MC_MoveSuperimposed | E | input | `Acceleration` | Yes | FbMoveSuperimposed.acceleration (ST LREAL via direct) |
| MC_MoveSuperimposed | E | input | `Deceleration` | Yes | FbMoveSuperimposed.deceleration (ST LREAL via direct) |
| MC_MoveSuperimposed | E | input | `Jerk` | Yes | FbMoveSuperimposed.jerk (ST LREAL via direct) |
| MC_MoveSuperimposed | B | output | `Done` | Yes | FbMoveSuperimposed.outputs.done (ST BOOL via direct) |
| MC_MoveSuperimposed | E | output | `Busy` | Yes | FbMoveSuperimposed.outputs.busy (ST BOOL via direct) |
| MC_MoveSuperimposed | E | output | `CommandAborted` | Yes | FbMoveSuperimposed.outputs.command_aborted (ST BOOL via direct) |
| MC_MoveSuperimposed | B | output | `Error` | Yes | FbMoveSuperimposed.outputs.error (ST BOOL via direct) |
| MC_MoveSuperimposed | E | output | `ErrorID` | Yes | FbMoveSuperimposed.outputs.error_id (ST DINT via direct) |
| MC_MoveSuperimposed | E | output | `CoveredDistance` | Yes | FbMoveSuperimposed.covered_distance (ST LREAL via direct) |

## MC_HaltSuperimposed

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_HaltSuperimposed | B | in_out | `Axis` | Yes | FbHaltSuperimposed.axis_ref (ST AXIS_REF via binding_ref) |
| MC_HaltSuperimposed | B | input | `Execute` | Yes | FbHaltSuperimposed.execute (ST BOOL via direct) |
| MC_HaltSuperimposed | E | input | `Deceleration` | Yes | FbHaltSuperimposed.deceleration (ST LREAL via direct) |
| MC_HaltSuperimposed | E | input | `Jerk` | Yes | FbHaltSuperimposed.jerk (ST LREAL via direct) |
| MC_HaltSuperimposed | B | output | `Done` | Yes | FbHaltSuperimposed.outputs.done (ST BOOL via direct) |
| MC_HaltSuperimposed | E | output | `Busy` | Yes | FbHaltSuperimposed.outputs.busy (ST BOOL via direct) |
| MC_HaltSuperimposed | E | output | `CommandAborted` | Yes | FbHaltSuperimposed.outputs.command_aborted (ST BOOL via direct) -- remains false because this FB is the superimposed halt initiator |
| MC_HaltSuperimposed | B | output | `Error` | Yes | FbHaltSuperimposed.outputs.error (ST BOOL via direct) |
| MC_HaltSuperimposed | E | output | `ErrorID` | Yes | FbHaltSuperimposed.outputs.error_id (ST DINT via direct) |

## MC_MoveVelocity

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_MoveVelocity | B | in_out | `Axis` | Yes | FbMoveVelocity.axis_ref (ST AXIS_REF via binding_ref) |
| MC_MoveVelocity | B | input | `Execute` | Yes | FbMoveVelocity.execute (ST BOOL via direct) |
| MC_MoveVelocity | E | input | `ContinuousUpdate` | Yes | FbMoveVelocity.continuous_update (ST BOOL via direct) |
| MC_MoveVelocity | E | input | `Velocity` | Yes | FbMoveVelocity.velocity (ST LREAL via direct) -- nonzero signed velocity accepted and zero rejected (KB-079 D-07) |
| MC_MoveVelocity | E | input | `Acceleration` | Yes | FbMoveVelocity.acceleration (ST LREAL via direct) |
| MC_MoveVelocity | E | input | `Deceleration` | Yes | FbMoveVelocity.deceleration (ST LREAL via direct) |
| MC_MoveVelocity | E | input | `Jerk` | Yes | FbMoveVelocity.jerk (ST LREAL via direct) |
| MC_MoveVelocity | E | input | `Direction` | Yes | FbMoveVelocity.direction (ST MC_DIRECTION via enum_cast) -- current positive negative supported and shortest_way rejected on linear axis (KB-079 D-07) |
| MC_MoveVelocity | E | input | `BufferMode` | Yes | FbMoveVelocity.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_MoveVelocity | B | output | `InVelocity` | Yes | FbMoveVelocity.in_velocity (ST BOOL via direct) |
| MC_MoveVelocity | E | output | `Busy` | Yes | FbMoveVelocity.outputs.busy (ST BOOL via direct) |
| MC_MoveVelocity | E | output | `Active` | Yes | FbMoveVelocity.outputs.active (ST BOOL via direct) |
| MC_MoveVelocity | E | output | `CommandAborted` | Yes | FbMoveVelocity.outputs.command_aborted (ST BOOL via direct) |
| MC_MoveVelocity | B | output | `Error` | Yes | FbMoveVelocity.outputs.error (ST BOOL via direct) |
| MC_MoveVelocity | E | output | `ErrorID` | Yes | FbMoveVelocity.outputs.error_id (ST DINT via direct) |

## MC_MoveContinuousAbsolute

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_MoveContinuousAbsolute | B | in_out | `Axis` | Yes | FbMoveContinuousAbsolute.axis_ref (ST AXIS_REF via binding_ref) |
| MC_MoveContinuousAbsolute | B | input | `Execute` | Yes | FbMoveContinuousAbsolute.execute (ST BOOL via direct) |
| MC_MoveContinuousAbsolute | E | input | `ContinuousUpdate` | Yes | FbMoveContinuousAbsolute.continuous_update (ST BOOL via direct) |
| MC_MoveContinuousAbsolute | B | input | `Position` | Yes | FbMoveContinuousAbsolute.position (ST LREAL via direct) |
| MC_MoveContinuousAbsolute | B | input | `EndVelocity` | Yes | FbMoveContinuousAbsolute.end_velocity (ST LREAL via direct) -- nonzero signed end velocity supported and zero rejected (KB-079 D-08) |
| MC_MoveContinuousAbsolute | B | input | `Velocity` | Yes | FbMoveContinuousAbsolute.velocity (ST LREAL via direct) |
| MC_MoveContinuousAbsolute | E | input | `Acceleration` | Yes | FbMoveContinuousAbsolute.acceleration (ST LREAL via direct) |
| MC_MoveContinuousAbsolute | E | input | `Deceleration` | Yes | FbMoveContinuousAbsolute.deceleration (ST LREAL via direct) |
| MC_MoveContinuousAbsolute | E | input | `Jerk` | Yes | FbMoveContinuousAbsolute.jerk (ST LREAL via direct) |
| MC_MoveContinuousAbsolute | E | input | `Direction` | Yes | FbMoveContinuousAbsolute.direction (ST MC_DIRECTION via enum_cast) -- linear axis sign rule without modulo multi-turn shortest_way (KB-079) |
| MC_MoveContinuousAbsolute | E | input | `BufferMode` | Yes | FbMoveContinuousAbsolute.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_MoveContinuousAbsolute | B | output | `InEndVelocity` | Yes | FbMoveContinuousAbsolute.in_end_velocity (ST BOOL via direct) |
| MC_MoveContinuousAbsolute | E | output | `Busy` | Yes | FbMoveContinuousAbsolute.outputs.busy (ST BOOL via direct) |
| MC_MoveContinuousAbsolute | E | output | `Active` | Yes | FbMoveContinuousAbsolute.outputs.active (ST BOOL via direct) |
| MC_MoveContinuousAbsolute | E | output | `CommandAborted` | Yes | FbMoveContinuousAbsolute.outputs.command_aborted (ST BOOL via direct) |
| MC_MoveContinuousAbsolute | B | output | `Error` | Yes | FbMoveContinuousAbsolute.outputs.error (ST BOOL via direct) |
| MC_MoveContinuousAbsolute | E | output | `ErrorID` | Yes | FbMoveContinuousAbsolute.outputs.error_id (ST DINT via direct) |

## MC_MoveContinuousRelative

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_MoveContinuousRelative | B | in_out | `Axis` | Yes | FbMoveContinuousRelative.axis_ref (ST AXIS_REF via binding_ref) |
| MC_MoveContinuousRelative | B | input | `Execute` | Yes | FbMoveContinuousRelative.execute (ST BOOL via direct) |
| MC_MoveContinuousRelative | E | input | `ContinuousUpdate` | Yes | FbMoveContinuousRelative.continuous_update (ST BOOL via direct) |
| MC_MoveContinuousRelative | B | input | `Distance` | Yes | FbMoveContinuousRelative.distance (ST LREAL via direct) |
| MC_MoveContinuousRelative | B | input | `EndVelocity` | Yes | FbMoveContinuousRelative.end_velocity (ST LREAL via direct) -- nonzero signed end velocity supported and zero rejected (KB-079 D-08) |
| MC_MoveContinuousRelative | B | input | `Velocity` | Yes | FbMoveContinuousRelative.velocity (ST LREAL via direct) |
| MC_MoveContinuousRelative | E | input | `Acceleration` | Yes | FbMoveContinuousRelative.acceleration (ST LREAL via direct) |
| MC_MoveContinuousRelative | E | input | `Deceleration` | Yes | FbMoveContinuousRelative.deceleration (ST LREAL via direct) |
| MC_MoveContinuousRelative | E | input | `Jerk` | Yes | FbMoveContinuousRelative.jerk (ST LREAL via direct) |
| MC_MoveContinuousRelative | E | input | `BufferMode` | Yes | FbMoveContinuousRelative.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_MoveContinuousRelative | B | output | `InEndVelocity` | Yes | FbMoveContinuousRelative.in_end_velocity (ST BOOL via direct) |
| MC_MoveContinuousRelative | E | output | `Busy` | Yes | FbMoveContinuousRelative.outputs.busy (ST BOOL via direct) |
| MC_MoveContinuousRelative | E | output | `Active` | Yes | FbMoveContinuousRelative.outputs.active (ST BOOL via direct) |
| MC_MoveContinuousRelative | E | output | `CommandAborted` | Yes | FbMoveContinuousRelative.outputs.command_aborted (ST BOOL via direct) |
| MC_MoveContinuousRelative | B | output | `Error` | Yes | FbMoveContinuousRelative.outputs.error (ST BOOL via direct) |
| MC_MoveContinuousRelative | E | output | `ErrorID` | Yes | FbMoveContinuousRelative.outputs.error_id (ST DINT via direct) |

## MC_TorqueControl

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_TorqueControl | B | in_out | `Axis` | Yes | FbTorqueControl.axis_ref (ST AXIS_REF via binding_ref) |
| MC_TorqueControl | B | input | `Execute` | Yes | FbTorqueControl.execute (ST BOOL via direct) |
| MC_TorqueControl | E | input | `ContinuousUpdate` | Yes | FbTorqueControl.continuous_update (ST BOOL via direct) |
| MC_TorqueControl | B | input | `Torque` | Yes | FbTorqueControl.torque (ST LREAL via direct) -- commanded CST setpoint contract while drive current-loop closure is external (KB-011 KB-079 D-09) |
| MC_TorqueControl | E | input | `TorqueRamp` | Yes | FbTorqueControl.torque_ramp (ST LREAL via direct) |
| MC_TorqueControl | E | input | `Velocity` | Yes | FbTorqueControl.velocity (ST LREAL via direct) |
| MC_TorqueControl | E | input | `Acceleration` | Yes | FbTorqueControl.acceleration (ST LREAL via direct) |
| MC_TorqueControl | E | input | `Deceleration` | Yes | FbTorqueControl.deceleration (ST LREAL via direct) |
| MC_TorqueControl | E | input | `Jerk` | Yes | FbTorqueControl.jerk (ST LREAL via direct) |
| MC_TorqueControl | E | input | `Direction` | Yes | FbTorqueControl.direction (ST MC_DIRECTION via enum_cast) -- current positive negative supported and shortest_way unsupported (KB-079 D-09) |
| MC_TorqueControl | E | input | `BufferMode` | Yes | FbTorqueControl.buffer_mode (ST MC_BUFFER_MODE via enum_cast) -- Aborting supported while buffered and blending modes report unsupported (KB-079 D-09) |
| MC_TorqueControl | B | output | `InTorque` | Yes | FbTorqueControl.in_torque (ST BOOL via direct) -- compares commanded CST torque while drive torque sensor truth is external (KB-011 KB-079 D-09) |
| MC_TorqueControl | E | output | `Busy` | Yes | FbTorqueControl.outputs.busy (ST BOOL via direct) |
| MC_TorqueControl | E | output | `Active` | Yes | FbTorqueControl.outputs.active (ST BOOL via direct) |
| MC_TorqueControl | E | output | `CommandAborted` | Yes | FbTorqueControl.outputs.command_aborted (ST BOOL via direct) |
| MC_TorqueControl | B | output | `Error` | Yes | FbTorqueControl.outputs.error (ST BOOL via direct) |
| MC_TorqueControl | E | output | `ErrorID` | Yes | FbTorqueControl.outputs.error_id (ST DINT via direct) |

## MC_PositionProfile

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_PositionProfile | B | in_out | `Axis` | Yes | FbPositionProfile.axis_ref (ST AXIS_REF via binding_ref) |
| MC_PositionProfile | B | in_out | `TimePosition` | Yes | FbPositionProfile.segments + segment_count (ST MC_TIME_POSITION via sequence) -- caller-owned 1..8 ProfileSegment sequence and external file import excluded (KB-024) |
| MC_PositionProfile | B | input | `Execute` | Yes | FbPositionProfile.execute (ST BOOL via direct) |
| MC_PositionProfile | E | input | `ContinuousUpdate` | Yes | FbPositionProfile.continuous_update (ST BOOL via direct) -- rising-edge latched single-segment retarget supported (KB-079 D-20) |
| MC_PositionProfile | E | input | `TimeScale` | Yes | FbPositionProfile.time_scale (ST LREAL via direct) |
| MC_PositionProfile | E | input | `PositionScale` | Yes | FbPositionProfile.position_scale (ST LREAL via direct) |
| MC_PositionProfile | E | input | `Offset` | Yes | FbPositionProfile.position_offset (ST LREAL via direct) |
| MC_PositionProfile | E | input | `BufferMode` | Yes | FbPositionProfile.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_PositionProfile | B | output | `Done` | Yes | FbPositionProfile.outputs.done (ST BOOL via direct) |
| MC_PositionProfile | E | output | `Busy` | Yes | FbPositionProfile.outputs.busy (ST BOOL via direct) |
| MC_PositionProfile | E | output | `Active` | Yes | FbPositionProfile.outputs.active (ST BOOL via direct) |
| MC_PositionProfile | E | output | `CommandAborted` | Yes | FbPositionProfile.outputs.command_aborted (ST BOOL via direct) |
| MC_PositionProfile | B | output | `Error` | Yes | FbPositionProfile.outputs.error (ST BOOL via direct) |
| MC_PositionProfile | E | output | `ErrorID` | Yes | FbPositionProfile.outputs.error_id (ST DINT via direct) |

## MC_VelocityProfile

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_VelocityProfile | B | in_out | `Axis` | Yes | FbVelocityProfile.axis_ref (ST AXIS_REF via binding_ref) |
| MC_VelocityProfile | B | in_out | `TimeVelocity` | Yes | FbVelocityProfile.segments + segment_count (ST MC_TIME_VELOCITY via sequence) -- caller-owned 1..8 ProfileSegment sequence and external file import excluded (KB-024) |
| MC_VelocityProfile | B | input | `Execute` | Yes | FbVelocityProfile.execute (ST BOOL via direct) |
| MC_VelocityProfile | E | input | `ContinuousUpdate` | Yes | FbVelocityProfile.continuous_update (ST BOOL via direct) -- rising-edge latched single-segment retarget supported (KB-079 D-20) |
| MC_VelocityProfile | E | input | `TimeScale` | Yes | FbVelocityProfile.time_scale (ST LREAL via direct) |
| MC_VelocityProfile | E | input | `VelocityScale` | Yes | FbVelocityProfile.velocity_scale (ST LREAL via direct) |
| MC_VelocityProfile | E | input | `Offset` | Yes | FbVelocityProfile.velocity_offset (ST LREAL via direct) |
| MC_VelocityProfile | E | input | `BufferMode` | Yes | FbVelocityProfile.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_VelocityProfile | B | output | `ProfileCompleted` | Yes | FbVelocityProfile.outputs.done (ST BOOL via direct) |
| MC_VelocityProfile | E | output | `Busy` | Yes | FbVelocityProfile.outputs.busy (ST BOOL via direct) |
| MC_VelocityProfile | E | output | `Active` | Yes | FbVelocityProfile.outputs.active (ST BOOL via direct) |
| MC_VelocityProfile | E | output | `CommandAborted` | Yes | FbVelocityProfile.outputs.command_aborted (ST BOOL via direct) |
| MC_VelocityProfile | B | output | `Error` | Yes | FbVelocityProfile.outputs.error (ST BOOL via direct) |
| MC_VelocityProfile | E | output | `ErrorID` | Yes | FbVelocityProfile.outputs.error_id (ST DINT via direct) |

## MC_AccelerationProfile

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_AccelerationProfile | B | in_out | `Axis` | Yes | FbAccelerationProfile.axis_ref (ST AXIS_REF via binding_ref) |
| MC_AccelerationProfile | B | in_out | `TimeAcceleration` | Yes | FbAccelerationProfile.segments + segment_count (ST MC_TIME_ACCELERATION via sequence) -- caller-owned 1..8 zero-order-hold ProfileSegment sequence (KB-024 KB-079 D-10) |
| MC_AccelerationProfile | B | input | `Execute` | Yes | FbAccelerationProfile.execute (ST BOOL via direct) |
| MC_AccelerationProfile | E | input | `ContinuousUpdate` | No | FbAccelerationProfile.continuous_update (ST BOOL via direct) -- field exposed for C++ and ST binding signature only and not consumed at runtime (KB-079) |
| MC_AccelerationProfile | E | input | `TimeScale` | Yes | FbAccelerationProfile.time_scale (ST LREAL via direct) |
| MC_AccelerationProfile | E | input | `AccelerationScale` | Yes | FbAccelerationProfile.acceleration_scale (ST LREAL via direct) |
| MC_AccelerationProfile | E | input | `Offset` | Yes | FbAccelerationProfile.acceleration_offset (ST LREAL via direct) |
| MC_AccelerationProfile | E | input | `BufferMode` | No | FbAccelerationProfile.buffer_mode (ST MC_BUFFER_MODE via enum_cast) -- field exposed for C++ and ST binding signature only and runtime executes aborting single-submission (KB-079) |
| MC_AccelerationProfile | B | output | `ProfileCompleted` | Yes | FbAccelerationProfile.outputs.done (ST BOOL via direct) |
| MC_AccelerationProfile | E | output | `Busy` | Yes | FbAccelerationProfile.outputs.busy (ST BOOL via direct) |
| MC_AccelerationProfile | E | output | `Active` | Yes | FbAccelerationProfile.outputs.active (ST BOOL via direct) |
| MC_AccelerationProfile | E | output | `CommandAborted` | Yes | FbAccelerationProfile.outputs.command_aborted (ST BOOL via direct) |
| MC_AccelerationProfile | B | output | `Error` | Yes | FbAccelerationProfile.outputs.error (ST BOOL via direct) |
| MC_AccelerationProfile | E | output | `ErrorID` | Yes | FbAccelerationProfile.outputs.error_id (ST DINT via direct) |

## MC_SetPosition

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_SetPosition | B | in_out | `Axis` | Yes | FbSetPosition.axis_ref (ST AXIS_REF via binding_ref) |
| MC_SetPosition | B | input | `Execute` | Yes | FbSetPosition.execute (ST BOOL via direct) |
| MC_SetPosition | B | input | `Position` | Yes | FbSetPosition.position (ST LREAL via direct) |
| MC_SetPosition | E | input | `Relative` | Yes | FbSetPosition.relative (ST BOOL via direct) |
| MC_SetPosition | E | input | `ExecutionMode` | Yes | FbSetPosition.execution_mode (ST MC_EXECUTION_MODE via direct) -- immediately and queued supported via fixed-capacity axis management queue (KB-079 D-11) |
| MC_SetPosition | B | output | `Done` | Yes | FbSetPosition.outputs.done (ST BOOL via direct) |
| MC_SetPosition | E | output | `Busy` | Yes | FbSetPosition.outputs.busy (ST BOOL via direct) |
| MC_SetPosition | B | output | `Error` | Yes | FbSetPosition.outputs.error (ST BOOL via direct) |
| MC_SetPosition | E | output | `ErrorID` | Yes | FbSetPosition.outputs.error_id (ST DINT via direct) |

## MC_SetOverride

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_SetOverride | B | in_out | `Axis` | Yes | FbSetOverride.axis_ref (ST AXIS_REF via binding_ref) |
| MC_SetOverride | B | input | `Enable` | Yes | FbSetOverride.enable (ST BOOL via direct) |
| MC_SetOverride | B | input | `VelFactor` | Yes | FbSetOverride.vel_factor (ST LREAL via direct) |
| MC_SetOverride | E | input | `AccFactor` | Yes | FbSetOverride.acc_factor (ST LREAL via direct) |
| MC_SetOverride | E | input | `JerkFactor` | Yes | FbSetOverride.jerk_factor (ST LREAL via direct) |
| MC_SetOverride | B | output | `Enabled` | Yes | FbSetOverride.enabled (ST BOOL via direct) |
| MC_SetOverride | E | output | `Busy` | Yes | FbSetOverride.busy (ST BOOL via direct) -- remains false for immediate level-controlled override |
| MC_SetOverride | B | output | `Error` | Yes | FbSetOverride.error (ST BOOL via direct) |
| MC_SetOverride | E | output | `ErrorID` | Yes | FbSetOverride.error_id (ST DINT via direct) |

## MC_ReadParameter & MC_ReadBoolParameter

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadParameter | B | in_out | `Axis` | Yes | FbReadParameter.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadParameter | B | input | `Enable` | Yes | FbReadParameter.enable (ST BOOL via direct) |
| MC_ReadParameter | B | input | `ParameterNumber` | Yes | FbReadParameter.parameter_number (ST MC_AXIS_PARAMETER via direct) |
| MC_ReadParameter | B | output | `Valid` | Yes | FbReadParameter.valid (ST BOOL via direct) |
| MC_ReadParameter | E | output | `Busy` | Yes | FbReadParameter.busy (ST BOOL via direct) |
| MC_ReadParameter | B | output | `Error` | Yes | FbReadParameter.error (ST BOOL via direct) |
| MC_ReadParameter | E | output | `ErrorID` | Yes | FbReadParameter.error_id (ST DINT via direct) |
| MC_ReadParameter | B | output | `Value` | Yes | FbReadParameter.value (ST LREAL via direct) |
| MC_ReadBoolParameter | B | in_out | `Axis` | Yes | FbReadBoolParameter.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadBoolParameter | B | input | `Enable` | Yes | FbReadBoolParameter.enable (ST BOOL via direct) |
| MC_ReadBoolParameter | B | input | `ParameterNumber` | Yes | FbReadBoolParameter.parameter_number (ST MC_AXIS_PARAMETER via direct) |
| MC_ReadBoolParameter | B | output | `Valid` | Yes | FbReadBoolParameter.valid (ST BOOL via direct) |
| MC_ReadBoolParameter | E | output | `Busy` | Yes | FbReadBoolParameter.busy (ST BOOL via direct) |
| MC_ReadBoolParameter | B | output | `Error` | Yes | FbReadBoolParameter.error (ST BOOL via direct) |
| MC_ReadBoolParameter | E | output | `ErrorID` | Yes | FbReadBoolParameter.error_id (ST DINT via direct) |
| MC_ReadBoolParameter | B | output | `Value` | Yes | FbReadBoolParameter.value (ST BOOL via direct) |

## MC_WriteParameter & MC_WriteBoolParameter

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_WriteParameter | B | in_out | `Axis` | Yes | FbWriteParameter.axis_ref (ST AXIS_REF via binding_ref) |
| MC_WriteParameter | B | input | `Execute` | Yes | FbWriteParameter.execute (ST BOOL via direct) |
| MC_WriteParameter | B | input | `ParameterNumber` | Yes | FbWriteParameter.parameter_number (ST MC_AXIS_PARAMETER via direct) |
| MC_WriteParameter | B | input | `Value` | Yes | FbWriteParameter.value (ST LREAL via direct) |
| MC_WriteParameter | E | input | `ExecutionMode` | Yes | FbWriteParameter.execution_mode (ST MC_EXECUTION_MODE via direct) -- immediately and queued supported via fixed-capacity axis management queue (KB-079 D-11) |
| MC_WriteParameter | B | output | `Done` | Yes | FbWriteParameter.done (ST BOOL via direct) |
| MC_WriteParameter | E | output | `Busy` | Yes | FbWriteParameter.busy (ST BOOL via direct) |
| MC_WriteParameter | B | output | `Error` | Yes | FbWriteParameter.error (ST BOOL via direct) |
| MC_WriteParameter | E | output | `ErrorID` | Yes | FbWriteParameter.error_id (ST DINT via direct) |
| MC_WriteBoolParameter | B | in_out | `Axis` | Yes | FbWriteBoolParameter.axis_ref (ST AXIS_REF via binding_ref) |
| MC_WriteBoolParameter | B | input | `Execute` | Yes | FbWriteBoolParameter.execute (ST BOOL via direct) |
| MC_WriteBoolParameter | B | input | `ParameterNumber` | Yes | FbWriteBoolParameter.parameter_number (ST MC_AXIS_PARAMETER via direct) |
| MC_WriteBoolParameter | B | input | `Value` | Yes | FbWriteBoolParameter.value (ST BOOL via direct) |
| MC_WriteBoolParameter | E | input | `ExecutionMode` | Yes | FbWriteBoolParameter.execution_mode (ST MC_EXECUTION_MODE via direct) -- immediately and queued supported via fixed-capacity axis management queue (KB-079 D-11) |
| MC_WriteBoolParameter | B | output | `Done` | Yes | FbWriteBoolParameter.done (ST BOOL via direct) |
| MC_WriteBoolParameter | E | output | `Busy` | Yes | FbWriteBoolParameter.busy (ST BOOL via direct) |
| MC_WriteBoolParameter | B | output | `Error` | Yes | FbWriteBoolParameter.error (ST BOOL via direct) |
| MC_WriteBoolParameter | E | output | `ErrorID` | Yes | FbWriteBoolParameter.error_id (ST DINT via direct) |

## MC_ReadDigitalInput

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadDigitalInput | B | in_out | `Input` | Yes | FbReadDigitalInput.axis_ref (ST MC_INPUT_REF via binding_ref) |
| MC_ReadDigitalInput | B | input | `Enable` | Yes | FbReadDigitalInput.enable (ST BOOL via direct) |
| MC_ReadDigitalInput | E | input | `InputNumber` | Yes | FbReadDigitalInput.input_number (ST ULINT via direct) |
| MC_ReadDigitalInput | B | output | `Valid` | Yes | FbReadDigitalInput.valid (ST BOOL via direct) |
| MC_ReadDigitalInput | E | output | `Busy` | Yes | FbReadDigitalInput.busy (ST BOOL via direct) |
| MC_ReadDigitalInput | B | output | `Error` | Yes | FbReadDigitalInput.error (ST BOOL via direct) |
| MC_ReadDigitalInput | E | output | `ErrorID` | Yes | FbReadDigitalInput.error_id (ST DINT via direct) |
| MC_ReadDigitalInput | B | output | `Value` | Yes | FbReadDigitalInput.value (ST BOOL via direct) |

## MC_ReadDigitalOutput

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadDigitalOutput | B | in_out | `Output` | Yes | FbReadDigitalOutput.axis_ref (ST MC_OUTPUT_REF via binding_ref) |
| MC_ReadDigitalOutput | B | input | `Enable` | Yes | FbReadDigitalOutput.enable (ST BOOL via direct) |
| MC_ReadDigitalOutput | E | input | `OutputNumber` | Yes | FbReadDigitalOutput.output_number (ST ULINT via direct) |
| MC_ReadDigitalOutput | B | output | `Valid` | Yes | FbReadDigitalOutput.valid (ST BOOL via direct) |
| MC_ReadDigitalOutput | E | output | `Busy` | Yes | FbReadDigitalOutput.busy (ST BOOL via direct) |
| MC_ReadDigitalOutput | B | output | `Error` | Yes | FbReadDigitalOutput.error (ST BOOL via direct) |
| MC_ReadDigitalOutput | E | output | `ErrorID` | Yes | FbReadDigitalOutput.error_id (ST DINT via direct) |
| MC_ReadDigitalOutput | B | output | `Value` | Yes | FbReadDigitalOutput.value (ST BOOL via direct) |

## MC_WriteDigitalOutput

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_WriteDigitalOutput | B | in_out | `Output` | Yes | FbWriteDigitalOutput.axis_ref (ST MC_OUTPUT_REF via binding_ref) |
| MC_WriteDigitalOutput | B | input | `Execute` | Yes | FbWriteDigitalOutput.execute (ST BOOL via direct) |
| MC_WriteDigitalOutput | E | input | `OutputNumber` | Yes | FbWriteDigitalOutput.output_number (ST ULINT via direct) |
| MC_WriteDigitalOutput | B | input | `Value` | Yes | FbWriteDigitalOutput.value (ST BOOL via direct) |
| MC_WriteDigitalOutput | E | input | `ExecutionMode` | Yes | FbWriteDigitalOutput.execution_mode (ST MC_EXECUTION_MODE via direct) -- immediately and queued supported via fixed-capacity axis management queue (KB-079 D-11) |
| MC_WriteDigitalOutput | B | output | `Done` | Yes | FbWriteDigitalOutput.done (ST BOOL via direct) |
| MC_WriteDigitalOutput | E | output | `Busy` | Yes | FbWriteDigitalOutput.busy (ST BOOL via direct) |
| MC_WriteDigitalOutput | B | output | `Error` | Yes | FbWriteDigitalOutput.error (ST BOOL via direct) |
| MC_WriteDigitalOutput | E | output | `ErrorID` | Yes | FbWriteDigitalOutput.error_id (ST DINT via direct) |

## MC_ReadActualPosition

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadActualPosition | B | in_out | `Axis` | Yes | FbReadActualPosition.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadActualPosition | B | input | `Enable` | Yes | FbReadActualPosition.enable (ST BOOL via direct) |
| MC_ReadActualPosition | B | output | `Valid` | Yes | FbReadActualPosition.valid (ST BOOL via direct) |
| MC_ReadActualPosition | E | output | `Busy` | Yes | FbReadActualPosition.busy (ST BOOL via direct) |
| MC_ReadActualPosition | B | output | `Error` | Yes | FbReadActualPosition.error (ST BOOL via direct) |
| MC_ReadActualPosition | E | output | `ErrorID` | Yes | FbReadActualPosition.error_id (ST DINT via direct) |
| MC_ReadActualPosition | B | output | `Position` | Yes | FbReadActualPosition.value (ST LREAL via direct) |

## MC_ReadActualVelocity

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadActualVelocity | B | in_out | `Axis` | Yes | FbReadActualVelocity.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadActualVelocity | B | input | `Enable` | Yes | FbReadActualVelocity.enable (ST BOOL via direct) |
| MC_ReadActualVelocity | B | output | `Valid` | Yes | FbReadActualVelocity.valid (ST BOOL via direct) |
| MC_ReadActualVelocity | E | output | `Busy` | Yes | FbReadActualVelocity.busy (ST BOOL via direct) |
| MC_ReadActualVelocity | B | output | `Error` | Yes | FbReadActualVelocity.error (ST BOOL via direct) |
| MC_ReadActualVelocity | E | output | `ErrorID` | Yes | FbReadActualVelocity.error_id (ST DINT via direct) |
| MC_ReadActualVelocity | B | output | `Velocity` | Yes | FbReadActualVelocity.value (ST LREAL via direct) |

## MC_ReadActualTorque

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadActualTorque | B | in_out | `Axis` | Yes | FbReadActualTorque.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadActualTorque | B | input | `Enable` | Yes | FbReadActualTorque.enable (ST BOOL via direct) |
| MC_ReadActualTorque | B | output | `Valid` | Yes | FbReadActualTorque.valid (ST BOOL via direct) |
| MC_ReadActualTorque | E | output | `Busy` | Yes | FbReadActualTorque.busy (ST BOOL via direct) |
| MC_ReadActualTorque | B | output | `Error` | Yes | FbReadActualTorque.error (ST BOOL via direct) |
| MC_ReadActualTorque | E | output | `ErrorID` | Yes | FbReadActualTorque.error_id (ST DINT via direct) |
| MC_ReadActualTorque | B | output | `Torque` | Yes | FbReadActualTorque.value (ST LREAL via direct) |

## MC_ReadStatus

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadStatus | B | in_out | `Axis` | Yes | FbReadStatus.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadStatus | B | input | `Enable` | Yes | FbReadStatus.enable (ST BOOL via direct) |
| MC_ReadStatus | B | output | `Valid` | Yes | FbReadStatus.valid (ST BOOL via direct) |
| MC_ReadStatus | E | output | `Busy` | Yes | FbReadStatus.busy (ST BOOL via direct) |
| MC_ReadStatus | B | output | `Error` | Yes | FbReadStatus.error (ST BOOL via direct) |
| MC_ReadStatus | E | output | `ErrorID` | Yes | FbReadStatus.error_id (ST DINT via direct) |
| MC_ReadStatus | B | output | `ErrorStop` | Yes | FbReadStatus.error_stop (ST BOOL via direct) |
| MC_ReadStatus | B | output | `Disabled` | Yes | FbReadStatus.disabled (ST BOOL via direct) |
| MC_ReadStatus | B | output | `Stopping` | Yes | FbReadStatus.stopping (ST BOOL via direct) |
| MC_ReadStatus | E | output | `Homing` | Yes | FbReadStatus.homing (ST BOOL via direct) |
| MC_ReadStatus | B | output | `Standstill` | Yes | FbReadStatus.standstill (ST BOOL via direct) |
| MC_ReadStatus | E | output | `DiscreteMotion` | Yes | FbReadStatus.discrete_motion (ST BOOL via direct) |
| MC_ReadStatus | E | output | `ContinuousMotion` | Yes | FbReadStatus.continuous_motion (ST BOOL via direct) |
| MC_ReadStatus | E | output | `SynchronizedMotion` | Yes | FbReadStatus.synchronized_motion (ST BOOL via direct) |

## MC_ReadMotionState

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadMotionState | B | in_out | `Axis` | Yes | FbReadMotionState.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadMotionState | B | input | `Enable` | Yes | FbReadMotionState.enable (ST BOOL via direct) |
| MC_ReadMotionState | E | input | `Source` | Yes | FbReadMotionState.source (ST MC_MASTER_VALUE_SOURCE via direct) |
| MC_ReadMotionState | B | output | `Valid` | Yes | FbReadMotionState.valid (ST BOOL via direct) |
| MC_ReadMotionState | E | output | `Busy` | Yes | FbReadMotionState.busy (ST BOOL via direct) |
| MC_ReadMotionState | B | output | `Error` | Yes | FbReadMotionState.error (ST BOOL via direct) |
| MC_ReadMotionState | E | output | `ErrorID` | Yes | FbReadMotionState.error_id (ST DINT via direct) |
| MC_ReadMotionState | E | output | `ConstantVelocity` | Yes | FbReadMotionState.constant_velocity (ST BOOL via direct) |
| MC_ReadMotionState | E | output | `Accelerating` | Yes | FbReadMotionState.accelerating (ST BOOL via direct) |
| MC_ReadMotionState | E | output | `Decelerating` | Yes | FbReadMotionState.decelerating (ST BOOL via direct) |
| MC_ReadMotionState | E | output | `DirectionPositive` | Yes | FbReadMotionState.direction_positive (ST BOOL via direct) |
| MC_ReadMotionState | E | output | `DirectionNegative` | Yes | FbReadMotionState.direction_negative (ST BOOL via direct) |

## MC_ReadAxisInfo

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadAxisInfo | B | in_out | `Axis` | Yes | FbReadAxisInfo.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadAxisInfo | B | input | `Enable` | Yes | FbReadAxisInfo.enable (ST BOOL via direct) |
| MC_ReadAxisInfo | B | output | `Valid` | Yes | FbReadAxisInfo.valid (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `Busy` | Yes | FbReadAxisInfo.busy (ST BOOL via direct) |
| MC_ReadAxisInfo | B | output | `Error` | Yes | FbReadAxisInfo.error (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `ErrorID` | Yes | FbReadAxisInfo.error_id (ST DINT via direct) |
| MC_ReadAxisInfo | E | output | `HomeAbsSwitch` | Yes | FbReadAxisInfo.home_abs_switch (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `LimitSwitchPos` | Yes | FbReadAxisInfo.limit_switch_pos (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `LimitSwitchNeg` | Yes | FbReadAxisInfo.limit_switch_neg (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `Simulation` | Yes | FbReadAxisInfo.simulation (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `CommunicationReady` | Yes | FbReadAxisInfo.communication_ready (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `ReadyForPowerOn` | Yes | FbReadAxisInfo.ready_for_power_on (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `PowerOn` | Yes | FbReadAxisInfo.power_on (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `IsHomed` | Yes | FbReadAxisInfo.is_homed (ST BOOL via direct) |
| MC_ReadAxisInfo | E | output | `AxisWarning` | Yes | FbReadAxisInfo.axis_warning (ST BOOL via direct) |

## MC_ReadAxisError

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_ReadAxisError | B | in_out | `Axis` | Yes | FbReadAxisError.axis_ref (ST AXIS_REF via binding_ref) |
| MC_ReadAxisError | B | input | `Enable` | Yes | FbReadAxisError.enable (ST BOOL via direct) |
| MC_ReadAxisError | B | output | `Valid` | Yes | FbReadAxisError.valid (ST BOOL via direct) |
| MC_ReadAxisError | E | output | `Busy` | Yes | FbReadAxisError.busy (ST BOOL via direct) |
| MC_ReadAxisError | B | output | `Error` | Yes | FbReadAxisError.error (ST BOOL via direct) |
| MC_ReadAxisError | B | output | `ErrorID` | Yes | FbReadAxisError.error_id (ST DINT via direct) |
| MC_ReadAxisError | E | output | `AxisErrorID` | Yes | FbReadAxisError.axis_error_id (ST DINT via direct) |

## MC_Reset

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_Reset | B | in_out | `Axis` | Yes | FbReset.axis_ref (ST AXIS_REF via binding_ref) |
| MC_Reset | B | input | `Execute` | Yes | FbReset.execute (ST BOOL via direct) |
| MC_Reset | B | output | `Done` | Yes | FbReset.outputs.done (ST BOOL via direct) |
| MC_Reset | E | output | `Busy` | Yes | FbReset.outputs.busy (ST BOOL via direct) |
| MC_Reset | B | output | `Error` | Yes | FbReset.outputs.error (ST BOOL via direct) |
| MC_Reset | E | output | `ErrorID` | Yes | FbReset.outputs.error_id (ST DINT via direct) |

## MC_DigitalCamSwitch

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_DigitalCamSwitch | B | in_out | `Axis` | Yes | FbDigitalCamSwitch.axis_ref (ST AXIS_REF via binding_ref) |
| MC_DigitalCamSwitch | B | in_out | `Switches` | Yes | FbDigitalCamSwitch.switches (ST MC_CAM_SWITCH_TABLE_VIEW via direct) -- fixed-capacity 1..8 actions across 1..4 digital tracks in scan domain (KB-022) |
| MC_DigitalCamSwitch | E | in_out | `Outputs` | Yes | FbDigitalCamSwitch.outputs (ST MC_CAM_SWITCH_OUTPUTS_VIEW via direct) -- fixed-capacity 1..4 boolean track outputs view (KB-022) |
| MC_DigitalCamSwitch | E | in_out | `TrackOptions` | Yes | FbDigitalCamSwitch.track_options (ST MC_CAM_TRACK_OPTIONS_VIEW via direct) -- fixed-capacity 1..4 on/off compensation options in integer nanoseconds (KB-022) |
| MC_DigitalCamSwitch | B | input | `Enable` | Yes | FbDigitalCamSwitch.enable (ST BOOL via direct) |
| MC_DigitalCamSwitch | E | input | `EnableMask` | Yes | FbDigitalCamSwitch.enable_mask (ST UDINT via direct) |
| MC_DigitalCamSwitch | E | input | `ValueSource` | Yes | FbDigitalCamSwitch.value_source (ST MC_MASTER_VALUE_SOURCE via direct) |
| MC_DigitalCamSwitch | B | output | `InOperation` | Yes | FbDigitalCamSwitch.in_operation (ST BOOL via direct) |
| MC_DigitalCamSwitch | E | output | `Busy` | Yes | FbDigitalCamSwitch.busy (ST BOOL via direct) |
| MC_DigitalCamSwitch | B | output | `Error` | Yes | FbDigitalCamSwitch.error (ST BOOL via direct) |
| MC_DigitalCamSwitch | E | output | `ErrorID` | Yes | FbDigitalCamSwitch.error_id (ST DINT via direct) |

## MC_TouchProbe

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_TouchProbe | B | in_out | `Axis` | Yes | FbTouchProbe.axis_ref (ST AXIS_REF via binding_ref) |
| MC_TouchProbe | E | in_out | `TriggerInput` | Yes | FbTouchProbe.trigger_input (ST ULINT via direct) -- fixed digital channel evaluated in scan cycle without hardware timestamp offload (KB-022) |
| MC_TouchProbe | B | input | `Execute` | Yes | FbTouchProbe.execute (ST BOOL via direct) |
| MC_TouchProbe | E | input | `WindowOnly` | Yes | FbTouchProbe.window_only (ST BOOL via direct) |
| MC_TouchProbe | E | input | `FirstPosition` | Yes | FbTouchProbe.first_position (ST LREAL via direct) |
| MC_TouchProbe | E | input | `LastPosition` | Yes | FbTouchProbe.last_position (ST LREAL via direct) |
| MC_TouchProbe | B | output | `Done` | Yes | FbTouchProbe.outputs.done (ST BOOL via direct) |
| MC_TouchProbe | E | output | `Busy` | Yes | FbTouchProbe.outputs.busy (ST BOOL via direct) |
| MC_TouchProbe | E | output | `CommandAborted` | Yes | FbTouchProbe.outputs.command_aborted (ST BOOL via direct) |
| MC_TouchProbe | B | output | `Error` | Yes | FbTouchProbe.outputs.error (ST BOOL via direct) |
| MC_TouchProbe | E | output | `ErrorID` | Yes | FbTouchProbe.outputs.error_id (ST DINT via direct) |
| MC_TouchProbe | B | output | `RecordedPosition` | Yes | FbTouchProbe.recorded_position (ST LREAL via direct) -- scan-cycle captured position while drive latch verification lives in adapters (KB-022 KB-120) |

## MC_AbortTrigger

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_AbortTrigger | B | in_out | `Axis` | Yes | FbAbortTrigger.axis_ref (ST AXIS_REF via binding_ref) |
| MC_AbortTrigger | E | in_out | `TriggerInput` | Yes | FbAbortTrigger.trigger_input (ST ULINT via direct) |
| MC_AbortTrigger | B | input | `Execute` | Yes | FbAbortTrigger.execute (ST BOOL via direct) |
| MC_AbortTrigger | B | output | `Done` | Yes | FbAbortTrigger.outputs.done (ST BOOL via direct) |
| MC_AbortTrigger | E | output | `Busy` | Yes | FbAbortTrigger.outputs.busy (ST BOOL via direct) -- remains false for immediate single-cycle probe disarm |
| MC_AbortTrigger | B | output | `Error` | Yes | FbAbortTrigger.outputs.error (ST BOOL via direct) |
| MC_AbortTrigger | E | output | `ErrorID` | Yes | FbAbortTrigger.outputs.error_id (ST DINT via direct) |

## MC_CamTableSelect

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_CamTableSelect | E | in_out | `Master` | Yes | FbCamTableSelect.master_ref (ST AXIS_REF via binding_ref) |
| MC_CamTableSelect | E | in_out | `Slave` | Yes | FbCamTableSelect.slave_ref (ST AXIS_REF via binding_ref) |
| MC_CamTableSelect | B | in_out | `CamTable` | Yes | FbCamTableSelect.cam_table (ST MC_CAM_TABLE_VIEW via direct) -- caller-owned 2..64 point CamTableView without external vendor repository |
| MC_CamTableSelect | B | input | `Execute` | Yes | FbCamTableSelect.execute (ST BOOL via direct) |
| MC_CamTableSelect | E | input | `Periodic` | Yes | FbCamTableSelect.periodic (ST BOOL via direct) |
| MC_CamTableSelect | E | input | `MasterAbsolute` | Yes | FbCamTableSelect.master_absolute (ST BOOL via direct) |
| MC_CamTableSelect | E | input | `SlaveAbsolute` | Yes | FbCamTableSelect.slave_absolute (ST BOOL via direct) |
| MC_CamTableSelect | E | input | `ExecutionMode` | Yes | FbCamTableSelect.execution_mode (ST MC_EXECUTION_MODE via direct) -- immediately supported and queued reports unsupported |
| MC_CamTableSelect | B | output | `Done` | Yes | FbCamTableSelect.done (ST BOOL via direct) |
| MC_CamTableSelect | E | output | `Busy` | Yes | FbCamTableSelect.busy (ST BOOL via direct) -- remains false for immediate table selection |
| MC_CamTableSelect | B | output | `Error` | Yes | FbCamTableSelect.error (ST BOOL via direct) |
| MC_CamTableSelect | E | output | `ErrorID` | Yes | FbCamTableSelect.error_id (ST DINT via direct) |
| MC_CamTableSelect | E | output | `CamTableID` | Yes | FbCamTableSelect.cam_table_id (ST UDINT via direct) |

## MC_CamIn

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_CamIn | B | in_out | `Master` | Yes | FbCamIn.master_ref (ST AXIS_REF via binding_ref) |
| MC_CamIn | B | in_out | `Slave` | Yes | FbCamIn.slave_ref (ST AXIS_REF via binding_ref) |
| MC_CamIn | B | input | `Execute` | Yes | FbCamIn.execute (ST BOOL via direct) |
| MC_CamIn | E | input | `ContinuousUpdate` | Yes | FbCamIn.continuous_update (ST BOOL via direct) |
| MC_CamIn | E | input | `MasterOffset` | Yes | FbCamIn.master_offset (ST LREAL via direct) |
| MC_CamIn | E | input | `SlaveOffset` | Yes | FbCamIn.slave_offset (ST LREAL via direct) |
| MC_CamIn | E | input | `MasterScaling` | Yes | FbCamIn.master_scaling (ST LREAL via direct) |
| MC_CamIn | E | input | `SlaveScaling` | Yes | FbCamIn.slave_scaling (ST LREAL via direct) |
| MC_CamIn | E | input | `MasterStartDistance` | Yes | FbCamIn.master_start_distance (ST LREAL via direct) |
| MC_CamIn | E | input | `MasterSyncPosition` | Yes | FbCamIn.master_sync_position (ST LREAL via direct) |
| MC_CamIn | E | input | `StartMode` | Yes | FbCamIn.start_mode (ST MC_CAM_START_MODE via direct) -- absolute and relative supported while ramp_in reports unsupported |
| MC_CamIn | E | input | `MasterValueSource` | Yes | FbCamIn.master_value_source (ST MC_MASTER_VALUE_SOURCE via direct) |
| MC_CamIn | E | input | `CamTableID` | Yes | FbCamIn.cam_table_id (ST UDINT via direct) |
| MC_CamIn | E | input | `BufferMode` | Yes | FbCamIn.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_CamIn | B | output | `InSync` | Yes | FbCamIn.in_sync (ST BOOL via direct) |
| MC_CamIn | E | output | `Busy` | Yes | FbCamIn.outputs.busy (ST BOOL via direct) |
| MC_CamIn | E | output | `Active` | Yes | FbCamIn.outputs.active (ST BOOL via direct) |
| MC_CamIn | E | output | `CommandAborted` | Yes | FbCamIn.outputs.command_aborted (ST BOOL via direct) |
| MC_CamIn | B | output | `Error` | Yes | FbCamIn.outputs.error (ST BOOL via direct) |
| MC_CamIn | E | output | `ErrorID` | Yes | FbCamIn.outputs.error_id (ST DINT via direct) |
| MC_CamIn | E | output | `EndOfProfile` | Yes | FbCamIn.end_of_profile (ST BOOL via direct) |

## MC_CamOut

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_CamOut | B | in_out | `Slave` | Yes | FbCamOut.axis_ref (ST AXIS_REF via binding_ref) |
| MC_CamOut | B | input | `Execute` | Yes | FbCamOut.execute (ST BOOL via direct) |
| MC_CamOut | B | output | `Done` | Yes | FbCamOut.done (ST BOOL via direct) |
| MC_CamOut | E | output | `Busy` | Yes | FbCamOut.outputs.busy (ST BOOL via direct) -- remains false for immediate single-cycle detach to ContinuousMotion (KB-079 D-14) |
| MC_CamOut | B | output | `Error` | Yes | FbCamOut.error (ST BOOL via direct) |
| MC_CamOut | E | output | `ErrorID` | Yes | FbCamOut.outputs.error_id (ST DINT via direct) |

## MC_GearIn

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_GearIn | B | in_out | `Master` | Yes | FbGearIn.master_ref (ST AXIS_REF via binding_ref) |
| MC_GearIn | B | in_out | `Slave` | Yes | FbGearIn.slave_ref (ST AXIS_REF via binding_ref) |
| MC_GearIn | B | input | `Execute` | Yes | FbGearIn.execute (ST BOOL via direct) |
| MC_GearIn | E | input | `ContinuousUpdate` | Yes | FbGearIn.continuous_update (ST BOOL via direct) |
| MC_GearIn | B | input | `RatioNumerator` | Yes | FbGearIn.ratio_numerator (ST LREAL via direct) |
| MC_GearIn | B | input | `RatioDenominator` | Yes | FbGearIn.ratio_denominator (ST LREAL via direct) |
| MC_GearIn | E | input | `MasterValueSource` | Yes | FbGearIn.master_value_source (ST MC_MASTER_VALUE_SOURCE via direct) |
| MC_GearIn | E | input | `Acceleration` | Yes | FbGearIn.acceleration (ST LREAL via direct) |
| MC_GearIn | E | input | `Deceleration` | Yes | FbGearIn.deceleration (ST LREAL via direct) |
| MC_GearIn | E | input | `Jerk` | Yes | FbGearIn.jerk (ST LREAL via direct) |
| MC_GearIn | E | input | `BufferMode` | Yes | FbGearIn.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_GearIn | B | output | `InGear` | Yes | FbGearIn.in_gear (ST BOOL via direct) |
| MC_GearIn | E | output | `Busy` | Yes | FbGearIn.outputs.busy (ST BOOL via direct) |
| MC_GearIn | E | output | `Active` | Yes | FbGearIn.outputs.active (ST BOOL via direct) |
| MC_GearIn | E | output | `CommandAborted` | Yes | FbGearIn.outputs.command_aborted (ST BOOL via direct) |
| MC_GearIn | B | output | `Error` | Yes | FbGearIn.outputs.error (ST BOOL via direct) |
| MC_GearIn | E | output | `ErrorID` | Yes | FbGearIn.outputs.error_id (ST DINT via direct) |

## MC_GearOut

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_GearOut | B | in_out | `Slave` | Yes | FbGearOut.axis_ref (ST AXIS_REF via binding_ref) |
| MC_GearOut | B | input | `Execute` | Yes | FbGearOut.execute (ST BOOL via direct) |
| MC_GearOut | B | output | `Done` | Yes | FbGearOut.done (ST BOOL via direct) |
| MC_GearOut | E | output | `Busy` | Yes | FbGearOut.outputs.busy (ST BOOL via direct) -- remains false for immediate single-cycle detach to ContinuousMotion (KB-079 D-14) |
| MC_GearOut | B | output | `Error` | Yes | FbGearOut.error (ST BOOL via direct) |
| MC_GearOut | E | output | `ErrorID` | Yes | FbGearOut.outputs.error_id (ST DINT via direct) |

## MC_GearInPos

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_GearInPos | B | in_out | `Master` | Yes | FbGearInPos.master_ref (ST AXIS_REF via binding_ref) |
| MC_GearInPos | B | in_out | `Slave` | Yes | FbGearInPos.slave_ref (ST AXIS_REF via binding_ref) |
| MC_GearInPos | B | input | `Execute` | Yes | FbGearInPos.execute (ST BOOL via direct) |
| MC_GearInPos | B | input | `RatioNumerator` | Yes | FbGearInPos.ratio_numerator (ST LREAL via direct) |
| MC_GearInPos | B | input | `RatioDenominator` | Yes | FbGearInPos.ratio_denominator (ST LREAL via direct) |
| MC_GearInPos | E | input | `MasterValueSource` | Yes | FbGearInPos.master_value_source (ST MC_MASTER_VALUE_SOURCE via direct) |
| MC_GearInPos | B | input | `MasterSyncPosition` | Yes | FbGearInPos.master_sync_position (ST LREAL via direct) |
| MC_GearInPos | B | input | `SlaveSyncPosition` | Yes | FbGearInPos.slave_sync_position (ST LREAL via direct) |
| MC_GearInPos | E | input | `SyncMode` | Yes | FbGearInPos.sync_mode (ST MC_SYNC_MODE via direct) |
| MC_GearInPos | E | input | `MasterStartDistance` | Yes | FbGearInPos.master_start_distance (ST LREAL via direct) |
| MC_GearInPos | E | input | `Velocity` | Yes | FbGearInPos.velocity (ST LREAL via direct) |
| MC_GearInPos | E | input | `Acceleration` | Yes | FbGearInPos.acceleration (ST LREAL via direct) |
| MC_GearInPos | E | input | `Deceleration` | Yes | FbGearInPos.deceleration (ST LREAL via direct) |
| MC_GearInPos | E | input | `Jerk` | Yes | FbGearInPos.jerk (ST LREAL via direct) |
| MC_GearInPos | E | input | `BufferMode` | Yes | FbGearInPos.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_GearInPos | E | output | `StartSync` | Yes | FbGearInPos.start_sync (ST BOOL via direct) |
| MC_GearInPos | B | output | `InSync` | Yes | FbGearInPos.in_sync (ST BOOL via direct) |
| MC_GearInPos | E | output | `Busy` | Yes | FbGearInPos.outputs.busy (ST BOOL via direct) |
| MC_GearInPos | E | output | `Active` | Yes | FbGearInPos.outputs.active (ST BOOL via direct) |
| MC_GearInPos | E | output | `CommandAborted` | Yes | FbGearInPos.outputs.command_aborted (ST BOOL via direct) |
| MC_GearInPos | B | output | `Error` | Yes | FbGearInPos.outputs.error (ST BOOL via direct) |
| MC_GearInPos | E | output | `ErrorID` | Yes | FbGearInPos.outputs.error_id (ST DINT via direct) |

## MC_PhasingAbsolute

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_PhasingAbsolute | B | in_out | `Master` | Yes | FbPhasingAbsolute.master_ref (ST AXIS_REF via binding_ref) |
| MC_PhasingAbsolute | B | in_out | `Slave` | Yes | FbPhasingAbsolute.slave_ref (ST AXIS_REF via binding_ref) |
| MC_PhasingAbsolute | B | input | `Execute` | Yes | FbPhasingAbsolute.execute (ST BOOL via direct) |
| MC_PhasingAbsolute | B | input | `PhaseShift` | Yes | FbPhasingAbsolute.phase_shift (ST LREAL via direct) |
| MC_PhasingAbsolute | E | input | `Velocity` | Yes | FbPhasingAbsolute.velocity (ST LREAL via direct) |
| MC_PhasingAbsolute | E | input | `Acceleration` | Yes | FbPhasingAbsolute.acceleration (ST LREAL via direct) |
| MC_PhasingAbsolute | E | input | `Deceleration` | Yes | FbPhasingAbsolute.deceleration (ST LREAL via direct) |
| MC_PhasingAbsolute | E | input | `Jerk` | Yes | FbPhasingAbsolute.jerk (ST LREAL via direct) |
| MC_PhasingAbsolute | E | input | `BufferMode` | Yes | FbPhasingAbsolute.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_PhasingAbsolute | B | output | `Done` | Yes | FbPhasingAbsolute.outputs.done (ST BOOL via direct) |
| MC_PhasingAbsolute | E | output | `Busy` | Yes | FbPhasingAbsolute.outputs.busy (ST BOOL via direct) |
| MC_PhasingAbsolute | E | output | `Active` | Yes | FbPhasingAbsolute.outputs.active (ST BOOL via direct) |
| MC_PhasingAbsolute | E | output | `CommandAborted` | Yes | FbPhasingAbsolute.outputs.command_aborted (ST BOOL via direct) |
| MC_PhasingAbsolute | B | output | `Error` | Yes | FbPhasingAbsolute.outputs.error (ST BOOL via direct) |
| MC_PhasingAbsolute | E | output | `ErrorID` | Yes | FbPhasingAbsolute.outputs.error_id (ST DINT via direct) |
| MC_PhasingAbsolute | E | output | `AbsolutePhaseShift` | Yes | FbPhasingAbsolute.absolute_phase_shift (ST LREAL via direct) |

## MC_PhasingRelative

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_PhasingRelative | B | in_out | `Master` | Yes | FbPhasingRelative.master_ref (ST AXIS_REF via binding_ref) |
| MC_PhasingRelative | B | in_out | `Slave` | Yes | FbPhasingRelative.slave_ref (ST AXIS_REF via binding_ref) |
| MC_PhasingRelative | B | input | `Execute` | Yes | FbPhasingRelative.execute (ST BOOL via direct) |
| MC_PhasingRelative | B | input | `PhaseShift` | Yes | FbPhasingRelative.phase_shift (ST LREAL via direct) |
| MC_PhasingRelative | E | input | `Velocity` | Yes | FbPhasingRelative.velocity (ST LREAL via direct) |
| MC_PhasingRelative | E | input | `Acceleration` | Yes | FbPhasingRelative.acceleration (ST LREAL via direct) |
| MC_PhasingRelative | E | input | `Deceleration` | Yes | FbPhasingRelative.deceleration (ST LREAL via direct) |
| MC_PhasingRelative | E | input | `Jerk` | Yes | FbPhasingRelative.jerk (ST LREAL via direct) |
| MC_PhasingRelative | E | input | `BufferMode` | Yes | FbPhasingRelative.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_PhasingRelative | B | output | `Done` | Yes | FbPhasingRelative.outputs.done (ST BOOL via direct) |
| MC_PhasingRelative | E | output | `Busy` | Yes | FbPhasingRelative.outputs.busy (ST BOOL via direct) |
| MC_PhasingRelative | E | output | `Active` | Yes | FbPhasingRelative.outputs.active (ST BOOL via direct) |
| MC_PhasingRelative | E | output | `CommandAborted` | Yes | FbPhasingRelative.outputs.command_aborted (ST BOOL via direct) |
| MC_PhasingRelative | B | output | `Error` | Yes | FbPhasingRelative.outputs.error (ST BOOL via direct) |
| MC_PhasingRelative | E | output | `ErrorID` | Yes | FbPhasingRelative.outputs.error_id (ST DINT via direct) |
| MC_PhasingRelative | E | output | `CoveredPhaseShift` | Yes | FbPhasingRelative.covered_phase_shift (ST LREAL via direct) |

## MC_CombineAxes

| Function block | Level | Direction | Pin | Supported | Comments |
|---|---|---|---|---|---|
| MC_CombineAxes | B | in_out | `Master1` | Yes | FbCombineAxes.master1_ref (ST AXIS_REF via binding_ref) |
| MC_CombineAxes | B | in_out | `Master2` | Yes | FbCombineAxes.master2_ref (ST AXIS_REF via binding_ref) |
| MC_CombineAxes | B | in_out | `Slave` | Yes | FbCombineAxes.slave_ref (ST AXIS_REF via binding_ref) |
| MC_CombineAxes | B | input | `Execute` | Yes | FbCombineAxes.execute (ST BOOL via direct) |
| MC_CombineAxes | E | input | `ContinuousUpdate` | Yes | FbCombineAxes.continuous_update (ST BOOL via direct) |
| MC_CombineAxes | E | input | `CombineMode` | Yes | FbCombineAxes.combine_mode (ST MC_COMBINE_MODE via direct) |
| MC_CombineAxes | E | input | `GearRationNumeratorM1` | Yes | FbCombineAxes.ratio_numerator_m1 (ST LREAL via direct) |
| MC_CombineAxes | E | input | `GearRatioDenominatorM1` | Yes | FbCombineAxes.ratio_denominator_m1 (ST LREAL via direct) |
| MC_CombineAxes | E | input | `GearRatioNumeratorM2` | Yes | FbCombineAxes.ratio_numerator_m2 (ST LREAL via direct) |
| MC_CombineAxes | E | input | `GearRatioDenominatorM2` | Yes | FbCombineAxes.ratio_denominator_m2 (ST LREAL via direct) |
| MC_CombineAxes | E | input | `MasterValueSourceM1` | Yes | FbCombineAxes.master_value_source_m1 (ST MC_MASTER_VALUE_SOURCE via direct) |
| MC_CombineAxes | E | input | `MasterValueSourceM2` | Yes | FbCombineAxes.master_value_source_m2 (ST MC_MASTER_VALUE_SOURCE via direct) |
| MC_CombineAxes | E | input | `BufferMode` | Yes | FbCombineAxes.buffer_mode (ST MC_BUFFER_MODE via enum_cast) |
| MC_CombineAxes | B | output | `InSync` | Yes | FbCombineAxes.in_sync (ST BOOL via direct) |
| MC_CombineAxes | E | output | `Busy` | Yes | FbCombineAxes.outputs.busy (ST BOOL via direct) |
| MC_CombineAxes | E | output | `Active` | Yes | FbCombineAxes.outputs.active (ST BOOL via direct) |
| MC_CombineAxes | E | output | `CommandAborted` | Yes | FbCombineAxes.outputs.command_aborted (ST BOOL via direct) |
| MC_CombineAxes | B | output | `Error` | Yes | FbCombineAxes.outputs.error (ST BOOL via direct) |
| MC_CombineAxes | E | output | `ErrorID` | Yes | FbCombineAxes.outputs.error_id (ST DINT via direct) |

