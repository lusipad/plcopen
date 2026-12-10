PROGRAM Toolpath
VAR
    G : GROUP_REF;
    Move : MC_MoveLinearAbsolute;
    Target : MC_GROUP_POSITION;
    Segment : INT;
    ExecuteMove : BOOL;
    Finished : BOOL;
    MotionError : BOOL;
    ErrorID : DINT;
END_VAR

(* The target retains the other coordinates between segments. *)
Target.size := 3;
CASE Segment OF
    0: Target.value[0] := 12.0;
    1: Target.value[1] := 8.0;
    2: Target.value[0] := 4.0;
       Target.value[2] := 6.0;
END_CASE;

ExecuteMove := (Segment < 3) AND NOT Move.Done;
Move(AxesGroup := G, Execute := ExecuteMove, Position := Target,
     Velocity := 0.2, Acceleration := 0.02,
     Deceleration := 0.02, Jerk := 0.01,
     CoordSystem := MC_COORD_SYSTEM#acs,
     BufferMode := MC_BUFFER_MODE#aborting);
IF Move.Done THEN
    Segment := Segment + 1;
END_IF;
Finished := Segment >= 3;
MotionError := Move.Error;
ErrorID := Move.ErrorID;
END_PROGRAM
