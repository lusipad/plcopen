PROGRAM GantryDemo
VAR
    StartPulse  AT %IX0.0 : BOOL;
    StopPulse   AT %IX0.1 : BOOL;
    PartPresent AT %IX0.2 : BOOL;
    ClampClosed AT %IX0.3 : BOOL;
    ClampOpened AT %IX0.4 : BOOL;
    ResetPulse  AT %IX0.5 : BOOL;
    ClampCmd      AT %QX0.0 : BOOL;
    ContourActive AT %QX0.1 : BOOL;
    CycleDone     AT %QX0.2 : BOOL;
    CycleHeld     AT %QX0.3 : BOOL;
    AlarmClampTimeout  AT %QX0.4 : BOOL;
    AlarmClampFeedback AT %QX0.5 : BOOL;

    G : GROUP_REF;
    GroupState : MC_GroupReadStatus;
    InterruptMotion : MC_GroupInterrupt;
    ContinueMotion : MC_GroupContinue;
    Move : MC_MoveLinearAbsolute;
    ClampDeadline : TON;
    Target : MC_GROUP_POSITION;
    Stage : INT;
    Segment : INT;
    ExecuteMove : BOOL;
    HoldRequested : BOOL;
    ResumeRequested : BOOL;
    NeedsContinue : BOOL;
    RequestInterrupt : BOOL;
    RequestContinue : BOOL;
    StopRequested : BOOL;
    AlarmCode : INT;
    Finished : BOOL;
    MotionError : BOOL;
    ErrorID : DINT;
END_VAR

GroupState(AxesGroup := G, Enable := TRUE);
ClampDeadline(IN := (Stage = 20) AND ClampCmd AND NOT ClampClosed
                    AND NOT HoldRequested, PT := T#250ms);
IF AlarmCode = 0 THEN
    IF ClampDeadline.Q THEN
        AlarmCode := 101;
    ELSIF (Stage = 30) AND NOT ClampClosed THEN
        AlarmCode := 102;
    END_IF;
END_IF;

(* Latch the hold before a new move can start. Keep the clamp commanded. *)
StopRequested := StopPulse OR (AlarmCode <> 0) OR
    ((Stage = 30) AND NOT (PartPresent AND ClampClosed));
RequestInterrupt := StopRequested AND NOT HoldRequested
    AND (Stage = 30) AND GroupState.GroupMoving;

IF StopRequested THEN
    IF (Stage >= 10) AND (Stage <= 40) THEN
        HoldRequested := TRUE;
        ResumeRequested := FALSE;
        NeedsContinue := NeedsContinue OR RequestInterrupt;
    END_IF;
ELSIF StartPulse THEN
    IF HoldRequested THEN
        ResumeRequested := TRUE;
    ELSIF (Stage = 0) OR (Stage = 50) THEN
        Segment := 0;
        Stage := 10;
    END_IF;
END_IF;

InterruptMotion(AxesGroup := G, Execute := RequestInterrupt,
                Deceleration := 0.035, Jerk := 0.012);
(* Reset only acknowledges the alarm. Start remains a separate action. *)
IF ResetPulse AND (AlarmCode <> 0) AND PartPresent AND ClampClosed
    AND NOT (GroupState.GroupMoving OR GroupState.GroupStopping
             OR GroupState.GroupErrorStop) THEN
    AlarmCode := 0;
END_IF;

RequestContinue := HoldRequested AND ResumeRequested AND NeedsContinue
    AND PartPresent AND ClampClosed
    AND NOT (GroupState.GroupMoving OR GroupState.GroupStopping
             OR GroupState.GroupErrorStop);
ContinueMotion(AxesGroup := G, Execute := RequestContinue);
IF HoldRequested AND ResumeRequested AND NOT GroupState.GroupErrorStop THEN
    IF ((Stage <> 30) OR (PartPresent AND ClampClosed)) AND
       (NOT NeedsContinue OR (RequestContinue AND NOT ContinueMotion.Error)) THEN
        HoldRequested := FALSE;
        ResumeRequested := FALSE;
        NeedsContinue := FALSE;
    END_IF;
END_IF;

(* Fixture feedback gates the next phase of the sequence. *)
IF NOT (HoldRequested OR MotionError) THEN
    CASE Stage OF
        10: IF PartPresent THEN Stage := 20; END_IF;
        20: IF ClampClosed AND PartPresent THEN Stage := 30; END_IF;
        30: IF Segment >= 7 THEN Stage := 40; END_IF;
        40: IF ClampOpened THEN Stage := 50; END_IF;
    END_CASE;
END_IF;

(* Approach, follow the rectangle, then retract before releasing the part. *)
Target.size := 3;
CASE Segment OF
    0: Target.value[0] := 22.0;
       Target.value[1] := 16.0;
       Target.value[2] := 9.0;
    1: Target.value[2] := 0.0;
    2: Target.value[0] := 92.0;
    3: Target.value[1] := 58.0;
    4: Target.value[0] := 22.0;
    5: Target.value[1] := 16.0;
    6: Target.value[2] := 18.0;
END_CASE;

ExecuteMove := (Stage = 30) AND (Segment < 7) AND NOT Move.Done
    AND (ExecuteMove OR (NOT (HoldRequested OR MotionError)
                         AND PartPresent AND ClampClosed));
Move(AxesGroup := G, Execute := ExecuteMove,
     Position := Target, Velocity := 0.45,
     Acceleration := 0.035, Deceleration := 0.035,
     Jerk := 0.012, CoordSystem := MC_COORD_SYSTEM#acs,
     BufferMode := MC_BUFFER_MODE#aborting);

IF Move.Done THEN
    Segment := Segment + 1;
END_IF;
IF Move.Error THEN
    MotionError := TRUE;
    ErrorID := Move.ErrorID;
ELSIF InterruptMotion.Error THEN
    MotionError := TRUE;
    ErrorID := InterruptMotion.ErrorID;
ELSIF ContinueMotion.Error THEN
    MotionError := TRUE;
    ErrorID := ContinueMotion.ErrorID;
END_IF;

ClampCmd := ((Stage = 20) AND PartPresent) OR (Stage = 30);
ContourActive := (Stage = 30) AND NOT (HoldRequested OR MotionError);
Finished := Stage = 50;
CycleDone := Finished;
CycleHeld := HoldRequested
    AND NOT (GroupState.GroupMoving OR GroupState.GroupStopping);
AlarmClampTimeout := AlarmCode = 101;
AlarmClampFeedback := AlarmCode = 102;
END_PROGRAM
