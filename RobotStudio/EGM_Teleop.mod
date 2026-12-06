
MODULE EGM_Teleop

    ! ===== TOOL CALIBRATED =====
    TASK PERS tooldata telePointer :=
        [TRUE,
            [[-1.92697,-4.78986,166.486],
             [1,0,0,0]],
            [0.8,
             [-3.7,-21.1,-19.9],
             [1,0,0,0],
             0.009,0.007,0.023]];

    ! ===== REAL ROBOT HOME =====
    LOCAL PERS jointtarget teleopHome :=
        [[1.00906,16.6521,32.7461,
          2.10562,39.6941,-1.63639],
         [9E9,9E9,9E9,9E9,9E9,9E9]];

    ! ===== TCP REFERENCE =====
    LOCAL PERS robtarget telePointerPose :=
        [[459.615,9.11626,264.74],
         [0.0079587,-0.00902655,
          0.999858,0.0117978],
         [0,0,-1,0],
         [9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];

    ! ===== EGM CONFIGURATION =====
    LOCAL CONST egm_minmax linRange := [-1,1];
    LOCAL CONST egm_minmax rotRange := [-2,2];

    LOCAL VAR pose corrFrame :=
        [[0,0,0],[1,0,0,0]];

    LOCAL VAR pose sensorFrame :=
        [[0,0,0],[1,0,0,0]];

    PROC main()
        TPWrite "EGM Teleoperation System Ready";
        TPWrite "Select a test routine manually";
    ENDPROC

    ! Save current joints
    PROC SaveHome()
        teleopHome := CJointT();
        TPWrite "Home saved";
    ENDPROC


    ! Move to saved Home - explicit operator action
    PROC GoHome()
        TPWrite "Speed override: " + NumToStr(CSpeedOverride(), 0) + "%";
        MoveAbsJ teleopHome, v50, fine, telePointer;
        TPWrite "Home reached";
    ENDPROC


    ! Read calibrated TCP (no movement)
    PROC ReadTCP()
        telePointerPose :=
            CRobT(\Tool:=telePointer \WObj:=wobj0);

        TPWrite "TCP captured";
    ENDPROC


    ! EGM feedback streaming - no EGMRunPose
    PROC StreamPointer()
        VAR egmident egmID;

        EGMGetId egmID;

        EGMSetupUC ROB_1, egmID,
            "default", "UCdevice"
            \Pose \CommTimeout:=60;

        EGMActPose egmID
            \StreamStart
            \Tool:=telePointer
            \WObj:=wobj0,
            corrFrame, EGM_FRAME_WOBJ,
            sensorFrame, EGM_FRAME_WOBJ
            \x:=linRange
            \y:=linRange
            \z:=linRange
            \rx:=rotRange
            \ry:=rotRange
            \rz:=rotRange
            \LpFilter:=4
            \SampleRate:=16;

        TPWrite "EGM stream started";

        WaitTime 80;

        EGMStreamStop egmID;
        EGMReset egmID;

        TPWrite "EGM stream stopped";
    ENDPROC

    PROC DirectPoseVirtual()
        VAR egmident egmID;

        EGMGetId egmID;
        EGMSetupUC ROB_1, egmID, "teleop", "UCdevice" \Pose \CommTimeout:=60;

        EGMActPose egmID
            \Tool:=telePointer
            \WObj:=wobj0,
            corrFrame, EGM_FRAME_WOBJ,
            sensorFrame, EGM_FRAME_WOBJ
            \x:=linRange
            \y:=linRange
            \z:=linRange
            \rx:=rotRange
            \ry:=rotRange
            \rz:=rotRange
            \LpFilter:=10
            \SampleRate:=4 
            \MaxSpeedDeviation:=40;

        TPWrite "EGM Pose Guidance active - VC only";
        EGMRunPose egmID, EGM_STOP_HOLD
            \x \y \z \rx \ry \rz
            \CondTime:=60
            \RampInTime:=0.10;
        EGMReset egmID;
        TPWrite "EGM Pose Guidance finished";
    ENDPROC

ENDMODULE
