' C4Check_Sim, Virtual 1 ONLY. Manual start. No external command text.
Global Long m3Seq, m3Ack, m3Phase
Global String m3Dir$

Function M3Sync
    Long m3ID, m3Stamp, m3Kind
    Double qa, qb, qc, qd, qe, qf
    String m3File$
    Print "M3 dry run / model", CtrlInfo(4), RobotInfo$(1)
    If CtrlInfo(4) <> 1 Or RobotInfo$(1) <> "C4-A601S" Then
        Exit Function
    EndIf
    m3Dir$ = "C:\Users\robotAdmin\Desktop\Transfer\M3Sync\"
    m3File$ = m3Dir$ + "request.csv"
    If FileExists(m3File$) Then
        Print "Remove stale request before restart"
        Exit Function
    EndIf
    m3Seq = 0
    m3Ack = 0
    m3Phase = 0
    Tool 0
    Xqt M3Publish
    OnErr GoTo readFail
    Do
readNext:
        Wait 0.05
        If FileExists(m3File$) Then
            Wait 0.08
            If FileExists(m3File$) Then
                ROpen m3File$ As #33
                Input #33, m3ID, m3Stamp, m3Kind, qa, qb, qc, qd, qe, qf
                Close #33
                If m3ID > m3Ack And m3Stamp <= m3Seq And m3Stamp >= m3Seq - 15 Then
                    m3Ack = m3ID
                    m3Phase = -1
                    If m3Kind = 0 Then
                        m3Phase = 3
                        Wait 0.3
                        Exit Do
                    EndIf
                    If m3Kind = 1 And CtrlInfo(4) = 1 And RobotInfo$(1) = "C4-A601S" Then
                        If Abs(qa) <= 170 And qb >= -160 And qb <= 65 And qc >= -51 And qc <= 225 And Abs(qd) <= 200 And Abs(qe) <= 135 And Abs(qf) <= 360 Then
                            If TargetOK(JA(qa, qb, qc, qd, qe, qf)) Then
                                m3Phase = 1
                                Motor On
                                Power Low
                                Speed 10
                                Accel 10, 10
                                Go JA(qa, qb, qc, qd, qe, qf)
                                Motor Off
                                m3Phase = 2
                            EndIf
                        EndIf
                    EndIf
                EndIf
                Wait 0.05
            EndIf
        EndIf
    Loop
    Exit Function
readFail:
    If Err = 7203 And m3Phase <> 1 Then
        EResume readNext
    EndIf
    Print "M3 stopped", Err
    m3Phase = 3
Fend

Function M3Publish
    String s1$, s2$
    OnErr GoTo writeFail
    Do
        m3Seq = m3Seq + 1
        s1$ = Str$(Agl(1)) + "," + Str$(Agl(2)) + "," + Str$(Agl(3)) + "," + Str$(Agl(4)) + "," + Str$(Agl(5)) + "," + Str$(Agl(6))
        s2$ = Str$(CX(Here)) + "," + Str$(CY(Here)) + "," + Str$(CZ(Here)) + "," + Str$(CU(Here)) + "," + Str$(CV(Here)) + "," + Str$(CW(Here))
        WOpen m3Dir$ + "state.csv" As #34
        Print #34, "M3V1,", m3Seq, ",", m3Ack, ",", m3Phase, ",", CtrlInfo(4), ",", RobotInfo$(1)
        Print #34, s1$
        Print #34, s2$
        Close #34
        If m3Phase = 3 Then
            Exit Do
        EndIf
        Wait 0.1
    Loop
    Exit Function
writeFail:
    If Err = 7203 Then
        Wait 0.02
        EResume
    EndIf
    Print "M3 publish stopped", Err
Fend
