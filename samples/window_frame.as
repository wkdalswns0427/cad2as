.PROGRAM frame1()
; ------------------------------------------------------------
; frame1  Window frame 1200 x 900, both sides
; drawing  window_frame.step  9c5c43750e19
; written  2026-12-01 14:29  cad2as 1.2.0
; robot    BA006L  9 axes  AS for E/F controller
;
; BEFORE THE FIRST RUN
; 1 TOOL must be the wire tip with +Z along the wire
;   planned TOOL: 0 35.9 544.9 90 21.8 -90
; 2 Front face: touch with the wire tip, HERE
;   HERE frame1.o1   drawing 0 0 50
;   HERE frame1.x1   drawing 1200 0 50
;   HERE frame1.y1   drawing 0 900 50
; 3 Back face, positioner turned 180: touch with the wire tip, HERE
;   HERE frame1.o2   drawing 0 0 0
;   HERE frame1.x2   drawing 1200 0 0
;   HERE frame1.y2   drawing 0 900 0
; 4 run frame1.cal and check the printed distances
; 5 run frame1.prf slowly: nothing on, 10 mm off the seams
;   (every run starts with a joint move to the home pose)
; 6 run frame1 with WELD OFF, then weld
;
; To load a newer version first delete the programs only:
; DELETE/P frame1,frame1.prf,frame1.run,frame1.cal,frame1.init
; DELETE/P frame1.chk1,frame1.chk2,frame1.w1,frame1.w2,frame1.w3
; DELETE/P frame1.w4,frame1.w5,frame1.w6,frame1.w7,frame1.w8
; DELETE/P frame1.w9,frame1.w10,frame1.w11,frame1.w12,frame1.w13
; DELETE/P frame1.w14,frame1.w15,frame1.w16,frame1.w17,frame1.w18
; DELETE/P frame1.w19,frame1.w20,frame1.w21,frame1.w22,frame1.w23
; DELETE/P frame1.w24,frame1.w25,frame1.w26,frame1.w27,frame1.w28
; DELETE/P frame1.w29,frame1.w30,frame1.w31,frame1.w32
; Never use DELETE without /P: it also erases the taught points.
; ------------------------------------------------------------
  frame1.dry = 0
  CALL frame1.run
.END
.PROGRAM frame1.prf()
; proof run: every weld is followed 10 mm off, nothing on
  frame1.dry = 1
  CALL frame1.run
.END
.PROGRAM frame1.run()
; the whole job: home, air moves and welds in order
  CALL frame1.init
; ---- setup 1: Front face
  HERE #frame1.j
  DECOMPOSE frame1.x[1] = #frame1.j
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,frame1.x[7],frame1.x[8],frame1.x[9])
  BREAK
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 24
    POINT/EXT frame1.v1[.i] = frame1.now
  END
  CALL frame1.w1
  CALL frame1.w2
  CALL frame1.w3
  CALL frame1.w4
  CALL frame1.w5
  CALL frame1.w6
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE frame1.wf1+frame1.v1[1]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[2]
  CALL frame1.w7
  CALL frame1.w8
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE frame1.wf1+frame1.v1[3]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[4]
  CALL frame1.w9
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE frame1.wf1+frame1.v1[5]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[6]
  CALL frame1.w10
  SPEED 250 MM/S ALWAYS
  ACCURACY 10 ALWAYS
  LMOVE frame1.wf1+frame1.v1[7]
  CALL frame1.w11
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE frame1.wf1+frame1.v1[8]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[9]
  CALL frame1.w12
  SPEED 250 MM/S ALWAYS
  ACCURACY 10 ALWAYS
  LMOVE frame1.wf1+frame1.v1[10]
  SPEED 20 ALWAYS
  JMOVE frame1.wf1+frame1.v1[11]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[12]
  CALL frame1.w13
  SPEED 250 MM/S ALWAYS
  ACCURACY 10 ALWAYS
  LMOVE frame1.wf1+frame1.v1[13]
  CALL frame1.w14
  CALL frame1.w15
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE frame1.wf1+frame1.v1[14]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[15]
  CALL frame1.w16
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE frame1.wf1+frame1.v1[16]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[17]
  CALL frame1.w17
  CALL frame1.w18
  CALL frame1.w19
  SPEED 250 MM/S ALWAYS
  ACCURACY 10 ALWAYS
  LMOVE frame1.wf1+frame1.v1[18]
  SPEED 20 ALWAYS
  JMOVE frame1.wf1+frame1.v1[19]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[20]
  CALL frame1.w20
  SPEED 250 MM/S ALWAYS
  ACCURACY 10 ALWAYS
  LMOVE frame1.wf1+frame1.v1[21]
  SPEED 20 ALWAYS
  JMOVE frame1.wf1+frame1.v1[22]
  SPEED 250 MM/S ALWAYS
  LMOVE frame1.wf1+frame1.v1[23]
  CALL frame1.w21
  SPEED 250 MM/S ALWAYS
  ACCURACY 10 ALWAYS
  LMOVE frame1.wf1+frame1.v1[24]
  SPEED 20 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,frame1.x[7],frame1.x[8],frame1.x[9])
  BREAK
; ---- setup 2: Back face, positioner turned 180
  TYPE "frame1: prepare Back face, positioner turned 1, then CONTINUE"
  PAUSE
  HERE #frame1.j
  DECOMPOSE frame1.x[1] = #frame1.j
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,frame1.x[7],frame1.x[8],frame1.x[9])
  BREAK
  CALL frame1.chk2
  CALL frame1.w22
  CALL frame1.w23
  CALL frame1.w24
  CALL frame1.w25
  CALL frame1.w26
  CALL frame1.w27
  CALL frame1.w28
  CALL frame1.w29
  CALL frame1.w30
  CALL frame1.w31
  CALL frame1.w32
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,frame1.x[7],frame1.x[8],frame1.x[9])
  BREAK
  TYPE "frame1 finished"
.END
.PROGRAM frame1.cal()
; run after teaching the corners: checks them against the drawing and sets the work frames
  CALL frame1.init
; setup 1: Front face
  frame1.sig1 = 0
  frame1.dox = DISTANCE(frame1.o1,frame1.x1)
  TYPE "frame1 setup 1  O-X taught ",frame1.dox,"  drawing 1200.0"
  frame1.doy = DISTANCE(frame1.o1,frame1.y1)
  TYPE "frame1 setup 1  O-Y taught ",frame1.doy,"  drawing 900.0"
  frame1.dxy = DISTANCE(frame1.x1,frame1.y1)
  TYPE "frame1 setup 1  X-Y taught ",frame1.dxy,"  drawing 1500.0"
  IF ABS(frame1.dox-1200.00)>3 THEN
    TYPE "frame1 STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(frame1.doy-900.00)>3 THEN
    TYPE "frame1 STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(frame1.dxy-1500.00)>3 THEN
    TYPE "frame1 STOP: the taught corners do not match the drawing"
    HALT
  END
; where the track and positioners stood; they must not move between the corners
  frame1.e1[7] = DEXT(frame1.o1,7)
  IF ABS(DEXT(frame1.x1,7)-frame1.e1[7])+ABS(DEXT(frame1.y1,7)-frame1.e1[7])>0.5 THEN
    TYPE "frame1 STOP: JT7 moved while the corners of setup 1 were touched"
    HALT
  END
  frame1.e1[8] = DEXT(frame1.o1,8)
  IF ABS(DEXT(frame1.x1,8)-frame1.e1[8])+ABS(DEXT(frame1.y1,8)-frame1.e1[8])>0.05 THEN
    TYPE "frame1 STOP: JT8 moved while the corners of setup 1 were touched"
    HALT
  END
  frame1.e1[9] = DEXT(frame1.o1,9)
  IF ABS(DEXT(frame1.x1,9)-frame1.e1[9])+ABS(DEXT(frame1.y1,9)-frame1.e1[9])>0.05 THEN
    TYPE "frame1 STOP: JT9 moved while the corners of setup 1 were touched"
    HALT
  END
  POINT frame1.wf1 = FRAME(frame1.o1,frame1.x1,frame1.y1,frame1.o1)
  frame1.sig1 = 606864
  TYPE "frame1 setup 1 frame OK"
; setup 2: Back face, positioner turned 180
  frame1.sig2 = 0
  frame1.dox = DISTANCE(frame1.o2,frame1.x2)
  TYPE "frame1 setup 2  O-X taught ",frame1.dox,"  drawing 1200.0"
  frame1.doy = DISTANCE(frame1.o2,frame1.y2)
  TYPE "frame1 setup 2  O-Y taught ",frame1.doy,"  drawing 900.0"
  frame1.dxy = DISTANCE(frame1.x2,frame1.y2)
  TYPE "frame1 setup 2  X-Y taught ",frame1.dxy,"  drawing 1500.0"
  IF ABS(frame1.dox-1200.00)>3 THEN
    TYPE "frame1 STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(frame1.doy-900.00)>3 THEN
    TYPE "frame1 STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(frame1.dxy-1500.00)>3 THEN
    TYPE "frame1 STOP: the taught corners do not match the drawing"
    HALT
  END
; where the track and positioners stood; they must not move between the corners
  frame1.e2[7] = DEXT(frame1.o2,7)
  IF ABS(DEXT(frame1.x2,7)-frame1.e2[7])+ABS(DEXT(frame1.y2,7)-frame1.e2[7])>0.5 THEN
    TYPE "frame1 STOP: JT7 moved while the corners of setup 2 were touched"
    HALT
  END
  frame1.e2[8] = DEXT(frame1.o2,8)
  IF ABS(DEXT(frame1.x2,8)-frame1.e2[8])+ABS(DEXT(frame1.y2,8)-frame1.e2[8])>0.05 THEN
    TYPE "frame1 STOP: JT8 moved while the corners of setup 2 were touched"
    HALT
  END
  frame1.e2[9] = DEXT(frame1.o2,9)
  IF ABS(DEXT(frame1.x2,9)-frame1.e2[9])+ABS(DEXT(frame1.y2,9)-frame1.e2[9])>0.05 THEN
    TYPE "frame1 STOP: JT9 moved while the corners of setup 2 were touched"
    HALT
  END
  POINT frame1.wf2 = FRAME(frame1.o2,frame1.x2,frame1.y2,frame1.o2)
  frame1.sig2 = 199494
  TYPE "frame1 setup 2 frame OK"
.END
.PROGRAM frame1.init()
; stops if the active TOOL is not the planned one, then sets the weld conditions
  POINT frame1.ta = TOOL
  POINT frame1.tb = frame1.ta+frame1.lev
  POINT frame1.tc = frame1.tool+frame1.lev
  IF DISTANCE(frame1.tb,frame1.tc)>3 THEN
    TYPE "frame1 STOP: active TOOL is not the planned TOOL"
    HALT
  END
; schedule 1: Fillet, 3 mm wall
  W1SET 1 = 50,150,19.5,0,0,0
  W2SET 1 = 0.4,110,17.5
; schedule 2: Butt / mitre, 3 mm wall
  W1SET 2 = 45,135,18.5,0,0,0
  W2SET 2 = 0.4,100,17
; schedule 3: Outside corner
  W1SET 3 = 55,130,18.5,0,0,0
  W2SET 3 = 0.3,100,17
.END
.PROGRAM frame1.chk1()
; setup 1: stops unless its frame was taught for exactly these corners
  IF frame1.sig1<>606864 THEN
    TYPE "frame1 STOP: teach setup 1 and run frame1.cal"
    HALT
  END
; waits until the track and positioners are where they were when the corners were touched
  frame1.bad = 1
  WHILE frame1.bad==1 DO
    HERE #frame1.j
    DECOMPOSE frame1.x[1] = #frame1.j
    frame1.bad = 0
    IF ABS(frame1.x[7]-frame1.e1[7])>0.5 THEN
      TYPE "frame1: JT7 is at ",frame1.x[7],", the corners were touched at ",frame1.e1[7]
      frame1.bad = 1
    END
    IF ABS(frame1.x[8]-frame1.e1[8])>0.05 THEN
      TYPE "frame1: JT8 is at ",frame1.x[8],", the corners were touched at ",frame1.e1[8]
      frame1.bad = 1
    END
    IF ABS(frame1.x[9]-frame1.e1[9])>0.05 THEN
      TYPE "frame1: JT9 is at ",frame1.x[9],", the corners were touched at ",frame1.e1[9]
      frame1.bad = 1
    END
    IF frame1.bad==1 THEN
      TYPE "frame1: move it there, then CONTINUE. Or stop, touch the corners again, run frame1.cal"
      PAUSE
    END
  END
.END
.PROGRAM frame1.chk2()
; setup 2: stops unless its frame was taught for exactly these corners
  IF frame1.sig2<>199494 THEN
    TYPE "frame1 STOP: teach setup 2 and run frame1.cal"
    HALT
  END
; waits until the track and positioners are where they were when the corners were touched
  frame1.bad = 1
  WHILE frame1.bad==1 DO
    HERE #frame1.j
    DECOMPOSE frame1.x[1] = #frame1.j
    frame1.bad = 0
    IF ABS(frame1.x[7]-frame1.e2[7])>0.5 THEN
      TYPE "frame1: JT7 is at ",frame1.x[7],", the corners were touched at ",frame1.e2[7]
      frame1.bad = 1
    END
    IF ABS(frame1.x[8]-frame1.e2[8])>0.05 THEN
      TYPE "frame1: JT8 is at ",frame1.x[8],", the corners were touched at ",frame1.e2[8]
      frame1.bad = 1
    END
    IF ABS(frame1.x[9]-frame1.e2[9])>0.05 THEN
      TYPE "frame1: JT9 is at ",frame1.x[9],", the corners were touched at ",frame1.e2[9]
      frame1.bad = 1
    END
    IF frame1.bad==1 THEN
      TYPE "frame1: move it there, then CONTINUE. Or stop, touch the corners again, run frame1.cal"
      PAUSE
    END
  END
.END
.PROGRAM frame1.w1()
; Weld 1: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p1[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p1[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p1[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p1[1],10
    LAPPRO frame1.wf1+frame1.p1[2],10
  ELSE
    LWS frame1.wf1+frame1.p1[1]
    LWE frame1.wf1+frame1.p1[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w2()
; Weld 2: Fillet 90 deg, 80.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p2[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p2[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p2[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p2[1],10
    LAPPRO frame1.wf1+frame1.p2[2],10
  ELSE
    LWS frame1.wf1+frame1.p2[1]
    LWE frame1.wf1+frame1.p2[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w3()
; Weld 3: Fillet 90 deg, 30.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p3[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p3[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p3[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p3[1],10
    LAPPRO frame1.wf1+frame1.p3[2],10
  ELSE
    LWS frame1.wf1+frame1.p3[1]
    LWE frame1.wf1+frame1.p3[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w4()
; Weld 4: Fillet 90 deg, 30.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p4[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p4[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p4[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p4[1],10
    LAPPRO frame1.wf1+frame1.p4[2],10
  ELSE
    LWS frame1.wf1+frame1.p4[1]
    LWE frame1.wf1+frame1.p4[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w5()
; Weld 5: Outside corner 270 deg, 50.0 mm, schedule 3
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p5[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p5[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p5[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p5[1],10
    LAPPRO frame1.wf1+frame1.p5[2],10
  ELSE
    LWS frame1.wf1+frame1.p5[1]
    LWE frame1.wf1+frame1.p5[2],3,3
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w6()
; Weld 6: Fillet 90 deg, 30.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p6[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p6[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p6[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p6[1],10
    LAPPRO frame1.wf1+frame1.p6[2],10
  ELSE
    LWS frame1.wf1+frame1.p6[1]
    LWE frame1.wf1+frame1.p6[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w7()
; Weld 7: Fillet 90 deg, 80.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p7[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p7[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p7[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p7[1],10
    LAPPRO frame1.wf1+frame1.p7[2],10
  ELSE
    LWS frame1.wf1+frame1.p7[1]
    LWE frame1.wf1+frame1.p7[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w8()
; Weld 8: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p8[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p8[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p8[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p8[1],10
    LAPPRO frame1.wf1+frame1.p8[2],10
  ELSE
    LWS frame1.wf1+frame1.p8[1]
    LWE frame1.wf1+frame1.p8[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w9()
; Weld 9: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p9[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p9[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p9[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p9[1],10
    LAPPRO frame1.wf1+frame1.p9[2],10
  ELSE
    LWS frame1.wf1+frame1.p9[1]
    LWE frame1.wf1+frame1.p9[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w10()
; Weld 10: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p10[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p10[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p10[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p10[1],10
    LAPPRO frame1.wf1+frame1.p10[2],10
  ELSE
    LWS frame1.wf1+frame1.p10[1]
    LWE frame1.wf1+frame1.p10[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w11()
; Weld 11: Butt 180 deg, 50.0 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p11[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p11[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p11[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p11[1],10
    LAPPRO frame1.wf1+frame1.p11[2],10
  ELSE
    LWS frame1.wf1+frame1.p11[1]
    LWE frame1.wf1+frame1.p11[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w12()
; Weld 12: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p12[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p12[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p12[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p12[1],10
    LAPPRO frame1.wf1+frame1.p12[2],10
  ELSE
    LWS frame1.wf1+frame1.p12[1]
    LWE frame1.wf1+frame1.p12[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w13()
; Weld 13: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p13[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p13[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p13[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p13[1],10
    LAPPRO frame1.wf1+frame1.p13[2],10
  ELSE
    LWS frame1.wf1+frame1.p13[1]
    LWE frame1.wf1+frame1.p13[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w14()
; Weld 14: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p14[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p14[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p14[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p14[1],10
    LAPPRO frame1.wf1+frame1.p14[2],10
  ELSE
    LWS frame1.wf1+frame1.p14[1]
    LWE frame1.wf1+frame1.p14[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w15()
; Weld 15: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p15[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p15[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p15[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p15[1],10
    LAPPRO frame1.wf1+frame1.p15[2],10
  ELSE
    LWS frame1.wf1+frame1.p15[1]
    LWE frame1.wf1+frame1.p15[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w16()
; Weld 16: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p16[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p16[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p16[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p16[1],10
    LAPPRO frame1.wf1+frame1.p16[2],10
  ELSE
    LWS frame1.wf1+frame1.p16[1]
    LWE frame1.wf1+frame1.p16[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w17()
; Weld 17: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p17[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p17[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p17[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p17[1],10
    LAPPRO frame1.wf1+frame1.p17[2],10
  ELSE
    LWS frame1.wf1+frame1.p17[1]
    LWE frame1.wf1+frame1.p17[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w18()
; Weld 18: Butt 180 deg, 50.0 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p18[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p18[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p18[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p18[1],10
    LAPPRO frame1.wf1+frame1.p18[2],10
  ELSE
    LWS frame1.wf1+frame1.p18[1]
    LWE frame1.wf1+frame1.p18[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w19()
; Weld 19: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p19[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p19[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p19[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p19[1],10
    LAPPRO frame1.wf1+frame1.p19[2],10
  ELSE
    LWS frame1.wf1+frame1.p19[1]
    LWE frame1.wf1+frame1.p19[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w20()
; Weld 20: Fillet 90 deg, 50.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p20[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p20[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p20[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p20[1],10
    LAPPRO frame1.wf1+frame1.p20[2],10
  ELSE
    LWS frame1.wf1+frame1.p20[1]
    LWE frame1.wf1+frame1.p20[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w21()
; Weld 21: Outside corner 270 deg, 50.0 mm, schedule 3
  CALL frame1.init
  CALL frame1.chk1
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p21[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf1+frame1.p21[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf1+frame1.p21[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf1+frame1.p21[1],10
    LAPPRO frame1.wf1+frame1.p21[2],10
  ELSE
    LWS frame1.wf1+frame1.p21[1]
    LWE frame1.wf1+frame1.p21[2],3,3
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w22()
; Weld 22: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p22[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p22[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p22[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p22[1],10
    LAPPRO frame1.wf2+frame1.p22[2],10
  ELSE
    LWS frame1.wf2+frame1.p22[1]
    LWE frame1.wf2+frame1.p22[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w23()
; Weld 23: Fillet 90 deg, 80.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p23[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p23[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p23[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p23[1],10
    LAPPRO frame1.wf2+frame1.p23[2],10
  ELSE
    LWS frame1.wf2+frame1.p23[1]
    LWE frame1.wf2+frame1.p23[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w24()
; Weld 24: Fillet 90 deg, 80.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p24[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p24[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p24[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p24[1],10
    LAPPRO frame1.wf2+frame1.p24[2],10
  ELSE
    LWS frame1.wf2+frame1.p24[1]
    LWE frame1.wf2+frame1.p24[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w25()
; Weld 25: Fillet 90 deg, 30.0 mm, schedule 1
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p25[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p25[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p25[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p25[1],10
    LAPPRO frame1.wf2+frame1.p25[2],10
  ELSE
    LWS frame1.wf2+frame1.p25[1]
    LWE frame1.wf2+frame1.p25[2],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w26()
; Weld 26: Outside corner 270 deg, 50.0 mm, schedule 3
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p26[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p26[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p26[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p26[1],10
    LAPPRO frame1.wf2+frame1.p26[2],10
  ELSE
    LWS frame1.wf2+frame1.p26[1]
    LWE frame1.wf2+frame1.p26[2],3,3
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w27()
; Weld 27: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p27[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p27[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p27[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p27[1],10
    LAPPRO frame1.wf2+frame1.p27[2],10
  ELSE
    LWS frame1.wf2+frame1.p27[1]
    LWE frame1.wf2+frame1.p27[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w28()
; Weld 28: Butt 180 deg, 50.0 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p28[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p28[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p28[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p28[1],10
    LAPPRO frame1.wf2+frame1.p28[2],10
  ELSE
    LWS frame1.wf2+frame1.p28[1]
    LWE frame1.wf2+frame1.p28[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w29()
; Weld 29: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p29[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p29[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p29[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p29[1],10
    LAPPRO frame1.wf2+frame1.p29[2],10
  ELSE
    LWS frame1.wf2+frame1.p29[1]
    LWE frame1.wf2+frame1.p29[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w30()
; Weld 30: Outside corner 270 deg, 50.0 mm, schedule 3
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p30[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p30[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p30[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p30[1],10
    LAPPRO frame1.wf2+frame1.p30[2],10
  ELSE
    LWS frame1.wf2+frame1.p30[1]
    LWE frame1.wf2+frame1.p30[2],3,3
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w31()
; Weld 31: Butt 180 deg, 70.7 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p31[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p31[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p31[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p31[1],10
    LAPPRO frame1.wf2+frame1.p31[2],10
  ELSE
    LWS frame1.wf2+frame1.p31[1]
    LWE frame1.wf2+frame1.p31[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM frame1.w32()
; Weld 32: Butt 180 deg, 50.0 mm, schedule 2
  CALL frame1.init
  CALL frame1.chk2
; keep the track and positioners where they are
  BREAK
  HERE frame1.now
  FOR .i = 1 TO 2
    POINT/EXT frame1.p32[.i] = frame1.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO frame1.wf2+frame1.p32[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO frame1.wf2+frame1.p32[1],10
  IF frame1.dry==1 THEN
    LAPPRO frame1.wf2+frame1.p32[1],10
    LAPPRO frame1.wf2+frame1.p32[2],10
  ELSE
    LWS frame1.wf2+frame1.p32[1]
    LWE frame1.wf2+frame1.p32[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.TRANS
frame1.tool 0.000 35.900 544.900 90.000 21.800 -90.000 0.000 0.000 0.000
frame1.lev 100.000 0.000 100.000 0.000 0.000 0.000 0.000 0.000 0.000
frame1.p1[1] 0.000 0.000 0.000 45.000 175.000 180.000 0.000 0.000 0.000
frame1.p1[2] 50.000 50.000 0.000 45.000 175.000 180.000 0.000 0.000 0.000
frame1.p2[1] 0.000 150.000 -10.000 11.241 134.445 112.923 0.000 0.000 0.000
frame1.p2[2] 0.000 230.000 -10.000 11.241 134.445 112.923 0.000 0.000 0.000
frame1.p3[1] 0.000 230.000 -40.000 -35.000 82.000 120.000 0.000 0.000 0.000
frame1.p3[2] 0.000 230.000 -10.000 -35.000 82.000 120.000 0.000 0.000 0.000
frame1.p4[1] 0.000 150.000 -40.000 45.000 82.000 75.000 0.000 0.000 0.000
frame1.p4[2] 0.000 150.000 -10.000 45.000 82.000 75.000 0.000 0.000 0.000
frame1.p5[1] 0.000 0.000 -50.000 45.000 85.000 75.000 0.000 0.000 0.000
frame1.p5[2] 0.000 0.000 0.000 45.000 85.000 75.000 0.000 0.000 0.000
frame1.p6[1] 0.000 670.000 -40.000 45.000 82.000 90.000 0.000 0.000 0.000
frame1.p6[2] 0.000 670.000 -10.000 45.000 82.000 90.000 0.000 0.000 0.000
frame1.p7[1] 0.000 670.000 -10.000 11.241 134.445 127.923 0.000 0.000 0.000
frame1.p7[2] 0.000 750.000 -10.000 11.241 134.445 127.923 0.000 0.000 0.000
frame1.p8[1] 0.000 900.000 0.000 -45.000 175.000 120.000 0.000 0.000 0.000
frame1.p8[2] 50.000 850.000 0.000 -45.000 175.000 120.000 0.000 0.000 0.000
frame1.p9[1] 50.000 850.000 -50.000 135.000 82.000 60.000 0.000 0.000 0.000
frame1.p9[2] 50.000 850.000 0.000 135.000 82.000 60.000 0.000 0.000 0.000
frame1.p10[1] 625.000 850.000 -50.000 135.000 82.000 60.000 0.000 0.000 0.000
frame1.p10[2] 625.000 850.000 0.000 135.000 82.000 60.000 0.000 0.000 0.000
frame1.p11[1] 575.000 850.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
frame1.p11[2] 625.000 850.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
frame1.p12[1] 575.000 850.000 -50.000 45.000 82.000 120.000 0.000 0.000 0.000
frame1.p12[2] 575.000 850.000 0.000 45.000 82.000 120.000 0.000 0.000 0.000
frame1.p13[1] 1150.000 850.000 -50.000 45.000 82.000 120.000 0.000 0.000 0.000
frame1.p13[2] 1150.000 850.000 0.000 45.000 82.000 120.000 0.000 0.000 0.000
frame1.p14[1] 1200.000 900.000 0.000 -135.000 175.000 75.000 0.000 0.000 0.000
frame1.p14[2] 1150.000 850.000 0.000 -135.000 175.000 75.000 0.000 0.000 0.000
frame1.p15[1] 1200.000 0.000 0.000 135.000 175.000 0.000 0.000 0.000 0.000
frame1.p15[2] 1150.000 50.000 0.000 135.000 175.000 0.000 0.000 0.000 0.000
frame1.p16[1] 1150.000 50.000 -50.000 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.p16[2] 1150.000 50.000 0.000 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.p17[1] 575.000 50.000 -50.000 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.p17[2] 575.000 50.000 0.000 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.p18[1] 575.000 50.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
frame1.p18[2] 625.000 50.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
frame1.p19[1] 625.000 50.000 -50.000 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.p19[2] 625.000 50.000 0.000 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.p20[1] 50.000 50.000 -50.000 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.p20[2] 50.000 50.000 0.000 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.p21[1] 1200.000 0.000 -50.000 135.000 85.000 105.000 0.000 0.000 0.000
frame1.p21[2] 1200.000 0.000 0.000 135.000 85.000 105.000 0.000 0.000 0.000
frame1.p22[1] 0.000 0.000 0.000 45.000 5.000 -75.000 0.000 0.000 0.000
frame1.p22[2] 50.000 50.000 0.000 45.000 5.000 -75.000 0.000 0.000 0.000
frame1.p23[1] 0.000 150.000 10.000 11.241 45.555 -52.923 0.000 0.000 0.000
frame1.p23[2] 0.000 230.000 10.000 11.241 45.555 -52.923 0.000 0.000 0.000
frame1.p24[1] 0.000 670.000 10.000 11.241 45.555 -82.923 0.000 0.000 0.000
frame1.p24[2] 0.000 750.000 10.000 11.241 45.555 -82.923 0.000 0.000 0.000
frame1.p25[1] 0.000 750.000 10.000 -45.000 82.000 -105.000 0.000 0.000 0.000
frame1.p25[2] 0.000 750.000 40.000 -45.000 82.000 -105.000 0.000 0.000 0.000
frame1.p26[1] 0.000 900.000 0.000 -45.000 85.000 -105.000 0.000 0.000 0.000
frame1.p26[2] 0.000 900.000 50.000 -45.000 85.000 -105.000 0.000 0.000 0.000
frame1.p27[1] 0.000 900.000 0.000 -45.000 5.000 0.000 0.000 0.000 0.000
frame1.p27[2] 50.000 850.000 0.000 -45.000 5.000 0.000 0.000 0.000 0.000
frame1.p28[1] 575.000 850.000 0.000 0.000 5.000 -15.000 0.000 0.000 0.000
frame1.p28[2] 625.000 850.000 0.000 0.000 5.000 -15.000 0.000 0.000 0.000
frame1.p29[1] 1200.000 900.000 0.000 -135.000 5.000 180.000 0.000 0.000 0.000
frame1.p29[2] 1150.000 850.000 0.000 -135.000 5.000 180.000 0.000 0.000 0.000
frame1.p30[1] 1200.000 900.000 0.000 -135.000 85.000 -75.000 0.000 0.000 0.000
frame1.p30[2] 1200.000 900.000 50.000 -135.000 85.000 -75.000 0.000 0.000 0.000
frame1.p31[1] 1200.000 0.000 0.000 135.000 5.000 -105.000 0.000 0.000 0.000
frame1.p31[2] 1150.000 50.000 0.000 135.000 5.000 -105.000 0.000 0.000 0.000
frame1.p32[1] 575.000 50.000 0.000 0.000 5.000 -15.000 0.000 0.000 0.000
frame1.p32[2] 625.000 50.000 0.000 0.000 5.000 -15.000 0.000 0.000 0.000
frame1.v1[1] -56.018 658.866 166.018 11.241 134.445 127.923 0.000 0.000 0.000
frame1.v1[2] -56.018 658.866 46.018 11.241 134.445 127.923 0.000 0.000 0.000
frame1.v1[3] 106.018 793.982 58.866 135.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[4] 106.018 793.982 -61.134 135.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[5] 681.018 793.982 58.866 135.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[6] 681.018 793.982 -61.134 135.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[7] 681.018 793.982 108.866 135.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[8] 518.982 793.982 58.866 45.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[9] 518.982 793.982 -61.134 45.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[10] 518.982 793.982 108.866 45.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[11] 1093.982 793.982 58.866 45.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[12] 1093.982 793.982 -61.134 45.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[13] 1093.982 793.982 108.866 45.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[14] 1093.982 106.018 58.866 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[15] 1093.982 106.018 -61.134 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[16] 518.982 106.018 58.866 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[17] 518.982 106.018 -61.134 -45.000 82.000 60.000 0.000 0.000 0.000
frame1.v1[18] 681.018 106.018 108.866 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[19] 106.018 106.018 58.866 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[20] 106.018 106.018 -61.134 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[21] 106.018 106.018 108.866 -135.000 82.000 120.000 0.000 0.000 0.000
frame1.v1[22] 1256.353 -56.353 63.028 135.000 85.000 105.000 0.000 0.000 0.000
frame1.v1[23] 1256.353 -56.353 -56.972 135.000 85.000 105.000 0.000 0.000 0.000
frame1.v1[24] 1256.353 -56.353 113.028 135.000 85.000 105.000 0.000 0.000 0.000
.END
