.PROGRAM window()
; ------------------------------------------------------------
; window  window_frame
; drawing  window_frame.step  9c5c43750e19
; written  2026-12-01 14:30  cad2as 1.1.0
; robot    BA006L  9 axes  AS for E/F controller
;
; BEFORE THE FIRST RUN
; 1 TOOL must be the wire tip with +Z along the wire
;   planned TOOL: 0 35.9 544.9 90 21.8 -90
; 2 Setup 1: touch with the wire tip, HERE
;   HERE window.o1   drawing 0 0 50
;   HERE window.x1   drawing 1200 0 50
;   HERE window.y1   drawing 0 900 50
; 3 run window.cal and check the printed distances
; 4 run window.prf slowly: nothing on, 10 mm off the seams
;   (every run starts with a joint move to the home pose)
; 5 run window with WELD OFF, then weld
;
; To load a newer version first delete the programs only:
; DELETE/P window,window.prf,window.run,window.cal,window.init
; DELETE/P window.chk1,window.w1,window.w2,window.w3,window.w4
; DELETE/P window.w5,window.w6
; Never use DELETE without /P: it also erases the taught points.
; ------------------------------------------------------------
  window.dry = 0
  CALL window.run
.END
.PROGRAM window.prf()
; proof run: every weld is followed 10 mm off, nothing on
  window.dry = 1
  CALL window.run
.END
.PROGRAM window.run()
; the whole job: home, air moves and welds in order
  CALL window.init
; ---- setup 1: Setup 1
  HERE #window.j
  DECOMPOSE window.x[1] = #window.j
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,window.x[7],window.x[8],window.x[9])
  BREAK
  CALL window.chk1
  CALL window.w1
  CALL window.w2
  CALL window.w3
  CALL window.w4
  CALL window.w5
  CALL window.w6
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,window.x[7],window.x[8],window.x[9])
  BREAK
  TYPE "window finished"
.END
.PROGRAM window.cal()
; run after teaching the corners: checks them against the drawing and sets the work frames
  CALL window.init
; setup 1: Setup 1
  window.sig1 = 0
  window.dox = DISTANCE(window.o1,window.x1)
  TYPE "window setup 1  O-X taught ",window.dox,"  drawing 1200.0"
  window.doy = DISTANCE(window.o1,window.y1)
  TYPE "window setup 1  O-Y taught ",window.doy,"  drawing 900.0"
  window.dxy = DISTANCE(window.x1,window.y1)
  TYPE "window setup 1  X-Y taught ",window.dxy,"  drawing 1500.0"
  IF ABS(window.dox-1200.00)>3 THEN
    TYPE "window STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(window.doy-900.00)>3 THEN
    TYPE "window STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(window.dxy-1500.00)>3 THEN
    TYPE "window STOP: the taught corners do not match the drawing"
    HALT
  END
; where the track and positioners stood; they must not move between the corners
  window.e1[7] = DEXT(window.o1,7)
  IF ABS(DEXT(window.x1,7)-window.e1[7])+ABS(DEXT(window.y1,7)-window.e1[7])>0.5 THEN
    TYPE "window STOP: JT7 moved while the corners of setup 1 were touched"
    HALT
  END
  window.e1[8] = DEXT(window.o1,8)
  IF ABS(DEXT(window.x1,8)-window.e1[8])+ABS(DEXT(window.y1,8)-window.e1[8])>0.05 THEN
    TYPE "window STOP: JT8 moved while the corners of setup 1 were touched"
    HALT
  END
  window.e1[9] = DEXT(window.o1,9)
  IF ABS(DEXT(window.x1,9)-window.e1[9])+ABS(DEXT(window.y1,9)-window.e1[9])>0.05 THEN
    TYPE "window STOP: JT9 moved while the corners of setup 1 were touched"
    HALT
  END
  POINT window.wf1 = FRAME(window.o1,window.x1,window.y1,window.o1)
  window.sig1 = 606864
  TYPE "window setup 1 frame OK"
.END
.PROGRAM window.init()
; stops if the active TOOL is not the planned one, then sets the weld conditions
  POINT window.ta = TOOL
  POINT window.tb = window.ta+window.lev
  POINT window.tc = window.tool+window.lev
  IF DISTANCE(window.tb,window.tc)>3 THEN
    TYPE "window STOP: active TOOL is not the planned TOOL"
    HALT
  END
; schedule 2: Butt / mitre, 3 mm wall
  W1SET 2 = 45,135,18.5,0,0,0
  W2SET 2 = 0.4,100,17
.END
.PROGRAM window.chk1()
; setup 1: stops unless its frame was taught for exactly these corners
  IF window.sig1<>606864 THEN
    TYPE "window STOP: teach setup 1 and run window.cal"
    HALT
  END
; waits until the track and positioners are where they were when the corners were touched
  window.bad = 1
  WHILE window.bad==1 DO
    HERE #window.j
    DECOMPOSE window.x[1] = #window.j
    window.bad = 0
    IF ABS(window.x[7]-window.e1[7])>0.5 THEN
      TYPE "window: JT7 is at ",window.x[7],", the corners were touched at ",window.e1[7]
      window.bad = 1
    END
    IF ABS(window.x[8]-window.e1[8])>0.05 THEN
      TYPE "window: JT8 is at ",window.x[8],", the corners were touched at ",window.e1[8]
      window.bad = 1
    END
    IF ABS(window.x[9]-window.e1[9])>0.05 THEN
      TYPE "window: JT9 is at ",window.x[9],", the corners were touched at ",window.e1[9]
      window.bad = 1
    END
    IF window.bad==1 THEN
      TYPE "window: move it there, then CONTINUE. Or stop, touch the corners again, run window.cal"
      PAUSE
    END
  END
.END
.PROGRAM window.w1()
; Weld 1: Butt 180 deg, 70.7 mm, schedule 2
  CALL window.init
  CALL window.chk1
; keep the track and positioners where they are
  BREAK
  HERE window.now
  FOR .i = 1 TO 2
    POINT/EXT window.p1[.i] = window.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO window.wf1+window.p1[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO window.wf1+window.p1[1],10
  IF window.dry==1 THEN
    LAPPRO window.wf1+window.p1[1],10
    LAPPRO window.wf1+window.p1[2],10
  ELSE
    LWS window.wf1+window.p1[1]
    LWE window.wf1+window.p1[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM window.w2()
; Weld 2: Butt 180 deg, 70.7 mm, schedule 2
  CALL window.init
  CALL window.chk1
; keep the track and positioners where they are
  BREAK
  HERE window.now
  FOR .i = 1 TO 2
    POINT/EXT window.p2[.i] = window.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO window.wf1+window.p2[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO window.wf1+window.p2[1],10
  IF window.dry==1 THEN
    LAPPRO window.wf1+window.p2[1],10
    LAPPRO window.wf1+window.p2[2],10
  ELSE
    LWS window.wf1+window.p2[1]
    LWE window.wf1+window.p2[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM window.w3()
; Weld 3: Butt 180 deg, 70.7 mm, schedule 2
  CALL window.init
  CALL window.chk1
; keep the track and positioners where they are
  BREAK
  HERE window.now
  FOR .i = 1 TO 2
    POINT/EXT window.p3[.i] = window.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO window.wf1+window.p3[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO window.wf1+window.p3[1],10
  IF window.dry==1 THEN
    LAPPRO window.wf1+window.p3[1],10
    LAPPRO window.wf1+window.p3[2],10
  ELSE
    LWS window.wf1+window.p3[1]
    LWE window.wf1+window.p3[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM window.w4()
; Weld 4: Butt 180 deg, 70.7 mm, schedule 2
  CALL window.init
  CALL window.chk1
; keep the track and positioners where they are
  BREAK
  HERE window.now
  FOR .i = 1 TO 2
    POINT/EXT window.p4[.i] = window.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO window.wf1+window.p4[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO window.wf1+window.p4[1],10
  IF window.dry==1 THEN
    LAPPRO window.wf1+window.p4[1],10
    LAPPRO window.wf1+window.p4[2],10
  ELSE
    LWS window.wf1+window.p4[1]
    LWE window.wf1+window.p4[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM window.w5()
; Weld 5: Butt 180 deg, 50.0 mm, schedule 2
  CALL window.init
  CALL window.chk1
; keep the track and positioners where they are
  BREAK
  HERE window.now
  FOR .i = 1 TO 2
    POINT/EXT window.p5[.i] = window.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO window.wf1+window.p5[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO window.wf1+window.p5[1],10
  IF window.dry==1 THEN
    LAPPRO window.wf1+window.p5[1],10
    LAPPRO window.wf1+window.p5[2],10
  ELSE
    LWS window.wf1+window.p5[1]
    LWE window.wf1+window.p5[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM window.w6()
; Weld 6: Butt 180 deg, 50.0 mm, schedule 2
  CALL window.init
  CALL window.chk1
; keep the track and positioners where they are
  BREAK
  HERE window.now
  FOR .i = 1 TO 2
    POINT/EXT window.p6[.i] = window.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO window.wf1+window.p6[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO window.wf1+window.p6[1],10
  IF window.dry==1 THEN
    LAPPRO window.wf1+window.p6[1],10
    LAPPRO window.wf1+window.p6[2],10
  ELSE
    LWS window.wf1+window.p6[1]
    LWE window.wf1+window.p6[2],2,2
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.TRANS
window.tool 0.000 35.900 544.900 90.000 21.800 -90.000 0.000 0.000 0.000
window.lev 100.000 0.000 100.000 0.000 0.000 0.000 0.000 0.000 0.000
window.p1[1] 0.000 0.000 0.000 45.000 175.000 180.000 0.000 0.000 0.000
window.p1[2] 50.000 50.000 0.000 45.000 175.000 180.000 0.000 0.000 0.000
window.p2[1] 0.000 900.000 0.000 -45.000 175.000 105.000 0.000 0.000 0.000
window.p2[2] 50.000 850.000 0.000 -45.000 175.000 105.000 0.000 0.000 0.000
window.p3[1] 1200.000 0.000 0.000 135.000 175.000 0.000 0.000 0.000 0.000
window.p3[2] 1150.000 50.000 0.000 135.000 175.000 0.000 0.000 0.000 0.000
window.p4[1] 1200.000 900.000 0.000 -135.000 175.000 75.000 0.000 0.000 0.000
window.p4[2] 1150.000 850.000 0.000 -135.000 175.000 75.000 0.000 0.000 0.000
window.p5[1] 575.000 850.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
window.p5[2] 625.000 850.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
window.p6[1] 575.000 50.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
window.p6[2] 625.000 50.000 0.000 0.000 175.000 165.000 0.000 0.000 0.000
.END
