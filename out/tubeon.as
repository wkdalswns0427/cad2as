.PROGRAM tubeon()
; ------------------------------------------------------------
; tubeon  tube_on_plate
; drawing  tube_on_plate.step  60a28d4ad191
; written  2026-11-30 15:23  cad2as 1.0.0
; robot    BA006L  9 axes  AS for E/F controller
;
; BEFORE THE FIRST RUN
; 1 TOOL must be the wire tip with +Z along the wire
;   planned TOOL: 0 35.9 544.9 90 21.8 -90
; 2 Setup 1: touch with the wire tip, HERE
;   HERE tubeon.o1   drawing 0 0 8
;   HERE tubeon.x1   drawing 200 0 8
;   HERE tubeon.y1   drawing 0 200 8
; 3 run tubeon.cal and check the printed distances
;   (everything below starts with a joint move to the home pose)
; 4 run tubeon.prf slowly: no arc, 10 mm off the seams
; 5 run tubeon with WELD OFF, then weld
;
; To load a newer version first delete the programs only:
; DELETE/P tubeon,tubeon.prf,tubeon.run,tubeon.cal,tubeon.init
; DELETE/P tubeon.chk1,tubeon.w1,tubeon.w2
; Never use DELETE without /P: it also erases the taught points.
; ------------------------------------------------------------
  tubeon.dry = 0
  CALL tubeon.run
.END
.PROGRAM tubeon.prf()
; proof run: every weld is followed 10 mm off, no arc
  tubeon.dry = 1
  CALL tubeon.run
  tubeon.dry = 0
.END
.PROGRAM tubeon.run()
; the whole job: home, air moves and welds in order
  CALL tubeon.init
; ---- setup 1: Setup 1
  HERE #tubeon.j
  DECOMPOSE tubeon.x[1] = #tubeon.j
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,tubeon.x[7],tubeon.x[8],tubeon.x[9])
  BREAK
  CALL tubeon.chk1
  CALL tubeon.w1
  CALL tubeon.w2
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JMOVE #PPOINT(0,-20,-110,0,-50,0,tubeon.x[7],tubeon.x[8],tubeon.x[9])
  BREAK
  TYPE "tubeon finished"
.END
.PROGRAM tubeon.cal()
; run after teaching the corners: checks them against the drawing and sets the work frames
  CALL tubeon.init
; setup 1: Setup 1
  tubeon.dox = DISTANCE(tubeon.o1,tubeon.x1)
  TYPE "tubeon setup 1  O-X taught ",tubeon.dox,"  drawing 200.0"
  tubeon.doy = DISTANCE(tubeon.o1,tubeon.y1)
  TYPE "tubeon setup 1  O-Y taught ",tubeon.doy,"  drawing 200.0"
  tubeon.dxy = DISTANCE(tubeon.x1,tubeon.y1)
  TYPE "tubeon setup 1  X-Y taught ",tubeon.dxy,"  drawing 282.8"
  IF ABS(tubeon.dox-200.00)>3 THEN
    TYPE "tubeon STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(tubeon.doy-200.00)>3 THEN
    TYPE "tubeon STOP: the taught corners do not match the drawing"
    HALT
  END
  IF ABS(tubeon.dxy-282.84)>3 THEN
    TYPE "tubeon STOP: the taught corners do not match the drawing"
    HALT
  END
  POINT tubeon.wf1 = FRAME(tubeon.o1,tubeon.x1,tubeon.y1,tubeon.o1)
  tubeon.sig1 = 567789
  TYPE "tubeon setup 1 frame OK"
.END
.PROGRAM tubeon.init()
; stops if the active TOOL is not the planned one, then sets the weld conditions
  POINT tubeon.ta = TOOL
  POINT tubeon.tb = tubeon.ta+tubeon.lev
  POINT tubeon.tc = tubeon.tool+tubeon.lev
  IF DISTANCE(tubeon.tb,tubeon.tc)>3 THEN
    TYPE "tubeon STOP: active TOOL is not the planned TOOL"
    HALT
  END
; schedule 1: Fillet, 3 mm wall
  W1SET 1 = 50,150,19.5,0,0,0
  W2SET 1 = 0.4,110,17.5
.END
.PROGRAM tubeon.chk1()
; setup 1: stops unless its frame was taught for exactly these corners
  IF tubeon.sig1<>567789 THEN
    TYPE "tubeon STOP: teach setup 1 and run tubeon.cal"
    HALT
  END
.END
.PROGRAM tubeon.w1()
; Weld 1: Fillet 90 deg, 188.5 mm, schedule 1
  CALL tubeon.init
  CALL tubeon.chk1
; keep the track and positioners where they are
  BREAK
  HERE tubeon.now
  FOR .i = 1 TO 10
    POINT/EXT tubeon.p1[.i] = tubeon.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO tubeon.wf1+tubeon.p1[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO tubeon.wf1+tubeon.p1[1],10
  IF tubeon.dry==1 THEN
    LAPPRO tubeon.wf1+tubeon.p1[1],10
    LAPPRO tubeon.wf1+tubeon.p1[2],10
    LAPPRO tubeon.wf1+tubeon.p1[3],10
    LAPPRO tubeon.wf1+tubeon.p1[4],10
    LAPPRO tubeon.wf1+tubeon.p1[5],10
    LAPPRO tubeon.wf1+tubeon.p1[6],10
    LAPPRO tubeon.wf1+tubeon.p1[7],10
    LAPPRO tubeon.wf1+tubeon.p1[8],10
    LAPPRO tubeon.wf1+tubeon.p1[9],10
    LAPPRO tubeon.wf1+tubeon.p1[10],10
  ELSE
    LWS tubeon.wf1+tubeon.p1[1]
    C1WC tubeon.wf1+tubeon.p1[2],1
    C2WC tubeon.wf1+tubeon.p1[3],1
    C1WC tubeon.wf1+tubeon.p1[4],1
    C2WC tubeon.wf1+tubeon.p1[5],1
    C1WC tubeon.wf1+tubeon.p1[6],1
    C2WC tubeon.wf1+tubeon.p1[7],1
    C1WC tubeon.wf1+tubeon.p1[8],1
    C2WC tubeon.wf1+tubeon.p1[9],1
    LWE tubeon.wf1+tubeon.p1[10],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.PROGRAM tubeon.w2()
; Weld 2: Edge 270 deg, 400.0 mm, schedule 1
  CALL tubeon.init
  CALL tubeon.chk1
; keep the track and positioners where they are
  BREAK
  HERE tubeon.now
  FOR .i = 1 TO 5
    POINT/EXT tubeon.p2[.i] = tubeon.now
  END
  DWRIST
  SPEED 20 ALWAYS
  ACCURACY 10 ALWAYS
  JAPPRO tubeon.wf1+tubeon.p2[1],80
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LAPPRO tubeon.wf1+tubeon.p2[1],10
  IF tubeon.dry==1 THEN
    LAPPRO tubeon.wf1+tubeon.p2[1],10
    LAPPRO tubeon.wf1+tubeon.p2[2],10
    LAPPRO tubeon.wf1+tubeon.p2[3],10
    LAPPRO tubeon.wf1+tubeon.p2[4],10
    LAPPRO tubeon.wf1+tubeon.p2[5],10
  ELSE
    LWS tubeon.wf1+tubeon.p2[1]
    LWC tubeon.wf1+tubeon.p2[2],1
    LWC tubeon.wf1+tubeon.p2[3],1
    LWC tubeon.wf1+tubeon.p2[4],1
    LWE tubeon.wf1+tubeon.p2[5],1,1
  END
  SPEED 100 MM/S ALWAYS
  ACCURACY 2 ALWAYS
  LDEPART 80
.END
.TRANS
tubeon.tool 0.000 35.900 544.900 90.000 21.800 -90.000 0.000 0.000 0.000
tubeon.lev 100.000 0.000 100.000 0.000 0.000 0.000 0.000 0.000 0.000
tubeon.p1[1] 130.000 100.000 0.000 168.759 134.445 82.077 0.000 0.000 0.000
tubeon.p1[2] 121.213 121.213 0.000 -146.241 134.445 82.077 0.000 0.000 0.000
tubeon.p1[3] 100.000 130.000 0.000 -101.241 134.445 82.077 0.000 0.000 0.000
tubeon.p1[4] 78.787 121.213 0.000 -56.241 134.445 82.077 0.000 0.000 0.000
tubeon.p1[5] 70.000 100.000 0.000 -11.241 134.445 82.077 0.000 0.000 0.000
tubeon.p1[6] 78.787 78.787 0.000 33.759 134.445 82.077 0.000 0.000 0.000
tubeon.p1[7] 100.000 70.000 0.000 78.759 134.445 82.077 0.000 0.000 0.000
tubeon.p1[8] 121.213 78.787 0.000 123.759 134.445 82.077 0.000 0.000 0.000
tubeon.p1[9] 130.000 100.000 0.000 168.759 134.445 82.077 0.000 0.000 0.000
tubeon.p1[10] 129.584 104.977 0.000 178.308 134.445 82.077 0.000 0.000 0.000
tubeon.p2[1] 0.000 0.000 0.000 78.759 134.445 78.852 0.000 0.000 0.000
tubeon.p2[2] 194.000 0.000 0.000 78.759 134.445 78.852 0.000 0.000 0.000
tubeon.p2[3] 200.000 0.000 0.000 123.759 134.445 112.077 0.000 0.000 0.000
tubeon.p2[4] 200.000 6.000 0.000 168.759 134.445 140.023 0.000 0.000 0.000
tubeon.p2[5] 200.000 200.000 0.000 168.759 134.445 140.023 0.000 0.000 0.000
.END
