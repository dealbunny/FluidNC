;Prepare

M5
G38.2 G91 Z30 F50 ;Touch first Time else Error

;Z-Probing:
M5
G38.2 G91 Z-30 F200 ;Fast Z-Probing
G0 Z3 F200  ;Lift Z again to 3mm
G38.2 G91 Z-10 F50 ;Slow Z-Probing
G92 Z5 X0 Y0  ;Reset Coordinates but with probe Thickness for Z
G90   ;back to absolute coordinates
G0 Z20 F200  ;Lift Z to 20mm Axis

;X-Probing:
M5
G0 X-30 F3000  ;Move X 30mm
G0 Z2 F200  ;Lower Z Again
G38.2 G91 X30 F200 ;Fast X-Probing
G0 X-3 F3000  ;Move X for slow probing
G38.2 G91 X10 F50 ;Slow X-Probing
G92 X-10   ;Reset X Coordinate (Probe X side Thickness)
G90   ;Absolute coordinates
G0 X-15 F3000  ;Move X for clearance
G0 Z20 F200  ;Lift Z to 15mm Axis
G0 X15 F3000  ;Move X Back for Y Probing

;Y-Probing:
M5
G0 Y-30 F3000  ;Move Y 30mm
G0 Z2 F200  ;Lower Z Again
G38.2 G91 Y30 F200 ;Fast Y-Probing
G0 Y-3   ;Move Y for slow probing
G38.2 G91 Y10 F50 ;Slow Y-Probing
G92 Y-10  ;Reset Y Coordinate (Y Probe side Thickness)
G90   ;Absolute coordinates
G0 Y-15 F3000  ;Move Y for clearance
G0 Z20 F200  ;Lift Z to 15mm Axis

G90

G0 X0 Y0 Z10 F3000

G92 X-3 Y-3 ;Reset X Coordinate (Tool Radius + Probe X side Thickness)
G0 X0 Y0 Z10 F3000 ;Move to 10mm above origin