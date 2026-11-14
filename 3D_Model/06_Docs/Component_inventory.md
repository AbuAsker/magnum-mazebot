# Component inventory (extracted from supplied STEP; robot frame, mm)
| Item | Source file / units | Extracted dimensions | Placement in robot frame | Status |
|---|---|---|---|---|
| Acrylic decks ×2 | 4WD arduino buggy.stp / mm | 257.0 × 150.0 × 3.0 each; gap 25.0 | lower Z 19.33–22.33, upper Z 47.33–50.33 | EXTRACTED (ref 2.35 thick differs) |
| Brass standoffs ×6 | same | hex 6 AF × 25.3 | (±85.x, ±42.25/45.05), (0, ±56.55) | EXTRACTED |
| Wheels/tyres ×4 | same | tyre Ø67.26 × 20.13, hub 25 wide | centres (±58.565, ±65.1, 33.63) | EXTRACTED |
| TT motors ×4 | MazeBot_TT_DC_Motor.step / mm | 69.8 × 22.6 × 22.0; hole pair 17 apart, 21.0 from axle | X 4.8–74.6 (front), mirrored rear; between decks | EXTRACTED; 0.4 mm hole-axle discrepancy vs chassis CAD |
| ESP32 30-pin | usb-micro_esp32_30pinpin.step / m+mm | PCB 29.0 × 52.0 × 1.6; pins −8.6; module +3.25; holes 24.0 × 46.5 | PCB X −12.0..17.0, Y −62.0..−9.9, underside Z 71.33 | EXTRACTED |
| L298N | L298N Motor Driver.step / m | 43.0 × 43.0 × 27.5; holes 37.3 × 36.8 | X −80.2..−37.2, |Y| ≤ 21.6, PCB underside Z 56.33 | EXTRACTED |
| HC-SR04 ×2 | Ultrasonic sensor.step / m | model 0.70× → corrected 45 × 20, Ø16 cans, 11.9 tall | front: between decks, faces X 113.4, Z 35.3; left: faces Y 75.6, Z 60.8 | EXTRACTED + scale correction |
| 18650 holder | 18650-holder2.step / mm | 42 × 76 × 16; holes 40 pitch | X −125..−83, base Z 24.33 on tray | EXTRACTED (ref 77.7 × 40.3 × 20.9 differs) |
| 18650 cells ×2 | – | Ø18.5 × 65 | axes Y, X −94/−114, Z 35.58 | PROVISIONAL |
| KCD11 switch | rocker switch KCD11.stp / mm | bezel 10.5 × 15.8, depth 19.3 | (−92.5, 0), rocker top Z 88.11 | EXTRACTED (cut-out to verify) |
| TCRT5000 5-ch | drawing (fzpz has no 3D) | 96.5 × 20.5 × 1.6; slots 3.6 | slots at X 115, board X 111–131.5, sensor face Z 6.0 | PROVISIONAL |
