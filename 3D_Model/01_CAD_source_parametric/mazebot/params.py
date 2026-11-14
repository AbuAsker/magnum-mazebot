"""MazeBot Magnum-Saber body — editable design parameters (all mm).
Robot frame: X forward, Y left, Z up. Origin: X=0 midway between front/rear axles,
Y=0 chassis centreline, Z=0 floor (tyre contact plane).
Values tagged EXTRACTED come from the supplied STEP files; PROVISIONAL are declared
assumptions; DESIGN are design choices.  Change values here and re-run build.py."""

P = dict(
    # ---------------- chassis (EXTRACTED from '4WD arduino buggy.stp') ----------------
    file_to_robot_dx=187.15,      # chassis file X centre (file X is robot -Y)
    floor_z_file=-19.33,          # tyre bottom in file Z
    plate_thk=3.0,                # EXTRACTED (supplier reference said 2.35)
    lower_deck_bot=19.33, lower_deck_top=22.33,
    upper_deck_bot=47.33, upper_deck_top=50.33,
    wheelbase=117.13, track=130.17, axle_z=33.63,
    tyre_d=67.26, tyre_w=20.13,
    tyre_outer_y=75.15,

    # ---------------- sensor scale correction (EXTRACTED discrepancy) ----------------
    hcsr04_scale=1.0 / 0.7,       # supplied model is uniformly 0.70x the reference 45x20 / Ø16

    # ---------------- component placement (DESIGN) ----------------
    front_us_back_x=100.0,        # HC-SR04 board back face (header pin line over Ø19 hole x=98.7)
    front_us_center_z=35.33,      # between decks, inverted (pins UP through upper-deck Ø19 hole); beam clears both deck edges
    left_us_face_y=75.6,          # left HC-SR04 transducer faces (just beyond tyre plane 75.15)
    left_us_board_bottom_z=50.83,   # board edge 0.5 above deck; bracket plate sits in front of board
    left_us_x=0.0,
    esp32_pcb_bottom_z=71.33,     # leaves 21 mm under PCB for Dupont housings + bend
    esp32_center=(2.5, -36.0),    # long axis along Y, USB facing -Y (right side)
    l298n_center=(-58.5, 0.0), l298n_pcb_bottom_z=56.33,
    switch_xy=(-92.5, 0.0),       # on L298N carrier, ahead of the wing, above rear Ø19 wire hole
    battery_center_x=-104.0, tray_base_thk=2.0,
    cell_d=18.5, cell_len=65.0,   # PROVISIONAL nominal 18650 (+wrap); protected cells up to 69
    tcrt_sensor_face_z=6.0,       # PROVISIONAL nominal sensor-face height above floor (adjust 3..10)
    tcrt_slot_x=115.0,            # board slots aligned with deck holes (115, ±37.35)
    tcrt_board=(96.5, 20.5, 1.6), # EXTRACTED from drawing (thickness PROVISIONAL)
    tcrt_body_h=7.0,              # PROVISIONAL TCRT5000 projection below PCB

    # ---------------- shell (DESIGN) ----------------
    wall=1.8, lip_len=7.0, lip_thk=1.6, joint_clear=0.30,
    tyre_clear=4.0, seam_x=-45.0,
    body_x_front=134.0, body_x_rear=-132.0, fender_half_w=78.5, waist_half_w=75.1,
    skirt_z_ends=36.0, skirt_z_beam=49.5, skirt_z_waist=52.0,
    us_hole_d=16.6,               # for measured Ø16.0 cans
    voxel_shell=0.45, voxel_small=0.2,
)
