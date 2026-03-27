ansi_bg_blue = '\u001b[44m'
ansi_bg_red = '\u001b[30m'
ansi_bg_reset = '\u001b[0m'
ansi_bg_gray = '\u001b[0;100m'
ansi_black = '\u001b[30m'
ansi_blue = '\u001b[34m'
ansi_white = '\u001b[0;37m'
ansi_gray = '\u001b[0;90m'
powerline = ''

ansi_h_line = '─'
ansi_v_line = '│'
ansi_tl_corner_round = '╭'
ansi_tr_corner_round = '╮'
ansi_bl_corner_round = '╰'
ansi_br_corner_round = '╯'

cli = f'''
╭─────────────────────────   COMMANDS   ────────────────────────────╮
│                                                                   │
│    [W] Gerak Maju                      [A] Arm & Takeoff          │
│    [A] Gerak Kiri                      [G] Mode Guided            │
│    [S] Gerak Mundur                                               │
│    [W] Gerak Kanan                                                │
│    [Q] Yaw Kiri                                                   │
│    [E] Yaw Kanan                                                  │
│                                                                   │
╰───────────────────────────────────────────────────────────────────╯

╭──────────────────────────   STATUS   ─────────────────────────────╮
│                                                                   │
│    X       10.7777771                                             │
│    Y       236.111120                                             │
│    Z       7.37462020                                             │
│    Yaw     -0.5151511                                             │
│                                                                   │
└─────────{ansi_bg_blue}{ansi_black}   MODE   {ansi_bg_gray}{ansi_blue}{powerline}{ansi_white}{ansi_bg_gray} DISARMED {ansi_bg_reset}{ansi_gray}{powerline}                   {ansi_white}READ: w ─────────┘

Log messages here

'''


print(cli)
