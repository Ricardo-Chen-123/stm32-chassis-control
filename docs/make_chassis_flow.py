# -*- coding: utf-8 -*-
"""Generate docs/chassis_flow.svg for the README (pure Python, no deps)."""
import io, sys

FONT = "'Microsoft YaHei','Segoe UI',Arial,sans-serif"
W, H = 1300, 440
out = []
a = out.append

a(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
a('<defs>')
a('<marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
  '<path d="M0,0 L10,5 L0,10 z" fill="#475569"/></marker>')
a('</defs>')
a(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')

def box(x, y, w, h, title, sub_lines, fill, stroke):
    a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" fill="{fill}" stroke="{stroke}" stroke-width="1.8"/>')
    fs = 14.0 if len(title) <= 13 else (13.0 if len(title) <= 16 else 12.0)
    cx = x + w / 2
    a(f'<text x="{cx}" y="{y+28}" text-anchor="middle" font-family="{FONT}" font-size="{fs}" font-weight="600" fill="#0f172a">{title}</text>')
    if len(sub_lines) == 1:
        a(f'<text x="{cx}" y="{y+54}" text-anchor="middle" font-family="{FONT}" font-size="11.5" fill="#334155">{sub_lines[0]}</text>')
    elif len(sub_lines) == 2:
        a(f'<text x="{cx}" y="{y+49}" text-anchor="middle" font-family="{FONT}" font-size="11.5" fill="#334155">{sub_lines[0]}</text>')
        a(f'<text x="{cx}" y="{y+66}" text-anchor="middle" font-family="{FONT}" font-size="11.5" fill="#334155">{sub_lines[1]}</text>')

def arrow(pts, label=None, lx=None, ly=None, color="#475569", anchor="middle", fs=12.0):
    d = " ".join(f"{x},{y}" if i == 0 else f"L{x},{y}" for i, (x, y) in enumerate(pts))
    a(f'<path d="M{d}" fill="none" stroke="{color}" stroke-width="1.8" marker-end="url(#ar)"/>')
    if label:
        a(f'<text x="{lx}" y="{ly}" text-anchor="{anchor}" font-family="{FONT}" font-size="{fs}" fill="#475569">{label}</text>')

# ---- group container ----
a('<rect x="12" y="42" width="1276" height="130" rx="14" fill="#f8faff" stroke="#93c5fd" stroke-width="1.5" stroke-dasharray="7 5"/>')
a(f'<text x="32" y="64" font-family="{FONT}" font-size="15" font-weight="700" fill="#1e293b">STM32F427 · user/infantry（自写应用层）</text>')

# ---- main chain ----
Y, BH, BW = 76, 84, 156
STEP = 182
BLUE_F, BLUE_S = "#e0efff", "#3b82f6"
boxes = [
    ("遥控器 DBUS",          ["100 kbps / 18 B 帧"],            "#f1f5f9", "#94a3b8"),
    ("DBUS.c",               ["USART1 + DMA", "IDLE 中断解包"], BLUE_F, BLUE_S),
    ("DBUS_GetVelocity",     ["归一化 / 死区", "断联保护 / 斜推限幅"], BLUE_F, BLUE_S),
    ("Chassis_Solve_Speed",  ["麦轮逆解 v0 .. v3"],              BLUE_F, BLUE_S),
    ("Motor_Set_Speed",      ["m/s → rpm", "限速 · PI · 限幅"],  BLUE_F, BLUE_S),
    ("CAN.c",                ["CAN1 0x200", "四路电流指令"],     "#dcfce7", "#16a34a"),
    ("4 × C620 电调",        ["M3508 电机", "执行层"],            "#fff7ed", "#f59e0b"),
]
xs = [26 + i * STEP for i in range(7)]
for (title, subs, f, s), x in zip(boxes, xs):
    box(x, Y, BW, BH, title, subs, f, s)

for i in range(6):
    x0 = xs[i] + BW + 2
    x1 = xs[i + 1] - 3
    a(f'<path d="M{x0},{Y+BH/2} L{x1},{Y+BH/2}" fill="none" stroke="#475569" stroke-width="1.8" marker-end="url(#ar)"/>')

# ---- feedback 1: ESC -> CAN ----
arrow([(1196, Y + BH), (1196, 236), (1014, 236), (1014, Y + BH + 3)],
      label="0x201~0x204 回传 rpm / 电流", lx=1105, ly=228)
# ---- feedback 2: CAN -> MOTOR ----
arrow([(962, Y + BH), (962, 276), (832, 276), (832, Y + BH + 3)],
      label="motor_rpm[4]", lx=897, ly=268)

# ---- UART / VOFA branch ----
UX, UY, UW, UH = 660, 336, 260, 76
box(UX, UY, UW, UH, "USART2 115200", ["VOFA+ FireWater", "Motor_Debug 上报"], "#f5f3ff", "#8b5cf6")
arrow([(790, Y + BH), (790, UY - 2)], label="Motor_Debug: tar / fb / cur", lx=772, ly=304, anchor="end")

a('</svg>')
p = sys.argv[1] if len(sys.argv) > 1 else "chassis_flow.svg"
io.open(p, "w", encoding="utf-8").write("\n".join(out))
print("wrote", p)
