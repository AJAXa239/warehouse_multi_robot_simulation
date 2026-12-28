#!/usr/bin/env python3
from pathlib import Path

scripts = Path.home() / 'warehouse_ws/scripts'


def patch(path, pairs):
    text = path.read_text()
    for old, new in pairs:
        if old not in text:
            raise SystemExit(f'{path.name}: could not find {old!r}')
        text = text.replace(old, new, 1)
    path.write_text(text)


SPAWN_BOX = '''def spawn_shoebox(x, y, z):
    parts = ''
    for name, dz, size in (('body', 0.0, '0.30 0.18 0.11'), ('handle', 0.075, '0.04 0.04 0.04')):
        geo = f'<pose>0 0 {dz} 0 0 0</pose><geometry><box><size>{size}</size></box></geometry>'
        parts += (f'<collision name="{name}_c">{geo}<surface><friction><ode><mu>1.5</mu>'
                  '<mu2>1.5</mu2></ode></friction></surface></collision>'
                  f'<visual name="{name}_v">{geo}<material><ambient>0.6 0.4 0.2 1</ambient>'
                  '<diffuse>0.6 0.4 0.2 1</diffuse></material></visual>')
    sdf = ('<sdf version="1.9"><model name="cargo"><link name="link"><inertial><mass>0.2</mass>'
           '<inertia><ixx>7.4e-4</ixx><iyy>1.7e-3</iyy><izz>2.0e-3</izz></inertia></inertial>'
           f'{parts}</link></model></sdf>')
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-string', sdf, '-name', 'cargo',
                    '-x', str(x), '-y', str(y), '-z', str(z)], check=True)


def husky_pose():'''

patch(scripts / 'load_cargo.py', [
    ("TABLE_H, BOX = 0.4, 0.04\n", "TABLE_H, BOX_H, HANDLE = 0.4, 0.11, 0.04\n"),
    ("HIGH = 0.75", "HIGH = 0.80"),
    ("def husky_pose():", SPAWN_BOX),
    ("f'0.25 0.25 {TABLE_H}'", "f'0.36 0.24 {TABLE_H}'"),
    ("spawn('cargo', *TABLE, TABLE_H + BOX / 2, f'{BOX} {BOX} {BOX}', False)",
     "spawn_shoebox(*TABLE, TABLE_H + BOX_H / 2)"),
    ("(0.25, 0.25, TABLE_H)", "(0.36, 0.24, TABLE_H)"),
    ("pick_z = TABLE_H + BOX / 2 + TCP", "pick_z = TABLE_H + BOX_H + HANDLE / 2 + TCP"),
    ("place_z = floor + BOX / 2 + 0.005 + TCP",
     "place_z = floor + 0.005 + BOX_H + HANDLE / 2 + TCP"),
])

tray = scripts / 'add_tray.py'
text = tray.read_text()
start, end = text.index('PARTS = {'), text.index('for name, (x, y, z, size)')
tray.write_text(text[:start] + '''PARTS = {
    'floor': (0, 0, 0.2525, '0.35 0.23 0.01'),
    'front': (0.17, 0, 0.2775, '0.01 0.23 0.04'),
    'back': (-0.17, 0, 0.2775, '0.01 0.23 0.04'),
    'left': (0, 0.11, 0.2775, '0.33 0.01 0.04'),
    'right': (0, -0.11, 0.2775, '0.33 0.01 0.04'),
}
''' + text[end:])
print('patched')
