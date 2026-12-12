#!/usr/bin/env python3
"""Patch alter Stonefish-Szenen (<=1.5-Syntax) auf 1.6.0.
 1) <specs thrust_coeff torque_coeff max_rpm inverted/>  ->  specs(max_setpoint,...) + rotor_dynamics + thrust_model
 2) <look ... color="r g b"> -> rgb="r g b"
Idempotent. Aufruf: patch_scn_1_6.py <dir_mit_scn> [--dry]"""
import re, sys, pathlib

SPECS = re.compile(r'<specs\b([^>]*?)/>', re.S)
ATTR = re.compile(r'(\w+)\s*=\s*"([^"]*)"')
ACT = re.compile(r'(<actuator\b[^>]*type="thruster"[^>]*>)(.*?)(</actuator>)', re.S)
LOOK = re.compile(r'(<look\b[^>]*?)\bcolor="([^"]*)"')


def fix_actuator(m):
    head, body, tail = m.groups()
    if 'max_setpoint' in body:
        return m.group(0)
    sm = SPECS.search(body)
    if not sm:
        return m.group(0)
    a = dict(ATTR.findall(sm.group(1)))
    if 'max_rpm' not in a:
        return m.group(0)
    ct, kq = a.get('thrust_coeff', '0.167'), a.get('torque_coeff', '0.016')
    inv = a.get('inverted', 'false')
    new_specs = (f'<specs max_setpoint="${{{a["max_rpm"]}/60.0*2.0*pi}}" '
                 f'inverted_setpoint="{inv}" normalized_setpoint="true"/>')
    body = body[:sm.start()] + new_specs + body[sm.end():]
    extra = ('\n\t\t\t<rotor_dynamics type="mechanical_pi">\n'
             '\t\t\t\t<kp value="1.0"/>\n\t\t\t\t<ki value="0.5"/>\n\t\t\t\t<ilimit value="2.0"/>\n'
             '\t\t\t</rotor_dynamics>\n'
             '\t\t\t<thrust_model type="fluid_dynamics">\n'
             f'\t\t\t\t<thrust_coeff forward="{ct}" reverse="{ct}"/>\n'
             f'\t\t\t\t<torque_coeff value="{kq}"/>\n'
             '\t\t\t</thrust_model>')
    if '</propeller>' in body:
        body = body.replace('</propeller>', '</propeller>' + extra, 1)
    else:
        return m.group(0)
    return head + body + tail


def main():
    d = pathlib.Path(sys.argv[1])
    dry = '--dry' in sys.argv
    for f in sorted(d.glob('*.scn')):
        t0 = f.read_text()
        n_th = sum(1 for x in ACT.finditer(t0) if 'max_setpoint' not in x.group(0))
        t = ACT.sub(fix_actuator, t0)
        t, n_col = LOOK.subn(r'\1rgb="\2"', t)
        if t != t0:
            print(f"{f.name}: Thruster-Bloecke ~{n_th}, color->rgb: {n_col}" + (" (dry)" if dry else ""))
            if not dry:
                f.write_text(t)
        else:
            print(f"{f.name}: unveraendert")

main()
