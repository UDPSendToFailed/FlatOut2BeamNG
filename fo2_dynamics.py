"""
FlatOut 2 -> BeamNG.drive Dynamic Destruction & Animated Signage Module
=======================================================================
100% data-driven conversion from FlatOut 2's native files (no map-specific hacks):
1. Parses `data/global/dynamics/dynamic_objects.bed` for ALL physics keys:
   Mass, Restitution, WakeupVelocity, Type, BonusType, DestroyFx, CollisionSound,
   MaxForce, BreakForce, BreakTorque, Hinge/Joint flags, AngleLimits/XAxisLimits.
2. Generates 4-frame animated glowing LED arrow billboard sprite sheets
   (`ledarrowboard_anim.png` + `_e.png`) for BeamNG `animFlags: 16`.
3. Builds Pre-Loaded Multi-Prop JBeam Clusters (`vehicles/<lvl>_c<N>/`) implementing
   FlatOut 2's exact 5 rigid-body constraint modes:
   - HINGE (OBJECT_GATE + OBJC dummy): coaxial 2-pin vertical hinge + |BOUNDED swing stop
     (BreakForce == 0 -> unbreakable FLT_MAX for cranes/tilt hazards).
   - JOINT (OBJECT_POLE + OBJC dummy): fixed base socket at OBJC pivot + 4 yield struts.
   - CROSSBAR (OBJECT_POLE without OBJC dummy): welded to nearest parent pole's top nodes.
   - SLEEP_LATCH (WakeupVelocity > 0, compound group_id >= 0, or DESTROYFX_GLASS):
     fragile gravity-hold latch that snaps instantly on touch (waking group_id together).
   - FREE (OBJECT_DEFAULT with WakeupVelocity == 0, group_id == -1): unanchored loose prop.
"""

import io
import json
import math
import os
import re
from PIL import Image, ImageDraw


def parse_dynamic_objects_bed(text):
    """Parse ALL physics keys (including nested Hinge/Joint limits & WakeupVelocity) from dynamic_objects.bed."""
    out = {}
    n = len(text)
    pat = re.compile(r'(?m)^[ \t]*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*\{')
    for m in pat.finditer(text):
        name = m.group(1)
        pos = m.end()
        depth = 1
        while pos < n and depth > 0:
            ch = text[pos]
            if ch == '{':
                depth += 1
            elif ch == '}':
                depth -= 1
            pos += 1
        body = text[m.end():pos - 1]

        def fval(key, default=0.0):
            mm = re.search(rf'\b{key}\s*=\s*([-0-9.]+)', body)
            return float(mm.group(1)) if mm else default

        def sval(key, default=''):
            mm = re.search(rf'\b{key}\s*=\s*([A-Z0-9_]+)', body)
            return mm.group(1) if mm else default

        ang_m = re.search(r'(?:AngleLimits|XAxisLimits)\s*=\s*\{\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*\}', body)
        out[name.lower()] = {
            'name': name,
            'mass': fval('Mass', 80.0),
            'restitution': fval('Restitution', 0.15),
            'wakeup_vel': fval('WakeupVelocity', 0.0),
            'type': sval('Type', 'OBJECT_DEFAULT'),
            'bonus': sval('BonusType', 'BONUSTYPE_ACCESSORY'),
            'fx': sval('DestroyFx', 'DESTROYFX_NONE'),
            'sound': sval('CollisionSound', 'COLLISIONSOUND_METAL'),
            'max_force': fval('MaxForce', 0.0),
            'break_force': fval('BreakForce', 0.0),
            'break_torque': fval('BreakTorque', 0.0),
            'has_hinge': 'Hinge' in body,
            'has_joint': 'Joint' in body,
            'angle_min': float(ang_m.group(1)) if ang_m else 0.0,
            'angle_max': float(ang_m.group(2)) if ang_m else 0.0,
            'avoid_impact': 'CATEGORY_AVOID_IMPACT' in body,
        }
    return out


def build_led_arrow_anim(raw_dds_bytes, tex_dir):
    """Build 4-frame glowing amber LED chevron sprite sheet (2048x256) + emissive map."""
    base = Image.open(io.BytesIO(raw_dds_bytes)).convert('RGB')
    w, h = base.size
    sheet = Image.new('RGB', (w * 4, h))
    emiss = Image.new('RGB', (w * 4, h), (0, 0, 0))

    panel_xs = [
        (int(w * 0.045), int(w * 0.255)),
        (int(w * 0.275), int(w * 0.485)),
        (int(w * 0.515), int(w * 0.725)),
        (int(w * 0.750), int(w * 0.960)),
    ]
    y_top = int(h * 0.36)
    y_bot = int(h * 0.91)
    y_mid = (y_top + y_bot) // 2

    for frame in range(4):
        f_img = base.copy()
        e_img = Image.new('RGB', (w, h), (0, 0, 0))
        d_f = ImageDraw.Draw(f_img)
        d_e = ImageDraw.Draw(e_img)
        for p_idx in range(frame + 1):
            x0, x1 = panel_xs[p_idx]
            pw = x1 - x0
            pts_glow = [
                (x0 + int(pw * 0.16), y_top + 6),
                (x0 + int(pw * 0.44), y_top + 6),
                (x0 + int(pw * 0.84), y_mid),
                (x0 + int(pw * 0.44), y_bot - 6),
                (x0 + int(pw * 0.16), y_bot - 6),
                (x0 + int(pw * 0.56), y_mid),
            ]
            d_f.polygon(pts_glow, fill=(255, 195, 25))
            d_e.polygon(pts_glow, fill=(255, 195, 25))
            for gx in range(x0, x1, 8):
                d_f.line([(gx, y_top), (gx, y_bot)], fill=(40, 28, 4), width=1)
                d_e.line([(gx, y_top), (gx, y_bot)], fill=(30, 20, 0), width=1)
            for gy in range(y_top, y_bot, 8):
                d_f.line([(x0, gy), (x1, gy)], fill=(40, 28, 4), width=1)
                d_e.line([(x0, gy), (x1, gy)], fill=(30, 20, 0), width=1)
        sheet.paste(f_img, (frame * w, 0))
        emiss.paste(e_img, (frame * w, 0))

    anim_name = 'ledarrowboard_anim.png'
    emiss_name = 'ledarrowboard_anim_e.png'
    sheet.save(os.path.join(tex_dir, anim_name))
    emiss.save(os.path.join(tex_dir, emiss_name))
    return anim_name, emiss_name


def mat4_fo2_to_bng_rot_quat(mat4):
    """Convert FlatOut 2 D3D9 row-major LH Y-up 4x4 matrix to BeamNG RH Z-up 3x3 rot_mat."""
    m0, m1, m2 = mat4[0], mat4[1], mat4[2]
    m4, m5, m6 = mat4[4], mat4[5], mat4[6]
    m8, m9, m10 = mat4[8], mat4[9], mat4[10]

    r00, r01, r02 = m0, m8, m4
    r10, r11, r12 = m2, m10, m6
    r20, r21, r22 = m1, m9, m5

    def norm3(a, b, c):
        L = math.sqrt(a * a + b * b + c * c)
        return (a / L, b / L, c / L) if L > 1e-6 else (1.0, 0.0, 0.0)

    c0 = norm3(r00, r10, r20)
    c1 = norm3(r01, r11, r21)
    c2 = norm3(
        c0[1] * c1[2] - c0[2] * c1[1],
        c0[2] * c1[0] - c0[0] * c1[2],
        c0[0] * c1[1] - c0[1] * c1[0],
    )
    c1 = norm3(
        c2[1] * c0[2] - c2[2] * c0[1],
        c2[2] * c0[0] - c2[0] * c0[2],
        c2[0] * c0[1] - c2[1] * c0[0],
    )
    r00, r10, r20 = c0
    r01, r11, r21 = c1
    r02, r12, r22 = c2

    return [
        round(r00, 6), round(r01, 6), round(r02, 6),
        round(r10, 6), round(r11, 6), round(r12, 6),
        round(r20, 6), round(r21, 6), round(r22, 6),
    ]


def transform_pt_fo2_to_bng(p_bng_local, mat4):
    """Transform a local BeamNG Z-up vertex by FlatOut 2's 4x4 row-major Y-up matrix."""
    x, y, z = p_bng_local[0], p_bng_local[2], p_bng_local[1]
    fx = x * mat4[0] + y * mat4[4] + z * mat4[8] + mat4[12]
    fy = x * mat4[1] + y * mat4[5] + z * mat4[9] + mat4[13]
    fz = x * mat4[2] + y * mat4[6] + z * mat4[10] + mat4[14]
    return (fx, fz, fy)


def transform_dir_fo2_to_bng(n_bng_local, mat4):
    x, y, z = n_bng_local[0], n_bng_local[2], n_bng_local[1]
    fx = x * mat4[0] + y * mat4[4] + z * mat4[8]
    fy = x * mat4[1] + y * mat4[5] + z * mat4[9]
    fz = x * mat4[2] + y * mat4[6] + z * mat4[10]
    L = math.sqrt(fx * fx + fy * fy + fz * fz)
    if L > 1e-6:
        return (fx / L, fz / L, fy / L)
    return (0.0, 0.0, 1.0)


def write_multi_node_dae(path, model_meshes):
    """Write ONE COLLADA .dae containing multiple named <node> meshes."""
    all_mats = sorted({m for mt in model_meshes.values() for m, tris in mt.items() if tris})
    if not all_mats:
        return False

    out = [
        '<?xml version="1.0" encoding="utf-8"?>',
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
        '  <asset>',
        '    <contributor><author>FlatOut 2 BeamNG Converter</author></contributor>',
        '    <unit meter="1" name="meter"/>',
        '    <up_axis>Z_UP</up_axis>',
        '  </asset>',
        '  <library_effects>',
    ]
    for m in all_mats:
        out.append(f'    <effect id="{m}-effect"><profile_COMMON><technique sid="common"><lambert><diffuse><color>0.8 0.8 0.8 1</color></diffuse></lambert></technique></profile_COMMON></effect>')
    out.append('  </library_effects>')
    out.append('  <library_materials>')
    for m in all_mats:
        out.append(f'    <material id="{m}-material" name="{m}"><instance_effect url="#{m}-effect"/></material>')
    out.append('  </library_materials>')
    out.append('  <library_geometries>')

    valid_nodes = []
    for node_name, mat_tris in sorted(model_meshes.items()):
        positions, pos_map = [], {}
        normals, norm_map = [], {}
        uvs, uv_map = [], {}
        mat_indices = {}
        for m, tris in mat_tris.items():
            if not tris:
                continue
            idxs = []
            for tri in tris:
                (p0, p1, p2), (uv0, uv1, uv2) = tri[0], tri[1]
                n = tri[-1]
                nk = (round(n[0], 3), round(n[1], 3), round(n[2], 3))
                ni = norm_map.get(nk)
                if ni is None:
                    ni = len(normals); norm_map[nk] = ni; normals.append(nk)
                for p, u in ((p0, uv0), (p1, uv1), (p2, uv2)):
                    pk = (round(p[0], 4), round(p[1], 4), round(p[2], 4))
                    pi = pos_map.get(pk)
                    if pi is None:
                        pi = len(positions); pos_map[pk] = pi; positions.append(pk)
                    uk = (round(u[0], 4), round(u[1], 4))
                    ui = uv_map.get(uk)
                    if ui is None:
                        ui = len(uvs); uv_map[uk] = ui; uvs.append(uk)
                    idxs.extend((pi, ni, ui))
            mat_indices[m] = (len(tris), idxs)
        if not mat_indices:
            continue
        valid_nodes.append((node_name, sorted(mat_indices.keys())))
        pos_str = ' '.join(f'{x:.4f} {y:.4f} {z:.4f}' for x, y, z in positions)
        norm_str = ' '.join(f'{x:.3f} {y:.3f} {z:.3f}' for x, y, z in normals)
        uv_str = ' '.join(f'{u:.4f} {v:.4f}' for u, v in uvs)
        out.append(f'    <geometry id="{node_name}-mesh" name="{node_name}">')
        out.append('      <mesh>')
        out.append(f'        <source id="{node_name}-positions"><float_array id="{node_name}-positions-array" count="{len(positions)*3}">{pos_str}</float_array><technique_common><accessor source="#{node_name}-positions-array" count="{len(positions)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>')
        out.append(f'        <source id="{node_name}-normals"><float_array id="{node_name}-normals-array" count="{len(normals)*3}">{norm_str}</float_array><technique_common><accessor source="#{node_name}-normals-array" count="{len(normals)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>')
        out.append(f'        <source id="{node_name}-uvs"><float_array id="{node_name}-uvs-array" count="{len(uvs)*2}">{uv_str}</float_array><technique_common><accessor source="#{node_name}-uvs-array" count="{len(uvs)}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>')
        out.append(f'        <vertices id="{node_name}-vertices"><input semantic="POSITION" source="#{node_name}-positions"/></vertices>')
        for m in sorted(mat_indices.keys()):
            cnt, idxs = mat_indices[m]
            out.append(f'        <triangles material="{m}-material" count="{cnt}">')
            out.append(f'          <input semantic="VERTEX" source="#{node_name}-vertices" offset="0"/>')
            out.append(f'          <input semantic="NORMAL" source="#{node_name}-normals" offset="1"/>')
            out.append(f'          <input semantic="TEXCOORD" source="#{node_name}-uvs" offset="2" set="0"/>')
            out.append(f'          <p>{" ".join(str(x) for x in idxs)}</p>')
            out.append('        </triangles>')
        out.append('      </mesh>')
        out.append('    </geometry>')

    out.extend([
        '  </library_geometries>',
        '  <library_visual_scenes>',
        '    <visual_scene id="Scene" name="Scene">',
    ])
    for node_name, mnames in valid_nodes:
        out.append(f'      <node id="{node_name}" name="{node_name}" type="NODE">')
        out.append('        <matrix sid="transform">1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>')
        out.append(f'        <instance_geometry url="#{node_name}-mesh" name="{node_name}">')
        out.append('          <bind_material><technique_common>')
        for m in mnames:
            out.append(f'            <instance_material symbol="{m}-material" target="#{m}-material"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material>')
        out.append('          </technique_common></bind_material>')
        out.append('        </instance_geometry>')
        out.append('      </node>')
    out.extend([
        '    </visual_scene>',
        '  </library_visual_scenes>',
        '  <scene><instance_visual_scene url="#Scene"/></scene>',
        '</COLLADA>',
    ])
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out))
    return True


# FlatOut 2 cars have an ~6.5x effective momentum multiplier vs CATEGORY_DYNAMIC_OBJECT.
FO2_MASS_SCALE = 1.0 / 6.5

SOUND_TO_MAT_GROUND = {
    'COLLISIONSOUND_WOOD': ('|NM_WOOD', 'wood', 0.75),
    'COLLISIONSOUND_TIRE': ('|NM_RUBBER', 'rubber', 0.95),
    'COLLISIONSOUND_RUBBERBRUSH': ('|NM_RUBBER', 'rubber', 0.85),
    'COLLISIONSOUND_PLASTIC': ('|NM_PLASTIC', 'plastic', 0.65),
    'COLLISIONSOUND_HEAVYPLASTIC': ('|NM_PLASTIC', 'plastic', 0.70),
    'COLLISIONSOUND_SOFT': ('|NM_PLASTIC', 'plastic', 0.70),
    'COLLISIONSOUND_NONE': ('|NM_PLASTIC', 'plastic', 0.60),
    'COLLISIONSOUND_WIREFENCE': ('|NM_METAL', 'metal', 0.65),
    'COLLISIONSOUND_PLATEFENCE': ('|NM_METAL', 'metal', 0.65),
    'COLLISIONSOUND_LIGHTMETAL': ('|NM_METAL', 'metal', 0.65),
}


def classify_jbeam_physics(group_name, bed_info, has_dummy=False, group_id=-1):
    """Translate FlatOut 2 dynamic_objects.bed class strictly into solver-safe BeamNG JBeam parameters."""
    g = group_name.lower()
    info = bed_info.get(g, {})
    fo2_mass = info.get('mass', 80.0)
    otype = info.get('type', 'OBJECT_DEFAULT')
    snd = info.get('sound', 'COLLISIONSOUND_METAL')
    fx = info.get('fx', 'DESTROYFX_NONE')
    wakeup = info.get('wakeup_vel', 0.0)
    bf = info.get('break_force', 0.0)
    max_f = info.get('max_force', 0.0)

    if fx == 'DESTROYFX_GLASS':
        mat, gmodel, fric = ('|NM_GLASS', 'glass', 0.50)
    else:
        mat, gmodel, fric = SOUND_TO_MAT_GROUND.get(snd, ('|NM_METAL', 'metal', 0.72))

    # Scale FO2 arcade mass to Newtonian BeamNG mass (min 6.4 kg = 0.8 kg/node for 2000Hz solver safety)
    scale = (1.0 / 10.0) if (snd == 'COLLISIONSOUND_NONE' or info.get('avoid_impact')) else FO2_MASS_SCALE
    bng_mass = max(6.4, min(240.0, fo2_mass * scale))
    node_w = round(bng_mass / 8.0, 2)

    # Crisp, non-rubbery cage stiffness (safe at 2000 Hz with triangulated 0-DOF anchors)
    spring = round(min(node_w * 16000.0, max(12000.0, node_w * 15000.0)))
    damp = round(min(node_w * 42.0, max(28.0, node_w * 38.0)))

    if mat == '|NM_GLASS':
        deform, strength = round(spring * 0.08), round(spring * 0.16)
    elif snd in ('COLLISIONSOUND_CARPART', 'COLLISIONSOUND_PLATEFENCE', 'COLLISIONSOUND_WIREFENCE'):
        deform, strength = round(spring * 0.35), 'FLT_MAX'
    else:
        deform, strength = round(spring * 0.75), 'FLT_MAX'

    # Exact FlatOut 2 constraint modes derived strictly from .bed + OBJC + group_id:
    if (info.get('has_hinge') or otype == 'OBJECT_GATE') and has_dummy:
        mode = 'HINGE'
        # BreakForce == 0.0 in FO2 means unbreakable mount (cranes, tilt hazards)
        latch_strength = 'FLT_MAX' if bf == 0.0 else max(4000.0, min(40000.0, bf * 0.25))
    elif (info.get('has_joint') or otype == 'OBJECT_POLE') and has_dummy:
        mode = 'JOINT'
        latch_strength = 'FLT_MAX' if bf == 0.0 else max(6000.0, min(45000.0, bf * 0.18))
    elif (info.get('has_joint') or otype == 'OBJECT_POLE') and not has_dummy:
        # Jointed sub-part without ground dummy (e.g. wood_electricpole_crossbar, BreakForce = 100)
        mode = 'CROSSBAR'
        latch_strength = max(400.0, bf * 4.0) if bf > 0.0 else 800.0
    else:
        # In FlatOut 2's physics engine, ALL OBJECT_DEFAULT props spawn asleep (frozen at 1G)
        # until touched by a car or neighbor! WakeupVelocity sets the wake threshold.
        mode = 'SLEEP_LATCH'
        latch_strength = round(max(600.0, bng_mass * 9.81 * (6.0 + wakeup * 0.5)))

    return {
        'node_weight': node_w,
        'total_mass': bng_mass,
        'fo2_mass': fo2_mass,
        'material': mat,
        'ground_model': gmodel,
        'friction': fric,
        'spring': spring,
        'damp': damp,
        'deform': deform,
        'strength': strength,
        'mode': mode,
        'latch_strength': latch_strength,
        'max_force': max_f,
        'angle_max': abs(info.get('angle_max', 90.0)) or 90.0,
    }


def build_cluster_jbeam(cluster_name, prop_specs):
    """
    Build ONE self-contained multi-prop JBeam vehicle implementing FO2's exact 5 modes:
    FREE, SLEEP_LATCH, HINGE (coaxial + |BOUNDED stop), JOINT (base socket), and CROSSBAR (parent pole weld).
    Right-handed BeamNG refNodes: r0=(0,0,0), r1=(0,1,0) [back], r2=(1,0,0) [left], r3=(0,0,1) [up].
    """
    nodes = [
        ['id', 'posX', 'posY', 'posZ'],
        {'nodeWeight': 5.0, 'fixed': True, 'collision': False, 'selfCollision': False, 'group': ''},
        ['r0', 0.0, 0.0, 0.0],
        ['r1', 0.0, 1.0, 0.0],
        ['r2', 1.0, 0.0, 0.0],
        ['r3', 0.0, 0.0, 1.0],
    ]
    beams = [
        ['id1:', 'id2:'],
        {'beamPrecompression': 1, 'beamType': '|NORMAL', 'beamLongBound': 1, 'beamShortBound': 1},
    ]
    triangles = [['id1:', 'id2:', 'id3:']]
    flexbodies = [
        ['mesh', '[group]:'],
        {'rot': {'x': 0, 'y': 0, 'z': 0}, 'pos': {'x': 0, 'y': 0, 'z': 0}},
    ]

    # Compute 3D AABB connected components (margin = 0.35 m) + group_id >= 0 unions
    # among SLEEP_LATCH props so physically touching structures (watertank + support truss + pipes,
    # bridge deck + posts, umbrella + base) share ONE wake breakGroup and drop together when hit!
    n_props = len(prop_specs)
    parent = list(range(n_props))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    # Union by shared group_id >= 0
    gid_first = {}
    aabbs = []
    # Count connected-component sizes so multi-part structures get spawn-proof breakGroups
    comp_size = {}
    for k in range(n_props):
        r = find(k)
        comp_size[r] = comp_size.get(r, 0) + 1

    for k, spec in enumerate(prop_specs):
        cs = spec['corners']
        xs = [c[0] for c in cs]; ys = [c[1] for c in cs]; zs = [c[2] for c in cs]
        aabbs.append((min(xs), max(xs), min(ys), max(ys), min(zs), max(zs)))
        gid = spec.get('group_id', -1)
        if gid >= 0:
            if gid in gid_first:
                union(k, gid_first[gid])
            else:
                gid_first[gid] = k

    # Union any two SLEEP_LATCH props whose 3D AABBs touch within 0.35 m
    MARGIN = 0.35
    sl_indices = [k for k, s in enumerate(prop_specs) if s['phys']['mode'] == 'SLEEP_LATCH']
    for ii in range(len(sl_indices)):
        a = sl_indices[ii]
        ax0, ax1, ay0, ay1, az0, az1 = aabbs[a]
        for jj in range(ii + 1, len(sl_indices)):
            b = sl_indices[jj]
            bx0, bx1, by0, by1, bz0, bz1 = aabbs[b]
            if (ax0 <= bx1 + MARGIN and bx0 <= ax1 + MARGIN and
                ay0 <= by1 + MARGIN and by0 <= ay1 + MARGIN and
                az0 <= bz1 + MARGIN and bz0 <= az1 + MARGIN):
                union(a, b)

    # Pre-index JOINT poles in this cluster (both top center & 3D AABB) so CROSSBARs AND any
    # SLEEP_LATCH sub-part physically touching a pole (e.g. lamp arms) weld to the pole instead of sky!
    pole_tops = []
    pole_aabbs = []
    # Count connected-component sizes so multi-part structures get spawn-proof breakGroups
    comp_size = {}
    for k in range(n_props):
        r = find(k)
        comp_size[r] = comp_size.get(r, 0) + 1

    for k, spec in enumerate(prop_specs):
        if spec['phys']['mode'] == 'JOINT':
            cs = spec['corners']
            top_mid = (
                0.25 * (cs[4][0] + cs[5][0] + cs[6][0] + cs[7][0]),
                0.25 * (cs[4][1] + cs[5][1] + cs[6][1] + cs[7][1]),
                0.25 * (cs[4][2] + cs[5][2] + cs[6][2] + cs[7][2]),
            )
            pole_tops.append((k, top_mid))
            pole_aabbs.append((k, aabbs[k]))

    # Re-route any SLEEP_LATCH prop touching a JOINT pole's 3D AABB (within 0.6 m) to weld to that pole!
    pole_attached = {}  # k -> pole_k
    for k in sl_indices:
        ax0, ax1, ay0, ay1, az0, az1 = aabbs[k]
        for pk, (bx0, bx1, by0, by1, bz0, bz1) in pole_aabbs:
            if (ax0 <= bx1 + 0.6 and bx0 <= ax1 + 0.6 and
                ay0 <= by1 + 0.6 and by0 <= ay1 + 0.6 and
                az0 <= bz1 + 0.6 and bz0 <= az1 + 0.6):
                pole_attached[k] = pk
                break

    # Count connected-component sizes so multi-part structures get spawn-proof breakGroups
    comp_size = {}
    for k in range(n_props):
        r = find(k)
        comp_size[r] = comp_size.get(r, 0) + 1

    for k, spec in enumerate(prop_specs):
        mesh_name = spec['mesh_name']
        corners = spec['corners']
        phys = spec['phys']
        mode = phys['mode']
        grp = f'p_{k}'
        flexbodies.append([mesh_name, [grp]])

        # selfCollision=False keeps 2000Hz cluster physics fast (vehicle-to-prop & cross-cluster still collide!)
        nodes.append({
            'nodeWeight': phys['node_weight'],
            'frictionCoef': phys['friction'],
            'nodeMaterial': phys['material'],
            'collision': True,
            'selfCollision': False,
            'fixed': False,
            'group': grp,
        })
        nids = [f'p{k}_{i}' for i in range(8)]
        # Inset JBeam collision nodes by 4% toward prop centroid (max 4 cm) so props sitting flush
        # against static concrete bridges/sidewalks/walls never suffer frame-1 static-mesh pushout!
        cx_p = sum(c[0] for c in corners) / 8.0
        cy_p = sum(c[1] for c in corners) / 8.0
        cz_p = sum(c[2] for c in corners) / 8.0
        anc_spring = round(min(phys['node_weight'] * 3800.0, max(2500.0, phys['spring'] * 0.35)))
        anc_damp = round(min(phys['node_weight'] * 70.0, max(45.0, phys['damp'] * 1.8)))
        c_size = comp_size.get(find(k), 1)
        if mode == 'JOINT' and spec.get('dummy_local'):
            ls_meta = phys['latch_strength']
            snap_meta = 'FLT_MAX' if ls_meta == 'FLT_MAX' else round(max(8000.0, ls_meta / 3.0))
        elif mode == 'HINGE' and spec.get('dummy_local'):
            snap_meta = phys['latch_strength']
        elif mode in ('SLEEP_LATCH', 'CROSSBAR'):
            if c_size > 1:
                snap_meta = round(max(4500.0, phys['total_mass'] * 9.81 * 12.0))
            elif phys.get('fo2_mass', 80.0) <= 50.0:
                snap_meta = round(max(600.0, phys['total_mass'] * 9.81 * 6.0))
            else:
                snap_meta = round(max(2200.0, phys['total_mass'] * 9.81 * 10.0))
        else:
            snap_meta = 0

        inset_corners = []
        for i in range(8):
            c = corners[i]
            dx, dy, dz = c[0] - cx_p, c[1] - cy_p, c[2] - cz_p
            L = math.sqrt(dx * dx + dy * dy + dz * dz)
            if L > 0.25:
                shrink = min(0.04, L * 0.04) / L
                ic = (c[0] - dx * shrink, c[1] - dy * shrink, c[2] - dz * shrink)
            else:
                ic = c
            inset_corners.append(ic)
            if i == 0:
                nodes.append([nids[i], round(ic[0], 3), round(ic[1], 3), round(ic[2], 3), {
                    'fo2Name': mesh_name,
                    'fo2Mode': mode,
                    'fo2Mass': round(phys['total_mass'], 1),
                    'fo2Spr': phys['spring'],
                    'fo2AncSpr': anc_spring,
                    'fo2Snap': snap_meta,
                }])
            else:
                nodes.append([nids[i], round(ic[0], 3), round(ic[1], 3), round(ic[2], 3)])
        corners = inset_corners

        beams.append({
            'beamType': '|NORMAL',
            'beamLongBound': 1,
            'beamShortBound': 1,
            'beamSpring': phys['spring'],
            'beamDamp': phys['damp'],
            'beamDeform': phys['deform'],
            'beamStrength': phys['strength'],
            'breakGroup': '',
            'breakGroupType': 0,
        })
        for a, b in (
            (0, 1), (2, 3), (0, 2), (1, 3),
            (4, 5), (6, 7), (4, 6), (5, 7),
            (0, 4), (1, 5), (2, 6), (3, 7),
            (0, 3), (1, 2), (4, 7), (5, 6),
            (0, 5), (1, 4), (2, 7), (3, 6),
            (0, 6), (2, 4), (1, 7), (3, 5),
            (0, 7), (1, 6), (2, 5), (3, 4),
        ):
            beams.append([nids[a], nids[b]])

        if mode == 'HINGE' and spec.get('dummy_local'):
            # TRUE FO2 COAXIAL VERTICAL HINGE + |BOUNDED swing stop!
            dx, dy, _ = spec['dummy_local']
            z_bot = min(c[2] for c in corners)
            z_top = max(c[2] for c in corners)
            h0, h1, s0 = f'h{k}_0', f'h{k}_1', f'hs{k}_0'
            cx_m = sum(c[0] for c in corners) / 8.0
            cy_m = sum(c[1] for c in corners) / 8.0
            vx, vy = cx_m - dx, cy_m - dy
            vlen = math.hypot(vx, vy) or 1.0
            ux, uy = vx / vlen, vy / vlen

            nodes.append({'nodeWeight': max(2.0, phys['node_weight']), 'fixed': True, 'collision': False, 'selfCollision': False, 'group': ''})
            nodes.append([h0, round(dx, 3), round(dy, 3), round(z_bot, 3)])
            nodes.append([h1, round(dx, 3), round(dy, 3), round(z_top, 3)])
            nodes.append([s0, round(dx - ux * vlen, 3), round(dy - uy * vlen, 3), round(0.5 * (z_bot + z_top), 3)])

            # Divide total gate BreakForce across the 16 hinge beams so beamStrength is per-beam!
            h_str = 'FLT_MAX' if phys['latch_strength'] == 'FLT_MAX' else round(max(400.0, phys['latch_strength'] / 16.0))
            beams.append({
                'beamType': '|NORMAL',
                'beamSpring': anc_spring,
                'beamDamp': anc_damp,
                'beamDeform': h_str,
                'beamStrength': h_str,
                'breakGroup': f'hinge_{k}',
                'breakGroupType': 0,
            })
            for i in range(8):
                beams.append([h0, nids[i]])
                beams.append([h1, nids[i]])

            # True |BOUNDED swing limiter using exact chord ratio for AngleLimits from dynamic_objects.bed:
            # At 0 deg (closed), dist(s0, far) = 2*R. At ±theta, dist = 2*R*sqrt((1 + cos(theta))/2).
            far_idx = max(range(4), key=lambda i: (corners[i][0] - dx) ** 2 + (corners[i][1] - dy) ** 2)
            ang_rad = math.radians(min(170.0, phys['angle_max']))
            short_b = round(math.sqrt(max(0.04, 0.5 * (1.0 + math.cos(ang_rad)))), 3)
            beams.append({
                'beamType': '|BOUNDED',
                'beamSpring': 0,
                'beamDamp': round(anc_damp * 0.35),
                'beamLimitSpring': anc_spring,
                'beamLimitDamp': anc_damp,
                'beamLongBound': 1.03,
                'beamShortBound': short_b,
                'beamDeform': h_str,
                'beamStrength': h_str,
                'breakGroup': f'hinge_{k}',
                'breakGroupType': 0,
            })
            beams.append([s0, nids[far_idx]])

        elif mode == 'JOINT' and spec.get('dummy_local'):
            # TRUE FO2 ELECTRIC POLE: fully triangulated 4-pin rigid truss (0 DOF at rest — CANNOT sway!)
            # Shares breakGroup `pole_{k}` with its attached crossbar & lamp arm so nothing ever floats!
            aids = [f'j{k}_{i}' for i in range(4)]
            nodes.append({'nodeWeight': max(3.0, phys['node_weight']), 'fixed': True, 'collision': False, 'selfCollision': False, 'group': ''})
            for i in range(4):
                ci = corners[i]
                nodes.append([aids[i], round(ci[0], 3), round(ci[1], 3), round(ci[2] - 0.30, 3)])

            ls = phys['latch_strength']
            p_str = 'FLT_MAX' if ls == 'FLT_MAX' else round(max(8000.0, ls / 3.0))
            beams.append({
                'beamType': '|NORMAL',
                'beamSpring': anc_spring,
                'beamDamp': round(anc_damp * 1.5),
                'beamDeform': p_str,
                'beamStrength': p_str,
                'breakGroup': f'pole_{k}',
                'breakGroupType': 0,
            })
            # Vertical + diagonal triangulation (0 DOF — mathematically rigid against X/Y/Z/roll/pitch/yaw!)
            for i in range(4):
                beams.append([aids[i], nids[i]])
                beams.append([aids[i], nids[4 + i]])
            beams.extend([
                [aids[0], nids[1]], [aids[1], nids[3]], [aids[3], nids[2]], [aids[2], nids[0]],
                [aids[0], nids[2]], [aids[1], nids[0]], [aids[2], nids[3]], [aids[3], nids[1]],
            ])

        elif (mode == 'CROSSBAR' and pole_tops) or (k in pole_attached):
            # Weld crossbar / lamp arm to its parent pole's top 4 nodes AND share `pole_{pk}` breakGroup
            # so if the pole ever breaks, the crossbar & lamp arm NEVER float in mid-air!
            if k in pole_attached:
                pk = pole_attached[k]
            else:
                cx_m = sum(c[0] for c in corners) / 8.0
                cy_m = sum(c[1] for c in corners) / 8.0
                cz_m = sum(c[2] for c in corners) / 8.0
                pk, _ = min(pole_tops, key=lambda item: (item[1][0] - cx_m) ** 2 + (item[1][1] - cy_m) ** 2 + (item[1][2] - cz_m) ** 2)
            cb_str = round(max(2500.0, phys['latch_strength'] * 1.5))
            beams.append({
                'beamType': '|NORMAL',
                'beamSpring': anc_spring,
                'beamDamp': round(anc_damp * 1.5),
                'beamDeform': round(cb_str * 0.7),
                'beamStrength': cb_str,
                'breakGroup': f'xbar_{k}',
                'breakGroupType': 0,
            })
            for i in range(4):
                beams.append([f'p{pk}_{4 + i}', nids[i]])
                beams.append([f'p{pk}_{4 + i}', nids[4 + ((i + 1) % 4)]])

        elif mode in ('SLEEP_LATCH', 'CROSSBAR'):
            # FO2 OBJECT_DEFAULT SLEEP-LATCH: fully triangulated 4-pin rigid truss (0 DOF — CANNOT sway!)
            # Eliminates the 4-bar parallelogram pendulum completely; snaps ALL beams instantly on car hit!
            bgrp = f'struct_{find(k)}'
            aids = [f'a{k}_{i}' for i in range(4)]
            nodes.append({'nodeWeight': phys['node_weight'], 'fixed': True, 'collision': False, 'selfCollision': False, 'group': ''})
            for i in range(4):
                ci = corners[i]
                nodes.append([aids[i], round(ci[0], 3), round(ci[1], 3), round(ci[2] - 0.30, 3)])
            sl_str = snap_meta
            beams.append({
                'beamType': '|NORMAL',
                'beamSpring': anc_spring,
                'beamDamp': round(anc_damp * 1.5),
                'beamDeform': sl_str,
                'beamStrength': sl_str,
                'breakGroup': bgrp,
                'breakGroupType': 0,
            })
            for i in range(4):
                beams.append([aids[i], nids[i]])
                beams.append([aids[i], nids[4 + i]])
            beams.extend([
                [aids[0], nids[1]], [aids[1], nids[3]], [aids[3], nids[2]], [aids[2], nids[0]],
                [aids[0], nids[2]], [aids[1], nids[0]], [aids[2], nids[3]], [aids[3], nids[1]],
            ])

        triangles.append({'dragCoef': 3, 'groundModel': phys['ground_model']})
        triangles.extend([
            [nids[0], nids[2], nids[3]], [nids[0], nids[3], nids[1]],
            [nids[4], nids[5], nids[7]], [nids[4], nids[7], nids[6]],
            [nids[0], nids[1], nids[5]], [nids[0], nids[5], nids[4]],
            [nids[2], nids[6], nids[7]], [nids[2], nids[7], nids[3]],
            [nids[0], nids[4], nids[6]], [nids[0], nids[6], nids[2]],
            [nids[1], nids[3], nids[7]], [nids[1], nids[7], nids[5]],
        ])

    return {
        cluster_name: {
            'information': {'authors': 'FlatOut 2 Port', 'name': f'FlatOut 2 Destruction Cluster ({cluster_name})'},
            'slotType': 'main',
            'flexbodies': flexbodies,
            'refNodes': [
                ['ref:', 'back:', 'left:', 'up:'],
                ['r0', 'r1', 'r2', 'r3'],
            ],
            'nodes': nodes,
            'beams': beams,
            'triangles': triangles,
        }
    }


def generate_preload_clusters_lua(level_name, cluster_origins):
    """
    Pre-load all multi-prop JBeam clusters ONCE at level start (ZERO runtime spawning, ZERO stutter!),
    and use BeamNG's native veh:setActive(1/0) using exact 2D AABB distance so NO edge prop is ever a ghost!
    """
    entries = []
    for idx, (cname, (cx, cy, cz), (x0, x1, y0, y1)) in enumerate(cluster_origins):
        entries.append(f'  {{ idx = {idx}, name = "{cname}", pos = vec3({cx:.3f}, {cy:.3f}, {cz:.3f}), x0 = {x0:.1f}, x1 = {x1:.1f}, y0 = {y0:.1f}, y1 = {y1:.1f} }},')
    entries_str = '\n'.join(entries)
    return f"""-- FlatOut 2 -> BeamNG.drive Pre-Loaded Multi-Prop Destruction Clusters ({level_name})
-- All clusters load ONCE at level start; native veh:setActive(1/0) uses exact cluster AABB distance.
local M = {{}}

local WAKE_MARGIN_SQ = 110.0 * 110.0
local SLEEP_MARGIN_SQ = 150.0 * 150.0
local TICK_INTERVAL = 0.20

-- Live controls & stability tuner state
local uiOpen = true
local arcadeMode = false
local anchorSpringMult = 1.0
local anchorDampMult = 1.0
local anchorSnapMult = 1.0
local cageSpringMult = 1.0
local cageDampMult = 1.0

-- Optional FlatOut 2 soundtrack player state (uses fo2_soundtrack.zip if installed)
local musicList = {{}}
local musicLoaded = false
local musicIdx = 1
local musicPlaying = false
local musicShuffle = true
local musicVol = 0.55
local musicSrc = nil
local musicElapsed = 0.0
local musicDur = 0.0

local function stopMusic()
  if musicSrc then
    pcall(function()
      local sfx = scenetree.findObjectById(musicSrc)
      if sfx then sfx:stop(-1) end
      Engine.Audio.deleteSource(musicSrc)
    end)
    musicSrc = nil
  end
  musicPlaying = false
  musicElapsed = 0.0
end

local function loadMusicList()
  if musicLoaded then return end
  musicLoaded = true
  if FS and FS:fileExists("art/sound/fo2_music/playlist.json") then
    local data = jsonReadFile("art/sound/fo2_music/playlist.json")
    if type(data) == "table" and #data > 0 then
      musicList = data
    end
  end
end

local function playMusicTrack(idx)
  loadMusicList()
  if #musicList == 0 then return end
  stopMusic()
  musicIdx = ((idx - 1) % #musicList) + 1
  local tr = musicList[musicIdx]
  if tr and tr.file then
    local ok, srcId = pcall(function()
      return Engine.Audio.createSource("AudioMusic", tr.file)
    end)
    if ok and srcId then
      local sfx = scenetree.findObjectById(srcId)
      if sfx then
        musicSrc = srcId
        pcall(function()
          sfx:setVolume(musicVol)
          sfx:play(-1)
        end)
        musicPlaying = true
        musicElapsed = 0.0
        local okLen, ms = pcall(function() return Engine.Audio.getAudioLengthMS(tr.file) end)
        musicDur = (okLen and type(ms) == "number" and ms > 1000) and (ms / 1000.0) or 180.0
      end
    end
  end
end

local function nextMusicTrack(step)
  if #musicList == 0 then return end
  if musicShuffle and #musicList > 1 then
    local nxt = math.random(1, #musicList)
    if nxt == musicIdx then nxt = (nxt % #musicList) + 1 end
    playMusicTrack(nxt)
  else
    playMusicTrack(musicIdx + (step or 1))
  end
end

local CLUSTERS = {{
{entries_str}
}}

local clusterState = {{}}
local loaded = false
local timer = 0.0
local diagLogged = {{}}
local buildTuningCmd

local function runClusterDiag(idx, veh, pPos, force)
  if not force and diagLogged[idx] then return end
  diagLogged[idx] = true
  local px, py, pz = pPos.x, pPos.y, pPos.z
  local cmd = string.format([[
    local vdata = v.data
    local px, py, pz = %.3f, %.3f, %.3f
    local count = 0
    if vdata and vdata.nodes then
      for cid, n in pairs(vdata.nodes) do
        if type(n.name) == "string" and string.sub(n.name, 1, 1) == "p" and string.sub(n.name, -2) == "_0" then
          local wpos = obj:getAbsNodePosition(cid)
          local cdx, cdy, cdz = wpos.x - px, wpos.y - py, wpos.z - pz
          local carDist = math.sqrt(cdx*cdx + cdy*cdy + cdz*cdz)
          if carDist >= 12.0 then
            local pos = obj:getNodePosition(cid)
            local vel = obj:getNodeVelocityVector(cid):length()
            local dx = pos.x - n.pos.x
            local dy = pos.y - n.pos.y
            local dz = pos.z - n.pos.z
            local disp = math.sqrt(dx*dx + dy*dy + dz*dz)
            if disp > 0.15 or vel > 0.25 or dz < -0.25 then
              local st = {{}}
              if dz < -0.25 then st[#st+1] = "FELL" end
              if vel > 0.25 then st[#st+1] = "DANCING" end
              if disp > 0.15 and #st == 0 then st[#st+1] = "SHIFTED" end
              count = count + 1
              log("I", "fo2_untouched", string.format(
                "C%d | %%s | state=%%s | mode=%%s | mass=%%.1fkg | spr=%%s | ancSpr=%%s | snap=%%s | disp=%%.2fm dz=%%.2fm vel=%%.2fm/s | carDist=%%.1fm",
                tostring(n.fo2Name or n.name), table.concat(st, "+"), tostring(n.fo2Mode or "?"),
                tonumber(n.fo2Mass or 0), tostring(n.fo2Spr or "?"), tostring(n.fo2AncSpr or "?"),
                tostring(n.fo2Snap or "?"), disp, dz, vel, carDist
              ))
            end
          end
        end
      end
    end
    if count == 0 then
      log("I", "fo2_untouched", "C%d | CLEAN (0 untouched props moved/fell/danced)")
    end
  ]], px, py, pz, idx, idx)
  veh:queueLuaCommand(cmd)
end

local function aabbDistSq(px, py, st)
  local dx = 0.0
  if px < st.x0 then dx = st.x0 - px elseif px > st.x1 then dx = px - st.x1 end
  local dy = 0.0
  if py < st.y0 then dy = st.y0 - py elseif py > st.y1 then dy = py - st.y1 end
  return dx * dx + dy * dy
end

local function setSilHidden(idx, hidden)
  local obj = scenetree.findObject("fo2_csil_" .. tostring(idx))
  if obj then
    obj:setHidden(hidden)
  end
end

local function cleanupClusters()
  for idx, st in pairs(clusterState) do
    local veh = be:getObjectByID(st.vehId)
    if veh then
      veh:delete()
    end
    setSilHidden(idx, false)
  end
  clusterState = {{}}
  loaded = false
end

local function updateClusterActivity(pPos)
  for idx, st in pairs(clusterState) do
    local d2 = aabbDistSq(pPos.x, pPos.y, st)
    if not st.active and d2 <= WAKE_MARGIN_SQ then
      local veh = be:getObjectByID(st.vehId)
      if veh then
        veh:setActive(1)
        st.active = true
        setSilHidden(idx, true)
        if arcadeMode or anchorSpringMult ~= 1.0 or anchorDampMult ~= 1.0 or anchorSnapMult ~= 1.0 or cageSpringMult ~= 1.0 or cageDampMult ~= 1.0 then
          veh:queueLuaCommand(buildTuningCmd())
        end
      end
    elseif st.active and d2 >= SLEEP_MARGIN_SQ then
      local veh = be:getObjectByID(st.vehId)
      if veh then
        veh:setActive(0)
        st.active = false
        setSilHidden(idx, false)
      end
    end
  end
end

local function spawnAllClusters()
  if loaded or not core_vehicles then return end
  loaded = true
  local cancelFlipRot = quat(0, 0, 1, 0)
  local playerVeh = be:getPlayerVehicle(0)
  local pPos = playerVeh and playerVeh:getPosition() or vec3(0, 0, 0)
  local count = 0
  for _, c in ipairs(CLUSTERS) do
    local veh = core_vehicles.spawnNewVehicle(c.name, {{
      pos = c.pos,
      rot = cancelFlipRot,
      cling = false,
      autoEnterVehicle = false,
      canSpawnAnotherVehicleCheck = false,
      centeredPosition = false,
    }})
    if veh then
      veh:setPositionRotation(c.pos.x, c.pos.y, c.pos.z, 0, 0, 0, 1)
      local near = aabbDistSq(pPos.x, pPos.y, c) <= WAKE_MARGIN_SQ
      veh:setActive(near and 1 or 0)
      setSilHidden(c.idx, near)
      clusterState[c.idx] = {{ vehId = veh:getID(), active = near, x0 = c.x0, x1 = c.x1, y0 = c.y0, y1 = c.y1 }}
      count = count + 1
    end
  end
  log("I", "fo2_dyn", "Pre-loaded " .. tostring(count) .. " FlatOut 2 breakable prop clusters (AABB setActive sleep).")
end

local function onClientStartMission(levelPath)
  if not string.find(string.lower(levelPath or ""), "/levels/{level_name}/", 1, true) then return end
  cleanupClusters()
  spawnAllClusters()
end

local function onClientEndMission(levelPath)
  stopMusic()
  cleanupClusters()
end

buildTuningCmd = function()
  local massMult = arcadeMode and 0.25 or 1.0
  local snapEff = arcadeMode and (anchorSnapMult * 0.45) or anchorSnapMult
  return string.format([[
    if v and v.data then
      if v.data.nodes then
        for cid, n in pairs(v.data.nodes) do
          if not n.fixed and n.nodeWeight and n.nodeWeight > 0 then
            obj:setNodeMass(cid, math.max(0.5, n.nodeWeight * %.3f))
          end
        end
      end
      if v.data.beams then
        for bid, b in pairs(v.data.beams) do
          if b.beamSpring and b.beamSpring > 0 then
            local isAnchor = (b.breakGroup ~= nil and b.breakGroup ~= "")
            local sm = isAnchor and %.3f or %.3f
            local dm = isAnchor and %.3f or %.3f
            obj:setBeamSpringDamp(bid, b.beamSpring * sm, (b.beamDamp or 10) * dm, -1, -1)
            if isAnchor and type(b.beamStrength) == "number" and b.beamStrength < 1e30 then
              local newStr = b.beamStrength * %.3f
              obj:setBeamStrength(bid, newStr)
              obj:setBeamDeform(bid, newStr)
            end
          end
        end
      end
    end
  ]], massMult, anchorSpringMult, cageSpringMult, anchorDampMult, cageDampMult, snapEff)
end

local function applyLiveTuning()
  local cmd = buildTuningCmd()
  for _, st in pairs(clusterState) do
    if st.active then
      local veh = be:getObjectByID(st.vehId)
      if veh then veh:queueLuaCommand(cmd) end
    end
  end
end

local function drawStabilityTunerUI()
  local im = ui_imgui
  if not im then return end
  if not uiOpen then
    im.SetNextWindowPos(im.ImVec2(12, 12), im.Cond_FirstUseEver)
    local flags = bit.bor(im.WindowFlags_NoTitleBar, im.WindowFlags_AlwaysAutoResize, im.WindowFlags_NoSavedSettings)
    if im.Begin("##fo2_reopen", nil, flags) then
      if im.Button("FO2 Controls") then uiOpen = true end
    end
    im.End()
    return
  end
  im.SetNextWindowSize(im.ImVec2(360, 210), im.Cond_FirstUseEver)
  local openPtr = im.BoolPtr(uiOpen)
  if im.Begin("FlatOut 2 Track Controls", openPtr) then
    local activeCnt, totalCnt = 0, 0
    for _, st in pairs(clusterState) do
      totalCnt = totalCnt + 1
      if st.active then activeCnt = activeCnt + 1 end
    end
    im.Text(string.format("Active prop zones: %d / %d", activeCnt, totalCnt))
    im.Spacing()

    if im.Button("Reset All Props") then
      cleanupClusters()
      diagLogged = {{}}
      spawnAllClusters()
      applyLiveTuning()
    end
    im.Separator()

    im.Text("Prop Impact Feel:")
    local changed = false
    if im.RadioButton1("Realistic (Full Weight)", not arcadeMode) then
      arcadeMode = false; changed = true
    end
    im.SameLine()
    if im.RadioButton1("Arcade (Light / Low Car Damage)", arcadeMode) then
      arcadeMode = true; changed = true
    end
    im.TextWrapped(arcadeMode and "Arcade: Props are lighter and snap easily so you can smash through them at speed with minimal car damage." or "Realistic: Props use full FlatOut 2 weights and dent your car realistically on impact.")
    im.Spacing()
    im.Separator()

    loadMusicList()
    if #musicList > 0 then
      local cur = musicList[musicIdx]
      im.Text("Soundtrack:")
      if cur then
        im.TextWrapped(string.format("%s - %s", cur.artist or "FlatOut 2", cur.song or ""))
      end
      if im.Button(musicPlaying and "Stop" or "Play") then
        if musicPlaying then stopMusic() else playMusicTrack(musicIdx) end
      end
      im.SameLine()
      if im.Button("Prev") then nextMusicTrack(-1) end
      im.SameLine()
      if im.Button("Next") then nextMusicTrack(1) end
      im.SameLine()
      local shPtr = im.BoolPtr(musicShuffle)
      if im.Checkbox("Shuffle", shPtr) then musicShuffle = shPtr[0] end
      local vPtr = im.FloatPtr(musicVol)
      if im.SliderFloat("Volume", vPtr, 0.0, 1.0, "%.2f") then
        musicVol = vPtr[0]
        if musicSrc then
          pcall(function()
            local sfx = scenetree.findObjectById(musicSrc)
            if sfx then sfx:setVolume(musicVol) end
          end)
        end
      end
    else
      im.TextDisabled("Soundtrack not installed (build with --soundtrack)")
    end
    im.Spacing()

    if im.CollapsingHeader1("Advanced Physics Tuning") then
      if im.Button("Reset Sliders") then
        anchorSpringMult = 1.0
        anchorDampMult = 1.0
        anchorSnapMult = 1.0
        cageSpringMult = 1.0
        cageDampMult = 1.0
        changed = true
      end
      im.SameLine()
      if im.Button("Log Untouched") then
        local pv = be:getPlayerVehicle(0)
        local pp = pv and pv:getPosition() or vec3(0, 0, 0)
        for idx, st in pairs(clusterState) do
          if st.active then
            local veh = be:getObjectByID(st.vehId)
            if veh then runClusterDiag(idx, veh, pp, true) end
          end
        end
      end
      im.Spacing()

      local p1 = im.FloatPtr(anchorSpringMult)
      if im.SliderFloat("Anchor Spring", p1, 0.05, 10.00, "%.2fx") then anchorSpringMult = p1[0]; changed = true end
      local p2 = im.FloatPtr(anchorDampMult)
      if im.SliderFloat("Anchor Damp", p2, 0.05, 10.00, "%.2fx") then anchorDampMult = p2[0]; changed = true end
      local p3 = im.FloatPtr(anchorSnapMult)
      if im.SliderFloat("Anchor Snap Force", p3, 0.05, 10.00, "%.2fx") then anchorSnapMult = p3[0]; changed = true end
      local p4 = im.FloatPtr(cageSpringMult)
      if im.SliderFloat("Cage Spring", p4, 0.10, 5.00, "%.2fx") then cageSpringMult = p4[0]; changed = true end
      local p5 = im.FloatPtr(cageDampMult)
      if im.SliderFloat("Cage Damp", p5, 0.10, 5.00, "%.2fx") then cageDampMult = p5[0]; changed = true end
    end

    if changed then
      applyLiveTuning()
    end
  end
  im.End()
  uiOpen = openPtr[0]
end

local function onUpdate(dt)
  drawStabilityTunerUI()
  local playerVeh = be:getPlayerVehicle(0)
  if not playerVeh then return end
  if not loaded then
    spawnAllClusters()
    return
  end
  timer = timer + dt
  if timer < TICK_INTERVAL then return end
  timer = 0.0
  if musicPlaying and musicSrc then
    musicElapsed = musicElapsed + TICK_INTERVAL
    if musicDur > 0 and musicElapsed >= musicDur then
      nextMusicTrack(1)
    end
  end
  local pPos = playerVeh:getPosition()
  updateClusterActivity(pPos)
end

M.onClientStartMission = onClientStartMission
M.onClientEndMission = onClientEndMission
M.onUpdate = onUpdate

return M
"""
