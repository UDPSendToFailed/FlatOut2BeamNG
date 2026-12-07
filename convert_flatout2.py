import argparse
import io
import json
import math
import os
import re
import shutil
import struct
import sys
import tempfile
import time
import uuid
import zipfile
import zlib
from collections import defaultdict

try:
    from PIL import Image, ImageDraw
except ImportError:
    sys.stderr.write(
        "Error: Pillow is required to run this converter.\n"
        "Install it with: pip install -r requirements.txt\n"
    )
    sys.exit(1)

from fo2_dynamics import (
    parse_dynamic_objects_bed,
    build_led_arrow_anim,
    mat4_fo2_to_bng_rot_quat,
    transform_pt_fo2_to_bng,
    transform_dir_fo2_to_bng,
    write_multi_node_dae,
    classify_jbeam_physics,
    build_cluster_jbeam,
    generate_preload_clusters_lua,
)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
FO2_ROOT = os.path.dirname(SCRIPT_DIR)
BFS_PATH = os.path.join(FO2_ROOT, 'data.bfs')
TILE_SIZE = 256.0


def resolve_bfs_path(bfs_arg=None):
    """Locate FlatOut 2's data.bfs from an explicit path or common relative locations."""
    candidates = []
    if bfs_arg:
        p = os.path.abspath(bfs_arg)
        if os.path.isdir(p):
            candidates.append(os.path.join(p, 'data.bfs'))
        else:
            candidates.append(p)
    else:
        candidates.extend([
            os.path.join(os.getcwd(), 'data.bfs'),
            os.path.join(SCRIPT_DIR, 'data.bfs'),
            os.path.join(FO2_ROOT, 'data.bfs'),
        ])
    for c in candidates:
        if os.path.isfile(c):
            return c
    if bfs_arg:
        raise FileNotFoundError(f'Could not find data.bfs at "{bfs_arg}". Pass the path to data.bfs or your FlatOut 2 install folder.')
    raise FileNotFoundError(
        'Could not find data.bfs automatically. Pass --bfs "path/to/FlatOut2/data.bfs" '
        'or place data.bfs in the current directory.'
    )

THEME_META = {
    'canal': ('Urban / Canal', 'Asphalt & Concrete Canal'),
    'city': ('Urban / Downtown', 'Asphalt City Streets'),
    'forest': ('Temperate Forest', 'Dirt & Timber Logging Roads'),
    'fields': ('Rural Farmland', 'Dirt & Country Asphalt'),
    'desert': ('Arid Desert / Canyon', 'Sand, Gravel & Desert Highway'),
    'racing': ('Motorsport Circuit', 'Race Tarmac & Pit Lane'),
    'arena': ('Demolition Arena', 'Dirt & Concrete Bowl'),
    'derby': ('Demolition Derby', 'Dirt & Mud Arena'),
    'stunt': ('Stunt Park', 'Asphalt Ramp & Arena'),
}


def sanitize(name):
    s = re.sub(r'[^A-Za-z0-9_]', '_', name.strip())
    if not s or s[0].isdigit():
        s = 'm_' + s
    return s


def read_cstr(buf, pos):
    end = buf.index(b'\0', pos)
    return buf[pos:end].decode('latin1', errors='replace'), end + 1


class BFSArchive:
    """Native Python reader for FlatOut 2 bfs1 (0x20040505) Huffman-indexed archives."""

    def __init__(self, path):
        self.path = path
        self.f = open(path, 'rb')
        magic, version, hdr_sz, file_cnt = struct.unpack('<4sIII', self.f.read(16))
        if magic != b'bfs1':
            raise ValueError(f'Unexpected BFS magic: {magic}')
        hash_sz = struct.unpack('<I', self.f.read(4))[0]
        buckets = [struct.unpack('<II', self.f.read(8)) for _ in range(hash_sz)]

        base = self.f.tell()
        nt_sz, off_offsets, off_lengths, off_tree, off_data = struct.unpack('<5I', self.f.read(20))
        n_strings = (off_lengths - off_offsets) // 4
        self.f.seek(base + off_offsets)
        str_offs = struct.unpack(f'<{n_strings}I', self.f.read(n_strings * 4))
        self.f.seek(base + off_lengths)
        str_lens = struct.unpack(f'<{n_strings}H', self.f.read(n_strings * 2))
        self.f.seek(base + off_tree)
        tree_raw = self.f.read(off_data - off_tree)
        nodes = [(tree_raw[i], tree_raw[i + 1]) for i in range(0, len(tree_raw), 2)]
        self.f.seek(base + off_data)
        huff_data = self.f.read(nt_sz - off_data)

        self.strings = []
        for s_off, s_len in zip(str_offs, str_lens):
            res = bytearray()
            bp = s_off
            bitp = 0
            while len(res) < s_len:
                idx = 0
                while nodes[idx][1] != 0x80:
                    bit = (huff_data[bp] >> bitp) & 1
                    bitp += 1
                    if bitp == 8:
                        bitp = 0
                        bp += 1
                    idx = (idx + 1) if bit else nodes[idx][0]
                res.append(nodes[idx][0])
            self.strings.append(res.decode('latin1'))

        self.files = {}
        for boff, bcnt in buckets:
            if bcnt == 0:
                continue
            self.f.seek(boff)
            for _ in range(bcnt):
                flags, doff, usz, psz, _unk, copies, fid, nid = struct.unpack('<IIIIHHHH', self.f.read(24))
                if copies > 0:
                    self.f.read(copies * 4)
                folder = self.strings[fid]
                fname = self.strings[nid]
                full = (folder + '/' + fname).lower() if folder else fname.lower()
                self.files[full] = (flags, doff, usz, psz)

    def read(self, name):
        flags, doff, usz, psz = self.files[name.lower()]
        self.f.seek(doff)
        data = self.f.read(psz)
        if flags & 1:
            data = zlib.decompress(data)
        return data

    def close(self):
        self.f.close()


def discover_tracks(bfs):
    prefix = 'data/tracks/'
    suffix = '/geometry/track_geom.w32'
    return sorted(
        fn[len(prefix):-len(suffix)]
        for fn in bfs.files
        if fn.startswith(prefix) and fn.endswith(suffix)
    )


def parse_w32(data):
    """Parse FlatOut 2 track_geom.w32 (materials, streams, surfaces, static batches, 3D trees, MESH dyn_*)."""
    p = 0
    ver, unk0, n_mat = struct.unpack_from('<III', data, p)
    p += 12
    mats = []
    for _ in range(n_mat):
        assert data[p:p + 4] == b'MATC', f'Expected MATC at 0x{p:x}'
        p += 4
        mname, p = read_cstr(data, p)
        n_alpha, v92, n_num_tex, n_shader_id, n_use_cm, v74 = struct.unpack_from('<6i', data, p)
        p += 116
        t0, p = read_cstr(data, p)
        t1, p = read_cstr(data, p)
        t2, p = read_cstr(data, p)
        mats.append({
            'name': mname,
            'alpha': n_alpha,
            'shader': n_shader_id,
            'use_cm': n_use_cm,
            't0': t0,
            't1': t1,
            't2': t2,
        })

    n_streams = struct.unpack_from('<I', data, p)[0]
    p += 4
    streams = []
    for _ in range(n_streams):
        stype = struct.unpack_from('<I', data, p)[0]
        p += 4
        if stype == 1:
            fvf, vcnt, vsize, flags = struct.unpack_from('<IIII', data, p)
            p += 16
            streams.append(('VB', flags, vcnt, vsize, data[p:p + vcnt * vsize]))
            p += vcnt * vsize
        elif stype == 2:
            flags, icnt = struct.unpack_from('<II', data, p)
            p += 8
            streams.append(('IB', flags, icnt, 2, data[p:p + icnt * 2]))
            p += icnt * 2
        elif stype == 3:
            flags, vcnt, vsize = struct.unpack_from('<III', data, p)
            p += 12
            streams.append(('T3', flags, vcnt, vsize, data[p:p + vcnt * vsize]))
            p += vcnt * vsize
        else:
            raise ValueError(f'Unknown stream type {stype} at 0x{p - 4:x}')

    n_surf = struct.unpack_from('<I', data, p)[0]
    p += 4
    surfs = []
    for _ in range(n_surf):
        is_c, mat_id, vcnt, fvf, pcnt, pmode, icnt, n_st = struct.unpack_from('<8I', data, p)
        p += 32
        st_refs = [struct.unpack_from('<II', data, p + i * 8) for i in range(n_st)]
        p += n_st * 8
        surfs.append((mat_id, vcnt, fvf, pcnt, pmode, icnt, st_refs))

    n_sb = struct.unpack_from('<I', data, p)[0]
    p += 4
    static_batches = []
    for _ in range(n_sb):
        u1, b1, b2, cx, cy, cz, rx, ry, rz = struct.unpack_from('<III6f', data, p)
        p += 36
        static_batches.append((u1, b1, b2, (cx, cy, cz), (rx, ry, rz)))

    n_tl = struct.unpack_from('<I', data, p)[0]
    p += 4 + n_tl * 4
    n_tm1 = struct.unpack_from('<I', data, p)[0]
    p += 4 + n_tm1 * 28

    n_tm2 = struct.unpack_from('<I', data, p)[0]
    p += 4
    tree_meshes = []
    for _ in range(n_tm2):
        _u0, _u1, _u2, _u3 = struct.unpack_from('<4I', data, p)
        mat4 = struct.unpack_from('<16f', data, p + 16)
        sx, sy, sz = struct.unpack_from('<3f', data, p + 80)
        s_trunk, s_branch, s_leaf, _a, _b, _c = struct.unpack_from('<6i', data, p + 92)
        p += 116
        tree_meshes.append({
            'mat4': mat4,
            'scale': (sx, sy, sz),
            'trunk': s_trunk,
            'branch': s_branch,
            'leaf': s_leaf,
        })

    bmods = []
    cmodels = []
    dmodels = []
    objc_dummies = {}
    p_bmod = data.find(b'BMOD', p)
    if p_bmod != -1:
        n_bmod = struct.unpack_from('<I', data, p_bmod - 4)[0]
        q = p_bmod
        for _ in range(n_bmod):
            if data[q:q + 4] != b'BMOD':
                break
            q += 8
            bm_name, q = read_cstr(data, q)
            q += 28
            ns = struct.unpack_from('<I', data, q)[0]
            q += 4
            sids = list(struct.unpack_from(f'<{ns}I', data, q))
            q += ns * 4
            bmods.append({'name': bm_name, 'surfs': sids})
        p_objc = data.find(b'OBJC', q)
        if p_objc != -1:
            n_objc = struct.unpack_from('<I', data, p_objc - 4)[0]
            q = p_objc
            for _ in range(n_objc):
                if data[q:q + 4] != b'OBJC':
                    break
                q += 4
                d_name, q = read_cstr(data, q)
                _, q = read_cstr(data, q)
                d_mat4 = struct.unpack_from('<16f', data, q + 4)
                q += 68
                objc_dummies[d_name.lower()] = d_mat4
            n_cm = struct.unpack_from('<I', data, q)[0]
            q += 4
            for _ in range(n_cm):
                n_lods = struct.unpack_from('<I', data, q)[0]
                q += 4
                lods = list(struct.unpack_from(f'<{n_lods}I', data, q))
                q += n_lods * 4 + 24
                cmodels.append(lods)
            n_dm = struct.unpack_from('<I', data, q)[0]
            q += 4
            for _ in range(n_dm):
                dm_name, q = read_cstr(data, q)
                cm_intact, cm_dam = struct.unpack_from('<ii', data, q)
                q += 8
                dmodels.append((dm_name, cm_intact, cm_dam))

    dyn_props = []
    p_mesh = data.find(b'MESH', p)
    if p_mesh != -1:
        n_mesh = struct.unpack_from('<I', data, p_mesh - 4)[0]
        q = p_mesh
        for _ in range(n_mesh):
            if data[q:q + 4] != b'MESH':
                break
            q += 4
            n1, q = read_cstr(data, q)
            n2, q = read_cstr(data, q)
            flags, grp = struct.unpack_from('<Ii', data, q)
            q += 8
            mat4 = struct.unpack_from('<16f', data, q)
            q += 64
            n_mod = struct.unpack_from('<I', data, q)[0]
            q += 4
            mods = list(struct.unpack_from(f'<{n_mod}I', data, q))
            q += n_mod * 4
            if n1.lower().startswith('dyn_'):
                px, py, pz = mat4[12], mat4[13], mat4[14]
                dyn_props.append({
                    'name': n1,
                    'group_name': n2,
                    'flags': flags,
                    'group_id': grp,
                    'model_ids': mods,
                    'position_beamng': [round(px, 4), round(pz, 4), round(py, 4)],
                    'mat4_fo2': [round(v, 6) for v in mat4],
                    'dummy_mat4': objc_dummies.get('dummy_' + n1.lower()),
                })

    return mats, streams, surfs, static_batches, tree_meshes, dyn_props, bmods, cmodels, dmodels


def fvf_uv_offsets(fvf):
    """Compute exact byte offsets of (uv0, uv1) inside a Direct3D9 FVF vertex."""
    off = 12
    if fvf & 0x010:
        off += 12
    if fvf & 0x040:
        off += 4
    if fvf & 0x080:
        off += 4
    n_tex = (fvf >> 8) & 0xF
    uv0_off = off if n_tex >= 1 else None
    uv1_off = (off + 8) if n_tex >= 2 else None
    return uv0_off, uv1_off


def classify_ground(mat_name, tex_name):
    s = (mat_name + ' ' + tex_name).lower()
    if 'water' in s:
        return 'WATER'
    if any(k in s for k in ['mud', 'swamp']):
        return 'MUD'
    if any(k in s for k in ['sand', 'desert', 'dune', 'beach', 'dust']):
        return 'SAND'
    if any(k in s for k in ['gravel', 'pebble', 'shingle']):
        return 'GRAVEL'
    if any(k in s for k in ['dirt', 'earth', 'soil', 'clay', 'trail', 'forest', 'pine', 'needle', 'field', 'farm', 'canyon']):
        return 'DIRT_DUSTY'
    if any(k in s for k in ['grass', 'turf', 'meadow', 'lawn', 'bush', 'tree', 'leaf', 'moss', 'hay', 'straw']):
        return 'GRASS'
    if any(k in s for k in ['rock', 'cliff', 'boulder']):
        return 'ROCK'
    if any(k in s for k in ['wood', 'plank', 'bridge_wood', 'timber', 'crate', 'shed', 'barn', 'log']):
        return 'WOOD'
    if any(k in s for k in ['metal', 'steel', 'wire', 'fence', 'pipe', 'rail', 'grate', 'valve', 'cargo']):
        return 'METAL'
    if any(k in s for k in ['tarmac', 'asphalt', 'highway', 'street', 'pave', 'road']):
        return 'ASPHALT'
    if any(k in s for k in ['concrete', 'canal', 'walkway', 'wall', 'tunnel', 'subway', 'brick', 'stone', 'roof', 'shop', 'building']):
        return 'CONCRETE'
    return 'ASPHALT'


def compute_normal(p0, p1, p2):
    ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    L = math.sqrt(nx * nx + ny * ny + nz * nz)
    if L < 1e-6:
        return None
    return (nx / L, ny / L, nz / L)


def extract_surface_tris(surf, streams, use_uv1=False, mat4=None, scale=None):
    """Decode D3D9 surface (TRILIST or TRISTRIP) into BeamNG Z-up CCW triangles."""
    mat_id, vcnt, fvf, pcnt, pmode, icnt, st_refs = surf
    if len(st_refs) < 2 or icnt < 3:
        return []
    vb_id, vb_off = st_refs[0]
    ib_id, ib_off = st_refs[1]
    if vb_id >= len(streams) or ib_id >= len(streams):
        return []
    vb_type, vb_flags, vb_vcnt, vsize, vb_raw = streams[vb_id]
    ib_type, ib_flags, ib_icnt, _, ib_raw = streams[ib_id]
    if vb_type != 'VB' or ib_type != 'IB':
        return []
    if ib_off + icnt * 2 > len(ib_raw):
        return []

    idxs = struct.unpack_from(f'<{icnt}H', ib_raw, ib_off)
    if not idxs:
        return []
    max_i = max(idxs)
    base = 0 if (max_i >= vcnt) else vb_off
    if base + max_i * vsize + vsize > len(vb_raw):
        return []

    uv0_off, uv1_off = fvf_uv_offsets(fvf)

    tri_idxs = []
    if pmode == 4:
        for i in range(0, icnt - 2, 3):
            a, b, c = idxs[i], idxs[i + 1], idxs[i + 2]
            if a != b and b != c and a != c:
                tri_idxs.append((a, c, b))
    elif pmode == 5:
        for i in range(icnt - 2):
            a, b, c = idxs[i], idxs[i + 1], idxs[i + 2]
            if a == b or b == c or a == c:
                continue
            tri_idxs.append((a, b, c) if (i & 1) else (a, c, b))
    else:
        return []

    v_cache = {}
    sx, sy, sz = scale if scale else (1.0, 1.0, 1.0)

    def get_v(vi):
        res = v_cache.get(vi)
        if res is not None:
            return res
        off = base + vi * vsize
        x, y, z = struct.unpack_from('<3f', vb_raw, off)
        if mat4 is not None:
            x *= sx
            y *= sy
            z *= sz
            wx = x * mat4[0] + y * mat4[4] + z * mat4[8] + mat4[12]
            wy = x * mat4[1] + y * mat4[5] + z * mat4[9] + mat4[13]
            wz = x * mat4[2] + y * mat4[6] + z * mat4[10] + mat4[14]
            x, y, z = wx, wy, wz
        pos = (x, z, y)
        if uv0_off is not None and uv0_off + 8 <= vsize:
            u0, v0 = struct.unpack_from('<2f', vb_raw, off + uv0_off)
            uv0 = (u0, 1.0 - v0)
        else:
            uv0 = (0.0, 0.0)
        if uv1_off is not None and uv1_off + 8 <= vsize:
            u1v, v1v = struct.unpack_from('<2f', vb_raw, off + uv1_off)
            uv1 = (u1v, 1.0 - v1v)
        else:
            uv1 = uv0
        res = (pos, uv0, uv1)
        v_cache[vi] = res
        return res

    out = []
    for a, b, c in tri_idxs:
        p0, uv0_a, uv1_a = get_v(a)
        p1, uv0_b, uv1_b = get_v(b)
        p2, uv0_c, uv1_c = get_v(c)
        n = compute_normal(p0, p1, p2)
        if n is not None:
            out.append(((p0, p1, p2), (uv0_a, uv0_b, uv0_c), (uv1_a, uv1_b, uv1_c), n))
    return out


def write_dae(path, mesh_name, mat_tris, dual_uv=False):
    positions, pos_map = [], {}
    normals, norm_map = [], {}
    uvs, uv_map = [], {}
    uvs1, uv1_map = [], {}

    def add_pos(p):
        k = (round(p[0], 4), round(p[1], 4), round(p[2], 4))
        idx = pos_map.get(k)
        if idx is None:
            idx = len(positions)
            pos_map[k] = idx
            positions.append(k)
        return idx

    def add_norm(n):
        k = (round(n[0], 3), round(n[1], 3), round(n[2], 3))
        idx = norm_map.get(k)
        if idx is None:
            idx = len(normals)
            norm_map[k] = idx
            normals.append(k)
        return idx

    def add_uv(u):
        k = (round(u[0], 4), round(u[1], 4))
        idx = uv_map.get(k)
        if idx is None:
            idx = len(uvs)
            uv_map[k] = idx
            uvs.append(k)
        return idx

    def add_uv1(u):
        k = (round(u[0], 4), round(u[1], 4))
        idx = uv1_map.get(k)
        if idx is None:
            idx = len(uvs1)
            uv1_map[k] = idx
            uvs1.append(k)
        return idx

    mat_indices = {}
    for mat_name, tris in mat_tris.items():
        if not tris:
            continue
        idxs = []
        for tri in tris:
            if len(tri) == 4:
                (p0, p1, p2), (uv0, uv1, uv2), (u1_0, u1_1, u1_2), n = tri
            else:
                (p0, p1, p2), (uv0, uv1, uv2), n = tri
                u1_0, u1_1, u1_2 = uv0, uv1, uv2
            ni = add_norm(n)
            if dual_uv:
                idxs.extend((
                    add_pos(p0), ni, add_uv(uv0), add_uv1(u1_0),
                    add_pos(p1), ni, add_uv(uv1), add_uv1(u1_1),
                    add_pos(p2), ni, add_uv(uv2), add_uv1(u1_2),
                ))
            else:
                idxs.extend((
                    add_pos(p0), ni, add_uv(uv0),
                    add_pos(p1), ni, add_uv(uv1),
                    add_pos(p2), ni, add_uv(uv2),
                ))
        mat_indices[mat_name] = (len(tris), idxs)

    if not mat_indices:
        return False

    mat_names = sorted(mat_indices.keys())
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
    for m in mat_names:
        out.append(f'    <effect id="{m}-effect"><profile_COMMON><technique sid="common"><lambert><diffuse><color>0.8 0.8 0.8 1</color></diffuse></lambert></technique></profile_COMMON></effect>')
    out.append('  </library_effects>')
    out.append('  <library_materials>')
    for m in mat_names:
        out.append(f'    <material id="{m}-material" name="{m}"><instance_effect url="#{m}-effect"/></material>')
    out.append('  </library_materials>')

    pos_str = ' '.join(f'{x:.4f} {y:.4f} {z:.4f}' for x, y, z in positions)
    norm_str = ' '.join(f'{x:.3f} {y:.3f} {z:.3f}' for x, y, z in normals)
    uv_str = ' '.join(f'{u:.4f} {v:.4f}' for u, v in uvs)

    out.append('  <library_geometries>')
    out.append(f'    <geometry id="{mesh_name}-mesh" name="{mesh_name}">')
    out.append('      <mesh>')
    out.append(f'        <source id="{mesh_name}-positions"><float_array id="{mesh_name}-positions-array" count="{len(positions)*3}">{pos_str}</float_array><technique_common><accessor source="#{mesh_name}-positions-array" count="{len(positions)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>')
    out.append(f'        <source id="{mesh_name}-normals"><float_array id="{mesh_name}-normals-array" count="{len(normals)*3}">{norm_str}</float_array><technique_common><accessor source="#{mesh_name}-normals-array" count="{len(normals)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>')
    out.append(f'        <source id="{mesh_name}-uvs"><float_array id="{mesh_name}-uvs-array" count="{len(uvs)*2}">{uv_str}</float_array><technique_common><accessor source="#{mesh_name}-uvs-array" count="{len(uvs)}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>')
    if dual_uv:
        uv1_str = ' '.join(f'{u:.4f} {v:.4f}' for u, v in uvs1)
        out.append(f'        <source id="{mesh_name}-uvs1"><float_array id="{mesh_name}-uvs1-array" count="{len(uvs1)*2}">{uv1_str}</float_array><technique_common><accessor source="#{mesh_name}-uvs1-array" count="{len(uvs1)}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>')
    out.append(f'        <vertices id="{mesh_name}-vertices"><input semantic="POSITION" source="#{mesh_name}-positions"/></vertices>')

    for m in mat_names:
        cnt, idxs = mat_indices[m]
        p_str = ' '.join(str(x) for x in idxs)
        out.append(f'        <triangles material="{m}-material" count="{cnt}">')
        out.append(f'          <input semantic="VERTEX" source="#{mesh_name}-vertices" offset="0"/>')
        out.append(f'          <input semantic="NORMAL" source="#{mesh_name}-normals" offset="1"/>')
        out.append(f'          <input semantic="TEXCOORD" source="#{mesh_name}-uvs" offset="2" set="0"/>')
        if dual_uv:
            out.append(f'          <input semantic="TEXCOORD" source="#{mesh_name}-uvs1" offset="3" set="1"/>')
        out.append(f'          <p>{p_str}</p>')
        out.append('        </triangles>')

    out.extend([
        '      </mesh>',
        '    </geometry>',
        '  </library_geometries>',
        '  <library_visual_scenes>',
        '    <visual_scene id="Scene" name="Scene">',
        f'      <node id="{mesh_name}" name="{mesh_name}" type="NODE">',
        '        <matrix sid="transform">1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>',
        f'        <instance_geometry url="#{mesh_name}-mesh" name="{mesh_name}">',
        '          <bind_material><technique_common>',
    ])
    for m in mat_names:
        if dual_uv:
            out.append(f'            <instance_material symbol="{m}-material" target="#{m}-material"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/><bind_vertex_input semantic="UVMap1" input_semantic="TEXCOORD" input_set="1"/></instance_material>')
        else:
            out.append(f'            <instance_material symbol="{m}-material" target="#{m}-material"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material>')
    out.extend([
        '          </technique_common></bind_material>',
        '        </instance_geometry>',
        '      </node>',
        '    </visual_scene>',
        '  </library_visual_scenes>',
        '  <scene><instance_visual_scene url="#Scene"/></scene>',
        '</COLLADA>',
    ])

    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out))
    return True


def parse_startpoints(bed_text):
    """Parse FlatOut 2 startpoints.bed into BeamNG Z-up (x, y, z, fwd_x, fwd_y) tuples."""
    spawns = []
    blocks = re.split(r'\[\d+\]\s*=\s*\{', bed_text)[1:]
    for blk in blocks:
        mp = re.search(r'Position\s*=\s*\{\s*([-\d.]+)\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\}', blk)
        mz = re.search(r'\["z"\]\s*=\s*\{\s*([-\d.]+)\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\}', blk)
        if mp:
            fx, fy, fz = float(mp.group(1)), float(mp.group(2)), float(mp.group(3))
            bx, by, bz = fx, fz, fy
            if mz:
                dx_fo, dy_fo, dz_fo = float(mz.group(1)), float(mz.group(2)), float(mz.group(3))
                dx, dy = dx_fo, dz_fo
            else:
                dx, dy = 0.0, 1.0
            spawns.append((bx, by, bz, dx, dy))
    return spawns


def sample_surface_z(x, y, road_tris, fallback_z):
    best_z = None
    best_diff = 1e9
    for p0, p1, p2 in road_tris:
        if x < min(p0[0], p1[0], p2[0]) or x > max(p0[0], p1[0], p2[0]):
            continue
        if y < min(p0[1], p1[1], p2[1]) or y > max(p0[1], p1[1], p2[1]):
            continue
        v0x, v0y = p2[0] - p0[0], p2[1] - p0[1]
        v1x, v1y = p1[0] - p0[0], p1[1] - p0[1]
        v2x, v2y = x - p0[0], y - p0[1]
        d00 = v0x * v0x + v0y * v0y
        d01 = v0x * v1x + v0y * v1y
        d02 = v0x * v2x + v0y * v2y
        d11 = v1x * v1x + v1y * v1y
        d12 = v1x * v2x + v1y * v2y
        denom = d00 * d11 - d01 * d01
        if abs(denom) < 1e-8:
            continue
        inv = 1.0 / denom
        u = (d11 * d02 - d01 * d12) * inv
        v = (d00 * d12 - d01 * d02) * inv
        if u >= -1e-4 and v >= -1e-4 and (u + v) <= 1.0001:
            z = p0[2] + u * (p2[2] - p0[2]) + v * (p1[2] - p0[2])
            diff = abs(z - fallback_z)
            if diff < best_diff:
                best_diff = diff
                best_z = z
    return best_z if best_z is not None else fallback_z


def build_rot_matrix_for_spawn(dx, dy):
    L = math.hypot(dx, dy)
    if L < 1e-6:
        dx, dy = 0.0, 1.0
    else:
        dx, dy = dx / L, dy / L
    return [
        round(dy, 6), round(dx, 6), 0.0,
        round(-dx, 6), round(dy, 6), 0.0,
        0.0, 0.0, 1.0,
    ]


def fix_dds_header(raw_bytes):
    if len(raw_bytes) >= 128 and raw_bytes[:4] == b'DDS ':
        hdr_size = struct.unpack_from('<I', raw_bytes, 4)[0]
        pf_size = struct.unpack_from('<I', raw_bytes, 76)[0]
        depth = struct.unpack_from('<I', raw_bytes, 24)[0]
        if hdr_size == 124 and (pf_size != 32 or depth == 0):
            buf = bytearray(raw_bytes)
            if pf_size != 32:
                struct.pack_into('<I', buf, 76, 32)
            if depth == 0:
                struct.pack_into('<I', buf, 24, 1)
            return bytes(buf)
    return raw_bytes


def convert_track(track_rel, display_title=None, bfs=None, bed_info=None, out_dir=FO2_ROOT):
    """Convert a FlatOut 2 track (e.g. 'forest/forest1/a') into a BeamNG level zip."""
    own_bfs = bfs is None
    if own_bfs:
        bfs = BFSArchive(BFS_PATH)

    track_rel = track_rel.strip('/').lower()
    parts = track_rel.split('/')
    theme = parts[0]
    track_id = sanitize('_'.join(parts[1:])) if len(parts) > 1 else sanitize(parts[0])
    level_name = f'fo2_{track_id}'
    if not display_title:
        title_tail = ' '.join(p.capitalize() for p in parts[1:]) if len(parts) > 1 else parts[0].capitalize()
        display_title = f'FlatOut 2 - {title_tail}'
    os.makedirs(out_dir, exist_ok=True)
    out_zip = os.path.join(out_dir, f'{level_name}.zip')

    stage_dir = tempfile.mkdtemp(prefix=f'fo2_stage_{level_name}_')
    try:
        print(f'=== Converting FlatOut 2 track: {track_rel} -> {out_zip} ===')

        theme_tex_prefix = f'data/tracks/{theme}/textures/'
        tex_lookup = {}
        for fn in bfs.files:
            if fn.endswith('.dds') or fn.endswith('.tga'):
                base = fn.split('/')[-1].lower()
                stem = base.rsplit('.', 1)[0]
                is_theme = fn.startswith(theme_tex_prefix)
                if base not in tex_lookup or is_theme:
                    tex_lookup[base] = fn
                if stem not in tex_lookup or is_theme:
                    tex_lookup[stem] = fn

        def resolve_tex(tex_name):
            if not tex_name:
                return None
            tl = tex_name.strip().lower()
            if tl in tex_lookup:
                return tex_lookup[tl]
            stem = tl.rsplit('.', 1)[0]
            if stem in tex_lookup:
                return tex_lookup[stem]
            return None

        w32_path = f'data/tracks/{track_rel}/geometry/track_geom.w32'
        print(f'1. Parsing {w32_path}...')
        mats, streams, surfs, static_batches, tree_meshes, dyn_props, bmods, cmodels, dmodels = parse_w32(bfs.read(w32_path))
        print(f'   mats={len(mats)}, streams={len(streams)}, surfs={len(surfs)}, static_batches={len(static_batches)}, trees={len(tree_meshes)}, dyn_props={len(dyn_props)}, dmodels={len(dmodels)}')

        lightmap_candidates = [
            f'data/tracks/{track_rel}/lighting/lightmap1_w2.dds',
        ] + sorted(fn for fn in bfs.files if fn.startswith(f'data/tracks/{track_rel}/lighting/lightmap') and fn.endswith('.dds'))
        lightmap_bfs = next((c for c in lightmap_candidates if c in bfs.files), None)

        materials = {}
        used_tex_bfs = {}

        def get_material(mat_idx):
            m = mats[mat_idx]
            mname = m['name']
            sh = m['shader']
            is_sdm = (m['t0'].lower() == 'colormap.tga' or sh == 2) and bool(m['t1'])
            bfs_detail = None
            if is_sdm and lightmap_bfs:
                bfs_tex = lightmap_bfs
                bfs_detail = resolve_tex(m['t1'])
                tex_raw = m['t1']
            else:
                tex_raw = m['t1'] if is_sdm else m['t0']
                bfs_tex = resolve_tex(tex_raw)
            ground = classify_ground(mname, tex_raw)
            is_water = (sh == 34 or 'water' in mname.lower())
            is_glass = (sh == 35 or 'window' in mname.lower() or 'glass' in mname.lower())
            is_translucent = is_water or is_glass
            is_alpha = (m['alpha'] != 0 or sh in (20, 21) or mname.lower().startswith('alpha_')) and not is_translucent

            key = f'fo2_{sanitize(mname)}_{mat_idx}'
            if key not in materials:
                out_tex_name = None
                if bfs_tex:
                    ext = bfs_tex.rsplit('.', 1)[1].lower()
                    out_tex_name = sanitize(bfs_tex.split('/')[-1].rsplit('.', 1)[0]) + '.' + ext
                    used_tex_bfs[bfs_tex] = out_tex_name
                out_detail_name = None
                if bfs_detail:
                    d_ext = bfs_detail.rsplit('.', 1)[1].lower()
                    out_detail_name = sanitize(bfs_detail.split('/')[-1].rsplit('.', 1)[0]) + '.' + d_ext
                    used_tex_bfs[bfs_detail] = out_detail_name
                materials[key] = {
                    'bfs_tex': bfs_tex,
                    'out_tex': out_tex_name,
                    'bfs_detail': bfs_detail,
                    'out_detail': out_detail_name,
                    'ground': 'ASPHALT' if is_water else ground,
                    'alpha': is_alpha,
                    'translucent': is_translucent,
                    'water': is_water,
                    'double': is_alpha or is_translucent or sh in (20, 21),
                    'color': [0.15, 0.35, 0.42, 0.72] if is_water else [0.75, 0.75, 0.75, 1.0],
                }
            return key, is_sdm, is_water, is_alpha

        track_tiles = defaultdict(lambda: defaultdict(list))
        solid_prop_tiles = defaultdict(lambda: defaultdict(list))
        foliage_prop_tiles = defaultdict(lambda: defaultdict(list))
        road_tris_for_raycast = []
        preview_pts = []

        print('2. Extracting StaticBatches...')
        sb_tris = 0
        for u1, si, b2, center, radius in static_batches:
            if si >= len(surfs):
                continue
            surf = surfs[si]
            mat_id = surf[0]
            mat_key, use_t1, is_water, is_alpha = get_material(mat_id)
            m_low = mats[mat_id]['name'].lower()
            is_non_coll = is_water or any(k in m_low for k in ['bush', 'tree', 'leaf', 'grass_blade', 'plant', 'weed', 'sprite', 'treelod', 'shadow', 'decal'])
            tris = extract_surface_tris(surf, streams, use_uv1=use_t1)
            for (p0, p1, p2), uv0s, uv1s, n in tris:
                cx = (p0[0] + p1[0] + p2[0]) / 3.0
                cy = (p0[1] + p1[1] + p2[1]) / 3.0
                tile = (int(math.floor(cx / TILE_SIZE)), int(math.floor(cy / TILE_SIZE)))
                bucket = foliage_prop_tiles[tile] if is_non_coll else track_tiles[tile]
                bucket[mat_key].append(((p0, p1, p2), uv0s, uv1s, n))
                sb_tris += 1
                if not is_non_coll and n[2] > 0.65:
                    road_tris_for_raycast.append((p0, p1, p2))
                    if (sb_tris & 7) == 0:
                        preview_pts.append((cx, cy, materials[mat_key]['ground']))
        print(f'   StaticBatch triangles: {sb_tris}')

        print('3. Extracting 3D TreeMeshes...')
        tree_solid_tris = 0
        tree_foliage_tris = 0
        for tm in tree_meshes:
            mx, my_up, mz = tm['mat4'][12], tm['mat4'][13], tm['mat4'][14]
            for role, si in (('trunk', tm['trunk']), ('branch', tm['branch']), ('leaf', tm['leaf'])):
                if si < 0 or si >= len(surfs):
                    continue
                surf = surfs[si]
                mat_id = surf[0]
                mat_key, use_t1, _, _ = get_material(mat_id)
                raw_tris = extract_surface_tris(surf, streams, use_uv1=use_t1, mat4=None, scale=None)
                if not raw_tris:
                    continue
                p0 = raw_tris[0][0][0]
                dist_to_mat = abs(p0[0] - mx) + abs(p0[1] - mz) + abs(p0[2] - my_up)
                dist_to_origin = abs(p0[0]) + abs(p0[1]) + abs(p0[2])
                if dist_to_origin < dist_to_mat:
                    tris = extract_surface_tris(surf, streams, use_uv1=use_t1, mat4=tm['mat4'], scale=tm['scale'])
                else:
                    tris = raw_tris
                is_solid = (role == 'trunk')
                for (p0, p1, p2), uv0s, uv1s, n in tris:
                    cx = (p0[0] + p1[0] + p2[0]) / 3.0
                    cy = (p0[1] + p1[1] + p2[1]) / 3.0
                    tile = (int(math.floor(cx / TILE_SIZE)), int(math.floor(cy / TILE_SIZE)))
                    bucket = solid_prop_tiles[tile] if is_solid else foliage_prop_tiles[tile]
                    bucket[mat_key].append(((p0, p1, p2), uv0s, n))
                    if is_solid:
                        tree_solid_tris += 1
                    else:
                        tree_foliage_tris += 1
        print(f'   Tree tris: solid_trunks={tree_solid_tris}, foliage_branches_leaves={tree_foliage_tris}')

        print('3b. Extracting dynamic breakable prop models (BMOD/DamageableModel)...')
        if bed_info is None:
            bed_info = {}
            if 'data/global/dynamics/dynamic_objects.bed' in bfs.files:
                bed_info = parse_dynamic_objects_bed(bfs.read('data/global/dynamics/dynamic_objects.bed').decode('latin1'))
        dyn_model_meshes = {}
        dyn_model_bboxes = {}
        dyn_model_groups = {}
        for p in dyn_props:
            if not p['model_ids']:
                continue
            mid = p['model_ids'][0]
            if mid not in dyn_model_groups:
                dyn_model_groups[mid] = p['group_name']
            if mid in dyn_model_meshes or mid >= len(dmodels):
                continue
            _, cm_intact, _ = dmodels[mid]
            if cm_intact < 0 or cm_intact >= len(cmodels) or not cmodels[cm_intact]:
                continue
            bmod_id = cmodels[cm_intact][0]
            if bmod_id < 0 or bmod_id >= len(bmods):
                continue
            m_tris = defaultdict(list)
            xs, ys, zs = [], [], []
            for si in bmods[bmod_id]['surfs']:
                if si >= len(surfs):
                    continue
                surf = surfs[si]
                mat_id = surf[0]
                mat_key, use_t1, _, _ = get_material(mat_id)
                tris = extract_surface_tris(surf, streams, use_uv1=use_t1, mat4=None, scale=None)
                for tri in tris:
                    m_tris[mat_key].append(tri)
                    for pt in tri[0]:
                        xs.append(pt[0]); ys.append(pt[1]); zs.append(pt[2])
            if xs:
                dyn_model_meshes[mid] = m_tris
                dyn_model_bboxes[mid] = (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))
        print(f'   Extracted {len(dyn_model_meshes)} unique dynamic prop 3D models.')

        if os.path.exists(stage_dir):
            shutil.rmtree(stage_dir)
        lvl_dir = os.path.join(stage_dir, 'levels', level_name)
        shapes_dir = os.path.join(lvl_dir, 'art', 'shapes')
        dyn_shapes_dir = os.path.join(shapes_dir, 'dyn')
        tex_dir = os.path.join(lvl_dir, 'art', 'textures')
        mg_dir = os.path.join(lvl_dir, 'main', 'MissionGroup')
        for d in [shapes_dir, dyn_shapes_dir, tex_dir,
                  os.path.join(mg_dir, 'Sky'),
                  os.path.join(mg_dir, 'PlayerDropPoints'),
                  os.path.join(mg_dir, 'Track'),
                  os.path.join(mg_dir, 'Props'),
                  os.path.join(mg_dir, 'DynProps')]:
            os.makedirs(d, exist_ok=True)

        print(f'4. Extracting {len(used_tex_bfs)} textures and generating opacityMaps...')
        alpha_bfs_needed = set(m['bfs_tex'] for m in materials.values() if (m['alpha'] or m['translucent']) and m['bfs_tex'])
        opacity_map_names = {}
        for bfs_tex, out_name in sorted(used_tex_bfs.items()):
            raw_bytes = bfs.read(bfs_tex)
            dst_path = os.path.join(tex_dir, out_name)
            if out_name.endswith('.tga'):
                im = Image.open(io.BytesIO(raw_bytes))
                png_name = out_name.rsplit('.', 1)[0] + '.png'
                im.save(os.path.join(tex_dir, png_name))
                used_tex_bfs[bfs_tex] = png_name
                out_name = png_name
            else:
                raw_bytes = fix_dds_header(raw_bytes)
                with open(dst_path, 'wb') as tf:
                    tf.write(raw_bytes)
            if bfs_tex in alpha_bfs_needed:
                try:
                    im = Image.open(io.BytesIO(raw_bytes))
                    if im.mode == 'RGBA':
                        op_name = out_name.rsplit('.', 1)[0] + '_o.data.png'
                        im.split()[3].convert('L').save(os.path.join(tex_dir, op_name))
                        opacity_map_names[bfs_tex] = op_name
                except Exception as e:
                    print(f'   Warning: opacityMap failed for {bfs_tex}: {e}')
        print(f'   Generated {len(opacity_map_names)} grayscale opacityMap PNGs.')

        led_anim_files = None
        for bfs_tex, out_name in used_tex_bfs.items():
            if 'ledarrowboard' in out_name.lower():
                try:
                    led_anim_files = build_led_arrow_anim(fix_dds_header(bfs.read(bfs_tex)), tex_dir)
                    print(f'   Generated 4-frame glowing LED arrow billboard animation: {led_anim_files}')
                except Exception as e:
                    print(f'   Warning: LED arrow animation failed: {e}')
                break

        bg_candidates = [
            f'data/tracks/{theme}/textures/{theme}_background_day.dds',
            f'data/tracks/{theme}/textures/{theme}_background.dds',
        ] + sorted(fn for fn in bfs.files if fn.startswith(f'data/tracks/{theme}/textures/') and 'background' in fn and fn.endswith('.dds'))
        bg_bfs = next((c for c in bg_candidates if c in bfs.files), None)
        horizon_has_backdrop = False
        apron_color = [0.58, 0.56, 0.50, 1.0]
        if bg_bfs:
            try:
                bg_im = Image.open(io.BytesIO(fix_dds_header(bfs.read(bg_bfs)))).convert('RGBA')
                bw, bh = bg_im.size
                if bw == bh and bh >= 256:
                    sh_strip = bh // 4
                    pano = Image.new('RGBA', (bw * 4, sh_strip))
                    for s_idx in range(4):
                        strip = bg_im.crop((0, s_idx * sh_strip, bw, (s_idx + 1) * sh_strip))
                        pano.paste(strip, (s_idx * bw, 0))
                else:
                    pano = bg_im
                pano.convert('RGB').save(os.path.join(tex_dir, 'horizon_backdrop.png'))
                pano.split()[3].convert('L').save(os.path.join(tex_dir, 'horizon_backdrop_o.data.png'))
                bot = pano.crop((0, pano.height - 8, pano.width, pano.height)).convert('RGB').resize((1, 1), Image.BILINEAR)
                r_a, g_a, b_a = bot.getpixel((0, 0))
                apron_color = [round(r_a / 255.0, 3), round(g_a / 255.0, 3), round(b_a / 255.0, 3), 1.0]
                horizon_has_backdrop = True
                print(f'   Unpacked 360-degree horizon backdrop from {bg_bfs} -> {pano.size}')
            except Exception as e:
                print(f'   Warning: horizon backdrop unpack failed ({bg_bfs}): {e}')

        print('5. Writing main.materials.json...')
        mat_json = {}
        for mat_key, m in sorted(materials.items()):
            bfs_tex = m['bfs_tex']
            out_tex = used_tex_bfs.get(bfs_tex) if bfs_tex else None
            stage0 = {
                'baseColorFactor': m['color'] if m['water'] else ([1, 1, 1, 1] if out_tex else m['color']),
                'roughnessFactor': 0.15 if m['water'] else (0.85 if m['ground'] in ('ASPHALT', 'GRASS', 'GRAVEL', 'DIRT', 'DIRT_DUSTY', 'SAND', 'MUD', 'ROCK', 'CONCRETE') else 0.65),
                'metallicFactor': 0.35 if m['ground'] == 'METAL' else 0.0,
            }
            if out_tex:
                stage0['baseColorMap'] = f'/levels/{level_name}/art/textures/{out_tex}'
                if (m['alpha'] or m['translucent']) and not m['water'] and bfs_tex in opacity_map_names:
                    stage0['opacityMap'] = f'/levels/{level_name}/art/textures/{opacity_map_names[bfs_tex]}'
            mk_low = mat_key.lower()
            if led_anim_files and 'ledarrowboard' in mk_low:
                stage0['baseColorMap'] = f'/levels/{level_name}/art/textures/{led_anim_files[0]}'
                stage0['emissiveMap'] = f'/levels/{level_name}/art/textures/{led_anim_files[1]}'
                stage0['emissive'] = True
                stage0['emissiveFactor'] = [1, 1, 1]
                stage0['emissiveIntensityNits'] = 4000
                stage0['animFlags'] = 16
                stage0['sequenceFramePerSec'] = 4
                stage0['sequenceSegmentSize'] = 0.25
            elif 'routearrow' in mk_low or 'warninglight' in mk_low:
                stage0['emissive'] = True
                stage0['emissiveFactor'] = [1.4, 1.15, 0.35] if 'routearrow' in mk_low else [1.8, 0.7, 0.15]
                if out_tex:
                    stage0['emissiveMap'] = f'/levels/{level_name}/art/textures/{out_tex}'
            bfs_detail = m.get('bfs_detail')
            out_detail = used_tex_bfs.get(bfs_detail) if bfs_detail else None
            if out_detail:
                stage0['detailMap'] = f'/levels/{level_name}/art/textures/{out_detail}'
                stage0['detailMapUseUV'] = 1
                stage0['detailScale'] = [1, 1]
            entry = {
                'name': mat_key,
                'mapTo': mat_key,
                'class': 'Material',
                'groundType': m['ground'],
                'doubleSided': m['double'],
                'Stages': [stage0, {}, {}, {}],
                'version': 1.5,
            }
            if m['translucent']:
                entry['translucent'] = True
                entry['translucentZWrite'] = False
                entry['castShadows'] = False
                if m['water']:
                    stage0['opacityFactor'] = 0.72
                    stage0['baseColorFactor'] = [0.14, 0.36, 0.44, 0.78]
                else:
                    stage0['opacityFactor'] = 0.35
                    stage0['baseColorFactor'] = [0.70, 0.82, 0.90, 0.35]
            elif m['alpha'] and bfs_tex in opacity_map_names:
                entry['alphaTest'] = True
                entry['alphaRef'] = 100
            mat_json[mat_key] = entry

        if horizon_has_backdrop:
            mat_json['fo2_horizon_backdrop'] = {
                'name': 'fo2_horizon_backdrop',
                'mapTo': 'fo2_horizon_backdrop',
                'class': 'Material',
                'groundType': 'ASPHALT',
                'doubleSided': True,
                'castShadows': False,
                'alphaTest': True,
                'alphaRef': 60,
                'Stages': [{
                    'baseColorFactor': [1, 1, 1, 1],
                    'roughnessFactor': 1.0,
                    'metallicFactor': 0.0,
                    'baseColorMap': f'/levels/{level_name}/art/textures/horizon_backdrop.png',
                    'opacityMap': f'/levels/{level_name}/art/textures/horizon_backdrop_o.data.png',
                }, {}, {}, {}],
                'version': 1.5,
            }
            mat_json['fo2_horizon_apron'] = {
                'name': 'fo2_horizon_apron',
                'mapTo': 'fo2_horizon_apron',
                'class': 'Material',
                'groundType': 'DIRT',
                'doubleSided': False,
                'castShadows': False,
                'Stages': [{
                    'baseColorFactor': apron_color,
                    'roughnessFactor': 0.95,
                    'metallicFactor': 0.0,
                }, {}, {}, {}],
                'version': 1.5,
            }

        with open(os.path.join(shapes_dir, 'main.materials.json'), 'w', encoding='utf-8') as f:
            json.dump(mat_json, f, indent=2)

        print('6. Exporting tiled COLLADA .dae meshes...')
        track_items = []
        for (tx, ty), mat_tris in sorted(track_tiles.items()):
            mname = f'track_{tx}_{ty}'.replace('-', 'n')
            if write_dae(os.path.join(shapes_dir, mname + '.dae'), mname, mat_tris, dual_uv=True):
                track_items.append(json.dumps({
                    'name': mname,
                    'class': 'TSStatic',
                    'persistentId': str(uuid.uuid4()),
                    '__parent': 'Track',
                    'position': [0, 0, 0],
                    'shapeName': f'/levels/{level_name}/art/shapes/{mname}.dae',
                    'collisionType': 'Visible Mesh Final',
                    'decalType': 'Visible Mesh Final',
                }))

        prop_items = []
        for (tx, ty), mat_tris in sorted(solid_prop_tiles.items()):
            mname = f'props_solid_{tx}_{ty}'.replace('-', 'n')
            if write_dae(os.path.join(shapes_dir, mname + '.dae'), mname, mat_tris):
                prop_items.append(json.dumps({
                    'name': mname,
                    'class': 'TSStatic',
                    'persistentId': str(uuid.uuid4()),
                    '__parent': 'Props',
                    'position': [0, 0, 0],
                    'shapeName': f'/levels/{level_name}/art/shapes/{mname}.dae',
                    'collisionType': 'Visible Mesh Final',
                    'decalType': 'None',
                }))

        for (tx, ty), mat_tris in sorted(foliage_prop_tiles.items()):
            mname = f'props_foliage_{tx}_{ty}'.replace('-', 'n')
            if write_dae(os.path.join(shapes_dir, mname + '.dae'), mname, mat_tris):
                prop_items.append(json.dumps({
                    'name': mname,
                    'class': 'TSStatic',
                    'persistentId': str(uuid.uuid4()),
                    '__parent': 'Props',
                    'position': [0, 0, 0],
                    'shapeName': f'/levels/{level_name}/art/shapes/{mname}.dae',
                    'collisionType': 'None',
                    'decalType': 'None',
                }))

        if horizon_has_backdrop and static_batches:
            bxs = [c[0] + s * r[0] for _, _, _, c, r in static_batches for s in (-1, 1)]
            bys = [c[2] + s * r[2] for _, _, _, c, r in static_batches for s in (-1, 1)]
            bzs = [c[1] + s * r[1] for _, _, _, c, r in static_batches for s in (-1, 1)]
            h_cx = 0.5 * (min(bxs) + max(bxs))
            h_cy = 0.5 * (min(bys) + max(bys))
            half_diag = math.hypot(0.5 * (max(bxs) - min(bxs)), 0.5 * (max(bys) - min(bys)))
            h_rad = max(half_diag + 250.0, 1200.0)
            z_min_track = min(bzs)
            z_base = z_min_track - 45.0
            z_top = z_base + h_rad * 0.24
            z_apron = z_min_track - 2.0

            segs = 64
            cyl_tris = []
            apron_tris = []
            for i in range(segs):
                a0 = 2.0 * math.pi * i / segs
                a1 = 2.0 * math.pi * (i + 1) / segs
                u0 = i / segs
                u1 = (i + 1) / segs
                x0, y0 = h_cx + h_rad * math.cos(a0), h_cy + h_rad * math.sin(a0)
                x1, y1 = h_cx + h_rad * math.cos(a1), h_cy + h_rad * math.sin(a1)
                p00 = (x0, y0, z_base)
                p10 = (x1, y1, z_base)
                p11 = (x1, y1, z_top)
                p01 = (x0, y0, z_top)
                n_in = compute_normal(p00, p01, p11)
                if n_in:
                    cyl_tris.append(((p00, p01, p11), ((u0, 0.0), (u0, 1.0), (u1, 1.0)), n_in))
                    cyl_tris.append(((p00, p11, p10), ((u0, 0.0), (u1, 1.0), (u1, 0.0)), n_in))
                pc = (h_cx, h_cy, z_apron)
                pa0 = (x0, y0, z_apron)
                pa1 = (x1, y1, z_apron)
                apron_tris.append(((pc, pa0, pa1), ((0.5, 0.5), (0.0, 0.0), (1.0, 0.0)), (0.0, 0.0, 1.0)))

            if write_dae(os.path.join(shapes_dir, 'horizon_backdrop.dae'), 'horizon_backdrop', {
                'fo2_horizon_backdrop': cyl_tris,
                'fo2_horizon_apron': apron_tris,
            }):
                prop_items.append(json.dumps({
                    'name': 'horizon_backdrop',
                    'class': 'TSStatic',
                    'persistentId': str(uuid.uuid4()),
                    '__parent': 'Props',
                    'position': [0, 0, 0],
                    'shapeName': f'/levels/{level_name}/art/shapes/horizon_backdrop.dae',
                    'collisionType': 'None',
                    'decalType': 'None',
                }))
                print(f'   Exported horizon_backdrop.dae (R={h_rad:.0f}m, Z=[{z_base:.1f},{z_top:.1f}]m)')

        print(f'   Exported {len(track_items)} track tiles, {len(prop_items)} prop tiles.')

        print('6b. Building full-map pre-loaded multi-prop JBeam destruction clusters...')
        live_props = [
            p for p in dyn_props
            if p['model_ids'] and p['model_ids'][0] in dyn_model_meshes
        ]

        PROPS_PER_CLUSTER = 200
        used_idx = set()
        units = []

        gid_buckets = defaultdict(list)
        for i, p in enumerate(live_props):
            if p['group_id'] >= 0:
                gid_buckets[p['group_id']].append(i)

        pole_indices = [
            i for i, p in enumerate(live_props)
            if p.get('dummy_mat4') is not None and bed_info.get(p['group_name'].lower(), {}).get('type') == 'OBJECT_POLE'
        ]
        pole_pairs = defaultdict(list)
        for i, p in enumerate(live_props):
            b = bed_info.get(p['group_name'].lower(), {})
            if p.get('dummy_mat4') is None and (b.get('type') == 'OBJECT_POLE' or b.get('has_joint')):
                if pole_indices:
                    px, py, _ = p['position_beamng']
                    best_pi = min(
                        pole_indices,
                        key=lambda pi: (live_props[pi]['position_beamng'][0] - px) ** 2 + (live_props[pi]['position_beamng'][1] - py) ** 2,
                    )
                    pole_pairs[best_pi].append(i)
                    used_idx.add(i)

        for gid, idxs in gid_buckets.items():
            unit = []
            for i in idxs:
                if i not in used_idx:
                    used_idx.add(i)
                    unit.append(live_props[i])
                    for ci_p in pole_pairs.get(i, ()):
                        unit.append(live_props[ci_p])
            if unit:
                units.append(unit)

        for pi, cbs in pole_pairs.items():
            if pi not in used_idx:
                used_idx.add(pi)
                units.append([live_props[pi]] + [live_props[ci_p] for ci_p in cbs])

        for i, p in enumerate(live_props):
            if i not in used_idx:
                units.append([p])

        units.sort(key=lambda u: (
            int(u[0]['position_beamng'][0] // 180),
            int(u[0]['position_beamng'][1] // 180),
            u[0]['position_beamng'][0],
            u[0]['position_beamng'][1],
        ))
        chunks = []
        cur = []
        for u in units:
            if cur and len(cur) + len(u) > PROPS_PER_CLUSTER:
                chunks.append(cur)
                cur = []
            cur.extend(u)
        if cur:
            chunks.append(cur)

        cluster_origins = []
        total_live_jbeam = 0
        for c_idx, chunk in enumerate(chunks):
            cname = f'{level_name}_c{c_idx}'
            cx = sum(p['position_beamng'][0] for p in chunk) / len(chunk)
            cy = sum(p['position_beamng'][1] for p in chunk) / len(chunk)
            cz = sum(p['position_beamng'][2] for p in chunk) / len(chunk)

            cluster_meshes = {}
            prop_specs = []
            for k, p in enumerate(chunk):
                mid = p['model_ids'][0]
                mat4 = p['mat4_fo2']
                m_tris = dyn_model_meshes[mid]
                baked_mat_tris = {}
                for mk, tris in m_tris.items():
                    b_list = []
                    for tri in tris:
                        (p0, p1, p2), uv0s = tri[0], tri[1]
                        n = tri[-1]
                        wp0 = transform_pt_fo2_to_bng(p0, mat4)
                        wp1 = transform_pt_fo2_to_bng(p1, mat4)
                        wp2 = transform_pt_fo2_to_bng(p2, mat4)
                        lp0 = (wp0[0] - cx, wp0[1] - cy, wp0[2] - cz)
                        lp1 = (wp1[0] - cx, wp1[1] - cy, wp1[2] - cz)
                        lp2 = (wp2[0] - cx, wp2[1] - cy, wp2[2] - cz)
                        wn = transform_dir_fo2_to_bng(n, mat4)
                        b_list.append(((lp0, lp1, lp2), uv0s, wn))
                    baked_mat_tris[mk] = b_list

                mesh_name = f'p_{k}'
                cluster_meshes[mesh_name] = baked_mat_tris

                x0, x1, y0, y1, z0, z1 = dyn_model_bboxes[mid]
                if x1 - x0 < 0.24:
                    mx = 0.5 * (x0 + x1); x0, x1 = mx - 0.12, mx + 0.12
                if y1 - y0 < 0.24:
                    my = 0.5 * (y0 + y1); y0, y1 = my - 0.12, my + 0.12
                if z1 - z0 < 0.24:
                    mz = 0.5 * (z0 + z1); z0, z1 = mz - 0.12, mz + 0.12
                local_corners = [
                    (x0, y0, z0), (x1, y0, z0), (x0, y1, z0), (x1, y1, z0),
                    (x0, y0, z1), (x1, y0, z1), (x0, y1, z1), (x1, y1, z1),
                ]
                corners = []
                for lc in local_corners:
                    wc = transform_pt_fo2_to_bng(lc, mat4)
                    corners.append((wc[0] - cx, wc[1] - cy, wc[2] - cz))

                dmat = p.get('dummy_mat4')
                dummy_local = (dmat[12] - cx, dmat[14] - cy, dmat[13] - cz) if dmat else None
                phys = classify_jbeam_physics(
                    p['group_name'], bed_info,
                    has_dummy=(dummy_local is not None),
                    group_id=p['group_id'],
                )
                prop_specs.append({
                    'name': p['name'],
                    'mesh_name': mesh_name,
                    'corners': corners,
                    'phys': phys,
                    'dummy_local': dummy_local,
                    'group_id': p['group_id'],
                })

            c_dir = os.path.join(stage_dir, 'vehicles', cname)
            os.makedirs(c_dir, exist_ok=True)
            write_multi_node_dae(os.path.join(c_dir, f'{cname}.dae'), cluster_meshes)
            with open(os.path.join(c_dir, f'{cname}.jbeam'), 'w', encoding='utf-8') as f:
                json.dump(build_cluster_jbeam(cname, prop_specs), f)
            with open(os.path.join(c_dir, 'info.json'), 'w', encoding='utf-8') as f:
                json.dump({'Name': f'FlatOut 2 Props ({cname})', 'Type': 'Unknown', 'isAuxiliary': True, 'Author': 'FlatOut 2 Port'}, f, indent=2)
            with open(os.path.join(c_dir, 'main.materials.json'), 'w', encoding='utf-8') as f:
                json.dump(mat_json, f, indent=2)
            cxs = [p['position_beamng'][0] for p in chunk]
            cys = [p['position_beamng'][1] for p in chunk]
            cluster_origins.append((cname, (cx, cy, cz), (min(cxs), max(cxs), min(cys), max(cys))))
            total_live_jbeam += len(chunk)

        dyn_static_items = []
        for c_idx, (cname, (cx, cy, cz), _aabb) in enumerate(cluster_origins):
            dyn_static_items.append(json.dumps({
                'name': f'fo2_csil_{c_idx}',
                'class': 'TSStatic',
                'persistentId': str(uuid.uuid4()),
                '__parent': 'DynProps',
                'position': [round(cx, 3), round(cy, 3), round(cz, 3)],
                'shapeName': f'/vehicles/{cname}/{cname}.dae',
                'collisionType': 'None',
                'decalType': 'None',
            }))

        with open(os.path.join(lvl_dir, 'mainLevel.lua'), 'w', encoding='utf-8') as f:
            f.write(generate_preload_clusters_lua(level_name, cluster_origins))
        print(f'   Pre-loaded {len(cluster_origins)} JBeam clusters ({total_live_jbeam} breakable props) with native setActive sleep.')

        print('7. Computing exact raycasted spawn points from startpoints.bed...')
        sp_bed_path = f'data/tracks/{track_rel}/data/startpoints.bed'
        spawns_raw = parse_startpoints(bfs.read(sp_bed_path).decode('latin1')) if sp_bed_path in bfs.files else []
        if not spawns_raw:
            spawns_raw = [(0.0, 0.0, 5.0, 0.0, 1.0)]
        spawn_lines = []
        info_spawns = []
        for idx, (sx, sy, sz_fb, dx, dy) in enumerate(spawns_raw[:4]):
            sz = sample_surface_z(sx, sy, road_tris_for_raycast, sz_fb)
            rot_mat = build_rot_matrix_for_spawn(dx, dy)
            sp_name = f'spawn_grid_{idx + 1}'
            sp_title = f'Start Grid #{idx + 1}'
            print(f'   {sp_name}: pos=({sx:.2f}, {sy:.2f}, {sz + 0.45:.2f}) [road_z={sz:.2f}, bed_z={sz_fb:.2f}] dir=({dx:.2f},{dy:.2f})')
            spawn_lines.append(json.dumps({
                'name': sp_name,
                'class': 'SpawnSphere',
                'persistentId': str(uuid.uuid4()),
                '__parent': 'PlayerDropPoints',
                'position': [round(sx, 3), round(sy, 3), round(sz + 0.45, 3)],
                'rotationMatrix': rot_mat,
                'autoplaceOnSpawn': '0',
                'dataBlock': 'SpawnSphereMarker',
                'radius': 1,
                'sphereWeight': '1',
            }))
            info_spawns.append({
                'translationId': sp_title,
                'objectname': sp_name,
                'preview': f'{level_name}_preview.png',
            })

        print('8. Extracting official FlatOut 2 preview image...')
        t_parts = track_rel.split('/')
        t_id = t_parts[1] if len(t_parts) > 1 else theme
        t_var = t_parts[2] if len(t_parts) > 2 else ''
        preview_candidates = [
            f'data/menu/loading_bg_{t_id}{t_var}.tga',
            f'data/menu/loading_bg_{t_id}.tga',
            f'data/menu/bg_{theme}s.tga',
            f'data/menu/bg_{theme}.tga',
        ]
        preview_bfs = next((c for c in preview_candidates if c in bfs.files), None)
        has_preview = False
        if preview_bfs:
            try:
                p_img = Image.open(io.BytesIO(bfs.read(preview_bfs))).convert('RGB')
                p_img.save(os.path.join(lvl_dir, f'{level_name}_preview.png'))
                has_preview = True
                print(f'   Extracted official preview from {preview_bfs}')
            except Exception as e:
                print(f'   Warning: preview extraction failed ({preview_bfs}): {e}')
        if not has_preview:
            for sp in info_spawns:
                sp.pop('preview', None)

        biome, roads = THEME_META.get(theme, ('FlatOut 2 Environment', 'Mixed Surface'))
        info_json = {
            'title': display_title,
            'description': f'Converted from FlatOut 2 ({track_rel}) with pre-baked D3D9 geometry, 3D trees, and live JBeam breakable props.',
            'previews': [f'{level_name}_preview.png'] if has_preview else [],
            'size': [2048, 2048],
            'biome': biome,
            'roads': roads,
            'suitablefor': 'Racing, Freeroam, Stunts',
            'features': 'FlatOut 2 Port',
            'authors': 'Bugbear Entertainment (Original) / Automated BeamNG Port',
            'defaultSpawnPointName': 'spawn_grid_1',
            'spawnPoints': info_spawns,
        }
        with open(os.path.join(lvl_dir, 'info.json'), 'w', encoding='utf-8') as f:
            json.dump(info_json, f, indent=2)

        main_items = [
            json.dumps({'name': 'MissionGroup', 'class': 'SimGroup', 'persistentId': str(uuid.uuid4())}),
        ]
        with open(os.path.join(lvl_dir, 'main', 'items.level.json'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(main_items) + '\n')

        mg_items = [
            json.dumps({'name': 'Sky', 'class': 'SimGroup', 'persistentId': str(uuid.uuid4()), '__parent': 'MissionGroup'}),
            json.dumps({'name': 'PlayerDropPoints', 'class': 'SimGroup', 'persistentId': str(uuid.uuid4()), '__parent': 'MissionGroup'}),
            json.dumps({'name': 'Track', 'class': 'SimGroup', 'persistentId': str(uuid.uuid4()), '__parent': 'MissionGroup'}),
            json.dumps({'name': 'Props', 'class': 'SimGroup', 'persistentId': str(uuid.uuid4()), '__parent': 'MissionGroup'}),
            json.dumps({'name': 'DynProps', 'class': 'SimGroup', 'persistentId': str(uuid.uuid4()), '__parent': 'MissionGroup'}),
            json.dumps({
                'name': 'LevelInfo',
                'class': 'LevelInfo',
                'persistentId': str(uuid.uuid4()),
                '__parent': 'MissionGroup',
                'canvasClearColor': [90, 140, 200, 255],
                'fogColor': [0.58, 0.72, 0.88, 1.0],
                'fogDensity': 0.00004,
                'fogDensityOffset': 250,
                'fogAtmosphereHeight': 400,
                'globalEnviromentMap': 'BNG_Sky_02_cubemap',
                'visibleDistance': 3500,
            }),
        ]
        with open(os.path.join(mg_dir, 'items.level.json'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(mg_items) + '\n')

        sky_items = [
            json.dumps({
                'name': 'sunsky',
                'class': 'ScatterSky',
                'persistentId': str(uuid.uuid4()),
                '__parent': 'Sky',
                'azimuth': 135,
                'elevation': 42,
                'brightness': 1.35,
                'castShadows': True,
                'shadowDistance': 1200,
                'shadowSoftness': 0.18,
                'texSize': 2048,
                'skyBrightness': 42,
                'rayleighScattering': 0.0045,
                'mieScattering': 0.0005,
                'sunScale': [1.0, 0.97, 0.92, 1.0],
                'ambientScale': [0.42, 0.54, 0.72, 1.0],
                'flareType': 'BNGSunFlare2',
                'flareScale': 1.0,
                'moonMat': 'moon_glow',
                'moonScale': 0.04,
                'nightColor': [0.06, 0.08, 0.14, 1.0],
                'nightFogColor': [0.04, 0.05, 0.09, 1.0],
            }),
            json.dumps({
                'name': 'clouds_low',
                'class': 'CloudLayer',
                'persistentId': str(uuid.uuid4()),
                '__parent': 'Sky',
                'texture': 'art/skies/clouds/clouds_normal_displacement.png',
                'texScale': [1.0, 1.0, 1.0],
                'texDirection': [0.8, 0.4, 0.0],
                'texSpeed': [0.0012, 0.0006, 0.0],
                'baseColor': [0.95, 0.97, 1.0, 1.0],
                'exposure': 1.1,
                'coverage': 0.50,
                'windSpeed': 0.35,
                'height': 4.0,
            }),
            json.dumps({
                'name': 'clouds_high',
                'class': 'CloudLayer',
                'persistentId': str(uuid.uuid4()),
                '__parent': 'Sky',
                'texture': 'art/skies/clouds/clouds_normal_displacement.png',
                'texScale': [0.55, 0.55, 0.55],
                'texDirection': [0.6, -0.3, 0.0],
                'texSpeed': [0.0007, 0.0004, 0.0],
                'baseColor': [0.92, 0.95, 1.0, 1.0],
                'exposure': 1.0,
                'coverage': 0.38,
                'windSpeed': 0.2,
                'height': 8.0,
            }),
            json.dumps({
                'name': 'tod',
                'class': 'TimeOfDay',
                'persistentId': str(uuid.uuid4()),
                '__parent': 'Sky',
                'animate': '0',
                'azimuthOverride': 0,
                'dstRule': 'us',
                'enableStartTimeFallBack': False,
                'latitude': 34.05,
                'longitude': -118.24,
                'play': False,
                'startTime': 0.191,
                'time': 0.191,
                'utcOffset': '-8',
                'version': 2,
            }),
        ]
        with open(os.path.join(mg_dir, 'Sky', 'items.level.json'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(sky_items) + '\n')

        with open(os.path.join(mg_dir, 'PlayerDropPoints', 'items.level.json'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(spawn_lines) + '\n')
        with open(os.path.join(mg_dir, 'Track', 'items.level.json'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(track_items) + '\n')
        with open(os.path.join(mg_dir, 'Props', 'items.level.json'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(prop_items) + '\n')
        with open(os.path.join(mg_dir, 'DynProps', 'items.level.json'), 'w', encoding='utf-8') as f:
            f.write('\n'.join(dyn_static_items) + '\n')

        print(f'9. Packaging {out_zip}...')
        file_count = 0
        with zipfile.ZipFile(out_zip, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
            for root, _, files in os.walk(stage_dir):
                for fn in sorted(files):
                    full = os.path.join(root, fn)
                    rel = os.path.relpath(full, stage_dir).replace('\\', '/')
                    zf.write(full, rel)
                    file_count += 1

        mb = os.path.getsize(out_zip) / (1024 * 1024)
        print(f'DONE! Wrote {out_zip} ({mb:.2f} MB, {file_count} files)')
        return out_zip
    finally:
        if os.path.exists(stage_dir):
            shutil.rmtree(stage_dir, ignore_errors=True)
        if own_bfs:
            bfs.close()


def convert_all_tracks(filter_pattern=None, out_dir=None, bfs_path=None):
    t0 = time.time()
    out_dir = os.path.abspath(out_dir or os.path.join(SCRIPT_DIR, 'output'))
    os.makedirs(out_dir, exist_ok=True)
    bfs_file = resolve_bfs_path(bfs_path)
    bfs = BFSArchive(bfs_file)
    try:
        all_tracks = discover_tracks(bfs)
        if filter_pattern and filter_pattern.lower() not in ('all', '--all'):
            pat = filter_pattern.strip('/').lower()
            tracks = [t for t in all_tracks if t == pat or t.startswith(pat + '/') or pat in t]
        else:
            tracks = all_tracks

        if not tracks:
            print(f'No tracks matched "{filter_pattern}".')
            print('Run with --list to see all available tracks.')
            return 1

        bed_info = {}
        if 'data/global/dynamics/dynamic_objects.bed' in bfs.files:
            bed_info = parse_dynamic_objects_bed(bfs.read('data/global/dynamics/dynamic_objects.bed').decode('latin1'))

        print(f'Batch converting {len(tracks)} FlatOut 2 track(s) into {out_dir}...')
        succeeded = []
        failed = []
        for idx, track_rel in enumerate(tracks, 1):
            print(f'\n[{idx}/{len(tracks)}] {track_rel}')
            try:
                zpath = convert_track(track_rel, bfs=bfs, bed_info=bed_info, out_dir=out_dir)
                succeeded.append((track_rel, zpath))
            except Exception as e:
                print(f'FAILED {track_rel}: {e}')
                failed.append((track_rel, str(e)))

        elapsed = time.time() - t0
        print(f'\n=== Batch complete in {elapsed:.1f}s: {len(succeeded)}/{len(tracks)} succeeded ===')
        for tr, err in failed:
            print(f'  FAIL: {tr} -> {err}')
        return 0 if not failed else 1
    finally:
        bfs.close()


def build_soundtrack_mod(out_dir=None, bfs_path=None):
    """Extract FlatOut 2's .ogg soundtrack and playlists from data.bfs into a shared fo2_soundtrack.zip mod."""
    out_dir = os.path.abspath(out_dir or os.path.join(SCRIPT_DIR, 'output'))
    os.makedirs(out_dir, exist_ok=True)
    bfs_file = resolve_bfs_path(bfs_path)
    bfs = BFSArchive(bfs_file)
    try:
        playlists = [
            'data/music/playlist_ingame.bed',
            'data/music/playlist_title.bed',
        ]
        seen = set()
        tracks = []
        entry_re = re.compile(
            r'File\s*=\s*"([^"]+)"[^}]*?Artist\s*=\s*"([^"]*)"[^}]*?Song\s*=\s*"([^"]*)"',
            re.DOTALL | re.IGNORECASE,
        )
        for pl in playlists:
            if pl not in bfs.files:
                continue
            text = bfs.read(pl).decode('latin1', errors='replace')
            for m in entry_re.finditer(text):
                f_rel = m.group(1).strip().replace('\\', '/').lower()
                if f_rel in seen or f_rel not in bfs.files:
                    continue
                artist = m.group(2).strip() or 'FlatOut 2'
                song = m.group(3).strip() or os.path.basename(f_rel)
                seen.add(f_rel)
                parts = f_rel.split('/')
                out_name = '_'.join(parts[-2:]) if len(parts) >= 2 else parts[-1]
                tracks.append({
                    'bfs': f_rel,
                    'file': f'art/sound/fo2_music/{out_name}',
                    'artist': artist,
                    'song': song,
                })

        if not tracks:
            print('No soundtrack .ogg files found in data.bfs.')
            return 1

        out_zip = os.path.join(out_dir, 'fo2_soundtrack.zip')
        print(f'Packaging {len(tracks)} FlatOut 2 soundtrack tracks into {out_zip}...')
        playlist_json = [{'file': t['file'], 'artist': t['artist'], 'song': t['song']} for t in tracks]
        with zipfile.ZipFile(out_zip, 'w', zipfile.ZIP_STORED) as zf:
            zf.writestr('art/sound/fo2_music/playlist.json', json.dumps(playlist_json, indent=2))
            for idx, t in enumerate(tracks, 1):
                zf.writestr(t['file'], bfs.read(t['bfs']))
                print(f'  [{idx}/{len(tracks)}] {t["artist"]} - {t["song"]}')
        mb = os.path.getsize(out_zip) / (1024 * 1024)
        print(f'DONE! Wrote {out_zip} ({mb:.2f} MB, {len(tracks)} tracks)')
        return 0
    finally:
        bfs.close()


def build_arg_parser():
    parser = argparse.ArgumentParser(
        prog='convert_flatout2.py',
        description='Convert FlatOut 2 tracks from data.bfs into ready-to-play BeamNG.drive level mods (.zip).',
        epilog=(
            'Examples:\n'
            '  python convert_flatout2.py --list\n'
            '  python convert_flatout2.py canal/canal1/a\n'
            '  python convert_flatout2.py forest --out ./mods\n'
            '  python convert_flatout2.py --all --bfs "C:/Games/FlatOut2/data.bfs"\n'
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        'track',
        nargs='?',
        default=None,
        help='Track path (e.g. canal/canal1/a), theme filter (e.g. forest, desert), or "all".',
    )
    parser.add_argument(
        '--bfs',
        dest='bfs_path',
        default=None,
        help='Path to FlatOut 2 data.bfs file or FlatOut 2 install folder.',
    )
    parser.add_argument(
        '--out',
        dest='out_dir',
        default=os.path.join(SCRIPT_DIR, 'output'),
        help='Output directory for generated BeamNG .zip mods (default: ./output).',
    )
    parser.add_argument(
        '--title',
        dest='title',
        default=None,
        help='Optional custom in-game map title (only used when converting a single track).',
    )
    parser.add_argument(
        '--list',
        action='store_true',
        help='List all tracks found inside data.bfs and exit.',
    )
    parser.add_argument(
        '--all',
        action='store_true',
        help='Convert every track found inside data.bfs.',
    )
    parser.add_argument(
        '--soundtrack',
        action='store_true',
        help='Build the shared fo2_soundtrack.zip mod from FlatOut 2 music inside data.bfs.',
    )
    return parser


def main(argv=None):
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if not args.list and not args.all and not args.soundtrack and not args.track:
        parser.print_help()
        return 0

    try:
        bfs_file = resolve_bfs_path(args.bfs_path)
    except FileNotFoundError as e:
        sys.stderr.write(f'Error: {e}\n')
        return 1

    if args.soundtrack:
        try:
            rc = build_soundtrack_mod(out_dir=args.out_dir, bfs_path=bfs_file)
            if not args.all and not args.track:
                return rc
        except Exception as e:
            sys.stderr.write(f'Soundtrack build failed: {e}\n')
            return 1

    if args.list:
        try:
            bfs = BFSArchive(bfs_file)
            try:
                tracks = discover_tracks(bfs)
            finally:
                bfs.close()
        except Exception as e:
            sys.stderr.write(f'Error reading {bfs_file}: {e}\n')
            return 1
        print(f'Found {len(tracks)} tracks in {bfs_file}:')
        for t in tracks:
            print(f'  {t}')
        return 0

    os.makedirs(os.path.abspath(args.out_dir), exist_ok=True)

    try:
        if args.all or (args.track and args.track.lower() == 'all'):
            return convert_all_tracks(None, out_dir=args.out_dir, bfs_path=bfs_file)

        if '/' in args.track:
            bfs = BFSArchive(bfs_file)
            try:
                all_tracks = discover_tracks(bfs)
                target = args.track.strip('/').lower()
                if target not in all_tracks:
                    sys.stderr.write(f'Error: Track "{target}" not found in {bfs_file}.\n')
                    sys.stderr.write('Run with --list to see all available tracks.\n')
                    return 1
                bed_info = {}
                if 'data/global/dynamics/dynamic_objects.bed' in bfs.files:
                    bed_info = parse_dynamic_objects_bed(
                        bfs.read('data/global/dynamics/dynamic_objects.bed').decode('latin1')
                    )
                convert_track(target, args.title, bfs=bfs, bed_info=bed_info, out_dir=os.path.abspath(args.out_dir))
                return 0
            finally:
                bfs.close()
        else:
            return convert_all_tracks(args.track, out_dir=args.out_dir, bfs_path=bfs_file)
    except KeyboardInterrupt:
        sys.stderr.write('\nCancelled by user.\n')
        return 130
    except Exception as e:
        sys.stderr.write(f'Conversion failed: {e}\n')
        return 1


if __name__ == '__main__':
    sys.exit(main())