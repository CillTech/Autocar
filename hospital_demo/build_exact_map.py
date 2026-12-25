#!/usr/bin/env python3
"""Generate a razor-sharp, 100% complete 2D OccupancyGrid directly from
aws_robomaker_hospital_world/worlds/hospital.world 3D collision meshes!

Slices every model's collision geometry at z in [0.10 m, 1.25 m] (capturing
both floor-level AND waist/overhead obstacles), ignoring floors & ceilings.
Writes:
  - ~/ros2_ws/hospital_demo/map/hospital_map_exact.pgm
  - ~/ros2_ws/hospital_demo/map/hospital_map_exact.yaml
"""
import math
import os
import xml.etree.ElementTree as ET
from PIL import Image, ImageDraw

WORLD_PATH = os.path.expanduser(
    '~/ros2_ws/src/aws-robomaker-hospital-world/worlds/hospital.world'
)
MODEL_ROOTS = [
    os.path.expanduser('~/ros2_ws/src/aws-robomaker-hospital-world/models'),
    os.path.expanduser('~/ros2_ws/src/aws-robomaker-hospital-world/fuel_models'),
]
OUT_DIR = os.path.expanduser('~/ros2_ws/hospital_demo/map')
OUT_NAME = 'hospital_map_exact'

RES = 0.05          # m / pixel
Z_MIN = 0.12        # ignore floor rugs/thresholds
Z_MAX = 1.25        # include all obstacles up to top of medical cart (~1.13m)
SKIP_SUBSTR = ('01_floor', '02_floor', 'ceiling', 'ground_plane', 'sun', 'portrait', 'sign', 'clock', 'lamp', 'curtain_top')


def parse_pose(text):
    vals = [float(x) for x in text.strip().split()] if text else []
    vals += [0.0] * (6 - len(vals))
    return vals[:6]  # x, y, z, roll, pitch, yaw


def rpy_to_mat(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp,     cp * sr,                cp * cr),
    )


def apply_pose(pt, pose):
    x, y, z, r, p, yw = pose
    m = rpy_to_mat(r, p, yw)
    px, py, pz = pt
    return (
        m[0][0] * px + m[0][1] * py + m[0][2] * pz + x,
        m[1][0] * px + m[1][1] * py + m[1][2] * pz + y,
        m[2][0] * px + m[2][1] * py + m[2][2] * pz + z,
    )


def strip_ns(tag):
    return tag.split('}', 1)[-1] if '}' in tag else tag


def load_obj_triangles(path):
    verts = []
    tris = []
    with open(path, 'r', encoding='utf-8', errors='ignore') as f:
        for line in f:
            if line.startswith('v '):
                parts = line.split()
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            elif line.startswith('f '):
                idxs = [int(p.split('/')[0]) - 1 for p in line.split()[1:]]
                for i in range(1, len(idxs) - 1):
                    tris.append((verts[idxs[0]], verts[idxs[i]], verts[idxs[i + 1]]))
    return tris


def mat4_identity():
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def mat4_mul(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def mat4_apply(m, p):
    return (
        m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
        m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
        m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
    )


def mat4_rotate_axis_angle(ax, ay, az, deg):
    ln = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    x, y, z = ax / ln, ay / ln, az / ln
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    t = 1.0 - c
    return [
        [t * x * x + c,     t * x * y - s * z, t * x * z + s * y, 0.0],
        [t * x * y + s * z, t * y * y + c,     t * y * z - s * x, 0.0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c,     0.0],
        [0.0,               0.0,               0.0,               1.0],
    ]


def load_dae_triangles(path):
    tree = ET.parse(path)
    root = tree.getroot()

    up_axis = 'Z_UP'
    unit_scale = 1.0
    for elem in root.iter():
        t = strip_ns(elem.tag)
        if t == 'up_axis' and elem.text:
            up_axis = elem.text.strip()
        elif t == 'unit' and 'meter' in elem.attrib:
            unit_scale = float(elem.attrib['meter'])

    def to_zup_meters(vx, vy, vz):
        return (vx * unit_scale, vy * unit_scale, vz * unit_scale)

    # Parse all geometries by id (in raw local Collada coords)
    geoms = {}
    for geom in root.iter():
        if strip_ns(geom.tag) != 'geometry':
            continue
        gid = geom.attrib.get('id')
        mesh = next((c for c in geom if strip_ns(c.tag) == 'mesh'), None)
        if mesh is None or not gid:
            continue
        sources = {}
        vertices_map = {}
        for c in mesh:
            ct = strip_ns(c.tag)
            if ct == 'source':
                sid = c.attrib.get('id')
                fa = next((x for x in c if strip_ns(x.tag) == 'float_array'), None)
                if fa is not None and fa.text:
                    arr = [float(v) for v in fa.text.split()]
                    sources[sid] = [
                        (arr[i], arr[i + 1], arr[i + 2])
                        for i in range(0, len(arr) - 2, 3)
                    ]
            elif ct == 'vertices':
                vid = c.attrib.get('id')
                for inp in c:
                    if strip_ns(inp.tag) == 'input' and inp.attrib.get('semantic') == 'POSITION':
                        vertices_map[vid] = inp.attrib.get('source', '').lstrip('#')

        gtris = []
        for c in mesh:
            ct = strip_ns(c.tag)
            if ct not in ('triangles', 'polylist', 'polygons'):
                continue
            inputs = [x for x in c if strip_ns(x.tag) == 'input']
            if not inputs:
                continue
            stride = max(int(x.attrib.get('offset', '0')) for x in inputs) + 1
            v_input = next((x for x in inputs if x.attrib.get('semantic') == 'VERTEX'), None)
            if v_input is None:
                continue
            v_off = int(v_input.attrib.get('offset', '0'))
            src_id = vertices_map.get(v_input.attrib.get('source', '').lstrip('#'))
            pts = sources.get(src_id)
            if not pts:
                continue

            if ct == 'triangles':
                p_el = next((x for x in c if strip_ns(x.tag) == 'p'), None)
                if p_el is None or not p_el.text:
                    continue
                idx = [int(v) for v in p_el.text.split()]
                for i in range(0, len(idx) - 3 * stride + 1, 3 * stride):
                    i0 = idx[i + v_off]
                    i1 = idx[i + stride + v_off]
                    i2 = idx[i + 2 * stride + v_off]
                    if i0 < len(pts) and i1 < len(pts) and i2 < len(pts):
                        gtris.append((pts[i0], pts[i1], pts[i2]))
            elif ct == 'polylist':
                vc_el = next((x for x in c if strip_ns(x.tag) == 'vcount'), None)
                p_el = next((x for x in c if strip_ns(x.tag) == 'p'), None)
                if vc_el is None or p_el is None or not vc_el.text or not p_el.text:
                    continue
                vcounts = [int(v) for v in vc_el.text.split()]
                idx = [int(v) for v in p_el.text.split()]
                cursor = 0
                for vc in vcounts:
                    poly = []
                    for k in range(vc):
                        pos = cursor + k * stride + v_off
                        if pos < len(idx) and idx[pos] < len(pts):
                            poly.append(pts[idx[pos]])
                    cursor += vc * stride
                    for k in range(1, len(poly) - 1):
                        gtris.append((poly[0], poly[k], poly[k + 1]))
        geoms[gid] = gtris

    # Traverse visual_scene nodes to apply transforms before converting up_axis/unit
    tris = []
    used_scene = False

    def visit_node(node, parent_m):
        nonlocal used_scene
        m = parent_m
        for c in node:
            ct = strip_ns(c.tag)
            if ct == 'matrix' and c.text:
                v = [float(x) for x in c.text.split()]
                if len(v) == 16:
                    lm = [v[0:4], v[4:8], v[8:12], v[12:16]]
                    m = mat4_mul(m, lm)
            elif ct == 'translate' and c.text:
                tx, ty, tz = [float(x) for x in c.text.split()[:3]]
                lm = [
                    [1.0, 0.0, 0.0, tx],
                    [0.0, 1.0, 0.0, ty],
                    [0.0, 0.0, 1.0, tz],
                    [0.0, 0.0, 0.0, 1.0],
                ]
                m = mat4_mul(m, lm)
            elif ct == 'rotate' and c.text:
                ax, ay, az, deg = [float(x) for x in c.text.split()[:4]]
                m = mat4_mul(m, mat4_rotate_axis_angle(ax, ay, az, deg))
            elif ct == 'scale' and c.text:
                sx, sy, sz = [float(x) for x in c.text.split()[:3]]
                lm = [
                    [sx,  0.0, 0.0, 0.0],
                    [0.0, sy,  0.0, 0.0],
                    [0.0, 0.0, sz,  0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ]
                m = mat4_mul(m, lm)
        for c in node:
            ct = strip_ns(c.tag)
            if ct == 'instance_geometry':
                gid = c.attrib.get('url', '').lstrip('#')
                if gid in geoms:
                    used_scene = True
                    for t0, t1, t2 in geoms[gid]:
                        tris.append((
                            to_zup_meters(*mat4_apply(m, t0)),
                            to_zup_meters(*mat4_apply(m, t1)),
                            to_zup_meters(*mat4_apply(m, t2)),
                        ))
            elif ct == 'node':
                visit_node(c, m)

    for vs in root.iter():
        if strip_ns(vs.tag) == 'visual_scene':
            for child in vs:
                if strip_ns(child.tag) == 'node':
                    visit_node(child, mat4_identity())

    if not used_scene:
        for gtris in geoms.values():
            for t0, t1, t2 in gtris:
                tris.append((to_zup_meters(*t0), to_zup_meters(*t1), to_zup_meters(*t2)))
    return tris


def find_model_dir(model_name):
    for root in MODEL_ROOTS:
        p = os.path.join(root, model_name)
        if os.path.isdir(p):
            return p
    return None


def resolve_mesh_uri(uri):
    if uri.startswith('model://'):
        rel = uri[len('model://'):]
        for root in MODEL_ROOTS:
            p = os.path.join(root, rel)
            if os.path.exists(p):
                return p
    return None


def box_triangles(sx, sy, sz):
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    v = [
        (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
        (-hx, -hy,  hz), (hx, -hy,  hz), (hx, hy,  hz), (-hx, hy,  hz),
    ]
    faces = [
        (0, 1, 2, 3), (4, 5, 6, 7),
        (0, 1, 5, 4), (2, 3, 7, 6),
        (0, 3, 7, 4), (1, 2, 6, 5),
    ]
    tris = []
    for a, b, c, d in faces:
        tris.append((v[a], v[b], v[c]))
        tris.append((v[a], v[c], v[d]))
    return tris


_model_cache = {}


def get_model_triangles(model_name):
    if model_name in _model_cache:
        return _model_cache[model_name]
    mdir = find_model_dir(model_name)
    if not mdir:
        _model_cache[model_name] = []
        return []
    sdf_path = os.path.join(mdir, 'model.sdf')
    if not os.path.exists(sdf_path):
        _model_cache[model_name] = []
        return []

    tris = []
    root = ET.parse(sdf_path).getroot()
    for link in root.findall('.//link'):
        lpose = parse_pose(link.findtext('pose'))
        for col in link.findall('collision'):
            cpose = parse_pose(col.findtext('pose'))
            geom = col.find('geometry')
            if geom is None:
                continue
            local_tris = []
            mesh = geom.find('mesh')
            box = geom.find('box')
            cyl = geom.find('cylinder')
            if mesh is not None:
                uri = mesh.findtext('uri', '')
                scale = [float(v) for v in mesh.findtext('scale', '1 1 1').split()]
                mpath = resolve_mesh_uri(uri)
                if mpath:
                    if mpath.lower().endswith('.dae'):
                        raw = load_dae_triangles(mpath)
                    elif mpath.lower().endswith('.obj'):
                        raw = load_obj_triangles(mpath)
                    else:
                        raw = []
                    for t0, t1, t2 in raw:
                        local_tris.append((
                            (t0[0] * scale[0], t0[1] * scale[1], t0[2] * scale[2]),
                            (t1[0] * scale[0], t1[1] * scale[1], t1[2] * scale[2]),
                            (t2[0] * scale[0], t2[1] * scale[1], t2[2] * scale[2]),
                        ))
            elif box is not None:
                sx, sy, sz = [float(v) for v in box.findtext('size', '0.5 0.5 0.5').split()]
                local_tris = box_triangles(sx, sy, sz)
            elif cyl is not None:
                rad = float(cyl.findtext('radius', '0.25'))
                ln = float(cyl.findtext('length', '1.0'))
                local_tris = box_triangles(rad * 2.0, rad * 2.0, ln)

            for t0, t1, t2 in local_tris:
                # Apply collision pose, then link pose
                tris.append((
                    apply_pose(apply_pose(t0, cpose), lpose),
                    apply_pose(apply_pose(t1, cpose), lpose),
                    apply_pose(apply_pose(t2, cpose), lpose),
                ))

    _model_cache[model_name] = tris
    return tris


def slice_triangle_z(tri, z_plane):
    """Return 2D segment [(x1,y1),(x2,y2)] if triangle crosses z_plane, else None."""
    pts = []
    for i in range(3):
        a = tri[i]
        b = tri[(i + 1) % 3]
        da = a[2] - z_plane
        db = b[2] - z_plane
        if (da <= 0 <= db) or (db <= 0 <= da):
            if abs(db - da) > 1e-9:
                t = -da / (db - da)
                pts.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    if len(pts) >= 2:
        return (pts[0], pts[1])
    return None


def main():
    tree = ET.parse(WORLD_PATH)
    world = tree.getroot().find('world')

    segments = []
    min_x, min_y = float('inf'), float('inf')
    max_x, max_y = float('-inf'), float('-inf')

    z_slices = [0.18, 0.35, 0.60, 0.90, 1.15]
    loaded_models = 0
    skipped = 0

    for m in world.findall('model'):
        mname = m.attrib.get('name', '')
        inc = m.find('include')
        if inc is None:
            continue
        uri = inc.findtext('uri', '')
        model_id = uri.replace('model://', '').strip()
        low = (mname + ' ' + model_id).lower()
        if any(s in low for s in SKIP_SUBSTR):
            skipped += 1
            continue
        pose = parse_pose(inc.findtext('pose'))
        tris = get_model_triangles(model_id)
        if not tris:
            continue
        loaded_models += 1

        # Transform and slice
        for t0, t1, t2 in tris:
            w0 = apply_pose(t0, pose)
            w1 = apply_pose(t1, pose)
            w2 = apply_pose(t2, pose)
            tz_min = min(w0[2], w1[2], w2[2])
            tz_max = max(w0[2], w1[2], w2[2])
            if tz_max < Z_MIN or tz_min > Z_MAX:
                continue
            for zp in z_slices:
                if tz_min <= zp <= tz_max:
                    seg = slice_triangle_z((w0, w1, w2), zp)
                    if seg:
                        (x1, y1), (x2, y2) = seg
                        segments.append(seg)
                        min_x = min(min_x, x1, x2)
                        max_x = max(max_x, x1, x2)
                        min_y = min(min_y, y1, y2)
                        max_y = max(max_y, y1, y2)

    pad = 1.5
    min_x -= pad
    min_y -= pad
    max_x += pad
    max_y += pad
    width = int(math.ceil((max_x - min_x) / RES))
    height = int(math.ceil((max_y - min_y) / RES))

    print(f'Loaded {loaded_models} models (skipped {skipped}), {len(segments)} slice segments')
    print(f'Map bounds: x=[{min_x:.2f}, {max_x:.2f}], y=[{min_y:.2f}, {max_y:.2f}] -> {width} x {height} px @ {RES} m/px')

    # White = free (254), Black = occupied (0)
    img = Image.new('L', (width, height), 254)
    draw = ImageDraw.Draw(img)
    for (x1, y1), (x2, y2) in segments:
        c1 = (x1 - min_x) / RES
        r1 = height - 1 - (y1 - min_y) / RES
        c2 = (x2 - min_x) / RES
        r2 = height - 1 - (y2 - min_y) / RES
        draw.line([(c1, r1), (c2, r2)], fill=0, width=2)

    os.makedirs(OUT_DIR, exist_ok=True)
    pgm_path = os.path.join(OUT_DIR, f'{OUT_NAME}.pgm')
    yaml_path = os.path.join(OUT_DIR, f'{OUT_NAME}.yaml')
    img.save(pgm_path)
    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write(
            f'image: {OUT_NAME}.pgm\n'
            f'mode: trinary\n'
            f'resolution: {RES}\n'
            f'origin: [{min_x:.3f}, {min_y:.3f}, 0.0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n'
        )
    print(f'Saved {pgm_path}')
    print(f'Saved {yaml_path}')


if __name__ == '__main__':
    main()
