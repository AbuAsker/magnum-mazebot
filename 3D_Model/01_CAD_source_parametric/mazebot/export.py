"""Exporters: binary STL (print orientation), 3MF print plates, GLB (coloured assembly), STEP AP242 assemblies."""
import os, sys, re, json, struct, zipfile, datetime
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import numpy as np
from steplib import StepFile

SRC_DIR = os.environ.get('MAZEBOT_INPUTS', '/home/claude/inputs/3D design')


# ------------------------------------------------------------------------------------------- STL
def write_stl(path, V, F, name='part'):
    V = np.asarray(V, np.float64); F = np.asarray(F, np.int64)
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    n = np.cross(b - a, c - a); n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20)
    rec = np.zeros(len(F), dtype=[('n', '<f4', 3), ('a', '<f4', 3), ('b', '<f4', 3), ('c', '<f4', 3), ('attr', '<u2')])
    rec['n'], rec['a'], rec['b'], rec['c'] = n, a, b, c
    hdr = f'MazeBot {name} | units=mm | binary STL'.encode()[:80].ljust(80, b' ')
    with open(path, 'wb') as fh:
        fh.write(hdr); fh.write(struct.pack('<I', len(F))); fh.write(rec.tobytes())


def read_stl(path):
    with open(path, 'rb') as fh:
        hdr = fh.read(80); n = struct.unpack('<I', fh.read(4))[0]
        rec = np.frombuffer(fh.read(n * 50), dtype=[('n', '<f4', 3), ('a', '<f4', 3), ('b', '<f4', 3), ('c', '<f4', 3), ('attr', '<u2')])
    P = np.stack([rec['a'], rec['b'], rec['c']], 1).reshape(-1, 3).astype(np.float64)
    key, inv = np.unique(P, axis=0, return_inverse=True)
    return key, inv.reshape(-1, 3), hdr


def print_pose(V, R, bed=(128.0, 128.0)):
    Vp = V @ np.asarray(R).T
    lo, hi = Vp.min(0), Vp.max(0)
    return Vp - np.array([(lo[0] + hi[0]) / 2 - bed[0], (lo[1] + hi[1]) / 2 - bed[1], lo[2]])


# ------------------------------------------------------------------------------------------- 3MF
def write_3mf(path, objects, title):
    """objects: list of (name, V(print coords, mm), F, rgb)"""
    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">',
           f'<metadata name="Title">{title}</metadata><metadata name="Designer">MazeBot body generator</metadata>',
           '<resources><basematerials id="1">']
    for (nm, V, F, col) in objects:
        out.append('<base name="%s" displaycolor="#%02X%02X%02XFF"/>' % (nm, *[int(255 * c) for c in col]))
    out.append('</basematerials>')
    for i, (nm, V, F, col) in enumerate(objects):
        out.append(f'<object id="{i + 2}" name="{nm}" type="model" pid="1" pindex="{i}"><mesh><vertices>')
        out.append(''.join('<vertex x="%.4f" y="%.4f" z="%.4f"/>' % tuple(v) for v in V))
        out.append('</vertices><triangles>')
        out.append(''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(t) for t in F))
        out.append('</triangles></mesh></object>')
    out.append('</resources><build>')
    for i in range(len(objects)):
        out.append(f'<item objectid="{i + 2}"/>')
    out.append('</build></model>')
    ct = ('<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
          '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
          '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', ct); z.writestr('_rels/.rels', rels); z.writestr('3D/3dmodel.model', '\n'.join(out))


def read_3mf(path):
    with zipfile.ZipFile(path) as z:
        x = z.read('3D/3dmodel.model').decode()
    objs = []
    for m in re.finditer(r'<object id="(\d+)" name="([^"]+)".*?<vertices>(.*?)</vertices><triangles>(.*?)</triangles>', x, re.S):
        V = np.array(re.findall(r'x="([-\d.]+)" y="([-\d.]+)" z="([-\d.]+)"', m.group(3)), float)
        F = np.array(re.findall(r'v1="(\d+)" v2="(\d+)" v3="(\d+)"', m.group(4)), int)
        objs.append((m.group(2), V, F))
    unit = re.search(r'unit="(\w+)"', x).group(1)
    return objs, unit


def pack_plate(items, size=256.0, margin=10.0, gap=8.0):
    """items: list of (name, Vp) with Vp already z>=0; simple shelf packing. returns list of (name, offset)"""
    usable = size - 2 * margin
    placed = []; x = y = 0.0; shelf_h = 0.0
    order = sorted(range(len(items)), key=lambda i: -np.ptp(items[i][1][:, 1]))
    for i in order:
        nm, Vp = items[i]
        w, h = np.ptp(Vp[:, 0]), np.ptp(Vp[:, 1])
        if x + w > usable + 1e-6:
            x = 0.0; y += shelf_h + gap; shelf_h = 0.0
        if y + h > usable + 1e-6:
            raise ValueError(f'plate overflow at {nm}')
        lo = Vp.min(0)
        placed.append((nm, np.array([margin + x - lo[0], margin + y - lo[1], -lo[2]])))
        x += w + gap; shelf_h = max(shelf_h, h)
    return placed


# ------------------------------------------------------------------------------------------- GLB
def write_glb(path, comps, title='MazeBot'):
    """comps: dicts with name, V (mm, robot Z-up), F, color or C(per-face), alpha(optional). Writes metres, Y-up."""
    bin_chunks = []; accessors = []; bufferViews = []; meshes = []; nodes = []; materials = []; matidx = {}
    offset = 0

    def add_view(arr, target):
        nonlocal offset
        data = arr.tobytes()
        pad = (-len(data)) % 4
        bufferViews.append(dict(buffer=0, byteOffset=offset, byteLength=len(data), target=target))
        bin_chunks.append(data + b'\0' * pad); offset += len(data) + pad
        return len(bufferViews) - 1

    def material(rgb, alpha=1.0, vcol=False):
        key = (tuple(np.round(rgb, 3)), round(alpha, 2), vcol)
        if key not in matidx:
            m = dict(name='mat%d' % len(materials), pbrMetallicRoughness=dict(baseColorFactor=[*map(float, rgb), float(alpha)],
                                                                             metallicFactor=0.1, roughnessFactor=0.55), doubleSided=True)
            if alpha < 1:
                m['alphaMode'] = 'BLEND'
            materials.append(m); matidx[key] = len(materials) - 1
        return matidx[key]
    for c in comps:
        V = np.asarray(c['V'], np.float64) / 1000.0; F = np.asarray(c['F'], np.int64)
        if 'Cv' in c:
            P = V.astype(np.float32); col = np.asarray(c['Cv'], np.float32); I = F.astype(np.uint32).ravel()
            bp = add_view(P, 34962); bc = add_view(col, 34962); bi = add_view(I, 34963)
            accessors += [dict(bufferView=bp, componentType=5126, count=len(P), type='VEC3', min=P.min(0).tolist(), max=P.max(0).tolist()),
                          dict(bufferView=bc, componentType=5126, count=len(col), type='VEC3'),
                          dict(bufferView=bi, componentType=5125, count=len(I), type='SCALAR')]
            prim = dict(attributes=dict(POSITION=len(accessors) - 3, COLOR_0=len(accessors) - 2), indices=len(accessors) - 1,
                        material=material((1, 1, 1)))
        elif 'C' in c:
            P = V[F].reshape(-1, 3).astype(np.float32)
            col = np.repeat(np.asarray(c['C'], np.float32), 3, axis=0)
            I = np.arange(len(P), dtype=np.uint32)
            bp = add_view(P, 34962); bc = add_view(col, 34962); bi = add_view(I, 34963)
            accessors += [dict(bufferView=bp, componentType=5126, count=len(P), type='VEC3', min=P.min(0).tolist(), max=P.max(0).tolist()),
                          dict(bufferView=bc, componentType=5126, count=len(col), type='VEC3'),
                          dict(bufferView=bi, componentType=5125, count=len(I), type='SCALAR')]
            prim = dict(attributes=dict(POSITION=len(accessors) - 3, COLOR_0=len(accessors) - 2), indices=len(accessors) - 1,
                        material=material((1, 1, 1)))
        else:
            P = V.astype(np.float32); I = F.astype(np.uint32).ravel()
            bp = add_view(P, 34962); bi = add_view(I, 34963)
            accessors += [dict(bufferView=bp, componentType=5126, count=len(P), type='VEC3', min=P.min(0).tolist(), max=P.max(0).tolist()),
                          dict(bufferView=bi, componentType=5125, count=len(I), type='SCALAR')]
            prim = dict(attributes=dict(POSITION=len(accessors) - 2), indices=len(accessors) - 1,
                        material=material(c['color'], c.get('alpha', 1.0)))
        meshes.append(dict(name=c['name'], primitives=[prim]))
        nodes.append(dict(name=c['name'], mesh=len(meshes) - 1))
    root = dict(name=title + ' (Z-up mm source; this file metres, Y-up)', rotation=[-0.70710678, 0, 0, 0.70710678],
                children=list(range(len(nodes))))
    nodes.append(root)
    gl = dict(asset=dict(version='2.0', generator='MazeBot body generator'), scene=0, scenes=[dict(nodes=[len(nodes) - 1])],
              nodes=nodes, meshes=meshes, materials=materials, accessors=accessors, bufferViews=bufferViews,
              buffers=[dict(byteLength=offset)])
    js = json.dumps(gl).encode(); js += b' ' * ((-len(js)) % 4)
    binb = b''.join(bin_chunks)
    with open(path, 'wb') as fh:
        fh.write(struct.pack('<III', 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(binb)))
        fh.write(struct.pack('<II', len(js), 0x4E4F534A)); fh.write(js)
        fh.write(struct.pack('<II', len(binb), 0x004E4942)); fh.write(binb)


def read_glb(path):
    with open(path, 'rb') as fh:
        magic, ver, length = struct.unpack('<III', fh.read(12))
        jl, jt = struct.unpack('<II', fh.read(8)); js = json.loads(fh.read(jl))
        bl, bt = struct.unpack('<II', fh.read(8)); binb = fh.read(bl)
    return js, binb


# ------------------------------------------------------------------------------------------- STEP AP242
def _f(v):
    s = repr(float(v))
    if 'e' in s or 'E' in s:
        m, e = s.lower().split('e'); s = (m if '.' in m else m + '.') + 'E' + e
    elif '.' not in s:
        s += '.'
    return s


class StepWriter:
    def __init__(self, name):
        self.L = []; self.n = 0; self.name = name
        self.app = self.add("APPLICATION_CONTEXT('managed model based 3d engineering')")
        self.add(f"APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2011,#{self.app})")
        self.pc = self.add(f"PRODUCT_CONTEXT('',#{self.app},'mechanical')")
        self.pdc = self.add(f"PRODUCT_DEFINITION_CONTEXT('part definition',#{self.app},'design')")
        self.ctx = {}
        self.styled = []
        self.copied = {}

    def add(self, body):
        self.n += 1; self.L.append(f'#{self.n}={body};'); return self.n

    def context(self, mm_per_unit):
        key = round(mm_per_unit, 9)
        if key in self.ctx:
            return self.ctx[key]
        if abs(mm_per_unit - 1.0) < 1e-12:
            lu = self.add('( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )')
        elif abs(mm_per_unit - 1000.0) < 1e-9:
            lu = self.add('( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) )')
        else:
            mm = self.add('( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )')
            mwu = self.add(f'LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({_f(mm_per_unit)}),#{mm})')
            de = self.add('DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)')
            lu = self.add(f"( CONVERSION_BASED_UNIT('SCALED_LENGTH_{mm_per_unit:.6f}MM',#{mwu}) LENGTH_UNIT() NAMED_UNIT(#{de}) )")
        au = self.add('( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )')
        su = self.add('( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )')
        unc = self.add(f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({_f(1e-3 / mm_per_unit)}),#{lu},'distance_accuracy_value','')")
        c = self.add(f"( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) "
                     f"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{lu},#{au},#{su})) REPRESENTATION_CONTEXT('ctx','3D') )")
        self.ctx[key] = c
        return c

    def axis(self, T=None):
        T = np.eye(4) if T is None else T
        o = self.add("CARTESIAN_POINT('',(%s,%s,%s))" % tuple(_f(v) for v in T[:3, 3]))
        z = self.add("DIRECTION('',(%s,%s,%s))" % tuple(_f(v) for v in T[:3, 2]))
        x = self.add("DIRECTION('',(%s,%s,%s))" % tuple(_f(v) for v in T[:3, 0]))
        return self.add(f"AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})")

    def product(self, name, ctx):
        nm = name.replace("'", '')
        p = self.add(f"PRODUCT('{nm}','{nm}','',(#{self.pc}))")
        self.add(f"PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#{p}))")
        pdf = self.add(f"PRODUCT_DEFINITION_FORMATION('','',#{p})")
        pd = self.add(f"PRODUCT_DEFINITION('design','',#{pdf},#{self.pdc})")
        pds = self.add(f"PRODUCT_DEFINITION_SHAPE('','',#{pd})")
        org = self.axis()
        sr = self.add(f"SHAPE_REPRESENTATION('{nm}',(#{org}),#{ctx})")
        self.add(f"SHAPE_DEFINITION_REPRESENTATION(#{pds},#{sr})")
        return dict(pd=pd, sr=sr, ctx=ctx, name=nm)

    def link(self, parent, child, T, inst_name):
        a1 = self.axis(); a2 = self.axis(T)
        idt = self.add(f"ITEM_DEFINED_TRANSFORMATION('','',#{a1},#{a2})")
        nauo = self.add(f"NEXT_ASSEMBLY_USAGE_OCCURRENCE('{inst_name}','{inst_name}','',#{parent['pd']},#{child['pd']},$)")
        pds = self.add(f"PRODUCT_DEFINITION_SHAPE('','',#{nauo})")
        rr = self.add(f"( REPRESENTATION_RELATIONSHIP('','',#{child['sr']},#{parent['sr']}) "
                      f"REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt}) SHAPE_REPRESENTATION_RELATIONSHIP() )")
        self.add(f"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{pds})")

    def style(self, item, rgb):
        col = self.add("COLOUR_RGB('',%s,%s,%s)" % tuple(_f(c) for c in rgb))
        fac = self.add(f"FILL_AREA_STYLE_COLOUR('',#{col})")
        fas = self.add(f"FILL_AREA_STYLE('',(#{fac}))")
        ssfa = self.add(f"SURFACE_STYLE_FILL_AREA(#{fas})")
        sss = self.add(f"SURFACE_SIDE_STYLE('',(#{ssfa}))")
        ssu = self.add(f"SURFACE_STYLE_USAGE(.BOTH.,#{sss})")
        psa = self.add(f"PRESENTATION_STYLE_ASSIGNMENT((#{ssu}))")
        self.styled.append(self.add(f"STYLED_ITEM('color',(#{psa}),#{item})"))

    def tessellated_leaf(self, name, V, F, rgb):
        ctx = self.context(1.0)
        pr = self.product(name, ctx)
        coords = ','.join('(%s,%s,%s)' % (_f(round(v[0], 4)), _f(round(v[1], 4)), _f(round(v[2], 4))) for v in V)
        cl = self.add(f"COORDINATES_LIST('',{len(V)},({coords}))")
        tris = ','.join('(%d,%d,%d)' % (t[0] + 1, t[1] + 1, t[2] + 1) for t in F)
        tf = self.add(f"TRIANGULATED_FACE('',#{cl},{len(V)},(),$,(),({tris}))")
        ts = self.add(f"TESSELLATED_SOLID('{pr['name']}',(#{tf}),$)")
        tsr = self.add(f"TESSELLATED_SHAPE_REPRESENTATION('',(#{ts}),#{ctx})")
        self.add(f"SHAPE_REPRESENTATION_RELATIONSHIP('','',#{pr['sr']},#{tsr})")
        self.style(ts, rgb)
        return pr

    def brep_leaf(self, src_file, solid_id, mm_per_unit, name, rgb):
        key = (src_file, solid_id, round(mm_per_unit, 6))
        if key in self.copied:
            return self.copied[key]
        sf = _SF.get(src_file)
        if sf is None:
            sf = _SF[src_file] = StepFile(os.path.join(SRC_DIR, src_file))
        # collect referenced subgraph
        order, seen, stack = [], set(), [solid_id]
        while stack:
            e = stack.pop()
            if e in seen:
                continue
            seen.add(e); order.append(e)
            stack.extend(int(r) for r in re.findall(r'#(\d+)', sf.raw[e]))
        idmap = {}
        base = self.n
        for i, e in enumerate(order):
            idmap[e] = base + 1 + i
        for e in order:
            body = re.sub(r'#(\d+)', lambda m: f'#{idmap[int(m.group(1))]}', sf.raw[e].strip())
            self.n += 1; self.L.append(f'#{self.n}={body};')
        ctx = self.context(mm_per_unit)
        pr = self.product(name, ctx)
        org = self.axis()
        absr = self.add(f"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{idmap[solid_id]},#{org}),#{ctx})")
        self.add(f"SHAPE_REPRESENTATION_RELATIONSHIP('','',#{pr['sr']},#{absr})")
        self.style(idmap[solid_id], rgb)
        self.copied[key] = pr
        return pr

    def write(self, path, description):
        if self.styled:
            ctx = self.context(1.0)
            self.add(f"MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({','.join('#%d' % s for s in self.styled)}),#{ctx})")
        now = datetime.datetime(2026, 11, 14, 12, 0, 0).isoformat()
        with open(path, 'w') as fh:
            fh.write('ISO-10303-21;\nHEADER;\n')
            fh.write(f"FILE_DESCRIPTION(('{description}'),'2;1');\n")
            fh.write(f"FILE_NAME('{os.path.basename(path)}','{now}',('MazeBot body generator'),(''),'mazebot export.py','','');\n")
            fh.write("FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'));\nENDSEC;\nDATA;\n")
            fh.write('\n'.join(self.L)); fh.write('\nENDSEC;\nEND-ISO-10303-21;\n')


_SF = {}
