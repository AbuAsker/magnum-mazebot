"""Minimal ISO-10303-21 (STEP) reader: entity parser, assembly/placement resolver,
unit handling, and a B-rep tessellator for analytic + B-spline faces.
No CAD kernel is used; this is written from the STEP spec for inspection/rendering."""
import re, math
import numpy as np

ENT_RE = re.compile(r"#(\d+)\s*=\s*", re.S)


class Ref(int):
    pass


class Enum(str):
    pass


def _tokenize_args(s, i):
    """parse a parenthesised list starting at s[i]=='(' ; returns (list, new_i)"""
    assert s[i] == '('
    i += 1
    out = []
    n = len(s)
    while i < n:
        c = s[i]
        if c in ' \t\r\n,':
            i += 1
            continue
        if c == ')':
            return out, i + 1
        if c == '(':
            sub, i = _tokenize_args(s, i)
            out.append(sub)
            continue
        if c == "'":
            j = i + 1
            buf = []
            while True:
                k = s.index("'", j)
                if k + 1 < n and s[k + 1] == "'":
                    buf.append(s[j:k + 1]); j = k + 2; continue
                buf.append(s[j:k]); i = k + 1; break
            out.append(''.join(buf))
            continue
        if c == '#':
            j = i + 1
            while j < n and s[j].isdigit():
                j += 1
            out.append(Ref(int(s[i + 1:j])))
            i = j
            continue
        if c == '.':
            # enum or number like .5
            if i + 1 < n and (s[i + 1].isalpha() or s[i + 1] == '_'):
                j = s.index('.', i + 1)
                out.append(Enum(s[i + 1:j]))
                i = j + 1
                continue
        if c == '$' or c == '*':
            out.append(None)
            i += 1
            continue
        if c.isalpha() or c == '_':
            # typed parameter e.g. LENGTH_MEASURE(1.0) or keyword
            j = i
            while j < n and (s[j].isalnum() or s[j] == '_'):
                j += 1
            name = s[i:j]
            while j < n and s[j] in ' \t\r\n':
                j += 1
            if j < n and s[j] == '(':
                sub, j = _tokenize_args(s, j)
                out.append((name, sub))
            else:
                out.append(name)
            i = j
            continue
        # number
        j = i
        while j < n and s[j] not in ',)':
            j += 1
        tok = s[i:j].strip()
        try:
            out.append(float(tok))
        except ValueError:
            out.append(tok)
        i = j
    raise ValueError('unterminated')


def parse_entity_body(body):
    body = body.strip()
    if body.startswith('('):
        # complex entity: (A(..) B(..) ...)
        parts = {}
        i = 1
        n = len(body)
        while i < n:
            while i < n and body[i] in ' \t\r\n':
                i += 1
            if i >= n or body[i] == ')':
                break
            j = i
            while body[j].isalnum() or body[j] == '_':
                j += 1
            name = body[i:j]
            while body[j] in ' \t\r\n':
                j += 1
            args, j = _tokenize_args(body, j)
            parts[name] = args
            i = j
        return '__COMPLEX__', parts
    m = re.match(r"([A-Za-z0-9_]+)\s*", body)
    name = m.group(1)
    args, _ = _tokenize_args(body, m.end())
    return name, args


class StepFile:
    def __init__(self, path):
        self.path = path
        raw = open(path, 'r', encoding='latin-1').read()
        self.header = raw[:raw.find('DATA;')]
        data = raw[raw.find('DATA;') + 5: raw.rfind('ENDSEC')]
        # split into statements on ';' that end an entity (strings rarely contain ';')
        self.ents = {}
        self.raw = {}
        for stmt in self._statements(data):
            m = ENT_RE.match(stmt)
            if not m:
                continue
            eid = int(m.group(1))
            body = stmt[m.end():]
            self.raw[eid] = body
        self._cache = {}
        self.by_type = {}
        for eid, body in self.raw.items():
            b = body.lstrip()
            if b.startswith('('):
                t = '__COMPLEX__'
            else:
                t = re.match(r"[A-Za-z0-9_]+", b).group(0)
            self.by_type.setdefault(t, []).append(eid)

    @staticmethod
    def _statements(data):
        buf = []
        inq = False
        start = 0
        for idx, ch in enumerate(data):
            if ch == "'":
                inq = not inq
            elif ch == ';' and not inq:
                yield data[start:idx].strip()
                start = idx + 1

    def get(self, eid):
        eid = int(eid)
        e = self._cache.get(eid)
        if e is None:
            e = parse_entity_body(self.raw[eid])
            self._cache[eid] = e
        return e

    def typ(self, eid):
        return self.get(eid)[0]

    def complex_part(self, eid, name):
        t, a = self.get(eid)
        if t == '__COMPLEX__':
            return a.get(name)
        return a if t == name else None

    def ids(self, t):
        return self.by_type.get(t, [])

    # ---------- geometry primitives ----------
    def point(self, eid):
        t, a = self.get(eid)
        return np.array(a[1], float)

    def direction(self, eid):
        t, a = self.get(eid)
        v = np.array(a[1], float)
        return v / np.linalg.norm(v)

    def placement(self, eid):
        """AXIS2_PLACEMENT_3D -> 4x4 matrix (local->parent), in file units"""
        t, a = self.get(eid)
        o = self.point(a[1])
        z = self.direction(a[2]) if a[2] is not None else np.array([0, 0, 1.])
        if len(a) > 3 and a[3] is not None:
            x = self.direction(a[3])
        else:
            x = np.array([1., 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1., 0])
        x = x - z * np.dot(x, z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        M = np.eye(4)
        M[:3, 0] = x; M[:3, 1] = y; M[:3, 2] = z; M[:3, 3] = o
        return M

    # ---------- units ----------
    def context_scale(self, ctx_id):
        """returns multiplier converting file length units -> mm"""
        t, a = self.get(ctx_id)
        units = None
        if t == '__COMPLEX__':
            g = a.get('GLOBAL_UNIT_ASSIGNED_CONTEXT')
            if g:
                units = g[0]
        if not units:
            return 1.0
        for u in units:
            ut, ua = self.get(u)
            if ut == '__COMPLEX__' and 'LENGTH_UNIT' in ua:
                si = ua.get('SI_UNIT')
                if si is not None:
                    pref = si[0]
                    return {None: 1000.0, 'MILLI': 1.0, 'CENTI': 10.0, 'MICRO': 1e-3}[pref if pref is None else str(pref)]
                cbu = ua.get('CONVERSION_BASED_UNIT')
                if cbu is not None:
                    name = cbu[0].lower()
                    if 'inch' in name:
                        return 25.4
                    # generic: measure_with_unit
                    mwu = self.get(cbu[1])[1]
                    val = mwu[0][1][0] if isinstance(mwu[0], tuple) else mwu[0]
                    base = self._unit_scale(mwu[1])
                    return float(val) * base
        return 1.0

    def _unit_scale(self, u):
        ut, ua = self.get(u)
        if ut == '__COMPLEX__':
            si = ua.get('SI_UNIT')
            if si is not None:
                return {None: 1000.0, 'MILLI': 1.0, 'CENTI': 10.0}[si[0] if si[0] is None else str(si[0])]
        return 1.0

    # ---------- product/assembly structure ----------
    def build_structure(self):
        prod_name = {}
        pd_to_prod = {}
        for pid in self.ids('PRODUCT'):
            prod_name[pid] = self.get(pid)[1][0]
        for fid in self.ids('PRODUCT_DEFINITION_FORMATION') + self.ids('PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE'):
            pass
        pdf_prod = {}
        for t in ('PRODUCT_DEFINITION_FORMATION', 'PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE'):
            for fid in self.ids(t):
                pdf_prod[fid] = self.get(fid)[1][2]
        for pdid in self.ids('PRODUCT_DEFINITION'):
            a = self.get(pdid)[1]
            pd_to_prod[pdid] = pdf_prod.get(a[2])
        pds_to_def = {}
        for t in ('PRODUCT_DEFINITION_SHAPE',):
            for sid in self.ids(t):
                pds_to_def[sid] = self.get(sid)[1][2]
        # rep of each product definition
        pd_rep = {}
        for sdr in self.ids('SHAPE_DEFINITION_REPRESENTATION'):
            a = self.get(sdr)[1]
            d = pds_to_def.get(a[0])
            if d is not None and self.typ(d) == 'PRODUCT_DEFINITION':
                pd_rep[d] = a[1]
        # rep graph: rep -> [(child_rep, T_child_to_parent(file units of parent), via)]
        children = {}
        # identity relationships (SR -> ABSR)
        for t in ('SHAPE_REPRESENTATION_RELATIONSHIP',):
            for rid in self.ids(t):
                a = self.get(rid)[1]
                r1, r2 = a[2], a[3]
                # one is the product SR, other the geometry rep; geometry rep becomes child
                children.setdefault(r1, []).append((r2, None, 'srr'))
                children.setdefault(r2, []).append((r1, None, 'srr'))
        # transformed relationships, via NAUO
        nauo_info = []
        cdsr = {}
        for cid in self.ids('CONTEXT_DEPENDENT_SHAPE_REPRESENTATION'):
            a = self.get(cid)[1]
            rr, pds = a[0], a[1]
            nauo = pds_to_def.get(pds)
            cdsr[nauo] = rr
        for nid in self.ids('NEXT_ASSEMBLY_USAGE_OCCURRENCE'):
            a = self.get(nid)[1]
            parent_pd, child_pd = a[3], a[4]
            rr = cdsr.get(nid)
            T = None
            if rr is not None:
                rrt = self.complex_part(rr, 'REPRESENTATION_RELATIONSHIP')
                rwt = self.complex_part(rr, 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION')
                idt = rwt[0]
                ia = self.get(idt)[1]
                rep1, rep2 = rrt[2], rrt[3]
                p_from = self.placement(ia[2]); p_to = self.placement(ia[3])
                child_rep = pd_rep.get(child_pd)
                # T maps child coords into parent coords
                if rep1 == child_rep:
                    T = p_to @ np.linalg.inv(p_from)
                else:
                    T = p_from @ np.linalg.inv(p_to)
            nauo_info.append(dict(nauo=nid, name=a[1], parent=parent_pd, child=child_pd, T=T))
        self.prod_name = prod_name
        self.pd_to_prod = pd_to_prod
        self.pd_rep = pd_rep
        self.srr_children = children
        self.nauo = nauo_info
        return self

    def rep_scale(self, rep):
        a = self.get(rep)[1]
        return self.context_scale(a[2])

    def rep_solids(self, rep, seen=None):
        """geometry items reachable from a rep via identity SRR, MAPPED_ITEM handled with transform"""
        seen = seen or set()
        if rep in seen:
            return []
        seen.add(rep)
        out = []
        t, a = self.get(rep)
        if t == '__COMPLEX__':
            # complex representation (rare)
            for k, v in a.items():
                if k.endswith('REPRESENTATION') and v:
                    a = v; break
        items = a[1]
        for it in items:
            it_t = self.typ(it)
            if it_t in ('MANIFOLD_SOLID_BREP', 'BREP_WITH_VOIDS', 'SHELL_BASED_SURFACE_MODEL', 'FACETED_BREP'):
                out.append((it, np.eye(4)))
            elif it_t == 'MAPPED_ITEM':
                ia = self.get(it)[1]
                rm = self.get(ia[1])[1]  # REPRESENTATION_MAP(origin, rep)
                origin = self.placement(rm[0])
                target = self.placement(ia[2]) if self.typ(ia[2]) == 'AXIS2_PLACEMENT_3D' else np.eye(4)
                T = target @ np.linalg.inv(origin)
                for s, T2 in self.rep_solids(rm[1], seen):
                    out.append((s, T @ T2))
        for (c, T, via) in self.srr_children.get(rep, []):
            if via == 'srr':
                ct = self.typ(c)
                for s, T2 in self.rep_solids(c, seen):
                    out.append((s, T2))
        return out

    def flatten(self):
        """returns list of dict(path, product, solid_id, T_mm (4x4 world mm), scale)"""
        self.build_structure()
        child_pds = {n['child'] for n in self.nauo}
        roots = [pd for pd in self.pd_to_prod if pd not in child_pds]
        out = []

        def rec(pd, T_world, path):
            rep = self.pd_rep.get(pd)
            name = self.prod_name.get(self.pd_to_prod.get(pd), '?')
            path = path + [name]
            if rep is not None:
                sc = self.rep_scale(rep)
                S = np.diag([sc, sc, sc, 1.0])
                for s, Tl in self.rep_solids(rep):
                    out.append(dict(path='/'.join(path), product=name, solid=s,
                                    T=T_world @ S @ Tl, scale=sc))
            for n in self.nauo:
                if n['parent'] == pd:
                    T = n['T'] if n['T'] is not None else np.eye(4)
                    sc_parent = self.rep_scale(rep) if rep is not None else 1.0
                    # translation of T is in parent units; convert
                    Tm = T.copy(); Tm[:3, 3] *= sc_parent
                    rep_c = self.pd_rep.get(n['child'])
                    sc_c = self.rep_scale(rep_c) if rep_c else 1.0
                    # child geometry is scaled inside rec (S); remove scale mismatch
                    rec(n['child'], T_world @ Tm, path)
        for r in roots:
            rec(r, np.eye(4), [])
        return out

    # ---------- topology walk ----------
    def solid_faces(self, sid):
        t, a = self.get(sid)
        shells = []
        if t in ('MANIFOLD_SOLID_BREP', 'FACETED_BREP'):
            shells = [a[1]]
        elif t == 'BREP_WITH_VOIDS':
            shells = [a[1]] + list(a[2])
        elif t == 'SHELL_BASED_SURFACE_MODEL':
            shells = list(a[1])
        faces = []
        for sh in shells:
            faces.extend(self.get(sh)[1][1])
        return faces
