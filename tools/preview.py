#!/usr/bin/env python3
"""Draws a GLB file of rd4-to-gltf with Ray Dream's own shading model, to compare it with
Ray Dream's renders. Needs numpy and Pillow, and a C++ compiler on the first run.

    preview.py SCENE.glb OUT.png [--time SECONDS] [--camera NAME] [--size WxH] [--samples 3]
"""
import argparse, ctypes, hashlib, io, json, math, os, struct, subprocess, tempfile, urllib.parse
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))


class Texture(ctypes.Structure):
    _fields_ = [(n, ctypes.c_int32) for n in ('width', 'height', 'channels', 'wrapS', 'wrapT')] + [('data', ctypes.c_void_p)]


class Material(ctypes.Structure):
    _fields_ = [('colour', ctypes.c_float * 4), ('glow', ctypes.c_float * 3), ('roughness', ctypes.c_float),
                ('highlight', ctypes.c_float), ('reflection', ctypes.c_float), ('ambient', ctypes.c_float * 3),
                ('blend', ctypes.c_int32), ('twoSided', ctypes.c_int32), ('facing', ctypes.c_int32), ('base', Texture), ('rough', Texture), ('normal', Texture), ('emissive', Texture)]


class Light(ctypes.Structure):
    _fields_ = [('position', ctypes.c_float * 4), ('direction', ctypes.c_float * 3), ('colour', ctypes.c_float * 3),
                ('cosInner', ctypes.c_float), ('cosOuter', ctypes.c_float), ('view', ctypes.c_float * 12),
                ('shadow', ctypes.c_float), ('slack', ctypes.c_float), ('size', ctypes.c_int32),
                ('perspective', ctypes.c_int32), ('map', ctypes.c_void_p)]


class Lighting(ctypes.Structure):
    _fields_ = [('ambient', ctypes.c_float * 3), ('environment', ctypes.c_float * 3), ('count', ctypes.c_int32),
                ('orthographic', ctypes.c_int32), ('lights', Light * 16)]


def raster():
    source = os.path.join(HERE, 'preview_raster.cpp')
    tag = hashlib.sha1(open(source, 'rb').read()).hexdigest()[:12]
    path = os.path.join(tempfile.gettempdir(), 'rd4_preview_%d_%s.so' % (os.getuid(), tag))
    if not os.path.exists(path):
        part = path + '.%d' % os.getpid()
        subprocess.check_call(['c++', '-std=c++17', '-O2', '-shared', '-fPIC', source, '-o', part])
        os.replace(part, path)
    lib = ctypes.CDLL(path)
    lib.canvas.restype = ctypes.c_void_p
    return lib


LIB = None


def srgb(c):
    c = np.maximum(np.asarray(c, float), 0)
    return np.where(c <= 0.0031308, c * 12.92, 1.055 * c ** (1 / 2.4) - 0.055)


def linear(c):
    c = np.maximum(np.asarray(c, float), 0)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def quat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Gltf:
    def __init__(self, path):
        d = open(path, 'rb').read()
        self.directory = os.path.dirname(path)
        n = struct.unpack('<I', d[12:16])[0]
        self.json = json.loads(d[20:20 + n])
        self.bin = d[28 + n:]
        self.nodes = self.json['nodes']
        self.cache = {}
        self.pictures = {}
        self.parents = {c: i for i, n in enumerate(self.nodes) for c in n.get('children', [])}

    def accessor(self, i):
        if i not in self.cache:
            a = self.json['accessors'][i]
            v = self.json['bufferViews'][a['bufferView']]
            kind = {5126: '<f4', 5125: '<u4', 5123: '<u2', 5122: '<i2', 5120: 'i1'}[a['componentType']]
            n = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}[a['type']]
            step = v.get('byteStride', n * np.dtype(kind).itemsize) // np.dtype(kind).itemsize
            self.cache[i] = np.frombuffer(self.bin, kind, a['count'] * step, v['byteOffset']).reshape(a['count'], step)[:, :n]
            if a.get('normalized'):
                self.cache[i] = np.ascontiguousarray(np.maximum(self.cache[i] / np.iinfo(kind).max, -1), np.float32)
        return self.cache[i]

    def picture(self, i):
        if i not in self.pictures:
            own = self.json['images'][i]
            if 'uri' in own:
                im = Image.open(os.path.join(self.directory, urllib.parse.unquote(own['uri'])))
            else:
                v = self.json['bufferViews'][own['bufferView']]
                im = Image.open(io.BytesIO(self.bin[v['byteOffset']:v['byteOffset'] + v['byteLength']]))
            if im.mode == 'P':
                im = im.convert('RGBA' if 'transparency' in im.info else 'RGB')
            self.pictures[i] = np.ascontiguousarray(np.asarray(im))
        return self.pictures[i]

    def poses(self, time):
        local = [dict(translation=np.array(n.get('translation', [0, 0, 0]), float), rotation=np.array(n.get('rotation', [0, 0, 0, 1]), float),
                      scale=np.array(n.get('scale', [1, 1, 1]), float), weights=None) for n in self.nodes]
        for a in self.json.get('animations', []):
            for c in a['channels']:
                s = a['samplers'][c['sampler']]
                t = self.accessor(s['input'])[:, 0]
                v = self.accessor(s['output']).astype(float)
                path = c['target']['path']
                if path == 'weights':
                    v = v.reshape(len(t), -1)
                i = int(np.clip(np.searchsorted(t, time, 'right') - 1, 0, len(t) - 1))
                f = 0 if i + 1 >= len(t) or time <= t[0] else (time - t[i]) / (t[i + 1] - t[i])
                p = v[i]
                if f > 0 and s.get('interpolation') != 'STEP':
                    q = v[i + 1]
                    if path == 'rotation':
                        q = -q if p @ q < 0 else q
                        angle = np.arccos(min(p @ q, 1))
                        if angle > 1e-6:
                            f, e = np.sin(f * angle) / np.sin(angle), np.sin((1 - f) * angle) / np.sin(angle)
                        else:
                            e = 1 - f
                        p = p * e + q * f
                    else:
                        p = p * (1 - f) + q * f
                if path == 'pointer':
                    where = c['target']['extensions']['KHR_animation_pointer']['pointer'].split('/')[1:]
                    o = self.json
                    for name in where[:-1]:
                        o = o[int(name) if isinstance(o, list) else name]
                    o[where[-1]] = p.tolist() if len(p) > 1 else float(p[0])
                    continue
                local[c['target']['node']][path] = p
        world = {}

        def matrix(i):
            if i not in world:
                m = np.eye(4)
                m[:3, :3] = quat(local[i]['rotation']) * local[i]['scale']
                m[:3, 3] = local[i]['translation']
                world[i] = matrix(self.parents[i]) @ m if i in self.parents else m
            return world[i]
        return [matrix(i) for i in range(len(self.nodes))], [l['weights'] for l in local]


def original(item):
    extras = item.get('extras', {})
    return extras.get('rayDream') or extras.get('studioMax') or {}


def at(extras, time):
    """The original values at a time, for those with keys."""
    keys = dict(extras.get('keys', {}))
    if not keys:
        return extras
    times = keys.pop('times')
    f = float(np.interp(time, times, range(len(times))))
    i = min(int(f), len(times) - 2)
    return {**extras, **{k: (np.array(v[i]) * (1 - f + i) + np.array(v[i + 1]) * (f - i)).tolist() for k, v in keys.items()}}


def material(g, m, keep, time):
    out = Material()
    pbr = m.get('pbrMetallicRoughness', {})
    colour = pbr.get('baseColorFactor', [1, 1, 1, 1])
    out.colour[:] = list(srgb(colour[:3])) + [colour[3]]
    out.glow[:] = list(srgb(m.get('emissiveFactor', [0, 0, 0])))
    out.roughness = pbr.get('roughnessFactor', 1)
    own = at(original(m), time)
    max_ = 'studioMax' in m.get('extras', {})
    out.highlight = (1 if max_ else 2) * own.get('highlight', 0)
    # 3D Studio MAX has a colour of its own for the ambient light; where the material has a
    # picture, that is darker as much as the colour is than the diffuse one.
    out.facing, out.ambient[:] = not max_, [1, 1, 1]
    if 'ambient' in own:
        a, d = np.array(own['ambient']), np.array(own['diffuse'])
        whole = a.sum() / d.sum() if d.sum() > 0 else 0
        out.ambient[:] = np.where(d > 0.01, a / np.maximum(d, 0.01), whole).tolist()
    out.reflection = own.get('reflection', 0)
    out.blend = m.get('alphaMode') == 'BLEND'
    out.twoSided = m.get('doubleSided', False)

    def texture(ref):
        t = Texture()
        if ref:
            tex = g.json['textures'][ref['index']]
            s = g.json['samplers'][tex['sampler']]
            p = g.picture(tex['source'])
            keep.append(p)
            t.height, t.width, t.channels = p.shape
            t.wrapS, t.wrapT, t.data = s['wrapS'], s['wrapT'], p.ctypes.data
        return t
    out.base, out.rough = texture(pbr.get('baseColorTexture')), texture(pbr.get('metallicRoughnessTexture'))
    out.normal, out.emissive = texture(m.get('normalTexture')), texture(m.get('emissiveTexture'))
    return out


def shadow_map(light, points, calls, keep, size=1500):
    """Fills in what the rasteriser needs to know which points a light reaches."""
    if light.shadow <= 0:
        return
    spot = light.position[3] != 0
    towards = np.array(light.position[:3])
    z = np.array(light.direction[:]) if spot and light.cosOuter > -1 else points.mean(0) - towards if spot else -towards
    z = z / np.linalg.norm(z)
    x = np.cross([0, 1, 0] if abs(z[1]) < 0.9 else [1, 0, 0], z)
    x /= np.linalg.norm(x)
    axes = np.stack([x, np.cross(z, x), z])
    p = (points - (towards if spot else 0)) @ axes.T
    if spot:
        front = p[p[:, 2] > 1e-3]
        if not len(front):
            return
        k = np.abs(front[:, :2] / front[:, 2:]).max()
        scale, move = 1 / max(min(k, 3), 1e-3), -axes @ towards
        light.slack = 4e-3 * float(np.median(front[:, 2])) / scale
    else:
        low, high = p.min(0), p.max(0)
        half = (high - low)[:2].max() / 2 * 1.01
        scale, move = size / 2 / half, -(low + high) / 2
        move[2] = 1 - low[2]
        light.slack = 3 * half / size * 2
    m = np.concatenate([axes, move[:, None]], 1)
    m[:2] *= scale
    light.view[:] = list(m.ravel())
    light.size, light.perspective = size, spot
    depth = np.full(size * size, 1e30, np.float32)
    for eye, index in calls:
        q = (eye @ m[:, :3].T + m[:, 3]).astype(np.float32)
        if spot:
            q[:, :2] *= size / 2 / np.maximum(q[:, 2:], 1e-6)
        q[:, :2] += size / 2
        q = np.ascontiguousarray(q)
        LIB.shadow(depth.ctypes.data_as(ctypes.c_void_p), size, int(spot), q.ctypes.data_as(ctypes.c_void_p),
                   index.ctypes.data_as(ctypes.c_void_p), index.size // 3)
    light.map = depth.ctypes.data
    keep.append(depth)


def render(g, size, time=0.0, camera=None, samples=3, lit=True, shadows=True, offset=(0, 0)):
    """An RGBA array (0..1, not premultiplied) of size (width, height), moved by offset pixels.
    Ray Dream's own pictures lie half a pixel to the right and down."""
    global LIB
    LIB = LIB or raster()
    world, weights = g.poses(time)
    cams = [i for i, n in enumerate(g.nodes) if 'camera' in n]
    def wanted(i):
        c = g.json['cameras'][g.nodes[i]['camera']]
        return c.get('name') == camera if camera else c.get('extras', {}).get('active', False)
    view = next((i for i in cams if wanted(i)), None)
    if view is None and not camera and cams:
        view = cams[0]
    if view is None:
        raise ValueError('no such camera: %s' % camera)
    cam = g.json['cameras'][g.nodes[view]['camera']]
    frame = world[view].copy()
    frame[:3, :3] /= np.linalg.norm(frame[:3, :3], axis=0)
    look = np.linalg.inv(frame)
    w, h = size[0] * samples, size[1] * samples
    ortho = cam['type'] == 'orthographic'
    half = cam['orthographic']['ymag'] if ortho else math.tan(cam['perspective']['yfov'] / 2)
    extras = at(original(g.json['scenes'][0]), time)
    lighting = Lighting()
    lighting.orthographic = ortho
    lighting.ambient[:] = extras.get('ambient', [0, 0, 0])
    lighting.environment[:] = extras.get('environment', [1, 1, 1])
    # --ambient-glow: these are part of the emission, and the lights are weaker by as much.
    baked = np.zeros(3)
    if 'ambientInMaterials' in extras:
        baked = np.array(extras.get('ambient', [0, 0, 0])) * extras['ambientInMaterials']
        lighting.ambient[:] = lighting.environment[:] = [0, 0, 0]
    lights = g.json.get('extensions', {}).get('KHR_lights_punctual', {}).get('lights', [])
    for i, n in enumerate(g.nodes):
        ref = n.get('extensions', {}).get('KHR_lights_punctual')
        if not ref or lighting.count >= 16 or not lit:
            continue
        l, m = lights[ref['light']], look @ world[i]
        out = lighting.lights[lighting.count]
        direction = -m[:3, 2] / np.linalg.norm(m[:3, 2])
        out.direction[:] = list(direction)
        out.cosOuter = out.cosInner = -2
        strength = l['intensity'] / math.pi
        if l['type'] == 'directional':
            out.position[:] = list(-direction) + [0]
        else:
            out.position[:] = list(m[:3, 3]) + [1]
            strength /= max(original(l).get('distance', 1) ** 2, 1e-9)
            if l['type'] == 'spot':
                out.cosInner, out.cosOuter = math.cos(l['spot']['innerConeAngle']), math.cos(l['spot']['outerConeAngle'])
        colour = np.array(l['color']) * strength
        # The converter makes them alike where the light falls at a cosine of 0.65.
        out.colour[:] = list((srgb(colour * 0.65 + linear(baked)) - baked) / 0.65 if baked.any() else srgb(colour))
        out.shadow = original(l).get('shadow', 1)
        lighting.count += 1
    if not lit:
        lighting.ambient[:] = [1, 1, 1]
    keep, materials = [], {}
    canvas = ctypes.c_void_p(LIB.canvas(w, h))
    pointer = lambda a: a.ctypes.data_as(ctypes.c_void_p)
    calls = []
    for i, n in enumerate(g.nodes):
        if 'mesh' not in n:
            continue
        m = look @ world[i]
        det = np.linalg.det(m[:3, :3])
        if abs(det) < 1e-15:
            continue
        for p in g.json['meshes'][n['mesh']]['primitives']:
            pos = g.accessor(p['attributes']['POSITION']).astype(float)
            nor = g.accessor(p['attributes']['NORMAL']).astype(float)
            if weights[i] is not None:
                for q, t in zip(weights[i], p.get('targets', [])):
                    if q:
                        pos = pos + q * g.accessor(t['POSITION'])
                        nor = nor + q * g.accessor(t['NORMAL'])
            eye = (pos @ m[:3, :3].T + m[:3, 3]).astype(np.float32)
            normals = (nor @ np.linalg.inv(m[:3, :3])).astype(np.float32)
            length = np.linalg.norm(normals, axis=1, keepdims=True)
            normals = normals / np.maximum(length, 1e-20)
            index = g.accessor(p['indices']).astype(np.uint32)[:, 0]
            if det < 0:
                index = index.reshape(-1, 3)[:, ::-1]
            calls.append((eye, normals, np.ascontiguousarray(index), p))
            if p['material'] not in materials:
                materials[p['material']] = material(g, g.json['materials'][p['material']], keep, time)
    if shadows and calls:
        points = np.concatenate([c[0] for c in calls])
        for k in range(lighting.count):
            shadow_map(lighting.lights[k], points, [(c[0], c[2]) for c in calls if not materials[c[3]['material']].blend], keep)
    for eye, normals, index, p in calls:
        depth = -eye[:, 2]
        k = np.ones_like(depth) if ortho else np.maximum(depth, 1e-6)
        screen = np.empty((len(eye), 4), np.float32)
        screen[:, 0] = w / 2 + offset[0] * samples + eye[:, 0] / k / half * h / 2
        screen[:, 1] = h / 2 + offset[1] * samples - eye[:, 1] / k / half * h / 2
        screen[:, 2] = depth if ortho else -1 / k
        screen[:, 3] = 1 if ortho else np.where(depth > 1e-3, depth, 0)
        def coordinates(texture):
            name = 'TEXCOORD_%d' % (texture or {}).get('texCoord', 0)
            return np.ascontiguousarray(g.accessor(p['attributes'][name])) if name in p['attributes'] else None
        m = g.json['materials'][p['material']]
        uv, bump, glow = coordinates(None), coordinates(m.get('normalTexture')), coordinates(m.get('emissiveTexture'))
        LIB.draw(canvas, pointer(screen), pointer(eye), pointer(np.ascontiguousarray(normals, np.float32)), pointer(uv) if uv is not None else None,
                 pointer(bump) if bump is not None else None, pointer(glow) if glow is not None else None, pointer(index), index.size // 3, ctypes.byref(materials[p['material']]), ctypes.byref(lighting))
    out = np.empty((h, w, 4), np.float32)
    LIB.resolve(canvas, pointer(out))
    out = out.reshape(size[1], samples, size[0], samples, 4).mean((1, 3))
    a = out[..., 3:]
    return np.concatenate([np.divide(out[..., :3], a, out=np.zeros_like(out[..., :3]), where=a > 0), a], -1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('scene'), p.add_argument('out')
    p.add_argument('--time', type=float, default=0)
    p.add_argument('--camera')
    p.add_argument('--size', default='640x480')
    p.add_argument('--samples', type=int, default=3)
    a = p.parse_args()
    im = render(Gltf(a.scene), tuple(map(int, a.size.split('x'))), a.time, a.camera, a.samples)
    Image.fromarray((np.clip(im, 0, 1) * 255 + 0.5).astype(np.uint8)).save(a.out)


if __name__ == '__main__':
    main()
