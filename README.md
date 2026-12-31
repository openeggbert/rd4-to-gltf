# rd4-to-gltf

Converts scenes of Ray Dream Designer 3 (`.rd3`, `.rd4`) and Ray Dream Studio 4/5 (`.rds`) to glTF 2.0:
geometry, materials, textures, texts, lights, cameras and animations. Scenes of 3D Studio MAX R1 to
R3 (`.max`) are converted too, without MAX, and so are the plain models of Amapi (`.a3d`) and
3D Studio for DOS (`.3ds`). C++20, no dependencies.

    cmake -B build
    cmake --build build -j3
    build/rd4-to-gltf scene.rd4 scene.glb
    build/rd4-to-gltf --out-dir converted scenes/      # a whole tree, its layout is kept

`rd4-to-gltf --help` lists the options. Where `scene.rd4` and `scene.rds` lie side by side, the
files become `scene_rd4.glb` and `scene_rds.glb`.

## What is converted

| Ray Dream | glTF |
|---|---|
| Groups, instances, hot points, mirroring | one node per object, its origin at the hot point; meshes are shared |
| Sphere, cube, cylinder, cone | meshes (`--segments`) |
| Free forms: sections, paths, envelopes, holes, open sections, pipes | meshes (`--path-steps`, `--section-steps`) |
| Mesh forms (Amapi, vertex modeller) | meshes with their own texture coordinates |
| Texts | extruded outlines from TrueType fonts, bevels included |
| Colour, transparency, glow | base colour, alpha, emission |
| Highlight, shininess, reflection | roughness and `KHR_materials_ior`; the original values are in `extras.rayDream` |
| Bump | normal maps |
| Texture maps, mixes, spots, wood, marble, wires | the picture itself where possible, otherwise textures baked per surface (`--texture-size`) |
| Shading domains (painted regions, decals) | baked into the textures |
| Key frames, eased or not; joints; the "spin" behaviour | animations (linear where that is exact, otherwise `--fps` samples, reduced) |
| Visibility over time | a node "exists" with a stepped scale |
| Free forms that change shape | morph targets |
| Per-axis scaling; the twist and wave deformers | the node's scale; applied to the mesh |
| The explosion deformer | one animated node per piece |
| Animated shaders, lights, camera zoom | `KHR_animation_pointer` |
| Distant lights, spots, bulbs | `KHR_lights_punctual` |
| Cameras, isometric and conical | cameras; the one that Ray Dream renders has `extras.active` |
| Ambient light, background colour | `extras.rayDream` of the scene |
| Fog | crossing stacks of translucent slices |

Other deformers and shaders are ignored with a warning; none occurred in the 528 scenes this was
made with. glTF has no counterpart for shadows' strength, reflections of other objects, lens flares
and other post effects. Shadows and reflections are up to the viewer.

### 3D Studio MAX

| 3D Studio MAX | glTF |
|---|---|
| Nodes, groups, look-at targets | one node per object |
| Meshes, primitives, texts, NURBS surfaces | meshes with smoothing groups and texture coordinates |
| Extrude, Bevel, Lathe, Boolean, Edit Spline, UVW Map, MeshSmooth, Noise | applied to the mesh |
| Animated Bend | morph targets |
| Bezier, TCB and look-at controllers | animations |
| Standard and multi/sub-object materials, bitmaps, gradient, checker, noise, bumps | base colour, textures, normal maps; the original values are in `extras.studioMax` |
| Spot, direct and omni lights, cameras | `KHR_lights_punctual`, cameras |

What is approximated or left out is listed in [docs/max.md](docs/max.md). The converter
warns about it, except for effects such as flares, which are not looked at.

### Models

`.a3d` and `.3ds` files give their meshes with normals; edges that are marked as sharp or bend by more
than 40 degrees stay sharp. `.3ds` materials give their colour only. Amapi's construction curves are
left out beside surfaces, `--hidden` keeps them; a file with nothing but curves becomes lines. These
files have no lights and cameras of their own that would be converted.

## Things to know

* **Pictures of MAX scenes** are files of their own (TIFF, BMP, TGA, JPEG, GIF, PNG). They are searched
  beside the scene and one directory up; others can be given with `--texture-dir` or
  `--texture NAME=FILE`. A file of the same name in another format takes the place of a missing one,
  with a warning. Many scenes use pictures of MAX's own library (its `Maps` directory); mind their
  licence before you publish files that contain them.
* **Smaller files.** `--compact` writes JPEG pictures (PNG with a palette where that is smaller, or where
  something is transparent), 16-bit positions, 8-bit normals, and equal data once. Files then need
  a reader that knows `KHR_mesh_quantization`, as Blender, three.js and Babylon.js do; nodes
  that move get a node below them that holds the mesh. `--share-textures` puts the pictures into a
  directory `textures`, named by their content, so that scenes share them; keep it beside the
  files. The archive of 691 files takes 302 MB, 138 MB with the first option, 108 MB with both.
  Without these options everything is stored exactly and each file stands alone.
* **Reflections in MAX scenes.** glTF has no counterpart for a picture that a surface reflects. It is
  painted on as seen from the scene's camera, and right from there only.
* **Fonts.** Ray Dream's scenes name their fonts but do not contain them. The system's fonts are searched;
  others can be given with `--font "Arial Black=/path/ariblk.ttf"` or `--font-dir`. A missing
  font is replaced, with a warning, and the text then has other proportions.
* **Hidden objects** are left out, as in Ray Dream's renders; `--hidden` keeps them.
* **Lights.** Ray Dream's lights do not fade with the distance. Spots and bulbs get the strength
  that is right at the centre of the scene. A light of strength 1 lights a white surface to exactly
  white, which is π in glTF's units. Blender divides these by 683 unless *Lighting Mode* is set to
  *Unitless* in its import dialog.
* **Ambient light** is not part of glTF: add a uniform environment with the strength in
  `scenes[0].extras.rayDream.ambient` (or `studioMax`), or shadows will be black. For viewers without an
  environment there is `--ambient-glow`: it writes the ambient light into the materials as emission,
  and adjusts the lamps so that lit surfaces stay close to the original. Do not use it where
  the viewer adds light of its own; everything is lit twice then.
* `KHR_animation_pointer` is not known to every viewer; those that lack it show the state at the
  start.

## Checking the result

`tools/preview.py` draws a GLB with the original program's shading model (NumPy, Pillow and a C++ compiler
are needed), so that it can be compared with an original render:

    tools/preview.py scene.glb picture.png --time 0.5

`ctest --test-dir build` runs the tests. How the format works, and how that was found, is in
[docs/format.md](docs/format.md) and [docs/max.md](docs/max.md).

## Licence

GPL 3, see [LICENSE](LICENSE).
