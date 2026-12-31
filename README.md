# rd4-to-gltf

Converts scenes of Ray Dream Designer 3 (`.rd4`) and Ray Dream Studio 4/5 (`.rds`) to glTF 2.0:
geometry, materials, textures, texts, lights, cameras and animations. C++20, no dependencies.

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

Other deformers and shaders are ignored with a warning; none occurred in the 526 scenes this was
made with. glTF has no counterpart for shadows' strength, reflections of other objects, lens flares
and other post effects. Shadows and reflections are up to the viewer.

## Things to know

* **Fonts.** Scenes name their fonts but do not contain them. The system's fonts are searched;
  others can be given with `--font "Arial Black=/path/ariblk.ttf"` or `--font-dir`. A missing
  font is replaced, with a warning, and the text then has other proportions.
* **Hidden objects** are left out, as in Ray Dream's renders; `--hidden` keeps them.
* **Lights.** Ray Dream's lights do not fade with the distance. Spots and bulbs get the strength
  that is right at the centre of the scene. A light of strength 1 lights a white surface to exactly
  white, which is π in glTF's units. Blender divides these by 683 unless *Lighting Mode* is set to
  *Unitless* in its import dialog.
* **Ambient light** is not part of glTF: add a uniform environment with the strength in
  `scenes[0].extras.rayDream.ambient`, or shadows will be black.
* `KHR_animation_pointer` is not known to every viewer; those that lack it show the state at the
  start.

## Checking the result

`tools/preview.py` draws a GLB with Ray Dream's own shading model (NumPy, Pillow and a C++ compiler
are needed), so that it can be compared with a render by Ray Dream:

    tools/preview.py scene.glb picture.png --time 0.5

`ctest --test-dir build` runs the tests. How the format works, and how that was found, is in
[docs/format.md](docs/format.md).

## Licence

GPL 3, see [LICENSE](LICENSE).
