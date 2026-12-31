# Notes on Ray Dream's scene files

There is no public description of the format. What follows was read out of 528 scenes and measured
on renders that Ray Dream Studio 4.1 made of them and of small scenes written for the purpose.
Items marked *(fitted)* or *(guess)* are approximations. The sources repeat the details where they
are used.

## The file

Text in Latin-1, a tree of tagged chunks, one item a line:

    3DC {
    asci 1
    sc {
     ob { ... }        masters: the forms, each with "nm" and its own shader
     tr { gr { ... } } the tree of objects, from the group "Univers" down
     TABL { ... }      tables: IMAP holds the bitmaps, by REFN
     }

Bitmaps are tiles of PackBits in hexadecimal (`TILE $...$`), or raw bytes in older files. Files
that were edited by hand may be indented with no-break spaces.

The older `.rd3` is text as well, but writes the points of free forms differently (`v3` in place of
`sap`); those forms are left out with a warning.

## Objects

* The world is Z-up. `po` is where the hot point `hp` lands; `mat` maps local to parent
  coordinates, row by row, about the hot point.
* `Scal` scales an instance's own geometry but not its children; on a group it scales the
  contents. `defo/affi` scales the master per axis, `xyzS` (Studio 5) likewise.
* `Cloa 0` hides an object from renders. Cameras count whatever it says.
* An instance may be nothing but its `ob` (Amapi writes such scenes); it then sits at the origin.
* `link` joints turn or slide an object about its hot point within its `mat` frame.

## Time

1800 ticks are a second. Tracks sit in `ATra`, `ACom` and similar chunks as `time`, value,
interpolator triples.

* `ROTA w,x,y,z,n` is the inverse rotation. Between keys the rotation is spherical at constant
  speed; the converter leaves no keys further apart than 60°, so that viewers with a cheaper
  interpolation agree.
* `EASE`/`EASO` bend the segment that starts at their key.
* `EXIS` shows and hides an object in steps.

## Forms

* Cube 5 units wide; sphere, cylinder and cone of radius 3; cylinder and cone 5 units high.
* Free forms: see the head of `src/FreeForm.cpp`. With `pi 0` ("sections parallel") the four
  envelopes are space curves along the sides of the section's *control point* box, and the section
  is stretched between them. An open section scales about roughly the centroid of its area
  *(guess)*, which moves the tips of leaves by a few per cent of their size.
* Mesh forms (`vmda`): `UV` is the picture's x and y.
* Texts: see the head of `src/Text.cpp`.

## Shaders

A shader is a list of layers (`elms`), the first (`sprm`) for the whole surface, the others for
regions: `srct` rectangle, `sovl` ellipse, `srgn` a mask. Each has eight channels in this order:
colour, highlight, shininess, bump, reflection, transparency, refraction, glow. An instance's
empty channel falls through to its master's.

With N the normal, V towards the camera, L towards a light and H between the two, for sRGB values:

    colour·(1 - reflection)·(ambient·(0.75 + 0.25·N·V) + Σ light·N·L)
      + reflection·environment + Σ light·2·highlight·(N·H)^(256·shininess) + glow

cut off at 1. `environment` is the background colour, white where the scene has none.

* Bump: N' = normalize(N - Δu·∂P/∂u - Δv·∂P/∂v), where Δ is the difference of the height to the
  one 1/256 of the picture further, without filtering, and P is in units before `Scal`.
* Wood, marble and spots depend on the place in the master. Their noise is Ray Dream's in
  character but not in its values: the pattern is similar, not the same.

## Lights and cameras

* `dist` shines from `dire`, whatever its matrix says; `spot` along its -Z axis; `bulb` all around.
  The strength is `colo`·`brit`. None of them fades with the distance.
* A spot is full up to `angl`·(1 - `fall`) from its axis and falls to nothing at `angl`, linearly in
  the *cosine*. glTF recommends the square of that, so edges look a little narrower in most viewers.
* A conical camera of `zoom` z sees 2·atan(frame·24.38/68.03/2/z); an isometric one sees frame/z
  units. The frame is fitted to the picture. Ray Dream's pictures lie half a pixel to the right
  and down.

## The deformers "twis", "wave" and "nexp"

Twist and wave act within the form's box. For the explosion, pieces are cells of a grid (`size`);
`mome` is the speed, `angm` the spin, `grav` the fall, `damp` slows, `stmr` delays the pieces, from
the top down with `topd`. How strongly these act was fitted to a single scene; the pieces have the
right size, order and speed but not the same outline *(fitted)*.

## Remaining differences

Of 674 frames compared with Ray Dream's renders, outlines overlap by 98.4 % and colours differ
by 3.5 % in the median. The larger differences are texts whose font is missing, the explosion, fog,
the tips of leaves, and floors that combine a strong bump with a reflection.

## The first version (`.rd3`)

Files with `vs "1.0"` have the same syntax. `modernize` in `src/Scene.cpp` rewrites them in the later
form. It was found from a scene that exists in both, and gives the same frames to 0.001 units.

* An object's frame is `ma`: three rows of the rotation and the position, then the scales along x, y
  and z and the uniform one; and `hp`, the hot point in the shape's own units, before all scales.
* The scales along the axes are relative to those of the next shape above; they act on shapes, not on
  the places of children. The uniform scale of every parent acts on the places of its children too.
  A child's position counts from the parent's `hp` as it is written.
* A free form's path is a list of `v3`: point, handle, handle, point and so on. `evt`, `evb`, `evl` and
  `evr` are the places of the envelopes' handles in space; the points have scales (`sct`, `scb`, `scl`,
  `scr`) in their section.
* A texture map is `CMap`: the bitmap itself and its placement. Lights keep `nm`, `ma` and `hp` inside
  the lamp. The ambient light is `ambR`, `ambG`, `ambB` times `ambb` in the head.

## Amapi (`.a3d`) and 3D Studio (`.3ds`)

See the head of `src/Model.cpp`. Of the 105 Amapi files seen, all are read. Not used: the 20 bytes
after the counts of `blokgeom`, `bloktmpi` (a box?), `blokref` (what a shape was made from?), units,
views and measures. Of `.3ds` only the meshes and the materials' names and colours are read; one file
was seen.
