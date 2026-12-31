# Notes on 3D Studio MAX's scene files (R1 to R3)

There is no public description of this format either. What follows was read out of 56 scenes,
saved by three versions of the program, and checked against renders and films that lay beside them. Items marked *(fitted)* or *(guess)* are approximations.

## The file

An OLE compound document. The streams that matter are `ClassDirectory`*n*, `Scene` and `Config`.
Each is a tree of chunks: a type (u16), a length with the 6 bytes of the header (u32; the top bit
marks a container; 0 means that a 64-bit length follows). Later versions compress the streams;
those files are refused.

The first chunk of `Scene` has one child for each object, and objects refer to each other by their
place in it. The type of the child is its place in the class directory (`2060`: two class numbers
and the super class; `2042`: the name, in the program's language). References are in `2034` (one for
each slot) or `2035` (a number, then pairs of slot and object).

| Object | Content |
|---|---|
| Node (super class 1) | `960` parent and flags, `962` name, `96a`–`96c` the object's offset; slots: 0 controller, 1 object, 3 material |
| `2032` | an object with modifiers: the last slot is the object below, slot 0 the modifier on top; one `2500` for each modifier with the frame (`2510`), the box (`2511`) and its own data (`2512`) |
| Parameter block (8) | one `2` for each parameter: `3` number, then `100` float, `101` integer, `102` colour; `2xx` stands for a controller, taken from the slots in order |
| Parameter block 2 (82) | entries `a`: number (u16), type (u16), the value at byte 11 |

`Config`: `20b0` has the frame rate (`10`), the start and end (`50`, `60`) and the current time (`70`),
all in ticks of 1/4800 s. `20d0` has the size of the picture.

## Controllers

* Quaternions turn the other way than usual.
* Bezier keys (`2516` float, `2525` scale of one number, `2524` point): time, flags, value, incoming
  and outgoing tangent. Tangents are slopes a tick, the incoming one reversed. Bits 7–9 and 10–12 of
  the flags are the kinds of the tangents; 2 is a step.
* TCB rotations (`2522`): time, flags, quaternion, five numbers for the curve, axis and angle since the
  key before, and the two quaternions for the squad interpolation.

## Objects

* Primitives stand on their base. The slice angles of cylinders and the like are in radians, other
  angles in degrees; the slice runs from the second one to the first.
* Texts store the outlines of their letters, so that no font is needed.
* A lathe turns about the Z axis of its own frame.
* *Edit Spline* keeps the list of all that was done: an insertion (`2110`) has the whole spline
  afterwards (`1090`), a move (`20a0`) the way of each point and handle.
* NURBS surfaces come in two kinds: with their points inside (`3e9`: 12 numbers, knots, points,
  weights), or with an object for each point (`17ad`). In a closed one of these the point at the seam
  is missing: it is the mean of its neighbours, weighted by the knots.
* Booleans: `100` has 40 for the union, 80 for the intersection, 100 for A−B and 200 for B−A.

## Materials

Highlights follow `4 · 2^(10 · glossiness)` as the exponent, for Blinn and *(fitted)* for Phong too.
The ambient light is multiplied by a colour of the material's own, which glTF does not have; it is in
`extras.studioMax.ambient`.

## Metals

Measured on the pictures of `init`, `win` and `create`; *(fitted)* throughout:

    colour = (1 - strength)·(ambient + diffuse) + amount·picture(R) + highlight

R is the view that the surface throws back. The picture lies around the scene as a sphere:
u = atan2(R.y, R.x)/2π + 3/4, v = asin(R.z)/π + 1/2. The exponent of a metal's highlight is a 25th of
the one that the same glossiness gives other surfaces.

The converter writes the picture as emission with texture coordinates of its own, taken from the
place of the scene's camera (among several the one with "rend" in its name). Triangles are divided
where the picture would bend by more than 0.006 of its size.

## Texture coordinates

*UVW Map* has 8 parameters in the first release: the kind, three tilings, three flips, the caps. Its
box is 2 units wide and only the scale of its frame differs. Later there are 13 or 15: number 9 is the
length (y), 10 the width (x), 11 the height, 12 the axis.

## How close it is

| Compared | Result |
|---|---|
| 6 stills of the walk with a mask (`blupi-marche-profil.max`, 60 × 60) | outlines overlap by 99.6–99.9 %, colours differ by 1.4–1.9 % |
| Films of the walk; the pictures of the menus | by eye: position, shape and shading agree |

## Remaining differences

* The bumps of the *Noise* modifier and the spots of the *Noise* map have the right size and strength
  but are at other places: MAX's table of random numbers is not in the file.
* *MeshSmooth* is one step of Loop's subdivision instead of MAX's own scheme *(fitted)*.
* Pictures that surfaces reflect are painted on as the scene's camera sees them, see below. From
  elsewhere and while something moves they stay where they are.
* Pictures of MAX's own library (`SUNSET90.JPG`, `CHRMWARP.JPG`, `REFMAP.GIF`, `SKY.JPG`,
  `OAKQRTRT.TGA`, …) are not in the archive. Without them a metal gets a `metallicFactor` instead and
  reflects the surroundings in the viewer. `SUNSET.jpg` and `Bevelrfl.jpg` were not found.
* Edits of the modifier *Edit Mesh*, *Mix* maps, and the bumps of objects without texture coordinates
  are left out. Flares, glows and volume lights are no part of the geometry and are left out as well.
* What bits 800 and 1000 of a node's flags mean is not known; nothing is taken for hidden.
