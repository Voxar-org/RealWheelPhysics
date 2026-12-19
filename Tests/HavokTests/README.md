# Havok tests

These tests run the game's own Havok (`Havok.dll` through `HavokWrapper`, with the game's world settings)
outside the game:

```powershell
dotnet test -c Release
```

- A flat body slides with the friction set on its contact points.
- The normal impulse on a wheel's contact points is its load, on flat and on triangle ground; the game's callback limit
  of 2 per contact leaves a rolling wheel silent.
- On unwelded triangle ground a wheel held upright spins at a drive it holds on flat ground, and moves nothing.
- Through the plugin a Wallaroo wheel accelerates at friction × g on flat and triangle ground without slipping (also on
  ice, also multithreaded, also with contacts the game had silenced), and climbs 20° at g (µ cos 20° − sin 20°).
- The plugin's sphere pushes the same and slides sideways over unwelded triangle edges at 15 and 30 m/s without being
  lifted.
- A wall beside the tyre, within the sphere's reach past either of the tyre's faces, does not touch the wheel; a box
  standing on the sphere past the outer face falls through; ground rising outward at 40°, which touches the sphere past
  that face, still carries it.
- In the game's grid shape a contact's shape key names which of a block's shapes it touched.
- A box sliding into the wheel's side along the axle stops at the tyre's face: the tyre's body stops it.
- A whole Wallaroo (its measured masses, inertias, suspension, restitution and wheel response modifier) bobs on
  cylinders and rolls flat on spheres. Driven on the plugin's spheres over triangles it stays down on ice. On rock
  (`PluginSphereRoverDrivesFlat`) it drifts off its line at speed with nobody steering and a wheel lifts a few
  centimetres: that test fails, cause not found. With the spheres a quarter tyre width further out it passed.
- A braked tyre keeps its grip on 20°.
- The list that brings wheels to a switched mode a few at a time.

- A new contact point calls back on its first frame whatever the body's callback delay.
- The direction check for terrain on the tyre's outer side.
- The push alone: the wheel's angular damping is not taken for the ground pushing.
