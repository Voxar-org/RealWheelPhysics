# Wheel Friction

A client and server plugin for Space Engineers 1 (Pulsar, .NET Framework). Rover wheels grip the ground like rubber: the grip is the wheel's friction times the surface's friction, so ice is slippery and rock is not.

## Why

The game turns the suspension's Friction setting into a wheel friction of 0.087 to 35 and multiplies it by the surface. At 80 % a wheel grips ice with about 5 and rock with about 34, where rubber manages about 1. When a rover slides sideways in a turn, a tyre with that much grip stops dead, the rover pivots over it and is thrown into the air. Slow contacts also skip the surface friction altogether.

## What it changes

- The suspension's Friction curve keeps its shape but ends at 1.0 instead of 35. Braking still doubles it.
- Every contact point between a wheel on a suspension and voxels gets wheel friction times the voxel material's friction, also the ones the game never handles: slow ones, and the points beyond the two callbacks a wheel gets each step. The game leaves those at Havok's mix of the two bodies.
- Traction: the game drives a wheel with a spin far stronger than a tyre grips and leaves the push to Havok's friction, which breaks on voxel ground. Voxel ground is a mesh of 1 m triangles without welding, and a wheel (the game's wheels collide as spheres) rolling from triangle to triangle loses grip and spins at about 70 % of the push it holds on flat ground. On the ground the plugin turns the drive into the tyre's push itself: the drive at the tyre's radius, at most what its ground contacts hold (friction × normal impulse of the last solve), less what Havok's own friction pushed in the last step, as an impulse at the wheel's centre, along the ground (the contact normals weighted by what they carry), and turns the wheel to roll with the ground. A wheel without a ground reading (in the air, or for the few frames after it touches down) gets the game's drive, but never turns faster than 0.5 m/s over its ground speed. Wheels report their contacts every 4 frames for this: the game's limit of 2 callbacks per contact point is lifted as a wheel enters the world, and the game's own contact handling (dust, trails, sounds) still gets only its 2.
- No dust on ice: the game throws up its snow dust (`WheelDust_Snow`) wherever a wheel touches ice.

Wheels on grids, restitution, braking and the game's sideways help (`MyWheel.SteeringLogic`) are unchanged.

## Build and load

```powershell
dotnet build -c Release -p:GameBin64="D:/SteamLibrary/steamapps/common/SpaceEngineers/Bin64"
```

In Pulsar, add `bin/Release/net48` as a development folder in the plugin sources menu, enable **WheelFriction** and restart the game. Pulsar supplies Harmony.

In multiplayer the server and every client need it: both simulate the rovers.

## Havok tests

`HavokTests` runs the game's own Havok (`Havok.dll` through `HavokWrapper`, with the game's world settings) outside the game and measures how it applies friction:

```powershell
dotnet test HavokTests -c Release -p:GameBin64="D:/SteamLibrary/steamapps/common/SpaceEngineers/Bin64"
```

- A flat body slides with the friction set on its contact points (deceleration µ × g).
- A cylinder wheel sliding along its axle gets 93 % of the friction set on its contact point; the wheel response modifier every suspension puts on its wheel, and the wheel's callback limit of 2, do not change it.
- The normal impulse on a wheel's contact points is its load, on flat and on triangle ground; the game's callback limit of 2 per contact leaves a rolling wheel silent.
- On unwelded triangle ground (as voxels are built) a sphere wheel spins at a drive it holds on flat ground, and the triangle edges push a rolling wheel on their own (about 9 % more acceleration for the same drive; welded, the mesh gives the flat ground's figures).
- The game's drive spins a Wallaroo wheel. Turned into the tyre's push it accelerates at friction × g on flat and triangle ground without slipping, passes a small drive on whole, and climbs 20° at g (µ cos 20° − sin 20°).
- A braked tyre keeps its grip on 20°.
