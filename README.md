# Wheel Friction

A client and server plugin for Space Engineers 1 (Pulsar, .NET Framework). Rover wheels grip the ground like rubber: the grip is the wheel's friction times the surface's friction, so ice is slippery and rock is not.

## Why

The game turns the suspension's Friction setting into a wheel friction of 0.087 to 35 and multiplies it by the surface. At 80 % a wheel grips ice with about 5 and rock with about 34, where rubber manages about 1. When a rover slides sideways in a turn, a tyre with that much grip stops dead, the rover pivots over it and is thrown into the air. Slow contacts also skip the surface friction altogether.

## What it changes

- The suspension's Friction curve keeps its shape but ends at 1.0 instead of 35. Braking still doubles it.
- Every contact point between a wheel on a suspension and voxels gets wheel friction times the voxel material's friction, also the ones the game never handles: slow ones, and the points beyond the two callbacks a wheel gets each step. The game leaves those at Havok's mix of the two bodies.
- Anti-spin: the game drives a wheel about 2.5 times harder than a rubber tyre grips, so it spins. Each frame the drive is limited to what the tyre can turn into push: friction × the normal impulse its ground contacts carried in the last solve × its radius, × the 93.3 % of the friction Havok gives a wheel. A wheel spinning clearly faster than the ground gets no drive until it grips again. Wheels report their contacts every 4 frames for this (the game's limit of 2 callbacks per contact is lifted on wheels).

Wheels on grids, restitution and the wheels' own steering and braking help are unchanged.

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

- A flat body slides with the friction set on its contact points (deceleration Âµ Ã— g).
- A wheel sliding along its axle gets 93 % of the friction set on its contact point.
- The wheel response modifier every suspension puts on its wheel, and the wheel's callback limit of 2, do not change it.
- The normal impulse on a wheel's contact points is its load; the game's callback limit of 2 per contact leaves a rolling wheel silent.
- The game's drive spins a Wallaroo wheel; limited, it accelerates at 89 % of what its friction allows and creeps no more than Havok lets a tyre at that drive creep anyway.
