# Wheel Friction

A client and server plugin for Space Engineers 1 (Pulsar, .NET Framework). Rover wheels grip the ground like rubber: the grip is the wheel's friction times the surface's friction, so ice is slippery and rock is not.

## Why

The game turns the suspension's Friction setting into a wheel friction of 0.087 to 35 and multiplies it by the surface. At 80 % a wheel grips ice with about 5 and rock with about 34, where rubber manages about 1. When a rover slides sideways in a turn, a tyre with that much grip stops dead, the rover pivots over it and is thrown into the air. Slow contacts also skip the surface friction altogether.

## What it changes

- The suspension's Friction curve keeps its shape but ends at 1.0 instead of 35. Braking still doubles it.
- Every contact point between a wheel on a suspension and voxels gets wheel friction times the voxel material's friction, also the ones the game never handles: slow ones, and the points beyond the two callbacks a wheel gets each step. The game leaves those at Havok's mix of the two bodies.
- Anti-spin: the game drives a wheel much harder than a tyre can grip, so it spins. Each frame the drive is limited to what the ground took from the wheel in the frame before, plus enough to keep the tyre at its allowed slip (15 % of the ground speed, at least 0.5 m/s). While a wheel is driven only the drive and the ground turn it about its axle, so that measure is exact.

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

- A flat body slides with the friction set on its contact points (deceleration µ × g).
- A wheel sliding along its axle gets 93 % of the friction set on its contact point.
- The wheel response modifier every suspension puts on its wheel, and the wheel's callback limit of 2, do not change it.
