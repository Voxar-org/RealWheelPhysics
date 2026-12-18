# Wheel Friction

A client and server plugin for Space Engineers 1 (Pulsar, .NET Framework). Rover wheels grip the ground like rubber: the grip is the wheel's friction times the surface's friction, so ice is slippery and rock is not.

## Why

The game turns the suspension's Friction setting into a wheel friction of 0.087 to 35 and multiplies it by the surface. At 80 % a wheel grips ice with about 5 and rock with about 34, where rubber manages about 1. When a rover slides sideways in a turn, a tyre with that much grip stops dead, the rover pivots over it and is thrown into the air. Slow contacts also skip the surface friction altogether.

## What it changes

- The suspension's Friction curve keeps its shape but ends at 1.0 instead of 35. Braking still doubles it.
- Every contact point between a wheel on a suspension and voxels gets wheel friction times the voxel material's friction, also the ones the game never handles: slow ones, and the points beyond the two callbacks a wheel gets each step. The game leaves those at Havok's mix of the two bodies.
- Traction: the game drives a wheel with a spin far stronger than a tyre grips and leaves the push to Havok's friction, which breaks on voxel ground. Voxel ground is a mesh of 1 m triangles without welding, and on it a wheel held upright by its suspension spins at a drive that flat ground carries whole, and moves nothing. On the ground the plugin turns the drive into the tyre's push itself: the drive at the tyre's radius, at most what its ground contacts hold (friction × normal impulse of the last solve), less what Havok's own friction pushed in the last step, as an impulse at the wheel's centre, along the ground (the contact normals weighted by what they carry), and turns the wheel to roll with the ground. A wheel without a ground reading (in the air, or for the few frames after it touches down) gets the game's drive, but never turns faster than 0.5 m/s over its ground speed. Wheels report their contacts every 4 frames for this: the game's limit of 2 callbacks per contact point is lifted as a suspension wheel enters the world and again whenever the game sets it (a new body, a shape rebuild), and the game's own contact handling (dust, trails, sounds) still gets only its 2.
- Tyre-sized wheels: a suspension wheel collides as its model's sphere, which is smaller than the tyre and sits inboard of it (the Wallaroo's: 0.67 m against a 0.76 m tyre, its centre 0.17 m inboard). The vehicle sits lower than its tyres show, its wheels turn 13 % faster than the ground, and its track is narrower than its tyres, so rovers tip easily. In the vehicle's physics shape each such wheel gets a sphere fitted to its tyre, read from the model's vertices: the tyre's radius less 5 cm (voxel ground collides 5 cm above the surface drawn) at the tyre's centre. A sphere, not a doughnut: Havok rolls a cylinder on ever new contact points (its rim is a ring of virtual corners), and the game's wheel restitution bounces each one; a rover on doughnuts bobs on its suspension. The model's own sphere stays for the game's check whether a new wheel fits.
- Debug draw: the game's physics debug draw shows spheres and cylinders on top of the models, at the size that collides.
- No dust on ice: the game throws up its snow dust (`WheelDust_Snow`) wherever a wheel touches ice.

- Rubber on blocks: the game gives a wheel on an armor block its friction × 0.07, made for its 0–35 scale (up to 2.45); on rubber's 0–1 that would be 0.07, like ice. A wheel on any block gets its own friction instead, rubber × a block surface of 1.

Restitution, braking and the game's sideways help (`MyWheel.SteeringLogic`) are unchanged.

## Settings

`/wheelfriction` in chat (or Pulsar's settings button, when the plugin is loaded through Pulsar) opens a window: Game wheel physics, the friction wheels get on blocks, and the friction wheels get on each voxel material, each with the game's value beside it (0–1.5). Changes act at once and are saved to `WheelFriction.cfg` in the game's user data when the window closes. They act on wheels only, and on this computer only: in multiplayer the server and every client have their own.

Game wheel physics, or the switch key in the game (alone, not in a menu or the chat), switches every change above off and on, to compare. A notice says which is on. Wheels already in the world follow at once, the player's own vehicle in the same frame and others 4 a frame: each gets its friction again from the game, its callback limit back (the game's 2, or lifted), and its block shape rebuilt (the game's sphere or the tyre-sized one), which also replaces its contacts and the friction the plugin set on them. A rebuild while driving gives the wheel new contact points, which the game's restitution of 0.5 can bounce (not measured). The debug draw stays in both. The switch is saved with the settings. The switch key is the one right of L (' on a US keyboard, Ä on a Swedish one) unless changed in the window (Switch key: click, then press a key; Escape keeps the old one): every letter is a game control (F is Use, which leaves the cockpit), the game uses F2 and F11 with Shift, Ctrl or Alt, and Rich HUD takes F1 and F2.

Anti-spin is a switch on each suspension block's terminal (off: that wheel gets the game's own drive). It is kept in the block's Custom Data as `[WheelFriction]` `AntiSpin=false`, because the game saves Custom Data with the world and blueprints and syncs it in multiplayer; on when the section is missing.

## Build and load

```powershell
dotnet build -c Release -p:GameBin64="D:/SteamLibrary/steamapps/common/SpaceEngineers/Bin64"
```

In Pulsar, add `bin/Release/net48` as a development folder in the plugin sources menu, enable **WheelFriction** and restart the game. Pulsar supplies Harmony.

In multiplayer the server and every client need it: both simulate the rovers. A plugin is not handed out by the server like a mod: each player and the server install it themselves.

## Havok tests

`HavokTests` runs the game's own Havok (`Havok.dll` through `HavokWrapper`, with the game's world settings) outside the game and measures how it applies friction:

```powershell
dotnet test HavokTests -c Release -p:GameBin64="D:/SteamLibrary/steamapps/common/SpaceEngineers/Bin64"
```

- A flat body slides with the friction set on its contact points (deceleration µ × g).
- A cylinder wheel sliding along its axle gets 93 % of the friction set on its contact point; the wheel response modifier every suspension puts on its wheel, and the wheel's callback limit of 2, do not change it.
- The normal impulse on a wheel's contact points is its load, on flat and on triangle ground; the game's callback limit of 2 per contact leaves a rolling wheel silent.
- On unwelded triangle ground (as voxels are built) a wheel held upright spins at a drive it holds on flat ground, and moves nothing.
- The game's drive spins a Wallaroo wheel. Through the plugin it accelerates at friction × g on flat and triangle ground without slipping (also on ice, also multithreaded, also with contacts the game had silenced), passes a small drive on whole, and climbs 20° at g (µ cos 20° − sin 20°).
- The tyre-sized sphere pushes the same and slides sideways over unwelded triangle edges at 15 and 30 m/s without being lifted.
- A whole Wallaroo (its measured masses, inertias, suspension constraint, restitution and wheel response modifier): on doughnuts it bobs, mostly from the restitution on its new contact points; on spheres, the game's or the tyre-sized, it rolls flat, towed over flat ground and triangles. Driven on tyre-sized spheres over triangles it stays down on ice; on rock it drifts off its line from about 25 m/s with nobody steering and a wheel kicks up 3-5 cm (the game's sphere from about 36 m/s): that test fails, cause not found.
- A braked tyre keeps its grip on 20°.
