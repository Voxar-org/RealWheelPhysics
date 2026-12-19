# Real Wheel Physics

A Space Engineers 1 plugin: tyres grip the ground with friction on a real tyre's scale instead of up to 35 times that.
Rovers no longer fly off flat ice for no reason.

- **Friction is the suspension's setting times the ground's.** The game turns a suspension's Friction setting into a wheel friction of up to
  35 and multiplies it by the ground's: at 80 % a tyre grips ice with about 5 and rock with about 34, where rubber
  manages about 1. A rover sliding sideways in a turn then stops dead on one tyre, pivots over it and is thrown into the
  air. Here the same setting ends at 1.0 (0.97 at 80 %, doubled while braking), so ice (0.50) is slippery and rock
  (1.0) is not.
- **The drive pushes as hard as each tyre grips.** Anti-spin can be switched off per wheel in its suspension's terminal.
- **Wheels collide at their tyres' centres.** The game's collision spheres sit inboard of the tyres, so a rover's track
  is narrower than its tyres and it tips easily. Here they keep the game's size and move to the tyres' real track
  width.

## Install

- Players: enable **Real Wheel Physics** in Pulsar's plugin list.
- Servers: enable the **Real Wheel Physics** server plugin in Magnetar. In multiplayer the server simulates every
  vehicle, so it needs the plugin as well, and every player needs the client one. Without it on the server, the
  server's wheels and the players' disagree.

## Settings

Type `/realwheelphysics` in chat, or use Pulsar's settings button:

- **Enable Real Wheel Physics**: switches between this plugin's wheels and the game's own, to compare.
- **Switch key**: the key that does the same in the game, pressed on its own (not in a menu or the chat). By default
  the key right of L (' on a US keyboard, Ä on a Swedish one), which neither the game nor Rich HUD uses. Click the
  button, then press a key; Escape keeps the old one.
- **Shift: no anti-spin** (on by default): while Shift is held, anti-spin is off on the wheels of the grid you control
  whose steering is off; the steering wheels keep it.
- **Full steering at speed** (off by default): steering keeps its full angle at any speed, and turns slower with
  speed only linearly: at half the top speed 60 % of its rate. The game narrows the angle toward a tenth of the
  wheel's max steer angle and slows the rate to 30 % there.
- **Dust size**: the size of the dust a small 3×3 wheel throws up, times the game's (0 to 1); bigger tyres throw up
  more, in proportion.
- **Blocks** and every **voxel material**: the friction a tyre gets on it, with the game's value beside it (0 to 1.5).
  Ice grips at least 0.50 unless set otherwise: the game gives most of its ice 0.15, slippery past what is fun to drive
  on. **Plugin defaults** puts every friction back to these defaults, **Keen defaults** to the game's own, ice included;
  both put the dust size back to its default, and leave the switch and its key as they are.

Changes act at once and are saved when the window closes, to `Data/RealWheelPhysics.cfg` in Pulsar's folder (or
`Storage/RealWheelPhysics.cfg` in the game's user data when the plugin is not loaded through Pulsar, and on a server).
A file in `Storage` from an earlier version is read once and then saved in Pulsar's folder.

**Anti-spin** is an On/Off switch in each suspension's terminal. Off gives that wheel the game's own drive. It is kept
in the block's Custom Data (`[RealWheelPhysics]` `AntiSpin=false`), so it is saved with the world and blueprints.
Text already in the Custom Data stays, below a `---` line.

## Bugs and ideas

Report them as an issue at https://github.com/Voxar-org/RealWheelPhysics/issues: what you drove, on what ground, and
what the wheels did.

## What it changes, in detail

- The suspension's Friction curve keeps its shape but ends at 1.0 instead of 35. Braking still doubles it.
- Every contact point between a suspension wheel and the ground gets wheel friction times the ground's friction: the
  voxel material's, or 1 for blocks. The game gives a wheel on an armor block its friction × 0.07, made for its 0–35
  scale; on the plugin's 0–1 that would be as slippery as ice.
- Traction: the game drives a wheel with a spin far stronger than a tyre grips and leaves the push to Havok's
  friction, which breaks on voxel ground (a mesh of 1 m triangles without welding: a wheel held upright spins on it at
  a drive flat ground carries whole). On the ground the plugin turns the drive into the tyre's push itself: the drive
  at the tyre's radius, at most what its ground contacts hold (friction × normal impulse of the last solve), less what
  Havok's own friction pushed in the last step, applied at the tyre's centre along the ground, and turns the wheel to
  roll with the ground. A wheel without a ground reading (in the air, or for the few frames after it touches down)
  gets the game's drive, but never turns faster than 0.5 m/s over its ground speed. Wheels report their contacts every
  4 frames for this; the game's own contact handling (dust, trails, sounds) still gets only its 2 callbacks per
  contact point.
- Wheels at their tyres' centres: each suspension wheel that collides as a sphere keeps the game's sphere, moved along
  the axle to the middle of its tyre, read from the model's vertices. The sphere reaches past the tyre's faces; from
  a fifth of the way from the face to the sphere's pole (7 cm for the Wallaroo), where the tyre is not, every contact
  is switched off: ground, rocks, walls, blocks and characters alike, decided again at every callback as the wheel
  turns. A character's contacts there are switched off too; the
  game would still hold it up with a second support check that sees the whole sphere, so a character whose last
  support was only the sphere past a tyre's face skips that check, and falls.
- The tyre's body: a sphere cannot fill a tyre, and a flat side pressed against the wheel meets the sphere at its pole,
  past the tyre's face. Each wheel also gets a cylinder across the tyre's width, 0.17 m smaller than the sphere so flat
  ground stays out of Havok's reach. It takes what the sphere lets go of: what comes in from the side, and the ground
  under a wheel tilted past the cut (on its rim) or lying on its side (on its face). Where the sphere would meet the
  same ground inside the cut, the cylinder lets go of it, so a wheel righted from its side goes back onto its sphere. A contact's shape key names the
  shape it touched. A sphere and not a cylinder: Havok rolls a cylinder on ever new contact points, and the game's wheel
  restitution bounces each one, so a rover on cylinders bobs.
- Voxels collide 5 cm above their drawn surface (the game's convex radius), grid blocks at theirs: the wheel's
  cylinders lie 5 cm inside the tyre they stand for, so on voxels it rests on the drawn ground, and against a block they
  sit 5 cm into it.
- Loose wheels: a wheel off its suspension collides as one cylinder across its tyre, of the radius a mounted wheel of
  its model rolls on, and a capsule for its axle stub, the stub's median radius read from the model. No contacts are
  switched off for it.
- Sliding tyres grip less: Havok gives a contact one friction, sliding or not, so a spinning or sideways sliding tyre
  held the ground as hard as a rolling one. Here a ground contact keeps full friction up to 10 % slip (its surface's
  speed over the ground against the wheel's, at least 2 m/s) and half from 30 %, blended between (rubber on asphalt
  keeps about three quarters; half drifts better). Its dust grows up to a fifth bigger and two fifths thicker as it slides.
  Holding Shift lets the wheels spin past it (see the settings).
- Dust where the tyre meets the ground: the game keeps a wheel's dust at an offset taken from a contact point of an
  earlier physics step, so it trails behind the wheel by the distance driven in between. Here it is moved every frame to
  the drawn tyre's contact patch: the tyre's centre less its radius along the ground's normal.
- Dust sized to the tyre: the game gives every wheel the same dust, a large 5×5 wheel that of a small 3×3 one. Here
  it grows with the tyre's radius, and the Dust size setting scales it on every ground (unless changed, a small 3×3
  wheel throws up 0.3 of the game's).

The game's restitution, braking and sideways help (`MyWheel.SteeringLogic`) are unchanged.

Switching to the game's wheels brings the wheels already in the world back to the game's friction, contact callback
limit and collision shape: the player's own vehicle at once, the others 4 a frame. Rebuilding a wheel's shape replaces
its contacts; while driving, the new contact points can bounce it once (not measured).

## Cost

Measured in game with 20 Workshop Wallaroos driving straight at 10 km/h on ice, 30 s each, the plugin on and switched
to the game's wheels:

| | Plugin on | Game's wheels |
|---|---|---|
| Physics step | 2.18–2.24 ms/frame | 2.24 ms/frame |
| Whole session update | 4.11–4.12 ms/frame | 4.09 ms/frame |
| Wheel contact callbacks | 159–170 a frame | 248 a frame |

The difference lies within what two runs of the same setting differ by. The plugin's wheels make fewer contact callbacks
than the game's: the game's call back on each new point's first two frames, the plugin's on its first and then every 4
frames.

## Build

Prerequisites: Space Engineers, the Space Engineers Dedicated Server, the .NET 10 SDK and the .NET Framework 4.8.1
Developer Pack.

```powershell
dotnet build RealWheelPhysics.sln -c Release
```

The game and server folders are found through Steam. Where that fails, set `Bin64` and `Dedicated64` in a
`Directory.Build.props.user` next to `Directory.Build.props` (copy its first `PropertyGroup` into a `<Project>`).
Setting `Pulsar` or `MagnetarData` there deploys each build into that loader's `Local` folder.

To try a change, add the repository as a development folder in Pulsar (start it with `-sources`) or Magnetar.

The version is in `Version.Build.props`, and again in the `AssemblyVersion` lines of both `Plugin.cs` files, which
Pulsar and Magnetar use when they compile the plugin from source.

## Tests

`Tests/HavokTests` runs the game's own Havok outside the game; see its README.

## License

MIT, see `LICENSE`.
