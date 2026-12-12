# Contact Physics changelog

## Contact Physics 1.6.0 (changes since 1.5.0)

> Needs Swofty launcher 1.10.64 or newer. Includes everything in 1.5.0.

### New
- **Physics: impact bounce and grip (Rigid body)** (new option: Angle / Speed, default Angle). Hits against walls and body-on-body car hits now take their bounce and grip from the angle of the hit, after Knight & Bernard, "Simulation of Vehicle Collisions in Real Time" (2003):
  - Bounce (restitution) goes from 0.3 for a glancing hit to 0.05 for a head-on one, on a cosine curve. A car that grazes a wall is turned away and keeps most of its speed; a car that hits it square on loses almost all of it.
  - Grip between car and wall (friction) goes from 0.3 glancing to 0 head-on, so a head-on hit doesn't send a car spinning from friction alone.
  - The angle is measured from the direction the contact point is moving, not where the car points: a car sliding sideways into a wall counts as head-on.
  - The game's solver stops a car at a wall with almost no bounce; the missing bounce is now added (up to 4 m/s). If the solver throws cars apart faster than the bounce allows (its push to separate overlapping cars leaks into their speed), the extra is taken back, once per hit, up to 4 m/s.
  - Tyre-on-tyre contact is unchanged (rolling tyres, launches): neither paper covers it.
  - Speed = the 1.5 values (bounce by closing speed, walls capped at 0.125), to compare.

### Log
- **Knight check lines** for every hard hit (2 m/s or more), 0.12 s after it: speed, yaw rate and energy kept, next to what Knight's formula (his eq. 15-17) predicts for the same hit. One line per wall hit and per car hit (up to 12 each per 30 s).
- A 30-second summary per angle band (glancing / angled / head-on): energy kept vs Knight, the largest yaw change, hits that **gained** energy (should be none), bounce top-ups, parting speeds cut, and how still cars resting on a wall stay.

## Contact Physics 1.5.0 (changes since 1.4.2; test build, never published)

> Needs Swofty launcher 1.10.64 or newer.

### New
- **Damage: floor and sidepods from car hits** (new option: Off / Light / Realistic / Heavy, default Realistic). A hard hit in the side of a car between its wheels now damages the floor and sidepod on that side, and the game takes downforce off for it with its own damage model (up to 5 % per floor side, the sidepod adds a little drag and engine cooling loss). The car carries on, just slower, like a real car with a damaged floor. On Realistic it starts at 11 km/h closing, a 22 km/h side hit is about a quarter of that floor side and a 54 km/h one damages it fully. Light gives half, Heavy twice as much. Hits add up.

### Changed
- **Punctures come from cuts, not rubbing.** In real F1 a tyre is punctured by a front wing endplate or a carbon edge, not by two tyres touching. A tyre hit by the other car's wing or bodywork now gets the full puncture chance, from 2 km/h closing and full from 14 km/h; tyre against tyre gets only a third of it (full from 22 km/h). Rare / Sometimes / Often = 8 / 20 / 40 % for a hard cut at 150 km/h.
- **Rear tyre taps can spin a car.** When a front tyre hits the rear tyre of the car ahead, that car now gets a turn from the push at its rear corner, like a real "tagged the rear" spin. It's bigger the harder the hit and the harder the car is cornering, because in a corner the rear tyres are already near their limit: the turn is held for a moment (80 ms on a straight, up to 250 ms mid-corner, then fades), so mid-corner a 11 km/h tap turns it about 60 deg/s and can spin it, while on a straight the same tap is a wobble the driver catches. No lift and no broken corner; the car's own grip and driver decide whether it spins. All Crashes levels (Dramatic x1.3, Hollywood x1.8). Rigid body only.
- **No fake breaks on Dramatic.** A hard tyre hit that didn't break the rear corner used to give the car a break-style kick on Dramatic, so an intact car spun like a broken one. That kick is now Hollywood only; on Dramatic a car only snaps round when its corner really breaks.

### Fixed
- **Wheels in replays.** A wheel that came off was made a loose wheel again every time a replay or flashback showed it, next to the game's recorded one: the "wheel disappears and another one glides" bug. Replays now show the game's own recording.
- **Front corners broke as easily as rear ones in car hits.** "Front suspension toughness" only applied to the game's own wall damage; it now applies to car hits too (Tougher = half, Much tougher = a quarter).

### Log
- Every corner broken by a car hit is logged with the car, the corner and the closing speed (and shown top-left with Testing: log contacts).
- Punctures say how many were cuts and how many tyre on tyre; floor damage and rear tyre taps have their own 30-second lines; with Testing: log contacts on, each tap is logged and shows TAPPED top-left. Each tap also gets a result line 3 s later: SPUN (90+ deg sideways), slid and caught (20 - 90 deg) or only a wobble, with the largest slip and yaw rate, and who tapped it; the 30-second line counts them.

## Contact Physics 1.4.2 (changes since 1.4.1)

> Needs Swofty launcher 1.10.64 or newer.

### Fixed
- **Wheel-over-wheel launches were tiny** (0.1 to 1.6 m/s up in the logs) and switched off on Realistic. When a front tyre runs into the rear tyre of the car ahead, it now climbs it by how hard the tyres hit: nothing under 11 km/h closing (just the tyre rub), and at 36 km/h closing the front of the car behind goes up about 4 m/s on Realistic, 5.6 on Dramatic and 8.4 on Hollywood. The push is at the front wheel, so the nose lifts first and a half-overlapping hit also rolls the car.
- **Rear suspensions broke far too easily.** A 7 km/h tyre tap already had the full break chance. Now there's no chance under 7 km/h closing and the full chance from 29 km/h, so a light touch from behind leaves the rear intact and a real hit can still break it. A hard hit that doesn't break the corner only jolts the car from 11 km/h closing (was 5).
- **Punctures came far too often.** On Rare about 1 car touch in 6 punctured a tyre, because the full chance already came at 7 km/h closing. Now light rubbing never punctures: the chance starts at 4 km/h closing and is full from 22 km/h, and the odds are lower (Rare 8 %, Sometimes 20 %, Often 40 % for a hard hit at 150 km/h; was 25 / 50 / 85 %).

## Contact Physics 1.4.1 (changes since 1.4.0)

> Needs Swofty launcher 1.10.64 or newer.

### Fixed
- **Suspension damage from car hits did almost nothing.** In 1.4.0 it added the game's own tiny number for car-to-car contact, so the damage barely moved. Now each hit at a wheel adds a share of what breaks the corner, by how hard the two cars hit. On Realistic, 25 km/h adds about a quarter and 43 km/h breaks it in one go. Light gives half that and Heavy twice as much. Hits add up, so a damaged corner breaks sooner. One hit counts once, even though the game reports it every physics step while the cars touch.
- The log now says how many car hits reached a wheel and how many corners broke, for bug reports.

### Changed
- Category is now **Cars** (was AI).

## Contact Physics 1.3.5 (changes since 1.3.3)

> Needs Swofty launcher 1.10.64 or newer.

### Changed
- **Uses the launcher's own hooks:** the contact physics, crashes and loose wheels now hook the game through Swofty's launcher (the bindings from PR #1637), not their own code patches. They install on every launch and work together with other addons that hook the same places. The game's push function (used for contacts, crash kicks and wheel lifts) is also found by the launcher now, so it keeps working after game updates.

### Fixed
- **Contact Physics could start with most of it switched off** (about 1 game start in 10; the log said "contact hook NOT installed"). This can't happen anymore: the launcher installs the hooks.

## Contact Physics 1.3.4 (changes since 1.3.3; uploaded, never approved)

### Fixed
- **Contact Physics could start with most of it switched off** (about 1 game start in 10): its hooks needed a small block of memory close to the game's code, and when the game had already filled that space, the contact physics, crashes and loose wheels were quietly skipped for that launch (the log said "contact hook NOT installed"). The hooks now use long jumps that work wherever their memory is, so they install on every launch.
- **If a hook still can't be installed**, a small notice now says so in your first session ("CONTACT PHYSICS: A HOOK FAILED - RESTART THE GAME"), instead of the addon silently running without it.

## Contact Physics 1.3.3 (changes since 1.3.2)

### Changed
- **"Your reaction after a hit" is now Off by default.** Turn it on in the addon settings (0.1 to 0.6 s, or Scales with the hit). A value you already picked stays.
- **Launches need a real hit:** on Dramatic and Hollywood, the extra launch of the car behind (its front tyre into a rear tyre) now grows with how hard the tyres hit: nothing for a brush, full from about 15 km/h closing. Before, even a light touch threw it up.

### Fixed
- **Floating cars after a wheel touch:** a launched car now flies from the speed it really got (before, it could be lifted further, to the full push the game had partly absorbed) and comes down with gravity plus its wings' downforce, like a real airborne F1 car (Realistic fully, Dramatic half; Hollywood keeps its slow movie fall). On Dramatic it used to fall slower than real gravity.
- **Loose wheels fly clear again:** since 1.3.1 no wheel that came off was thrown clear of its car (the game moved it before Contact Physics could). Now it is thrown at once, or as soon as the game has finished making it.

## Contact Physics 1.3.2 (changes since 1.2.6)

> AI cars losing control in big spins needs AI Driver Behaviour 0.4.3 or newer.

### New
- **Your reaction after a hit** (new setting, default 0.4 s): AI cars get a short delay after a hit before they can correct (AI Driver Behaviour), and now your car gets one too. For that long after an AI car hits you, you can't steer away the turn the hit gave your car (you can still steer into it). The size is what the hit really did to your car, so a nudge stays a nudge and a big hit costs you as much as it costs the AI. Choose Off (a short twist, as in 1.2.6), 0.1 to 0.6 s, or Scales with the hit. Needs "Damage: your car too" on.
- **Rollovers:** a launched car that rolls keeps rolling in the air instead of coming down on its wheels, so it can land on its side or roof and slide on upside down. On Dramatic and Hollywood a big launch rolls faster (up to 150 / 260 deg/s); Realistic keeps the car's own roll.
- **Rear breaks hit harder on Realistic:** a broken rear corner now gives the car a small kick on Realistic too (before, it only turned, so the car hardly moved). Dramatic and Hollywood are unchanged.

### Fixed
- **Loose wheels in a race** were only thrown clear by luck (the game had not finished making the wheel yet). Now the throw waits for it.
- **Replays:** watching a crash again in the replay no longer counts its rear break again.

### Changed
- New setting "Damage: your reaction after a hit" (13 settings now). New setting texts for Crashes ("how high cars fly and roll") and Damage: your car too.

## Contact Physics 1.3.1 (changes since 1.2.6)

Published 2026-11-20 and replaced by 1.3.2 seven minutes later: the same changes, but your reaction delay after a hit followed AI Driver Behaviour's "Reaction: after a hit" setting instead of having its own.

## Contact Physics 1.2.6 (changes since 1.2.2)

> Works with any AI Driver Behaviour. "AI loses control in big spins" needs **AI Driver Behaviour 0.4.3 or newer**.

### New
- **Your car feels the hit:** with "Damage: your car too" on, a touch with an AI car now gives your car the short twist it gives an AI car, held for a quarter of a second before you can catch it. Before, touches barely moved your car: only AI cars react with a delay (AI Driver Behaviour), so only they were pushed off line. Size by the Crashes level: at most 23 / 40 / 57 deg/s (Realistic / Dramatic / Hollywood).
- **AI loses control in big spins:** an AI car spinning past the point it could catch (sliding 30 degrees or more, or turning 70 deg/s or more) cannot steer until it slows down or straightens, then it catches the car. Spins play out over several turns instead of being pulled straight within a few metres (needs AI Driver Behaviour 0.4.3).
- **Loose wheels fly clear:** a wheel that comes off is thrown outwards and up, so it no longer ends up under its own car (a car sitting on its own wheel shook and spun on).

### Fixed
- **Endless spin after a rear break:** a broken car could spin faster and faster (up to about 500 deg/s at low speed) instead of slowing down, worst with a wheel trapped under it. Slides and spins still die down more slowly than in the game, but never get faster than they started.
- **Slide distances in the log** were inflated by replays and flashbacks.

## Contact Physics 1.2.2 (changes since 0.8.2)

> Works best with **AI Driver Behaviour 0.3.0 or newer**.

### New
- **Crashes** (Realistic / Dramatic / Hollywood, default Dramatic): touches now always use real values; this one setting decides how hard a crash plays out. Press **P** in a race (or its pause menu) to switch level live; a small label shows which one.
- **Real flights:** a car thrown up at speed (wheel over wheel, a hop over a nose or sidepod, a kick) now flies on a real arc until it lands, instead of being pressed back onto the road by its downforce in a tenth of a second. Hills and crests never count as a launch.
- **Long slides and spins:** a sliding, spinning, broken or upside-down car keeps sliding and rotating much longer (the game's tyres kept almost full grip even fully sideways, so spun cars stopped dead). A spun car can now turn 2-3 times and slide 100 m+. Wall and car impacts are never softened.
- **Rear suspension breaks from wheel hits:** only a front tyre into a rear tyre breaks a rear corner (a wing into a tyre breaks nothing). The broken car gets a kick, snaps round and slides on. Rear breaks from wall hits (the game) or Terminal Damage get the snap and slide too.
- **Wheel-over-wheel launch:** the car behind is thrown up at its front wheel.
- **Loose wheels:** a wheel torn off flies off as debris instead of hanging on the game's tethers and dragging the car to a dead stop.
- **Front suspension toughness** (default Tougher): the game broke front corners as easily as rear ones; now the rear is the weak end, like in F1.
- **Jump damage** Off / Damage / Break, and tyre punctures, are harsher and more likely at speed.
- **Testing: log contacts** also shows crash events (breaks, launches, flights, slides) top-left for 6 s.

### Changed
- **Contact Physics has priority over Terminal Damage:** its suspension damage always runs. With Terminal Damage installed, a small notice says so once per game start.
- **Fewer settings (12):** the six Rigid body presets, bounce, friction, aero loss, kick and other single settings are gone or folded into Crashes; Classic is one "Classic: strength" setting; "Damage: your car too" covers punctures, breaks, jumps, launches and flights.
- Touches feel less stiff: taps no longer bounce off springy, rubbing cars no longer grab each other.

### Fixed
- Aero loss works on the November 2026 game build (Swofty's live car values are off there).
- A rare timing bug could drop the spin after a rear break at once.

## Contact Physics 0.8.2 (changes since 0.8.1)

### Fixed
- **The game could look stuck on launch for about a minute** (0 frames) with many addons installed. When it installs its hooks, Contact Physics looks for free memory near the game code. It searched in 64 KB steps with one Windows memory query per step, which took 100,000+ queries when the space around the game is crowded. It now jumps over a whole used region per query and puts all its small hook blocks in one shared block, so the search takes well under a millisecond (in our test of a crowded address space: 95,000 queries and 75 ms before, 0.1 ms now). Thanks to the Swofty Manager review for finding it.
- No setting or physics changes.

## Contact Physics 0.8.1 (changes since 0.8.0)

### New
- **Choose the contact model** ("Physics: contact model"): **Rigid body** (the new physics, default) or **Classic** (the 0.5 contact with set spin, twitch and tyre lift effects, so cars fly more on wheel-to-wheel contact). Players asked for the old one back. The Classic settings (AI spin from hits, twitch, who spins, rear hit, wheel-over-wheel lift, wheel-to-wheel push) are back too.

### Changed
- **Settings in groups:** Physics, Rigid body, Classic, Contact, Walls, Aero, Damage, Testing. Each model's settings say which model they belong to. Walls, aero loss, punctures and damage work with both models; energy-based wing damage needs Rigid body.

## Contact Physics 0.8.0 (changes since 0.6.6)

> **Important:** install AI Driver Behaviour 0.2.0 or newer together with this version. The AI reaction time moved there (see "Moved").

### New
- **Wall physics** (on): cars scrape along walls and lose speed, and barriers absorb most of a hit's energy, so a car no longer bounces back off a wall like a pinball. Loose car parts, cones, signs and kerbs don't count as walls.
- **Aero loss when sideways** (Realistic): a sliding or spinning car loses most of its downforce, like a real F1 car, so a spin slides further. Realistic = down to 30 % when fully sideways, Strong = 12 %, Off = the game.
- **Energy-based wing damage** (Normal): hard car-to-car hits add front-wing damage that grows with the energy of the hit (speed squared), on top of the game's own. Off / Normal / High.
- **Equal damage for AI cars** (on): the game gives AI cars a different damage factor than your car. Now they take the same damage from a hit as you would (wing, body parts, suspension).
- **Leave suspension to Terminal Damage** (on): if the Terminal Damage addon is installed, this addon changes no suspension damage, so the two don't fight.

### Changed
- **Bounce depends on the speed of the hit:** gentle touches bounce a bit more, high-speed hits less. Friction gets weaker at high sliding speeds.
- Less CPU work on the physics thread (about 0.1 - 2.5 ms per second in our tests).

### Moved
- **"Contact: AI reaction time"** is now **"Reaction: after a hit"** in AI Driver Behaviour 0.2.0. Contact Physics still finds the hits and passes them on. Without AI Driver Behaviour 0.2.0 the AI reacts to hits at once, like in the game.
- **From now on:** Contact Physics = what happens to a car (contact, walls, aero, damage). AI Driver Behaviour = how the AI drives. No setting is in both.

## Contact Physics 0.6.6

- Removed the hotkeys (Ctrl+F9 softening, Ctrl+F10 wheel push) and the "On-screen messages" option. Everything is set in the addon settings.

## Contact Physics 0.6.2

- New icon (top view of a car punting another car's rear corner).
- No other changes; the physics and settings are the same as 0.6.1.
