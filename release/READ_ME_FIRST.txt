Contact Physics for F1 25 - Swofty Launcher addon (kizi.ai-tweaks) v1.3.3 - EXPERIMENTAL
==========================================================================================

Every car-to-car touch gets a rigid-body response: the push comes from both cars' mass and inertia at the point where they
touch, with real bounce and grip and rolling tyres that rub against each other. AI cars are pushed too (the game itself
only pushes your car), and AI against AI touches count. The older contact (0.5: set spin, twitch, tyre lift and wheel push)
is a choice: "Physics: contact model" Rigid body (default) or Classic.

WHO DOES WHAT: this addon = what happens to a CAR (contact, walls, aero, damage, crashes). AI Driver Behaviour
(kizi.ai-driver-behaviour) = how the AI DRIVES (racecraft, slides and spins, reaction time). No setting is in both.

This is an experiment. It changes how the game handles car contact in memory; the effect on racing is tuned by test
races, not proven, and may be unstable. Back up your save before using it.

WHAT IT CHANGES (memory only, nothing on disk)
  Contact physics: the game's car-to-car contact code edits each contact before the game solves it. The addon adds a
    small jump at the end of that code and, for every touch between two cars, works out an impulse from both cars'
    mass, inertia, speeds and the contact point (bounce, friction; tyre on tyre also with the tyres' rolling speed) and
    applies it with the game's own apply-impulse function. The game's solver still does the main push of a hit, so the
    game's damage system sees how hard the hit was; the addon adds the bounce, friction and tyre rub on top.
  Crashes (Realistic / Dramatic / Hollywood; in a race P = next level): touches are always real, the level sets how a
    crash plays out:
    - Flights: a car thrown up at speed (a wheel climbing a wheel, a hop over a nose, a kick) flies on a gravity curve
      until it lands, pressed down by its wings as a real F1 car is (its floor stops working off the road). The game would
      press it back onto the road with its full downforce within a tenth of a second.
    - Rollovers: a launched car that rolls keeps rolling in the air (on Dramatic and Hollywood a real launch rolls faster),
      so it can come down on its side or roof and slide on upside down.
    - Slides: a spinning, broken or upside-down car loses its speed and spin more slowly (the game's tyres keep nearly
      full grip at any slip angle), so it slides and turns on like a real spun car - never faster than it started.
    - Rear breaks: a front tyre into another car's rear tyre at speed can break that rear corner (setting); the broken
      car gets a kick (small on Realistic) and a snap (it pivots round the broken corner). Rear breaks by the game or
      Terminal Damage get the snap and the slide too. A break you watch again in a replay does not count again.
    - Wheel over wheel: the car behind is launched. Nose up or sideways a car loses its downforce.
    - Your reaction after a hit: with "Damage: your car too" on, after an AI car hits you, you can't steer away the turn
      the hit gave your car for a moment (setting "Damage: your reaction after a hit", off by default; 0.4 s is what AI
      cars get from AI Driver Behaviour by default; you can still steer into it). Off = a short twist instead.
  Walls: cars scrape along walls (friction) and barriers absorb most of a hit's energy (no pinball rebound).
  Energy-based wing damage: hard car-to-car hits add front-wing damage that grows with the energy of the hit.
  Punctures: a hard hit at a tyre can give it a puncture, through the game's own puncture function.
  Loose wheels: a wheel torn off flies free instead of hanging on the game's tethers, thrown clear of its car as soon
    as the game has finished making it.
  Suspension after a jump: a car that flies and lands can get one corner of its suspension damaged (or broken), by
    chance; written into the game's own suspension damage counters, up to the game's own breaking point.
  Front suspension: front corners are tougher than the rear (in F1 the rear is the vulnerable end).
  Equal damage: AI cars get your car's damage factors (the game gives them different ones), so the same hit damages
    them as much as you.
  Softening: the two car-to-car contact assist switches (game: on) are set to off.
  AI driving is not in this addon: the AI's reaction after a hit and to a slide is in AI Driver Behaviour (0.2.0 or
    newer). This addon finds the hits and passes them on; without AI Driver Behaviour there is no reaction hold. With AI
    Driver Behaviour 0.4.3 or newer an AI car in a big spin also loses control until it slows or straightens.
  Terminal Damage: this addon has priority over its suspension damage (1.2.2). Its own suspension damage always runs; if
    Terminal Damage's suspension model is on too, both run. A small notice says so once per game start.
  Contact log (testing only, off by default): writes touches to swofty\loader.log and shows crash events on screen.

INSTALL
Needs Swofty Launcher 1.7.0 or newer. Drag this .zip onto the Swofty Launcher (Addons panel) and turn the addon on. Don't unzip it, don't run anything.
Settings: on the addon's row in the launcher, or ADDON SETTINGS in game. All settings change live.
Do not run it together with the test addons kizi.contact-sim-light / kizi.contact-sim-heavy (same hook).

WHAT IS IN THIS ZIP
  swofty.json               the addon's info for Swofty (name, version, settings, what to load)
  native\kizi_ai_tweaks.dll in-game part: contact physics, crashes, walls, aero, damage, punctures, jump damage
  icon.png                  the addon's logo
  source_code\              the complete source code and how to build it
  LICENSE.txt, THIRD_PARTY_LICENSES.txt

WHAT IT DOES AND DOESN'T DO
- No internet, installs nothing, nothing at startup, no registry or system changes, starts no other programs.
- The DLL only touches the memory of the game it runs in (F1 25). It writes no files (it reads Swofty's settings.json
  once, to see whether Terminal Damage's suspension damage is on).
- Game files on disk are not changed.

WHY ANTIVIRUS MIGHT COMPLAIN
The DLL is a small native file that is not code-signed. The source code is included so anyone can check it.

CREDITS
Swofty for the Swofty Launcher and its MIT-licensed SDK. Made with the help of an AI assistant.
